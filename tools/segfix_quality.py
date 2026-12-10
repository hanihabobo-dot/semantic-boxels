"""cc_segfix: the own segmentation against the simulator's id mask.

On rendered scenes of the holding task's table (random-pairs: 1 to 4
blocks, as many hidden targets; or scalability: one target, shown or
hidden), the arm camera at its start pose:
  * pixels: per body with at least DETECTION_MIN_PIXELS oracle pixels,
    found (one cluster holds >= half its pixels and is >= half this body),
    split (>= 2 clusters each hold >= 10 % of it), merged (its cluster
    holds >= 10 % of another body too), missed (no cluster holds half);
    spurious clusters (no body is half of it);
  * boxes: the estimates the pipeline makes from each image (perception.
    detect_objects_from_render on the oracle mask and on the own label
    image), per body found under both: centre error and 3D overlap (IoU);
  * the target: recognized by color when the oracle sees it.
Usage (WSL): python tools/segfix_quality.py [n_scenes] [first_seed] [random-pairs|scalability]
Scene seeds are 1..n by default, never the pilot's instances (33000+).
"""
import sys
import time
from pathlib import Path

import numpy as np
import pybullet as p

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sensing import arm_eye, own_segmentation as own  # noqa: E402
from sensing.perception import DETECTION_MIN_PIXELS, detect_objects_from_render  # noqa: E402
from world.boxel_env import BoxelTestEnv  # noqa: E402
from world.own_eye import OwnEye  # noqa: E402
from world.world_scenes import random_pairs_scene, scalability_scene  # noqa: E402

SCENE = sys.argv[3] if len(sys.argv) > 3 else 'random-pairs'


def iou(a, b):
    lo = np.maximum(a[0], b[0])
    hi = np.minimum(a[1], b[1])
    inter = float(np.prod(np.clip(hi - lo, 0, None)))
    va = float(np.prod(a[1] - a[0]))
    vb = float(np.prod(b[1] - b[0]))
    return inter / max(va + vb - inter, 1e-12)


def one_scene(seed, k, hidden):
    if SCENE == 'random-pairs':      # the holding pilot's table: k blocks, k hidden targets
        cfg = random_pairs_scene(n_occluders=k, seed=seed)
    else:
        cfg = scalability_scene(n_occluders=k, n_targets=1, n_hidden=hidden, seed=seed)
    cfg.hide_from = 'arm'
    cfg.hide_from_joints = None
    env = BoxelTestEnv(gui=False, scene_config=cfg)
    try:
        arm_eye.place_arm(env, arm_eye.TABLE_START_JOINTS)
        env.step_simulation(50)
        env.update_object_positions()
        arm_eye.use_start_view(env)
        view, proj = env._view_and_projection_matrices()
        W, H = env.image_width, env.image_height
        _, _, rgb, depth, seg = p.getCameraImage(
            width=W, height=H, viewMatrix=view, projectionMatrix=proj,
            renderer=p.ER_TINY_RENDERER, physicsClientId=env.client_id)
        rgb = np.asarray(rgb, dtype=np.uint8).reshape((H, W, 4))[:, :, :3]
        buf = np.asarray(depth, dtype=float).reshape((H, W))
        seg = np.asarray(seg).reshape((H, W))
        robot = env.objects['robot'].object_id
        names = {i.object_id: n for n, i in env.objects.items()
                 if n not in ('plane', 'table', 'robot')}
        t0 = time.perf_counter()
        S = own.segment(buf, rgb, view, proj, seg == robot, env.table_surface_height)
        t_seg = time.perf_counter() - t0
        eye = OwnEye(env)
        goal = cfg.targets[0].name or "target_1"
        t0 = time.perf_counter()
        own_mask = eye.label(rgb, buf, seg, view, proj)
        t_label = time.perf_counter() - t0
        cam_xy = env.camera_position[:2]
        d_or = detect_objects_from_render(seg, buf, view, proj, names, cam_xy,
                                          env.table_surface_height)
        d_own = detect_objects_from_render(own_mask, buf, view, proj, names, cam_xy,
                                           env.table_surface_height)
        res = dict(bodies=0, found=0, split=0, merged=0, missed=0, spurious=0,
                   centre_mm=[], iou=[], name_ok=0, name_n=0,
                   target_seen=0, target_recognized=0,
                   table_fitted=int(S.table_fitted), t_seg=t_seg, t_label=t_label)
        cl_pix = [set(zip(c.rows.tolist(), c.cols.tolist())) for c in S.clusters]
        body_pix = {}
        for bid, n in names.items():
            r, c = np.nonzero(seg == bid)
            if r.size >= DETECTION_MIN_PIXELS:
                body_pix[bid] = set(zip(r.tolist(), c.tolist()))
        over = {(b, j): len(bp & cp) for b, bp in body_pix.items()
                for j, cp in enumerate(cl_pix)}
        for b, bp in body_pix.items():
            res['bodies'] += 1
            nb = len(bp)
            parts = [j for j in range(len(cl_pix)) if over[(b, j)] >= max(6, 0.1 * nb)]
            best = max(range(len(cl_pix)), key=lambda j: over[(b, j)], default=None)
            found = (best is not None and over[(b, best)] >= 0.5 * nb
                     and over[(b, best)] >= 0.5 * len(cl_pix[best]))
            res['found'] += int(found)
            res['split'] += int(len(parts) >= 2)
            res['missed'] += int(best is None or over[(b, best)] < 0.5 * nb)
            res['merged'] += int(any(
                over[(o, j)] >= max(6, 0.1 * len(body_pix[o]))
                for j in parts for o in body_pix if o != b))
        for j, cp in enumerate(cl_pix):
            if not any(over[(b, j)] >= 0.5 * len(cp) for b in body_pix):
                res['spurious'] += 1
        # Check (c) of the coordinator (10 Dec 10:07): clusters named after a
        # body that is not the oracle's main body for their pixels.
        res['named'] = res['misnamed'] = 0
        for c in S.clusters:
            lab = int(own_mask[c.rows[0], c.cols[0]])
            if lab not in names:
                continue
            ids, cnt = np.unique(seg[c.rows, c.cols], return_counts=True)
            res['named'] += 1
            if int(ids[np.argmax(cnt)]) != lab:
                res['misnamed'] += 1
                res.setdefault('misnamed_list', []).append(
                    (names[lab], names.get(int(ids[np.argmax(cnt)]), int(ids[np.argmax(cnt)])), c.size))
        for n in d_or:
            if n == goal:
                res['target_seen'] += 1
                res['target_recognized'] += int(n in d_own)
            if n in d_own:
                a, b = d_or[n], d_own[n]
                res['centre_mm'].append(1000 * float(np.linalg.norm(a.est_center - b.est_center)))
                res['iou'].append(iou((a.est_min, a.est_max), (b.est_min, b.est_max)))
                # The label the own path gave covers this body's oracle pixels.
                bid = env.objects[n].object_id
                res['name_n'] += 1
                res['name_ok'] += int(np.count_nonzero(own_mask[seg == bid] == bid)
                                      >= 0.5 * np.count_nonzero(seg == bid))
        res['own_only'] = sorted(set(d_own) - set(d_or))
        res['oracle_only'] = sorted(set(d_or) - set(d_own))
        res['stats'] = dict(eye.stats)
        return res
    finally:
        env.close()


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 12
    first = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    tot = dict(bodies=0, found=0, split=0, merged=0, missed=0, spurious=0,
               target_seen=0, target_recognized=0, table_fitted=0, name_ok=0, name_n=0,
               named=0, misnamed=0)
    cm, io, ts = [], [], []
    scenes = 0
    for s in range(first, first + n):
        k = 1 + (s - first) % 4
        hidden = (s - first) % 2
        try:
            r = one_scene(s, k, hidden)
        except Exception as e:          # an unbuildable scene: say so, go on
            print(f"seed {s} blocks {k} hidden {hidden}: not built ({e})")
            continue
        scenes += 1
        for key in tot:
            tot[key] += r[key]
        cm += r['centre_mm']
        io += r['iou']
        ts.append(r['t_seg'] + r['t_label'])
        print(f"seed {s} blocks {k} hidden {hidden}: bodies {r['bodies']} found {r['found']} "
              f"split {r['split']} merged {r['merged']} missed {r['missed']} spurious {r['spurious']} "
              f"target seen {r['target_seen']} recognized {r['target_recognized']} "
              f"own only {r['own_only']} oracle only {r['oracle_only']} "
              f"centre mm {['%.1f' % x for x in r['centre_mm']]} "
              f"iou {['%.2f' % x for x in r['iou']]} table fit {r['table_fitted']} "
              f"named {r['named']} misnamed {r['misnamed']} {r.get('misnamed_list', '')} "
              f"time {r['t_seg'] + r['t_label']:.2f}s stats {r['stats']}")
    print(f"\nSCENES {scenes}  " + "  ".join(f"{k} {v}" for k, v in tot.items()))
    if cm:
        print(f"box centre error mm: mean {np.mean(cm):.2f} median {np.median(cm):.2f} "
              f"max {np.max(cm):.2f}; IoU mean {np.mean(io):.3f} median {np.median(io):.3f} "
              f"min {np.min(io):.3f} (n {len(cm)})")
    if ts:
        print(f"own segmentation time per image s: mean {np.mean(ts):.2f} max {np.max(ts):.2f}")


if __name__ == '__main__':
    main()
