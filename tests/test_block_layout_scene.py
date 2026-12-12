"""SB_BLOCK_LAYOUT=middle in whole scenes (the reviews of the damage and the middle layout:
D6 and M7).  Instances are built the way `run boxels` builds them (test_full_pipeline.py's
__main__: the pipeline's own parser with run boxels' flags, random.seed and np.random.seed,
random_pairs_scene, --hide-from arm, then BoxelTestEnv(gui=False)), with 9 blocks at the
family's spacing for 9 (0.11 m).

On the first instances of SEEDS that build (until two were redrawn and two not, or the budget
ends), redrawn ones among them: those whose hidden cubes needed new places for the blocks
(world/hide_from.py's redraw, which draws the blocks again by the same rule from the cubes' own
stream and hands their sizes over in the blocks' order):
- the blocks: in the window, in reach, the spacing kept; one on a centre line of each 20 cm
  cell's aim, the blocks that hide the most nearest the base (test_block_layout's rule);
- the hidden cubes: in the 2 cm window, in reach, 10 cm apart;
- a redrawn instance built twice is the same scene.
When no instance met was redrawn the test is skipped after the rules (the redraw unchecked).
SB_BLOCK_LAYOUT is read at import, so the scenes are built in a fresh interpreter.  Builds
only; no episode runs."""
import json
import os
import signal
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
from test_block_layout import blocks_at_aims, hand_out, middle_aims   # noqa: E402

N_BLOCKS, SPACING = 9, 0.11
# 33014 first: by the post-review's arithmetic builder the first of these instances whose blocks
# are drawn again (17 redraws); seven refused instances come before it in plain order
SEEDS = [33014] + [s for s in range(33001, 33061) if s != 33014]
BUDGET_S = 600      # the probe stops starting builds after this; each build has 60 s
TOL = 5e-4          # the blocks and cubes as they stand after the build's settle steps

SCENE_PROBE = r'''
import gc, json, random, signal, sys, time
import numpy as np
import pybullet as p
from console.run_logger import parse_pipeline_args
from world.world_scenes import random_pairs_scene
from world.boxel_env import BoxelTestEnv
from world import world_placement as wp
from sensing import arm_eye

RUN_BOXELS = ['--no-gui', '--scene', 'random-pairs', '--goal', 'holding', '--look', 'boxel', '--eye', 'arm',
              '--interior-regions', 'on', '--hide-from', 'arm']
n, seeds, budget = int(sys.argv[1]), [int(v) for v in sys.argv[2].split(',')], float(sys.argv[3])


class Slow(Exception):
    pass


def on_alarm(signum, frame):
    raise Slow()


signal.signal(signal.SIGALRM, on_alarm)
geometry = {}


def build(seed):
    args = parse_pipeline_args(RUN_BOXELS + ['--seed', str(seed), '--n-occluders', str(n)])
    if getattr(args, 'eye_start_tilt', None) is not None:
        from sensing import start_tilt
        start_tilt.apply(args)
    random.seed(args.seed)
    np.random.seed(args.seed)
    cfg = random_pairs_scene(n_occluders=args.n_occluders, extra_distractors=args.n_extra_distractors,
                             seed=args.seed)
    if getattr(args, 'hide_from', 'fixed') != 'fixed':
        cfg.hide_from = args.hide_from
        cfg.hide_from_joints = arm_eye.parse_joints(getattr(args, 'eye_start_joints', ''))
    env = None
    try:
        signal.alarm(60)
        try:
            env = BoxelTestEnv(gui=False, scene_config=cfg)
        finally:
            signal.alarm(0)
        if not geometry:
            sizes = list(wp.DAMAGE_SIZES_M)
            geometry.update(
                cells=[[float(x), float(y)] for x, y in env._damage_places()[sizes.index(wp.MIDDLE_SIZE_M)][0]],
                base=[float(v) for v in env._ROBOT_BASE_XY], reach=float(env._PANDA_REACH_RADIUS),
                safe_x=[float(v) for v in env._SAFE_TABLE_X_RANGE], safe_y=[float(v) for v in env._SAFE_TABLE_Y_RANGE],
                jitter=wp.MIDDLE_JITTER_M, min_h=wp.MIDDLE_MIN_HEIGHT_M, min_w=wp.MIDDLE_MIN_WIDTH_M,
                window=wp.hidden_window_margin(0.10), layout=wp.BLOCK_LAYOUT, spacing=wp.OBJECT_SPACING_M)
        hidden = {spec.name for spec in cfg.targets[:cfg.n_hidden_targets]}
        blocks, cubes = [], []
        for name, info in env.objects.items():
            if name in ('plane', 'table', 'robot') or getattr(info, 'is_tray', False):
                continue
            pos, _ = p.getBasePositionAndOrientation(info.object_id, physicsClientId=env.client_id)
            rec = {'name': name, 'x': float(pos[0]), 'y': float(pos[1]), 'size': [float(v) for v in info.size]}
            if info.is_occluder:
                blocks.append(rec)
            elif name in hidden:
                cubes.append(rec)
        return {'seed': seed, 'blocks': blocks, 'cubes': cubes, 'n_hidden': int(cfg.n_hidden_targets),
                'redraws': int(getattr(env, 'hide_from_redraws', 0) or 0)}
    finally:
        if env is not None:
            try:
                env.close()
            except Exception:
                pass
        for cid in range(64):          # a build cut by the alarm leaves its client open
            try:
                if p.isConnected(physicsClientId=cid):
                    p.disconnect(physicsClientId=cid)
            except Exception:
                pass
        gc.collect()


start = time.time()
rows, tried, failed = [], [], []
for seed in seeds:
    if time.time() - start > budget:
        break
    tried.append(seed)
    try:
        rows.append(build(seed))
    except BaseException as e:     # an instance that does not build is not this test's question
        if isinstance(e, KeyboardInterrupt):
            raise
        failed.append([seed, type(e).__name__, str(e)[:120]])
        continue
    if sum(r['redraws'] > 0 for r in rows) >= 2 and sum(r['redraws'] == 0 for r in rows) >= 2:
        break
redrew = [r for r in rows if r['redraws'] > 0]
again, again_error = None, None
if redrew:
    try:
        again = build(redrew[0]['seed'])
    except BaseException as e:
        if isinstance(e, KeyboardInterrupt):
            raise
        again_error = '%s: %s' % (type(e).__name__, str(e)[:200])
print(json.dumps({'geometry': geometry, 'rows': rows, 'again': again, 'again_error': again_error, 'tried': tried,
                  'failed': failed, 'secs': round(time.time() - start, 1)}))
'''


def _dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


def test_middle_scenes_keep_the_rules():
    pytest.importorskip('pybullet')
    if not hasattr(signal, 'SIGALRM'):
        pytest.skip('the probe limits each build with SIGALRM (Linux and WSL)')
    env = dict(os.environ)
    for k in ('SB_BLOCK_LAYOUT', 'SB_EDGE_MARGIN', 'SB_OBJECT_SPACING', 'SB_SCENE_SCALE'):
        env.pop(k, None)
    env.update(SB_BLOCK_LAYOUT='middle', SB_OBJECT_SPACING=str(SPACING))
    p = subprocess.run([sys.executable, '-c', SCENE_PROBE, str(N_BLOCKS), ','.join(map(str, SEEDS)), str(BUDGET_S)],
                       cwd=REPO, env=env, capture_output=True, text=True, timeout=BUDGET_S + 300)
    if p.returncode != 0:
        pytest.fail(f"the probe ended with {p.returncode}; its stderr ends:\n{p.stderr[-3000:]}")
    # the probe's JSON line (pybullet may print after it when its threads stop)
    r = json.loads(next(line for line in reversed(p.stdout.strip().splitlines()) if line.startswith('{"geometry"')))
    g, rows = r['geometry'], r['rows']
    print(f"built {len(rows)} of {len(r['tried'])} tried in {r['secs']} s; redraws "
          f"{[(row['seed'], row['redraws']) for row in rows]}; not built {r['failed']}")
    assert g['layout'] == 'middle' and g['spacing'] == SPACING and g['window'] == 0.02
    assert len(g['cells']) == 8
    assert rows, f"none of the {len(r['tried'])} instances tried in {BUDGET_S} s was built: {r['failed']}"
    aims = middle_aims(g['cells'], g['base'], g['reach'])
    (x_lo, x_hi), (y_lo, y_hi) = g['safe_x'], g['safe_y']
    for row in rows:
        blocks, cubes = row['blocks'], row['cubes']
        xys = [(b['x'], b['y']) for b in blocks]
        assert len(blocks) == N_BLOCKS
        assert all(x_lo + 0.03 - TOL <= x <= x_hi - 0.03 + TOL and y_lo + 0.03 - TOL <= y <= y_hi - 0.03 + TOL
                   and _dist((x, y), g['base']) <= g['reach'] + TOL for x, y in xys), row['seed']
        assert all(_dist(a, b) >= SPACING - TOL for i, a in enumerate(xys) for b in xys[i + 1:]), row['seed']
        at = blocks_at_aims(xys, aims, g['jitter'], TOL)
        assert all(len(v) == 1 for v in at.values()) and len(at) == 8, (row['seed'], at)
        got, wanted = hand_out(at, aims, g['base'], [b['size'] for b in blocks], g['min_h'], g['min_w'])
        assert got == wanted, (row['seed'], row['redraws'], got, wanted)
        w = g['window']
        cxy = [(c['x'], c['y']) for c in cubes]
        assert len(cubes) == row['n_hidden']
        assert all(x_lo + w - TOL <= x <= x_hi - w + TOL and y_lo + w - TOL <= y <= y_hi - w + TOL
                   and _dist((x, y), g['base']) <= g['reach'] + TOL for x, y in cxy), row['seed']
        assert all(_dist(a, b) >= 0.10 - TOL for i, a in enumerate(cxy) for b in cxy[i + 1:]), row['seed']
    if not any(row['redraws'] > 0 for row in rows):
        pytest.skip(f"the rules held on the {len(rows)} instances built, but none of the {len(r['tried'])} met in "
                    f"{BUDGET_S} s was redrawn: the redraw and the second build were not checked")
    first = next(row for row in rows if row['redraws'] > 0)
    assert r['again'] is not None, f"the second build of {first['seed']} failed: {r['again_error']}"
    assert r['again']['redraws'] == first['redraws']
    for kind in ('blocks', 'cubes'):
        assert [b['name'] for b in r['again'][kind]] == [b['name'] for b in first[kind]]
        for b, c in zip(r['again'][kind], first[kind]):
            assert abs(b['x'] - c['x']) <= 1e-6 and abs(b['y'] - c['y']) <= 1e-6, (kind, b, c)
