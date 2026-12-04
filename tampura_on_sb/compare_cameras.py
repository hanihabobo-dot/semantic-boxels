#!/usr/bin/env python3
"""TAMPURA with our fixed camera against TAMPURA with its own hand camera, beside
our arm, on the same seeds of `run boxels` (path 5, P5-Q6).  Standard library only:

  python3 -I -B compare_cameras.py BATCH1_DIR HAND_DIR [B_DIR]

BATCH1_DIR holds batch 1's results.jsonl (arm S and arm T with the fixed camera,
2026-11-06), HAND_DIR the hand batch's (arm T only, camera `hand`: their hand
camera for every image, as find_dice runs; Hani, 2026-11-07: "it should be able
to run exactly like it did in their env, and sense its standard anyway").  The
optional B_DIR holds rows of the variant `hand_looks` (our camera for the first
image, their hand camera for the looks), run on a few seeds before Hani's words
reached the session; they get a table of their own and are not in the pairs.
Writes HAND_DIR/camera_comparison.txt and prints it.  Arm S's rows are batch 1's:
arm S is not run again.

Success is analysis.py's: Held(T) in the executing world.  TAMPURA's executor is
kinematic (no stepping), so its Held(T) is a geometric test, SB's a physical one;
that stays the first caveat of every table.  The hand camera is deviation D-1 of
our env (GLUE.md): a sensor SB does not have.

Look columns, per TAMPURA episode (counted from the recorded action strings):
  looks   number of look actions executed
  rep     look actions that repeat the action right before them exactly (same
          object, same occluder, same conf alias): the look loop
  run     the longest run of one identical look
  saw     (hand batches only) looks whose image showed the target
"""
import importlib.util
import json
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('analysis', os.path.join(HERE, 'analysis.py'))
analysis = importlib.util.module_from_spec(spec)
spec.loader.exec_module(analysis)

COUNTED = ('success', 'failure', 'cap')


def look_stats(actions):
    """(looks, repeats, longest run of one identical look) of a list of action strings."""
    looks = repeats = longest = run = 0
    prev = None
    for a in actions or []:
        is_look = a.startswith('look(')
        if is_look:
            looks += 1
            run = run + 1 if a == prev else 1
            repeats += a == prev
        else:
            run = 0
        longest = max(longest, run)
        prev = a
    return looks, repeats, longest


def saw_target(row):
    """Looks of a hand-batch row whose image showed the target; None where not recorded."""
    logged = row.get('looks')
    if logged is None:
        return None
    return sum(1 for l in logged if l.get('target_seen'))


def first_image(row):
    """(objects in the first image, target in it, unseen cells of the belief grid after it)."""
    sc = (row or {}).get('scene') or {}
    return (len(sc.get('objects_in_first_image') or []), bool(sc.get('target_in_first_image')),
            sc.get('grid_cells_unseen'))


def counted(final, arm, seed):
    r = final.get((arm, seed))
    return r if r and r['status'] in COUNTED else None


def med(xs):
    return analysis.med(xs)


def summarize(final1, final_hand, final_b=None):
    out = []
    seeds = sorted({s for (arm, s) in final_hand if arm == 'T'})
    valid = [s for s in seeds
             if counted(final1, 'S', s) and counted(final1, 'T', s) and counted(final_hand, 'T', s)]
    left = [s for s in seeds if s not in valid]
    S = lambda s: final1[('S', s)]
    TF = lambda s: final1[('T', s)]
    TH = lambda s: final_hand[('T', s)]
    out.append('TAMPURA with our fixed camera (batch 1) against TAMPURA with its own hand camera (camera hand),')
    out.append('beside our arm S (batch 1, not run again), the same seeds and targets of `run boxels`.')
    out.append('CAVEAT FIRST: TAMPURA executes kinematically (teleport and attach, no stepping); its Held(T) is a')
    out.append('geometric test of both finger pads at the target, SB\'s is a physical one (contact force).')
    out.append('DEVIATION D-1: TAMPURA senses through its own hand camera, for the first image and every look, as')
    out.append('find_dice runs; SB has no such sensor. Arm S keeps its fixed camera.')
    out.append('seeds run in the hand batch: %s; counted in all three columns: %d%s'
               % (seeds, len(valid), '; left out: %s' % left if left else ''))
    targets = sorted({TH(s).get('target_source') for s in valid})
    out.append('target of each seed: the S record of batch 1 (target_source in the hand batch: %s)' % targets)
    out.append('')

    out.append('=' * 78)
    out.append('SUCCESS (Held(T) in the executing world, no wall budget beyond the kill cap)')
    out.append('=' * 78)
    ok = lambda r: bool(r and r.get('success'))
    out.append('  SB, our arm (batch 1, run boxels):       %s' % analysis.fmt_ci(sum(ok(S(s)) for s in valid), len(valid)))
    out.append('  TAMPURA, fixed camera (batch 1):         %s' % analysis.fmt_ci(sum(ok(TF(s)) for s in valid), len(valid)))
    out.append('  TAMPURA, own hand camera (this batch):   %s' % analysis.fmt_ci(sum(ok(TH(s)) for s in valid), len(valid)))
    out.append('  TAMPURA own reward (holding(die) and at-home, belief): fixed %s; hand %s'
               % (analysis.fmt_ci(sum(bool(TF(s).get('tampura_reward')) for s in valid), len(valid)),
                  analysis.fmt_ci(sum(bool(TH(s).get('tampura_reward')) for s in valid), len(valid))))
    out.append('  TAMPURA held and arm at home (world):                  fixed %s; hand %s'
               % (analysis.fmt_ci(sum(bool(TF(s).get('world_held_and_home')) for s in valid), len(valid)),
                  analysis.fmt_ci(sum(bool(TH(s).get('world_held_and_home')) for s in valid), len(valid))))
    for budget in (900,):
        okb = lambda r: analysis.ok(r, budget)
        out.append('  under %d s of wall (BF#63\'s cap, from the recorded wall): SB %d, T fixed %d, T hand %d of %d'
                   % (budget, sum(okb(S(s)) for s in valid), sum(okb(TF(s)) for s in valid),
                      sum(okb(TH(s)) for s in valid), len(valid)))
    out.append('')
    analysis.pairs_block('PAIRS, SB vs TAMPURA hand camera', valid, lambda s: ok(S(s)), lambda s: ok(TH(s)),
                         'SB', 'T-hand', out)
    analysis.pairs_block('PAIRS, SB vs TAMPURA fixed camera (batch 1)', valid, lambda s: ok(S(s)),
                         lambda s: ok(TF(s)), 'SB', 'T-fixed', out)
    analysis.pairs_block('PAIRS, TAMPURA fixed vs hand camera', valid, lambda s: ok(TF(s)), lambda s: ok(TH(s)),
                         'T-fixed', 'T-hand', out)
    out.append('')

    out.append('=' * 78)
    out.append('LOOKS (counted from the actions; rep = a look repeating the action before it exactly)')
    out.append('=' * 78)
    for name, get in (('T fixed', TF), ('T hand ', TH)):
        st = [look_stats(get(s).get('actions')) for s in valid]
        loopers = [s for s, (lk, rp, rn) in zip(valid, st) if rp >= 2]
        out.append('  %s: looks %d in total (median %s per episode), repeats %d, seeds with a loop of 3 or more '
                   'identical looks: %d of %d %s'
                   % (name, sum(x[0] for x in st), med([x[0] for x in st]), sum(x[1] for x in st),
                      len(loopers), len(valid), loopers))
    seen = [saw_target(TH(s)) for s in valid]
    if all(x is not None for x in seen):
        looks_h = [look_stats(TH(s).get('actions'))[0] for s in valid]
        out.append('  T hand: looks whose image showed the target: %d of %d looks; seeds where some look showed it: %d of %d'
                   % (sum(seen), sum(looks_h), sum(1 for x in seen if x), len(valid)))
    out.append('')

    out.append('=' * 78)
    out.append('THE FIRST IMAGE (objects in it, the target in it, unseen cells of the belief grid after it)')
    out.append('=' * 78)
    fi_f = [first_image(TF(s)) for s in valid]
    fi_h = [first_image(TH(s)) for s in valid]
    out.append('  target visible in the first image: fixed camera %d of %d seeds, hand camera %d of %d'
               % (sum(x[1] for x in fi_f), len(valid), sum(x[1] for x in fi_h), len(valid)))
    out.append('  unseen grid cells after it, median: fixed %s, hand %s'
               % (med([x[2] for x in fi_f]), med([x[2] for x in fi_h])))
    out.append('')

    out.append('=' * 78)
    out.append('STEPS AND TIME (counted episodes; wall excludes the wait for the lock)')
    out.append('=' * 78)
    out.append('  TAMPURA non-no-op actions executed, median: fixed %s, hand %s'
               % (med([TF(s).get('n_actions_executed') for s in valid]),
                  med([TH(s).get('n_actions_executed') for s in valid])))
    out.append('  TAMPURA actions to the first reward 1, median over episodes that reached it: fixed %s, hand %s'
               % (med([TF(s).get('t_first_reward') for s in valid if TF(s).get('tampura_reward')]),
                  med([TH(s).get('t_first_reward') for s in valid if TH(s).get('tampura_reward')])))
    out.append('  wall (s), median: SB %s, T fixed %s, T hand %s'
               % (med([S(s).get('wall_s') for s in valid]), med([TF(s).get('wall_s') for s in valid]),
                  med([TH(s).get('wall_s') for s in valid])))
    out.append('  planning (s, get_action spans), median: SB %s, T fixed %s, T hand %s'
               % (med([S(s).get('planning_s') for s in valid]), med([TF(s).get('planning_s') for s in valid]),
                  med([TH(s).get('planning_s') for s in valid])))
    ld = lambda get: med([(((get(s).get('loadavg') or {}).get('start')) or [None])[0] for s in valid])
    out.append('  load average (1 min) at the start of the episode, median: SB %s, T fixed %s, T hand %s'
               % (ld(S), ld(TF), ld(TH)))
    out.append('')

    out.append('PER SEED')
    out.append('  seed target         | S: Held t_eq   wall | T fixed: Held own   act looks rep run   wall |'
               ' T hand: Held own   act looks rep run saw   wall | first image objs/tgt/unseen: fixed | hand')
    for s in valid:
        sr, tf, th = S(s), TF(s), TH(s)
        lf, lh = look_stats(tf.get('actions')), look_stats(th.get('actions'))
        sw = saw_target(th)
        ff, fh = first_image(tf), first_image(th)
        out.append('  s%-3d %-14s | %-5s %-4s %6s | %-5s %-5s %-4s %-5d %-3d %-3d %6s | %-5s %-5s %-4s %-5d %-3d %-3d %-3s %6s'
                   ' | %d/%s/%s | %d/%s/%s'
                   % (s, th.get('target'), sr['success'], sr.get('t_equiv'), sr.get('wall_s'),
                      tf['success'], tf.get('tampura_reward'), tf.get('n_actions_executed'), lf[0], lf[1], lf[2],
                      tf.get('wall_s'),
                      th['success'], th.get('tampura_reward'), th.get('n_actions_executed'), lh[0], lh[1], lh[2],
                      '-' if sw is None else sw, th.get('wall_s'),
                      ff[0], 'T' if ff[1] else 'F', ff[2], fh[0], 'T' if fh[1] else 'F', fh[2]))
    out.append('')
    out.append('LAST NON-NO-OP ACTION OF EACH T EPISODE (fixed | hand)')
    for s in valid:
        last = lambda r: next((a for a in reversed(r.get('actions') or []) if not a.startswith('no-op')), '-')
        out.append('  s%-3d %-40s | %s' % (s, last(TF(s)), last(TH(s))))

    if final_b:
        b_seeds = sorted(s for (arm, s) in final_b if arm == 'T' and counted(final_b, 'T', s))
        out.append('')
        out.append('=' * 78)
        out.append('VARIANT B (camera hand_looks: our camera for the first image, their hand camera for the looks)')
        out.append('run on the seeds below before Hani\'s words reached the session, then stopped; not in the pairs')
        out.append('=' * 78)
        TB = lambda s: final_b[('T', s)]
        out.append('  Held(T): %s over seeds %s' % (analysis.fmt_ci(sum(ok(TB(s)) for s in b_seeds), len(b_seeds)),
                                                  b_seeds))
        hand_run = [s for s in b_seeds if final_hand.get(('T', s)) is not None]   # a seed without a C row is not a failure
        out.append('  same seeds, T fixed (batch 1): %d of %d; T hand (camera hand): %d of %d run'
                   % (sum(ok(final1.get(('T', s))) for s in b_seeds), len(b_seeds),
                      sum(ok(final_hand[('T', s)]) for s in hand_run), len(hand_run)))
        out.append('  seed | B: Held act looks rep run saw wall')
        for s in b_seeds:
            tb = TB(s)
            lb = look_stats(tb.get('actions'))
            sw = saw_target(tb)
            out.append('  s%-3d | %-5s %-4s %-5d %-3d %-3d %-3s %6s'
                       % (s, tb['success'], tb.get('n_actions_executed'), lb[0], lb[1], lb[2],
                          '-' if sw is None else sw, tb.get('wall_s')))
    return out


def main():
    if len(sys.argv) not in (3, 4):
        raise SystemExit(__doc__)
    d1, dh = sys.argv[1:3]
    final1, final_hand = analysis.load([d1]), analysis.load([dh])
    final_b = analysis.load([sys.argv[3]]) if len(sys.argv) == 4 else None
    for name, final, want in (('the hand batch', final_hand, 'hand'), ('the B batch', final_b, 'hand_looks')):
        if final is None:
            continue
        bad = sorted({r.get('camera') for (arm, _), r in final.items() if arm == 'T'} - {want})
        if bad:
            raise SystemExit('%s holds rows of camera %s, not %s' % (name, bad, want))
    text = '\n'.join(summarize(final1, final_hand, final_b))
    print(text)
    with open(os.path.join(dh, 'camera_comparison.txt'), 'w', encoding='utf-8') as f:
        f.write(text + '\n')


if __name__ == '__main__':
    main()
