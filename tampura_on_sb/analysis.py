#!/usr/bin/env python3
"""The tables of a path 5 batch: both arms on the same seeds of `run boxels`
(PLAN section 8).  Standard library only; python3 -I -B analysis.py OUT [OUT ...]

Reads OUT/results.jsonl (tampura_on_sb/batch.py), writes OUT/summary.txt and
prints it.  The primary success is the world-state test (PLAN section 6): SB's
own verifier, TAMPURA's Held(T) in its executing world; TAMPURA's own reward
and "held and at home" are the second columns.

Counting (as BF#63): an episode counts if it ended with an outcome (success,
failure, or the cap, a failure of that arm); a crashed episode does not, and a
seed whose arm has no counted episode leaves the pairs for both arms and is
listed.  Wilson 95 % intervals; exact two-sided McNemar on the discordant pairs.

Two wall budgets, both from the recorded wall time of the episode: 900 s, the
cap BF#63 ran both arms under on the cluster, and the kill cap of this batch
(1800 s: the laptop is shared, and one TAMPURA planning step alone took 458 s
under a load average of 6 to 7).  An episode that succeeded after more than a
budget counts as a failure under that budget.  Two step budgets: TAMPURA as
configured (20 steps) and SB as `run boxels` runs it, plus SB's 20-step
re-count by BF#63's t_equiv rule (picks + places + senses + observes, + 1
go-home on a success; a success past 20 is a failure).
"""
import json
import math
import os
import statistics
import sys

Z = 1.959964
BUDGETS = (900, None)      # None: the kill cap of the batch, whatever it was


def wilson(k, n):
    if n == 0:
        return (float('nan'), float('nan'))
    p = k / n
    d = 1 + Z * Z / n
    c = (p + Z * Z / (2 * n)) / d
    h = Z * math.sqrt(p * (1 - p) / n + Z * Z / (4 * n * n)) / d
    return (c - h, c + h)


def mcnemar_exact(b, c):
    """Two-sided exact p on b and c discordant pairs."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def load(paths):
    rows = []
    for p in paths:
        f = p if p.endswith('.jsonl') else os.path.join(p, 'results.jsonl')
        with open(f, encoding='utf-8') as fh:
            rows += [json.loads(l) for l in fh if l.strip()]
    final = {}
    for r in rows:      # the last counted attempt of an (arm, seed); else the last row
        k = (r['arm'], r['seed'])
        counted = r['status'] in ('success', 'failure', 'cap')
        if k not in final or counted or final[k]['status'] == 'crashed':
            if k in final and final[k]['status'] in ('success', 'failure', 'cap') and not counted:
                continue
            final[k] = r
    return final


def med(xs):
    xs = [x for x in xs if x is not None]
    return round(statistics.median(xs), 1) if xs else None


def fmt_ci(k, n):
    lo, hi = wilson(k, n)
    return '%d/%d = %.2f (Wilson %.2f to %.2f)' % (k, n, k / n if n else float('nan'), lo, hi)


def ok(r, budget):
    """Success of an episode record under a wall budget (None: no extra budget)."""
    if not r or not r.get('success'):
        return False
    return budget is None or (r.get('wall_s') is not None and r['wall_s'] <= budget)


def pairs_block(title, seeds, a, b, name_a, name_b, out):
    both = sum(1 for s in seeds if a(s) and b(s))
    only_a = sum(1 for s in seeds if a(s) and not b(s))
    only_b = sum(1 for s in seeds if b(s) and not a(s))
    neither = len(seeds) - both - only_a - only_b
    out.append('%s: %d pairs: both %d, only %s %d, only %s %d, neither %d; exact McNemar p = %.3f'
               % (title, len(seeds), both, name_a, only_a, name_b, only_b, neither,
                  mcnemar_exact(only_a, only_b)))


def counted_rows(final, arm):
    return [r for (a, _), r in sorted(final.items(), key=lambda x: x[0][1])
            if a == arm and r['status'] in ('success', 'failure', 'cap')]


def budget_block(final, valid, budget, cap_s, out):
    S = lambda s: final[('S', s)]
    T = lambda s: final[('T', s)]
    label = ('%d s per episode (BF#63\'s cap, counted from the recorded wall time)' % budget
             if budget else '%s s per episode (the kill cap of this batch)' % (cap_s or 'no'))
    out.append('=' * 78)
    out.append('WALL BUDGET %s' % label)
    out.append('=' * 78)
    out.append('SUCCESS (world-state test, counted pairs)')
    out.append('  SB (our arm, run boxels, no step budget): %s'
               % fmt_ci(sum(1 for s in valid if ok(S(s), budget)), len(valid)))
    out.append('  TAMPURA (Held(T) in its world, 20 steps):  %s'
               % fmt_ci(sum(1 for s in valid if ok(T(s), budget)), len(valid)))
    out.append('  TAMPURA own reward (holding(die) and at-home, belief): %s'
               % fmt_ci(sum(1 for s in valid if T(s).get('tampura_reward') and ok(T(s), budget)), len(valid)))
    out.append('  TAMPURA held and arm at home (world):                  %s'
               % fmt_ci(sum(1 for s in valid if T(s).get('world_held_and_home') and ok(T(s), budget)), len(valid)))
    out.append('  SB re-counted under 20 steps (t_equiv <= 20):          %s'
               % fmt_ci(sum(1 for s in valid if ok(S(s), budget) and (S(s).get('t_equiv') or 99) <= 20), len(valid)))
    out.append('')
    pairs_block('PAIRS as run (SB vs TAMPURA Held)', valid, lambda s: ok(S(s), budget),
                lambda s: ok(T(s), budget), 'SB', 'TAMPURA', out)
    pairs_block('PAIRS, SB under 20 steps', valid,
                lambda s: ok(S(s), budget) and (S(s).get('t_equiv') or 99) <= 20,
                lambda s: ok(T(s), budget), 'SB', 'TAMPURA', out)
    pairs_block('PAIRS, SB vs TAMPURA own reward', valid, lambda s: ok(S(s), budget),
                lambda s: bool(T(s).get('tampura_reward')) and ok(T(s), budget), 'SB', 'TAMPURA', out)
    out.append('')
    cs, ct = counted_rows(final, 'S'), counted_rows(final, 'T')
    out.append('ALL COUNTED EPISODES, not paired: SB %s; TAMPURA %s'
               % (fmt_ci(sum(1 for r in cs if ok(r, budget)), len(cs)),
                  fmt_ci(sum(1 for r in ct if ok(r, budget)), len(ct))))
    out.append('')


NO_SCENE = 'Could not place'     # random_pairs_scene: the hidden targets do not fit behind the occluders


def no_scene(final, s):
    """The seed's scene cannot be built (our own generator raises, identically for
    both arms, before any planning): a seed without a scene, not a crash of an arm."""
    rows = [final.get((arm, s)) for arm in ('S', 'T')]
    return all(r and r['status'] == 'crashed' and NO_SCENE in (r.get('crash') or '') for r in rows)


def summarize(final):
    out = []
    scene_less = sorted({s for (_, s) in final if no_scene(final, s)})
    final = {k: r for k, r in final.items() if k[1] not in scene_less}
    seeds_all = sorted({s for (_, s) in final})
    if scene_less:
        out.append('seeds without a scene (random_pairs_scene cannot place the hidden targets; both arms '
                   'stop at scene build, no planning ran): %s' % scene_less)
    valid = [s for s in seeds_all
             if all(final.get((arm, s), {}).get('status') in ('success', 'failure', 'cap')
                    for arm in ('S', 'T'))]
    crashed = [(arm, s) for (arm, s), r in sorted(final.items(), key=lambda x: (x[0][1], x[0][0]))
               if r['status'] == 'crashed']
    out.append('seeds run: %s' % seeds_all)
    out.append('counted pairs (both arms ended with an outcome): %d of %d seeds' % (len(valid), len(seeds_all)))
    if crashed:
        out.append('crashed, counted apart (arm, seed): %s' % crashed)
        for arm, s in crashed:
            c = (final[(arm, s)].get('crash') or '').strip().splitlines()
            out.append('   %s s%d: %s' % (arm, s, c[-1] if c else 'no record'))
    left_out = [s for s in seeds_all if s not in valid]
    if left_out:
        out.append('seeds left out of the pairs: %s' % left_out)
    odd = [(s, final[('T', s)].get('target_source')) for s in seeds_all
           if final.get(('T', s)) and final[('T', s)].get('target_source') not in (None, 'S record')]
    if odd:
        out.append('TARGET NOT FROM THE S RECORD (seed, source): %s' % odd)
    caps = sorted({r.get('cap_s') for r in final.values() if r.get('cap_s')})
    out.append('kill cap(s) of the batch: %s s' % caps)
    out.append('')
    S = lambda s: final[('S', s)]
    T = lambda s: final[('T', s)]
    for budget in BUDGETS:
        budget_block(final, valid, budget, caps[-1] if caps else None, out)

    out.append('=' * 78)
    out.append('STEPS, TIME AND LOAD (counted pairs; independent of the wall budget)')
    out.append('=' * 78)
    out.append('  SB t_equiv (picks+places+senses+observes+1), median over successes: %s'
               % med([S(s).get('t_equiv') for s in valid if S(s)['success']]))
    out.append('  SB dispatched steps (all episodes), median: %s'
               % med([(S(s).get('metrics') or {}).get('steps') for s in valid]))
    out.append('  TAMPURA actions to the first reward 1 (their count), median: %s'
               % med([T(s).get('t_first_reward') for s in valid if T(s).get('tampura_reward')]))
    out.append('  TAMPURA non-no-op actions executed (all episodes), median: %s'
               % med([T(s).get('n_actions_executed') for s in valid]))
    out.append('  wall excludes the wait for the lock')
    out.append('  SB wall %s, planning %s'
               % (med([S(s).get('wall_s') for s in valid]), med([S(s).get('planning_s') for s in valid])))
    out.append('  TAMPURA wall %s, planning (get_action spans) %s, loop %s'
               % (med([T(s).get('wall_s') for s in valid]), med([T(s).get('planning_s') for s in valid]),
                  med([T(s).get('loop_s') for s in valid])))
    out.append('  lock waits (s): SB %s, TAMPURA %s'
               % (med([S(s).get('lock_wait_s') for s in valid]), med([T(s).get('lock_wait_s') for s in valid])))
    ld = lambda arm, i: med([((final[(arm, s)].get('loadavg') or {}).get('start') or [None] * 3)[0]
                             if i == 0 else ((final[(arm, s)].get('loadavg') or {}).get('end') or [None] * 3)[0]
                             for s in valid])
    out.append('  load average (1 min) at the start / end of the episode, median: SB %s / %s, TAMPURA %s / %s'
               % (ld('S', 0), ld('S', 1), ld('T', 0), ld('T', 1)))
    out.append('')
    out.append('PER SEED (S: SB success / t_equiv / wall; T: Held / own reward / actions / wall; load1 at start S/T; target; grid cells; target in first image)')
    for s in seeds_all:
        sr, tr = final.get(('S', s)), final.get(('T', s))
        sc = (tr or {}).get('scene') or {}
        l1 = lambda r: (((r or {}).get('loadavg') or {}).get('start') or [None])[0]
        out.append('  s%-3d S %-8s %-5s t_eq %-4s %6ss | T %-8s Held %-5s own %-5s act %-3s %6ss | load %s/%s | %s | cells %s | in view %s'
                   % (s, sr['status'] if sr else '-', sr['success'] if sr else '-',
                      sr.get('t_equiv') if sr else '-', sr.get('wall_s') if sr else '-',
                      tr['status'] if tr else '-', tr['success'] if tr else '-',
                      tr.get('tampura_reward') if tr else '-', tr.get('n_actions_executed') if tr else '-',
                      tr.get('wall_s') if tr else '-', l1(sr), l1(tr),
                      (sr or {}).get('target') or (tr or {}).get('target'),
                      sc.get('grid_cells'), sc.get('target_in_first_image')))
    return out


def main():
    paths = sys.argv[1:]
    if not paths:
        raise SystemExit(__doc__)
    final = load(paths)
    text = '\n'.join(summarize(final))
    print(text)
    out_dir = paths[0] if os.path.isdir(paths[0]) else os.path.dirname(paths[0])
    with open(os.path.join(out_dir, 'summary.txt'), 'w', encoding='utf-8') as f:
        f.write(text + '\n')


if __name__ == '__main__':
    main()
