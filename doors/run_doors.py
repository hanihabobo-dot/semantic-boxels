"""Run our arm on LW1's Doors hidden states, one process per call, resumable.

    python doors/run_doors.py --size 05 --ids 1-25 --out DIR

State k is LW1's broken-hidden file number k (h01.. for p05, h001.. for p07, h0001.. above),
the files their own experiment runs.  One row per state in DIR/results.jsonl:
seed (= k), outcome, actions, moves, blocked, planner_calls, planning_s,
wall_s, mem (peak RSS of this process), and rule 18's fields with partial success
(rule18_fields: drops and collisions "cannot happen" here).  A crash of an episode is written as
outcome 'error' with its exception; nothing is retried.  Output: seed and
outcome only (Hani's minimal-debug rule for evals).
"""
import argparse
import contextlib
import io
import json
import os
import resource
import sys
import time
import traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT in sys.path:          # first, ahead of doors/ (its world.py is not main's world package)
    sys.path.remove(ROOT)
sys.path.insert(0, ROOT)

from doors.gridenv import DoorsEnv                             # noqa: E402
from doors.sb_doors import run_sb_doors                        # noqa: E402
from doors.world import DoorsWorld                             # noqa: E402
from world import world_counts                                 # noqa: E402  (main's world package)

BENCH = '/root/lw1-work/cp2fsc-and-replanner/benchmarks/lw1/doors'


def hfile(size, k):
    return {'05': f"h{k:02d}.pddl", '07': f"h{k:03d}.pddl"}.get(size, f"h{k:04d}.pddl")


def rule18_fields(success):
    """The drop, collision and partial success fields of a Doors episode (Hani, 2026-12-01):
    a grid world with no arm physics, so neither a drop nor a collision can happen; a success is
    clean, never partial."""
    words = world_counts.CANNOT_HAPPEN + ' (grid world, no arm physics)'
    return {'drops': 0, 'collisions': 0, 'drop_detector': words, 'collision_detector': words,
            'clean_success': bool(success), 'partial_success': False, 'partial_success_why': [],
            world_counts.EMPTY_HAND_FIELD: None}


def ids(spec):
    out = []
    for part in spec.split(','):
        a, _, b = part.partition('-')
        out += list(range(int(a), int(b or a) + 1))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--size', required=True)
    ap.add_argument('--ids', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--bench', default=BENCH)
    ap.add_argument('--plan-max-time', type=float, default=60.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, 'results.jsonl')
    have = set()
    if os.path.isfile(path):
        for line in open(path, encoding='utf-8'):
            try:
                have.add(json.loads(line)['seed'])
            except (ValueError, KeyError):
                pass
    p = os.path.join(a.bench, f'p{a.size}', 'p.pddl')
    for k in ids(a.ids):
        if k in have:
            continue
        h = os.path.join(a.bench, f'p{a.size}', 'broken-hidden', hfile(a.size, k))
        t0 = time.time()
        row = {'size': a.size, 'seed': k, 'hidden': os.path.basename(h)}
        try:
            env = DoorsEnv(DoorsWorld.from_files(p, h))
            with contextlib.redirect_stdout(io.StringIO()):
                res = run_sb_doors(env, plan_max_time=a.plan_max_time)
            sb = res['sb']
            row.update(outcome=res['outcome'], reason=res['reason'], actions=sb['actions'],
                       moves=sb['moves'], blocked=sb['blocked'], planner_calls=sb['planner_calls'],
                       planning_s=round(sb['planning_s'], 3),
                       found_rule_plans=sum(1 for x in sb.get('found_rule_cells', []) if x), at_goal=env.robot_cell() == env.goal_cell(),
                       region_sizes=sb['region_sizes'])
        except Exception as ex:                                # a crash is a failure, never retried
            row.update(outcome='error', reason=f'{type(ex).__name__}: {ex}',
                       tb=traceback.format_exc()[-1500:])
        row.update(rule18_fields(row['outcome'] == 'success'))
        row['wall_s'] = round(time.time() - t0, 3)
        row['mem'] = {'peak_rss_kb': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss}
        with open(path, 'a', encoding='utf-8') as f:
            f.write(json.dumps(row) + '\n')
        print(f"p{a.size} {k} {row['outcome']}", flush=True)


if __name__ == '__main__':
    main()
