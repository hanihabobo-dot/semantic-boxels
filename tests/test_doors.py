"""Doors (job D, 2026-11-19): the world parser, the env and our arm's loop
(with a breadth-first stand-in for the planner, so no planner runs here)."""
import collections
import os

import pytest

from doors import sb_doors
from doors.gridenv import DoorsEnv
from doors.world import DoorsWorld, cell_name


def _p_pddl(n):
    adj, opened = [], []
    for c in range(1, n + 1):
        for r in range(1, n + 1):
            if r < n:
                adj += [f'(adj p{c}-{r} p{c}-{r + 1})', f'(adj p{c}-{r + 1} p{c}-{r})']
            if c < n:
                adj.append(f'(adj p{c}-{r} p{c + 1}-{r})')
            if c % 2 == 1:
                opened.append(f'(opened p{c}-{r})')
    mid = (n + 1) // 2
    return (f"(define (problem p) (:domain doors) (:objects) (:init {' '.join(adj)} "
            f"(need-start) (at p1-{mid}) {' '.join(opened)}) (:goal (at p{n}-{mid})))")


@pytest.fixture
def files(tmp_path):
    def make(n, doors):
        p = tmp_path / 'p.pddl'
        p.write_text(_p_pddl(n))
        h = tmp_path / 'h.pddl'
        h.write_text('(define (problem x) (:hidden ' +
                     ' '.join(f'(opened p{c}-{r})' for c, r in doors.items()) + '))')
        return str(p), str(h)
    return make


def _bfs(init, goal, max_time):
    at = next(f[1] for f in init if f[0] == 'at')
    ok = {f[1] for f in init if f[0] == 'passable'}
    nb = collections.defaultdict(list)
    for f in init:
        if f[0] == 'adj':
            nb[f[1]].append(f[2])
    prev = {at: None}
    q = collections.deque([at])
    while q:
        c = q.popleft()
        if c == goal[1]:
            path = []
            while prev[c] is not None:
                path.append(('move', prev[c], c))
                c = prev[c]
            return path[::-1], 0.0, ''
        for d in nb[c]:
            if d in ok and d not in prev:
                prev[d] = c
                q.append(d)
    return None, 0.0, ''


def test_the_world_reads_their_files(files):
    w = DoorsWorld.from_files(*files(5, {2: 1, 4: 3}))
    assert (w.n, w.start, w.goal) == (5, 'p1-3', 'p5-3')
    assert w.is_open('p2-1') and not w.is_open('p2-3') and w.is_open('p3-2')
    assert w.sense('p1-1') is True and w.sense('p1-3') is False
    assert w.sense('p2-1') is None and w.sense('p3-3') is True
    assert 'p2-1' not in w.neighbors('p3-1')          # no leftward move, as their adj


def test_the_env_refuses_a_closed_cell(files):
    env = DoorsEnv(DoorsWorld.from_files(*files(5, {2: 1, 4: 3})))
    r = env.move('p2-3')
    assert r['blocked'] and env.robot_cell() == 'p1-3'
    assert env.perceive()['door_in_my_row'] is False


@pytest.mark.parametrize('doors', [{2: 1, 4: 3}, {2: 5, 4: 5}, {2: 3, 4: 1}])
def test_our_arm_reaches_the_goal_without_entering_a_closed_cell(files, monkeypatch, doors):
    monkeypatch.setattr(sb_doors, 'solve', _bfs)
    env = DoorsEnv(DoorsWorld.from_files(*files(5, doors)))
    res = sb_doors.run_sb_doors(env)
    assert res['outcome'] == 'success' and env.robot_cell() == 'p5-3'
    assert env.n_blocked == 0                         # the bit is read before every door
    assert res['sb']['planner_calls'] >= 1


def test_the_runner_plans_for_real_with_the_checkout_on_pythonpath(tmp_path):
    """run_doors.py as sb_batch.sh once called it (PYTHONPATH = the checkout): doors/world.py
    must not stand in for main's world package; one state, the real planner, one row."""
    import json
    import subprocess
    import sys
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    bench = tmp_path / 'bench' / 'p05' / 'broken-hidden'
    bench.mkdir(parents=True)
    (tmp_path / 'bench' / 'p05' / 'p.pddl').write_text(_p_pddl(5))
    (bench / 'h01.pddl').write_text('(define (problem x) (:hidden (opened p2-1) (opened p4-3)))')
    out = tmp_path / 'out'
    proc = subprocess.run([sys.executable, os.path.join(root, 'doors', 'run_doors.py'), '--size', '05',
                           '--ids', '1', '--out', str(out), '--bench', str(tmp_path / 'bench')],
                          capture_output=True, text=True, timeout=300,
                          env=dict(os.environ, PYTHONPATH=root, PYTHONHASHSEED='0'))
    assert proc.returncode == 0, proc.stderr[-2000:]
    (row,) = [json.loads(ln) for ln in (out / 'results.jsonl').read_text().splitlines()]
    assert row['outcome'] == 'success' and row['blocked'] == 0, row
    # rule 18 and partial success (2026-12-01): nothing can drop or collide in a grid world
    assert (row['drops'], row['collisions'], row['clean_success'], row['partial_success'],
            row['partial_success_why'], row['partial_only_empty_hand_hit']) == (0, 0, True, False, [], None)
    assert row['drop_detector'] == row['collision_detector'] == \
        'cannot happen (grid world, no arm physics)'


def test_a_doors_failure_is_neither_clean_nor_partial():
    from doors import run_doors
    f = run_doors.rule18_fields(False)
    assert (f['clean_success'], f['partial_success'], f['partial_only_empty_hand_hit']) == \
        (False, False, None)


def test_the_controller_cannot_read_the_hidden_state(files):
    env = sb_doors._Blind(DoorsEnv(DoorsWorld.from_files(*files(5, {2: 1, 4: 3}))))
    with pytest.raises(AttributeError):
        env.world
