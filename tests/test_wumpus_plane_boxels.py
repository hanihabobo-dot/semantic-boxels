"""The boxels of the continuous diagonal Wumpus and the boxel-by-boxel drive
(wumpus/plane_boxels.py), and the texts LW1 gets (wumpus/plane_lw1.py).  No
planner and no window here."""
import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from wumpus import lw1_exec, lw1_problem, plane, plane_lw1          # noqa: E402
from wumpus.plane_boxels import Partition, PlaneBoxelEnv, clearance  # noqa: E402

SIZES = (5, 6, 7, 10, 15)
BENCH = '/root/lw1-work/cp2fsc-and-replanner/benchmarks/lw1/wumpus'


@pytest.mark.parametrize('n', SIZES)
@pytest.mark.parametrize('merge', (True, False))
def test_partition_covers_the_board_once(n, merge):
    part = Partition(n, merge=merge)
    seen = [c for b in part.boxels for c in b.cells]
    assert sorted(seen) == [(i, j) for i in range(1, n + 1) for j in range(1, n + 1)]
    assert len(set(part.names())) == len(part.boxels)
    assert len(part.candidates) == 2 * (n - 2)
    if not merge:
        assert len(part.boxels) == n * n
    else:
        assert len(part.boxels) < n * n
    for b in part.boxels:
        if b.kind != 'quiet':
            assert len(b.cells) == 1
        for c in b.cells:                      # one percept model per boxel
            assert part.signature[c] == part.signature[b.cells[0]]


@pytest.mark.parametrize('n', SIZES)
def test_adjacent_to_a_candidate_is_having_it_in_the_signature(n):
    """LW1's sensing model and K1d's rule read `adj`: on the merged partition
    a boxel is adjacent to a candidate exactly when it smells of it."""
    part = Partition(n, merge=True)
    cand = {c: part.of_cell[c].name for pair in part.pairs for c in pair}
    for b in part.boxels:
        sig = set()
        for c in b.cells:
            sig |= {cand[x] for x in part.signature[c]}
        adj_cand = {x for x in part.neighbours[b.name] if x in part.candidates}
        assert adj_cand == sig, b.name
        if b.kind == 'quiet':
            assert not adj_cand


@pytest.mark.parametrize('n', SIZES)
@pytest.mark.parametrize('merge', (True, False))
def test_every_move_keeps_half_a_cell_from_everything_else(n, merge):
    part = Partition(n, merge=merge)
    world = plane.PlaneWorld(n, 1)
    env = PlaneBoxelEnv(plane.Episode(world), part)
    # the stand point of a boxel is the entry point of whichever neighbour the robot came from
    stands = {part.start: [world.start]}
    for (a, b) in part.adjacent:
        stands.setdefault(b, []).append(env.way(a, b)[1])
    for (a, b) in part.adjacent:
        for s in stands[a]:
            pts = env.way(a, b)
            assert clearance(part, a, b, pts, s, step=0.05) >= 0.5 - 1e-9, (a, b, s)
            assert part.by_name[b].holds(*pts[1])
            x0, y0, x1, y1 = part.by_name[b].rect      # strictly inside, half a cell from each side
            assert min(pts[1][0] - x0, x1 - pts[1][0], pts[1][1] - y0, y1 - pts[1][1]) >= 0.5 - 1e-9


def _walk(env, names):
    out = []
    for b in names:
        r = env.move(b)
        out.append(r)
        if not r['ok']:
            break
    return out


def test_env_walks_the_edge_to_the_gold_on_state_1():
    # state 1 of 5x5: every wumpus in the A cell (p2-3, p3-4, p4-5); the B side is free
    world = plane.PlaneWorld(5, 1)
    part = Partition(5, merge=False)
    env = PlaneBoxelEnv(plane.Episode(world), part)
    assert env.robot_cell() == 'p1-1'
    pc = env.perceive()
    assert pc['ok'] and not pc['stench'] and not pc['glitter']
    assert env.registry.get_boxel('p1-1').boxel_type.value == 'free_space'
    assert env.registry.get_boxel('p1-2').boxel_type.value == 'shadow'
    res = _walk(env, ['p2-1', 'p3-1', 'p4-1', 'p5-1', 'p5-2', 'p5-3', 'p5-4', 'p5-5'])
    assert all(r['ok'] for r in res)
    pc = env.perceive()
    assert pc['glitter'] and pc['stench']          # the gold's corner always smells
    assert env.grab()['held']
    assert abs(env.driven - 8.0) < 1e-6
    assert not env.move('p4-5')['ok']              # the episode is over


def test_env_dies_in_a_wumpus_square_and_refuses_a_far_boxel():
    world = plane.PlaneWorld(5, 1)
    part = Partition(5, merge=False)
    env = PlaneBoxelEnv(plane.Episode(world), part)
    assert not env.move('p3-3')['ok']              # not adjacent
    _walk(env, ['p1-2', 'p1-3'])
    assert env.perceive()['stench']                # p1-3 is beside p2-3
    r = env.move('p2-3')
    assert r['dead'] == 'wumpus' and not r['ok']


def test_env_reports_the_same_on_merged_boxels():
    world = plane.PlaneWorld(7, 5)
    part = Partition(7, merge=True)
    env = PlaneBoxelEnv(plane.Episode(world), part)
    start = part.by_name[part.start]
    assert start.kind == 'quiet' and (1, 1) in start.cells
    for b in part.neighbours[part.start]:
        e2 = PlaneBoxelEnv(plane.Episode(world), part)
        r = e2.move(b)
        if part.by_name[b].kind == 'candidate':
            continue
        assert r['ok'], (b, r)
        wum = set(world.wumpus_cells)
        truth = bool(part.signature[part.by_name[b].cells[0]] & wum)
        assert e2.perceive()['stench'] == truth


@pytest.mark.parametrize('n', (5, 7, 10))
def test_lw1_texts_name_boxels_lw1_can_parse(n):
    part = Partition(n, merge=True)
    dom, prob = plane_lw1.domain_text(part), plane_lw1.problem_text(part)
    for name in part.names():
        assert '_' not in name and name == name.lower()
        assert lw1_exec.parse_action(f'move_{part.start}_{name}') == ('move', part.start, name)
        assert f' {name}' in dom
    assert dom.count('(:variable wumpus-') == n - 2
    p = lw1_problem.parse(prob)
    assert f'(at {part.start})' in p['init'] and f'(gold-at {part.gold})' in p['init']
    free = [x for x in p['init'] if x.startswith('(not (wumpus-at')]
    assert len(free) == len(part.boxels) - 2 * (n - 2)
    assert not any(c in x for x in free for c in part.candidates if x == f'(not (wumpus-at {c}))')


@pytest.mark.parametrize('n', (5, 7, 10))
def test_unmerged_lw1_problem_equals_lw1s_own(n):
    """With --merge off the boxels are the grid's cells and the problem is
    LW1's p<NN>d/p.pddl fact for fact; the domain differs from theirs in
    nothing but layout (same constants, same pair variables)."""
    theirs = os.path.join(BENCH, f'p{n:02d}d')
    if not os.path.isdir(theirs):
        pytest.skip('LW1\'s benchmark files are not on this machine')
    part = Partition(n, merge=False)
    with open(os.path.join(theirs, 'p.pddl')) as f:
        assert lw1_problem.compare(plane_lw1.problem_text(part), f.read()) == {}
    with open(os.path.join(theirs, 'd.pddl')) as f:
        their_dom = f.read()
    def tokens(text):          # comments dropped: their files differ in them from size to size
        return ' '.join(line.split(';')[0] for line in text.splitlines()).split()
    assert tokens(plane_lw1.domain_text(part)) == tokens(their_dom)
