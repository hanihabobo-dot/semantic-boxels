"""The continuous classic Wumpus, 3 Dec additions: ours on a fixed grid (arm oursg, the fourth
method of the meeting of 1 Dec), LW1's inference option (up | ac3) and how the eval keeps the
two LW1 options apart.  No planner and no window here."""
import os
import random
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from wumpus import plane_classic as pc                      # noqa: E402
from wumpus import plane_classic_arms as arms               # noqa: E402
@pytest.fixture(autouse=True)
def _boxes_of_0_4(monkeypatch):
    # These tests were written for boxes of 0.4 on cells of 1 (the world before Hani's whole numbers
    # of 3 Dec).  The rules do not depend on the size, so they still check the code at that size;
    # the whole-number world has its own tests (test_wumpus_plane_whole.py).
    monkeypatch.setattr(pc, 'SIDE', 0.4)
    monkeypatch.setattr(pc, 'HAZARD', 0.4)
    monkeypatch.setattr(pc, 'CELL', 1)
from wumpus import plane_eval                               # noqa: E402


def test_ours_grid_places_are_lw1_alone_points_every_time():
    k = pc.Knowledge(5, 1.0)
    m, xy, _, _ = arms.alone_grid(5, 1.0)
    for i, j in ((0, 0), (1, 0), (1, 1)):
        k.add(*xy(i, j), False, False, None)
    places, moves, of = arms.grid_places(k, 5, 1.0)
    assert len(places) == m * m == 121                    # the whole grid, no cap, no filter
    assert {x for x, p in places.items() if p['kind'] == 'visited'} == {'g0-0', 'g1-0', 'g1-1'}
    assert of == {'v0': 'g0-0', 'v1': 'g1-0', 'v2': 'g1-1'}
    assert len(moves) == 4 * 11 * 10                      # the four-neighbour drives of lw1a, both ways
    assert all(pc.bdist(places[a]['xy'], places[b]['xy']) == pytest.approx(arms.alone_pitch()) for a, b in moves)
    k.add(0.73, 0.5, False, False, None)                  # the robot stands on grid points only
    with pytest.raises(RuntimeError):
        arms.grid_places(k, 5, 1.0)


def test_ours_grid_at_the_small_box_uses_lw1_alones_finer_pitch():
    k = pc.Knowledge(5, 0.4)
    k.add(0.5, 0.5, False, False, None)
    places, moves, _ = arms.grid_places(k, 5, 0.4)
    m, _, _, _ = arms.alone_grid(5, 0.4)
    assert arms.alone_pitch(0.4) == pytest.approx(0.2) and len(places) == m * m
    assert all(pc.bdist(places[a]['xy'], places[b]['xy']) == pytest.approx(0.2) for a, b in moves)


def test_ours_grid_leaves_out_points_and_drives_in_walls():
    old = list(pc.WALLS)
    try:
        pc.maze_world('sketch')
        k = pc.Knowledge(5, 1.0)
        k.add(0.5, 0.5, False, False, None)
        places, moves, _ = arms.grid_places(k, 5, 1.0)
        assert places and all(not pc.wall_hit(p['xy'][0], p['xy'][1], pc.SIDE / 2, pc.WALLS) for p in places.values())
        assert all(pc.wall_free_line(places[a]['xy'], places[b]['xy'], pc.SIDE / 2, pc.WALLS) for a, b in moves)
        assert len(places) < 121
    finally:
        pc.WALLS = old


def test_a_neighbour_drive_is_covered_by_the_robot_boxes_at_its_two_ends():
    # why K1's (safe ?b) on the end is the whole test on the grid: a hazard box that overlaps the
    # robot anywhere on a drive of one pitch overlaps it at one of the two ends
    rng = random.Random(3)
    for half in (1.0, 0.4):
        pitch = arms.alone_pitch(half)
        for _ in range(4000):
            a = (rng.uniform(1, 4), rng.uniform(1, 4))
            d = rng.choice(((pitch, 0), (-pitch, 0), (0, pitch), (0, -pitch)))
            b = (a[0] + d[0], a[1] + d[1])
            h = (rng.uniform(0, 5), rng.uniform(0, 5))
            if pc.bdist(a, h) >= pc.SIDE and pc.bdist(b, h) >= pc.SIDE:
                for t in [s / 20 for s in range(21)]:
                    q = (a[0] + t * d[0], a[1] + t * d[1])
                    assert pc.bdist(q, h) >= pc.SIDE - 1e-9


def test_lw1_inference_options_are_lw1s_own():
    assert arms.INFERENCE['up'] == arms.OPTIONS
    assert 'lw1:inference:ac3' in arms.INFERENCE['ac3'].split(',')
    assert 'lw1:inference:ac3:create-ad-hoc-groups' in arms.INFERENCE['ac3'].split(',')
    with pytest.raises(ValueError):
        arms.run_lw1(None, 5, inference='fc')


def test_the_eval_keeps_the_two_lw1_options_apart():
    old = {'arm': 'lw1', 'places': 'classic', 'merge': 'touch', 'size': 5, 'state': 5, 'outcome': 'success',
           'solved': True, 'driven': 1.0, 'actions': 3, 'planner_calls': 2, 'planning_s': 1.0, 'boxels': 4}
    new = dict(old, lw1_inference='ac3')
    ours = dict(old, arm='oursg')
    assert plane_eval._inf(old) == 'up' and plane_eval._inf(new) == 'ac3' and plane_eval._inf(ours) == '-'
    lines = plane_eval.table([dict(old), dict(new), dict(ours)])[2:]
    assert len(lines) == 3
    assert any('LW1 unit resolution' in x for x in lines) and any('LW1 AC3' in x for x in lines)
    assert any('on a fixed grid' in x for x in lines)
