"""The continuous diagonal Wumpus (wumpus/plane.py, plane_view.py, run_plane.py):
the world's rules, the fog bookkeeping, the scripted walk on two states, the
launcher and the pictures.  No window anywhere: the rule and fog tests start
no PyBullet at all, the view tests use the DIRECT client and its software
renderer; run the file under `flock /root/sb_pipeline.lock`."""
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from wumpus import run_plane
from wumpus.plane import (Episode, FogMap, PlaneWorld, display_tile, dist_to_square, n_states,
                          pair_cells)

ROOT = Path(__file__).resolve().parents[1]
# LW1's benchmarks/lw1/wumpus/p05d/h.pddl, its 8 hidden blocks in order (read 2026-11-21)
H_P05D = [('p2-3', 'p3-4', 'p4-5'), ('p2-3', 'p3-4', 'p5-4'), ('p2-3', 'p4-3', 'p4-5'),
          ('p2-3', 'p4-3', 'p5-4'), ('p3-2', 'p3-4', 'p4-5'), ('p3-2', 'p3-4', 'p5-4'),
          ('p3-2', 'p4-3', 'p4-5'), ('p3-2', 'p4-3', 'p5-4')]
EDGE_WALK = '4.5,0.5 4.5,4.5 grab'          # along the near edge, then up the far side
MIRROR_WALK = '0.5,4.5 4.5,4.5 grab'        # up the near side, then along the far edge


def walk(ep, text):
    for w in run_plane.parse_walk(text):
        if ep.over:
            break
        ep.grab() if w[0] == 'grab' else ep.move_to(w[1], w[2])
    return ep


# ------------------------------------------------------------------ the world
def test_states_follow_lw1_order():
    assert n_states(5) == 8 and n_states(7) == 32 and n_states(10) == 256
    assert pair_cells(1) == ((2, 3), (3, 2)) and pair_cells(3) == ((4, 5), (5, 4))
    for s, cells in enumerate(H_P05D, start=1):
        assert tuple(PlaneWorld(5, s).to_dict()['wumpus_cells']) == cells
    w = PlaneWorld(5, 1)
    assert w.start == (0.5, 0.5) and w.gold_xy == (4.5, 4.5) and w.gold_cell == (5, 5)
    assert w.to_dict()['wumpus_squares'] == [[1, 2, 2, 3], [2, 3, 3, 4], [3, 4, 4, 5]]
    for n in (5, 7, 10):                       # exactly one wumpus per pair, in every state
        for s in range(1, n_states(n) + 1, max(1, n_states(n) // 16)):
            cells = PlaneWorld(n, s).wumpus_cells
            assert all(cells[k - 1] in pair_cells(k) for k in range(1, n - 1))


def test_bad_worlds_are_refused():
    for bad in (lambda: PlaneWorld(5, 0), lambda: PlaneWorld(5, 9), lambda: PlaneWorld(2, 1),
                lambda: PlaneWorld(5, 1, stench_rule='nose'), lambda: PlaneWorld(5, 1, body_radius=0.5),
                lambda: FogMap(5, 0.3), lambda: Episode(PlaneWorld(5, 1), window='star'),
                lambda: Episode(PlaneWorld(5, 1), sense_half=-0.1),
                lambda: Episode(PlaneWorld(5, 1), step=0.3)):        # longer than the body radius
        with pytest.raises(ValueError):
            bad()


def test_display_tile_keeps_the_tiles_few():
    assert display_tile(5) == 0.2 and display_tile(8) == 0.2
    assert display_tile(10) == pytest.approx(1 / 3) and display_tile(13) == pytest.approx(1 / 3)
    assert display_tile(14) == 1.0
    for n in (3, 5, 7, 8, 10, 13, 14, 25):
        assert FogMap(n, display_tile(n)).m <= 40


def test_stench_edge_rule():
    w = PlaneWorld(5, 1)                       # wumpuses in p2-3, p3-4, p4-5
    smelly = {(1, 3), (3, 3), (2, 2), (2, 4), (4, 4), (3, 5), (5, 5)}
    for i in range(1, 6):
        for j in range(1, 6):
            if (i, j) in w.wumpus_cells:
                continue
            for dx, dy in ((0.5, 0.5), (0.1, 0.9), (0.95, 0.05)):      # anywhere in the square
                assert w.stench(i - 1 + dx, j - 1 + dy) == ((i, j) in smelly), (i, j)
    assert not w.stench(0.5, 0.5) and not w.stench(4.5, 3.5)
    # the squares are closed: a point on a smelly square's edge smells
    assert w.stench(0.5, 2.0) and w.stench(0.5, 3.0) and not w.stench(0.5, 1.99)


def test_stench_radius_rule_is_one_switch():
    w = PlaneWorld(5, 1, stench_rule='radius', stench_radius=1.0)
    assert w.stench(0.5, 2.5) and w.stench(0.2, 2.5)          # 0.5 and 0.8 from p2-3's square
    assert w.stench(0.5, 1.5)                                 # the corner (1, 2) is 0.71 away
    assert not w.stench(0.5, 0.5) and not w.stench(4.5, 0.5)
    assert not PlaneWorld(5, 1).stench(0.5, 1.5)              # the default rule: quiet there


def test_death_is_the_body_touching_a_square():
    w = PlaneWorld(5, 1)
    assert dist_to_square(0.5, 2.5, (2, 3)) == pytest.approx(0.5)
    assert w.touches_wumpus(0.79, 2.5) is None and w.touches_wumpus(0.81, 2.5) == (2, 3)
    assert w.touches_wumpus(2.1, 1.9) == (2, 3)               # past the corner (2, 2) by 0.14
    assert w.touches_wumpus(2.2, 1.8) is None                 # 0.28 from that corner
    assert PlaneWorld(5, 1, body_radius=0.1).touches_wumpus(0.81, 2.5) is None
    assert w.inside(0.2, 0.2) and not w.inside(0.19, 2.0) and not w.inside(2.0, 4.81)


def test_the_diagonal_shortcut_kills_in_every_state():
    """A point could walk the diagonal through the pairs' shared corners; the
    body cannot (WUMPUS_DIAGONAL.md section 7)."""
    for s in range(1, 9):
        ep = Episode(PlaneWorld(5, s))
        res = ep.move_to(4.5, 4.5)
        assert res.get('dead') and not ep.alive and ep.over
        assert ep.dead_at == PlaneWorld(5, s).wumpus_cells[0]         # pair 1 stops it
        assert ep.x == pytest.approx(ep.y) and 1.8 <= ep.x <= 1.9     # 0.2 before the corner (2, 2)
        assert ep.move_to(0.5, 0.5)['ok'] is False                    # the episode is over


def test_gold_reach_and_grab():
    ep = Episode(PlaneWorld(5, 1))
    assert not ep.world.gold_in_reach(3.9, 4.5) and ep.world.gold_in_reach(4.0, 4.5)
    assert ep.grab() == {'ok': False, 'why': 'the gold is not in reach'} and not ep.held
    ep.move_to(4.5, 0.5)
    assert ep.fog.gold_xy is None                             # 4 cells away: not in the window
    ep.move_to(4.5, 3.4)
    assert ep.fog.gold_xy is None and not ep.percept['gold_in_window']
    ep.move_to(4.5, 3.6)
    assert ep.fog.gold_xy == (4.5, 4.5) and ep.percept['gold_in_window']
    assert ep.grab()['ok'] is False                           # seen, not in reach
    ep.move_to(4.5, 4.1)
    assert ep.grab() == {'ok': True, 'held': True} and ep.held and ep.over and ep.fog.gold_held


def test_moves_are_straight_and_stay_on_the_board():
    ep = Episode(PlaneWorld(5, 1))
    assert ep.steps_to(4.5, 0.5) == 160 and ep.steps_to(0.5, 0.5) == 0
    assert ep.move_to(5.0, 0.5)['ok'] is False and (ep.x, ep.y) == (0.5, 0.5) and ep.steps == 0
    assert ep.move_to(1.5, 0.5)['ok'] and (ep.x, ep.y) == (1.5, 0.5) and ep.steps == 40
    assert all(row[1] == 0.5 for row in ep.trace) and len(ep.trace) == 41
    ep.move_by(-9.0, -9.0)                                    # the key drive stops at the edge
    assert (ep.x, ep.y) == pytest.approx((0.2, 0.2))


# -------------------------------------------------------------------- the fog
def test_fog_at_the_start_and_after_a_walk():
    ep = Episode(PlaneWorld(5, 1))
    fog = ep.fog
    assert fog.m == 25 and fog.codes().shape == (25, 25)
    # the window [-0.5, 1.5]^2: the tiles wholly inside are the first 7 each way
    assert fog.lit[:7, :7].all() and fog.lit.sum() == 49 and fog.seen.sum() == 49
    assert (fog.codes()[:7, :7] == FogMap.LIT).all() and (fog.codes() == FogMap.FOG).sum() == 625 - 49
    assert fog.smell[2, 2] == FogMap.QUIET and (fog.smell != FogMap.UNSENSED).sum() == 1
    ep.move_to(2.5, 0.5)
    # now the window is [1.5, 3.5] x [-0.5, 1.5]: tiles 8..16 by 0..6 are lit; everything
    # it swept, tiles 0..16 by 0..6, stays seen, dimmer
    assert fog.lit.sum() == 63 and fog.lit[8:17, :7].all()
    assert fog.seen.sum() == 17 * 7 and fog.seen[:17, :7].all()
    codes = fog.codes()
    assert (codes[:8, :7] == FogMap.SEEN).all() and (codes[8:17, :7] == FogMap.LIT).all()
    assert (codes[17:, :] == FogMap.FOG).all() and (codes[:, 7:] == FogMap.FOG).all()
    assert (fog.smell[2:13, 2] == FogMap.QUIET).all() and (fog.smell != FogMap.UNSENSED).sum() == 11
    # two windows that each cover half of a tile reveal it together: no strip of fog
    # is left between the window at x = 2.5 and the one at x = 4.5 (they meet at x = 3.5)
    ep2 = Episode(PlaneWorld(5, 1))
    ep2.fog.note({**ep2.percept, 'x': 2.5, 'y': 0.5})
    ep2.fog.note({**ep2.percept, 'x': 4.5, 'y': 0.5})
    assert ep2.fog.seen[8:25, :7].all() and not ep2.fog.lit[17, 0] and ep2.fog.codes()[17, 0] == FogMap.SEEN


def test_circle_window_is_inside_the_square_one():
    sq, ci = Episode(PlaneWorld(5, 1)), Episode(PlaneWorld(5, 1), window='circle')
    ci.move_to(2.5, 2.5 - 2.0)      # same place for both, clear of the board's edges in x
    sq.move_to(2.5, 0.5)
    assert ci.fog.lit.sum() < sq.fog.lit.sum() and not (ci.fog.lit & ~sq.fog.lit).any()
    # by hand: a tile is lit when its farthest corner is within the radius
    t, want = 0.2, 0
    for a in range(25):
        for b in range(25):
            far = max(math.hypot(a * t + dx - 2.5, b * t + dy - 0.5) for dx in (0, t) for dy in (0, t))
            want += far <= 1.0 + 1e-9
    assert ci.fog.lit.sum() == want


def test_stench_marks_follow_the_walk():
    ep = Episode(PlaneWorld(5, 2))            # wumpuses in p2-3, p3-4, p5-4
    ep.move_to(0.5, 4.5)                      # up the near side: p1-3 smells (it touches p2-3)
    fog = ep.fog
    assert (fog.smell[2, 2:9] == FogMap.QUIET).all()          # y in [0.4, 1.8]
    assert (fog.smell[2, 11:14] == FogMap.STENCH).all()       # y in [2.2, 2.8]
    assert (fog.smell[2, 16:23] == FogMap.QUIET).all()        # y in [3.2, 4.6]
    assert (fog.smell[3:, :] == FogMap.UNSENSED).all() and (fog.smell[:2, :] == FogMap.UNSENSED).all()
    codes = fog.codes()
    assert (codes[2, 11:14] == FogMap.STENCH_SEEN).all()      # marked, behind the robot now
    ep.move_to(0.5, 2.5)
    assert ep.fog.codes()[2, 12] == FogMap.STENCH_LIT         # marked and in the window
    stench = [row[2] for row in ep.trace[:161]]
    assert stench == [int(2.0 - 1e-9 <= 0.5 + 0.025 * k <= 3.0 + 1e-9) for k in range(161)]


def test_the_fog_holds_nothing_the_robot_did_not_sense():
    """Two hidden states, the same percepts so far: the same map, bit for bit."""
    eps = [Episode(PlaneWorld(5, s)) for s in (1, 2)]         # they differ in pair 3 only
    for ep in eps:
        ep.move_to(4.5, 0.5)
        ep.move_to(4.5, 1.5)
    a, b = (ep.fog for ep in eps)
    assert (a.codes() == b.codes()).all() and (a.smell == b.smell).all() and a.gold_xy == b.gold_xy
    assert 'world' not in vars(a) and not any(isinstance(v, PlaneWorld) for v in vars(a).values())
    eps[0].move_to(4.5, 2.5)
    eps[1].move_to(4.5, 2.5)                                  # p5-3 touches p5-4: state 2 smells
    assert a.smell[22, 12] == FogMap.QUIET and b.smell[22, 12] == FogMap.STENCH


# ------------------------------------------------------- the walk, two states
def test_edge_walk_reaches_the_gold_on_state_1():
    ep = walk(Episode(PlaneWorld(5, 1)), EDGE_WALK)
    assert ep.alive and ep.held and (ep.x, ep.y) == (4.5, 4.5) and ep.steps == 320
    stench = [(row[0], row[1]) for row in ep.trace if row[2]]
    # the rule: on this walk only the gold's square smells (it touches p4-5)
    assert stench and all(x == 4.5 and y >= 4.0 - 1e-6 for x, y in stench)
    assert len(stench) == 21 + 1              # y = 4.0 .. 4.5 in drive steps, and the grab's percept


def test_the_same_walk_dies_on_state_2():
    ep = walk(Episode(PlaneWorld(5, 2)), EDGE_WALK)
    assert not ep.alive and not ep.held and ep.dead_at == (5, 4)
    assert ep.x == 4.5 and ep.y == pytest.approx(2.8) and ep.steps == 252   # the disc reaches y = 3
    assert ep.fog.death_square == (5, 4) and ep.trace[-1][2] is None
    assert any(row[2] for row in ep.trace)                             # p5-3 smelled before
    ep2 = walk(Episode(PlaneWorld(5, 2)), MIRROR_WALK)
    assert ep2.alive and ep2.held


def test_a_7x7_board_by_the_same_rules():
    """A board the brief does not list: 32 states, five pairs."""
    assert PlaneWorld(7, 1).wumpus_cells == [(2, 3), (3, 4), (4, 5), (5, 6), (6, 7)]
    assert PlaneWorld(7, 32).wumpus_cells == [(3, 2), (4, 3), (5, 4), (6, 5), (7, 6)]
    ep = walk(Episode(PlaneWorld(7, 1)), '6.5,0.5 6.5,6.5 grab')
    assert ep.alive and ep.held and ep.steps == 480
    assert {(row[0], row[1]) for row in ep.trace if row[2]} == {(6.5, round(6.0 + 0.025 * k, 4))
                                                                 for k in range(21)}
    ep = walk(Episode(PlaneWorld(7, 32)), '6.5,0.5 6.5,6.5 grab')
    assert not ep.alive and ep.dead_at == (7, 6) and ep.y == pytest.approx(4.8)
    # p3-1 smells in state 32 (it shares an edge with p3-2): the lower edge has a stench there
    assert {round(row[0], 3) for row in ep.trace if row[2] and row[1] == 0.5} == \
        {round(2.0 + 0.025 * k, 3) for k in range(41)}


def test_sense_radius_zero_reveals_only_the_ground_stood_on():
    ep = Episode(PlaneWorld(5, 1), sense_half=0.0)
    assert ep.fog.lit.sum() == 1 and ep.fog.seen.sum() == 1
    ep.move_to(4.5, 0.5)
    assert ep.fog.lit.sum() == 1 and ep.fog.seen.sum() == 21 and ep.fog.gold_xy is None
    walk(ep, '4.5,4.5 grab')
    assert ep.held and ep.fog.seen.sum() == 41


# --------------------------------------------------------------- the launcher
def run(capsys, *argv):
    code = run_plane.main(list(argv))
    return code, capsys.readouterr()


def test_launcher_walk_success_log_and_record(tmp_path, capsys):
    code, io = run(capsys, '--size', '5', '--seed', '0', '--vis', '0', '--save-dir', str(tmp_path),
                   '--walk', EDGE_WALK)
    assert code == 0
    lines = [ln for ln in io.out.splitlines() if ln.startswith('plane: [')]
    whats = [ln.split(' | ', 1)[1] for ln in lines]
    assert whats == ['start', 'way point 1', 'gold in the window', 'stench begins', 'way point 2', 'grab']
    assert 'at (4.500, 4.000)' in lines[3] and 'stench yes' in lines[3] and 'stench no' in lines[1]
    assert 'gold held yes' in lines[-1] and 'outcome success (gold held at (4.500, 4.500))' in io.out
    assert 'p2-3' not in io.out and 'wumpus square' not in io.out       # no truth unasked
    rec = json.loads((tmp_path / 'episode.json').read_text())
    assert rec['outcome']['outcome'] == 'success' and rec['state'] == 1 and rec['drive_steps'] == 320
    assert rec['instance']['wumpus_cells'] == ['p2-3', 'p3-4', 'p4-5'] and len(rec['trace']) == 322
    assert rec['fog']['stood_stench'] == 3 and 'frames' not in rec


def test_launcher_walk_into_a_wumpus(tmp_path, capsys):
    code, io = run(capsys, '--size', '5', '--state', '2', '--vis', '0', '--save-dir', str(tmp_path),
                   '--walk', EDGE_WALK)
    assert code == 1
    assert '| death: touched the wumpus square p5-4' in io.out and 'stench -    alive no' in io.out
    assert 'outcome death (touched the wumpus square p5-4 at (4.500, 2.8' in io.out
    rec = json.loads((tmp_path / 'episode.json').read_text())
    assert rec['outcome']['outcome'] == 'death' and rec['events'][-1]['what'][0].startswith('death')
    assert [e['what'] for e in rec['events']][:3] == [['start'], ['way point 1'], ['stench begins']]


def test_launcher_state_seed_and_refusals(capsys):
    assert run(capsys, '--seed', '2', '--vis', '0', '--walk', MIRROR_WALK)[0] == 0     # seed 2: state 2
    code, io = run(capsys, '--state', '9', '--vis', '0', '--walk', EDGE_WALK)
    assert code == 2 and 'no state 9' in io.err
    code, io = run(capsys, '--vis', '0')
    assert code == 2 and '--walk or --demo' in io.err
    code, io = run(capsys, '--vis', '0', '--walk', '9,9')
    assert code == 2 and 'not on the board' in io.err
    code, io = run(capsys, '--vis', '0', '--walk', 'north')
    assert code == 2 and 'neither x,y nor grab' in io.err
    code, io = run(capsys, '--vis', '0', '--state', '2', '--demo')
    assert code == 2 and 'state 1 of the 5x5 board' in io.err
    code, io = run(capsys, '--vis', '0', '--walk', '4.5,0.5 grab')
    assert code == 1 and 'grab refused' in io.out and 'outcome ended' in io.out


def test_demo_shows_fog_a_stench_and_the_gold(capsys):
    code, io = run(capsys, '--vis', '0', '--demo', '--show-truth')
    assert code == 0 and io.out.count('stench begins') == 2 and io.out.count('stench ends') == 1
    assert 'the truth (the robot does not know it): wumpus squares p2-3, p3-4, p4-5' in io.out


def test_run_wumpus_hands_over_and_the_grid_line_is_untouched(tmp_path):
    """--continuous goes to run_plane with plain lines; without it run_wumpus.py parses as before."""
    out = subprocess.run([sys.executable, '-B', str(ROOT / 'wumpus' / 'run_wumpus.py'), '--size', '5',
                          '--seed', '0', '--vis', '0', '--save-dir', str(tmp_path), '--continuous',
                          '--walk', EDGE_WALK], capture_output=True, text=True, cwd=str(ROOT), timeout=120)
    assert out.returncode == 0, out.stderr
    assert out.stdout.startswith('plane: continuous diagonal Wumpus 5x5, state 1 of 8')
    assert 'outcome success' in out.stdout and (tmp_path / 'episode.json').exists()
    bad = subprocess.run([sys.executable, '-B', str(ROOT / 'wumpus' / 'run_wumpus.py'),
                          '--log-level', 'normal', '--walk', 'x'],
                         capture_output=True, text=True, cwd=str(ROOT), timeout=120)
    assert bad.returncode == 2 and 'unrecognized arguments: --walk' in bad.stderr


# ------------------------------------------------- the view, without a window
@pytest.fixture
def view_of():
    made = []

    def make(ep, truth=False):
        from wumpus.plane_view import PlaneView
        v = PlaneView(ep.world.n, ep.fog.tile, ep.world.body_radius, gui=False,
                      truth=ep.world.to_dict() if truth else None)
        made.append(v)
        return v

    yield make
    for v in made:
        v.close()


def mean_rgb(rgb, seg, body):
    mask = (seg & ((1 << 24) - 1)) == body
    assert mask.sum() >= 20, f'body {body} has {mask.sum()} pixels in the picture'
    return rgb[mask].mean(axis=0)


def test_view_draws_only_what_the_fog_holds(view_of):
    import pybullet as p
    ep = Episode(PlaneWorld(5, 2))
    view = view_of(ep)
    bodies0 = p.getNumBodies(physicsClientId=view.cid)
    assert view.truth_bodies == []
    assert view.update(ep.fog) == 625 and view.update(ep.fog) == 0       # the whole board once, then only changes
    ep.move_to(0.5, 4.5)
    ep.move_to(0.5, 3.5)
    view.update(ep.fog)
    per_step = []
    ep.on_step = lambda e, pc: per_step.append(view.update(e.fog))
    ep.move_to(1.5, 3.5)
    assert max(per_step) <= 40 and sum(per_step) > 0     # a step recolours a few tiles, never the board
    assert p.getNumBodies(physicsClientId=view.cid) == bodies0 + 4       # the window's four bars, once
    rgb, seg = view.render()
    fog_c = mean_rgb(rgb, seg, view.tiles[20, 5])        # never sensed
    seen_c = mean_rgb(rgb, seg, view.tiles[2, 3])        # walked past, out of the window now
    lit_c = mean_rgb(rgb, seg, view.tiles[6, 20])        # in the window, not stood on
    mark_c = mean_rgb(rgb, seg, view.tiles[2, 12])       # stood on, smelled (p1-3)
    assert fog_c.max() < 60 and fog_c.mean() < seen_c.mean() - 30 < lit_c.mean() - 60
    assert mark_c[1] > 1.8 * mark_c[0] and mark_c[1] > 1.8 * mark_c[2]   # green
    assert abs(float(lit_c[1]) - float(lit_c[0])) < 12                   # plain ground is grey
    # no wumpus anywhere: every tile of the three wumpus squares is fog or plain ground
    codes = ep.fog.codes()
    for i, j in ep.world.wumpus_cells:
        assert set(codes[(i - 1) * 5:i * 5, (j - 1) * 5:j * 5].ravel()) <= {FogMap.FOG, FogMap.SEEN, FogMap.LIT}
    red = (rgb[:, :, 0].astype(int) > 150) & (rgb[:, :, 1] < 70) & (rgb[:, :, 2] < 70)
    magenta = (rgb[:, :, 0] > 180) & (rgb[:, :, 1] < 80) & (rgb[:, :, 2] > 180)
    assert red.sum() == 0 and magenta.sum() == 0


def test_view_truth_gold_and_death(view_of):
    ep = Episode(PlaneWorld(5, 2))
    view = view_of(ep, truth=True)
    assert len(view.truth_bodies) == 3 * 5 + 6
    view.update(ep.fog)
    rgb, seg = view.render()
    magenta = (rgb[:, :, 0] > 180) & (rgb[:, :, 1] < 80) & (rgb[:, :, 2] > 180)
    assert magenta.sum() > 300                           # the truth's frames are in the picture
    ids = seg & ((1 << 24) - 1)
    assert (ids == view.gold).sum() == 0                 # the robot's own gold: not seen yet
    assert (ids == view.truth_gold[-1]).sum() > 0        # the viewer's is there
    walk(ep, '4.5,0.5 4.5,2.0')
    view.update(ep.fog)
    assert ep.fog.gold_xy is None
    ep.move_to(4.5, 4.5)                                 # dies at p5-4
    view.update(ep.fog)
    rgb, seg = view.render()
    ids = seg & ((1 << 24) - 1)
    assert (ids == view.death_mark).sum() > 100 and not ep.alive
    assert all((ids == b).sum() == 0 for b, *_ in view.window_bars)      # no window for the dead


def test_a_10x10_view_stays_cheap(view_of):
    import pybullet as p
    ep = Episode(PlaneWorld(10, 77), tile=display_tile(10))
    view = view_of(ep)
    assert view.m == 30 and view.update(ep.fog) == 900
    # 900 tiles, the wall's four sides, the robot, the gold's pedestal and bar, the death mark,
    # the window's four bars
    assert p.getNumBodies(physicsClientId=view.cid) == 900 + 4 + 4 + 4
    per_step = []
    ep.on_step = lambda e, pc: per_step.append(view.update(e.fog))
    ep.move_to(5.5, 0.5)
    assert max(per_step) <= 20 and p.getNumBodies(physicsClientId=view.cid) == 912


def test_frames_are_saved_headless(tmp_path, capsys):
    frames = tmp_path / 'frames'
    code, io = run(capsys, '--vis', '0', '--state', '2', '--walk', MIRROR_WALK, '--frames', str(frames),
                   '--frame-every', '40')
    assert code == 0
    meta = json.loads((frames / 'frames.json').read_text())
    files = sorted(f for f in os.listdir(frames) if f.endswith('.png'))
    assert files == [f['file'] for f in meta['frames']] and len(files) >= 10 and meta['show_truth'] is False
    from PIL import Image
    img = np.asarray(Image.open(frames / files[-1]).convert('RGB')).astype(int)
    assert img.shape[1:] == (960, 3) and img.shape[0] > 720 + 60     # the scene, the step's line, the legend rows
    board = img[40:720]
    green = (board[:, :, 1] > 1.6 * board[:, :, 0]) & (board[:, :, 1] > 1.6 * board[:, :, 2]) & (board[:, :, 1] > 60)
    dark = board.max(axis=2) < 50
    assert green.sum() > 200 and dark.sum() > 20000      # the stench marks, and fog left of the walk
    code, io = run(capsys, '--vis', '0', '--walk', EDGE_WALK, '--frames', str(frames))
    assert code == 2 and 'holds frames already' in io.err
