"""The continuous classic Wumpus in whole numbers (Hani, 3 Dec): every box 1 wide, the stench box 1 past
the wumpus box's edge, the robot sensing only where it stands (meeting of 1 Dec: one radius, round the
wumpus).  No planner and no window here."""
import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from wumpus import plane_classic as pc                      # noqa: E402
from wumpus import plane_classic_arms as arms               # noqa: E402

WIN_BENCH = r'\\wsl.localhost\Ubuntu\root\lw1-work\cp2fsc-and-replanner\benchmarks\lw1\wumpus'


def test_the_sizes_are_whole_numbers():
    assert pc.SIDE == 1 and pc.HAZARD == 1 and pc.HALF == 1
    w = pc.ClassicWorld(5, (2.5, 2.5), (4.5, 0.5), (0.5, 4.5))
    assert w.contact == 1 and w.reach == pytest.approx(1.5)
    k = pc.Knowledge(5)
    assert k.keep == pytest.approx(0.5)           # a quiet reading clears the robot poses within 0.5 of it
    assert arms.alone_pitch() == pytest.approx(0.5)


def test_the_robot_smells_in_the_eight_cells_round_the_wumpus_and_dies_only_when_the_boxes_overlap():
    w = pc.ClassicWorld(5, (2.5, 2.5), (4.5, 0.5), (0.5, 4.5))
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if (dx, dy) != (0, 0):
                x, y = 2.5 + dx, 2.5 + dy
                assert w.stench(x, y) and w.touches_wumpus(x, y) is None   # next to it, edge to edge: alive
    assert not w.stench(0.5, 2.5) and not w.stench(4.5, 4.5)               # two cells away: quiet
    assert w.stench(1.0, 2.5) and not w.stench(0.99, 2.5)                  # the stench box ends 1 past the edge
    assert w.touches_wumpus(1.51, 2.5) is not None                         # the boxes overlap


def test_the_episode_senses_only_where_the_robot_stands_and_still_finds_the_gold_by_touch():
    w = pc.ClassicWorld(5, (4.5, 4.5), (4.5, 0.5), (2.5, 0.5))
    ep = pc.ClassicEpisode(w, sense_half=0.0)
    env = pc.ClassicEnv(ep)
    r = env.perceive()
    assert r['ok'] and r['gold_in_reach'] is False and r['gold'] is None
    env.move_to(1.6, 0.5)                                                  # the boxes overlap by 0.1
    assert env.perceive()['gold_in_reach'] is True and env.grab()['held']


def test_an_lw1_state_sits_on_cells_of_CELL_and_every_box_stays_in_its_cell():
    for k in (5, 26, 98):
        bench = pc.BENCH if os.path.isdir(pc.BENCH) else WIN_BENCH          # Windows reads WSL's files
        try:
            w = pc.ClassicWorld.from_lw1_state(5, k, bench=bench)
        except (OSError, ValueError) as ex:                                # LW1's files live in WSL
            pytest.skip(f'no LW1 benchmark here: {ex}')
        assert w.n == 5 * pc.CELL
        for kind, xy in (('wumpus', w.wumpus), ('pit', w.pit), ('gold', w.gold_xy)):
            i, j = map(int, w.cells[kind][1:].split('-'))
            for v, c in zip(xy, (i, j)):
                lo, hi = (c - 1) * pc.CELL, c * pc.CELL
                assert lo + pc.SIDE / 2 - 1e-9 <= v <= hi - pc.SIDE / 2 + 1e-9, (k, kind, xy)


def test_the_sketch_is_hanis_2d_board_in_whole_numbers():
    old = list(pc.WALLS)
    try:
        w = pc.maze_world('sketch')
        assert (w.n, w.half, w.start) == (6, 1.0, (0.5, 0.5))
        # every robot spot of the corridor (x 0.5..3.5, y 0.5..4.5): above the bottom band (y >= 1.5)
        # it smells wall to wall, in the band it is quiet, the pit is never felt
        kinds, strips = set(), set()
        for i in range(61):
            for j in range(81):
                x, y = 0.5 + i * 0.05, 0.5 + j * 0.05
                assert w.inside(x, y), (x, y)
                if w.touches_wumpus(x, y) is not None:
                    continue
                assert w.stench(x, y) == (y >= 1.5 - 1e-9), (x, y)
                assert not w.breeze(x, y)
                kinds.add(w.stench(x, y))
                if 2.0 < y < 4.0:                                          # beside the wumpus
                    strips.add('left' if x <= 1.0 + 1e-9 else 'right' if x >= 3.0 - 1e-9 else 'middle')
        assert kinds == {True, False} and strips == {'left', 'right'}
        assert not w.inside(3.6, 1.0) and not w.inside(1.0, 4.6)           # the right wall, the top wall
        assert w.touches_wumpus(3.5, 4.5) is None and w.gold_in_reach(3.5, 4.5)
    finally:
        pc.WALLS = old

def test_on_the_sketch_only_the_one_wumpus_rule_reaches_the_gold():
    # the planner-free walk (a hint, not a planner result): ours' rule (one-step, K1) and the rule
    # without the count (cover) never know anything past the stench to be safe; the rule that knows
    # there is exactly one wumpus (exact, what LW1 told one can conclude) pins it from two stench
    # readings and walks to the gold, as the supervisor's example on 1 Dec
    old = list(pc.WALLS)
    try:
        got = {}
        for rule in pc.RULES:
            w = pc.maze_world('sketch')
            r = pc.predict(w, rule, drive_checked=True)
            got[rule] = (r['solved'], r['why'])
        assert got['one-step'] == (False, 'nothing more is safe')
        assert got['cover'] == (False, 'nothing more is safe')
        assert got['exact'][0] is True, got
    finally:
        pc.WALLS = old

def test_a_wumpus_pinned_to_a_line_stays_possible_for_the_one_wumpus_rule_and_for_lw1():
    # review of 3 Dec (SHOULD 1): on the sketch two stench readings at x 0.5 (the board edge) and 3.5
    # (the right wall) meet edge to edge on the line x = 2, where the wumpus really is.  That line has
    # no width; it must still count as where the wumpus can be.
    old = list(pc.WALLS)
    try:
        w = pc.maze_world('sketch')
        k = pc.Knowledge(w.n, w.half, rule='exact')
        for x, y in ((0.5, 0.5), (0.5, 2.0), (3.5, 2.0)):
            k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
        assert [r['stench'] for r in k.readings] == [False, True, True]
        assert w.touches_wumpus(2.0, 2.2) is not None
        assert not k.clear((2.0, 2.2), 'stench')                            # the robot would die there
        assert k.clear((0.5, 3.0), 'stench') and k.clear((3.5, 3.0), 'stench')   # the strips stay safe
        places = {'v0': {'xy': (0.5, 0.5), 'kind': 'visited'}, 'v1': {'xy': (0.5, 2.0), 'kind': 'visited'},
                  'v2': {'xy': (3.5, 2.0), 'kind': 'visited'}, 'f0': {'xy': (2.0, 2.2), 'kind': 'frontier'}}
        n, pos, reach, block = arms._zones(k, 'stench', places, [('v1', 'f0'), ('f0', 'v1')])
        both = set(pos['v1']) & set(pos['v2'])
        assert both, (pos, n)                                               # LW1's one wumpus fits both readings
        assert both <= set(reach['f0'])                                     # and LW1 sees it can be in reach of f0
        assert both & set(block[('v1', 'f0')])                              # and that the drive there may die
    finally:
        pc.WALLS = old


def test_a_wumpus_edge_to_edge_with_where_the_robot_stood_stays_possible():
    # review of 3 Dec (fixes, SHOULD 1): the robot stood at (1, 3) and (3, 3), each box edge to edge with the
    # wumpus box (box distance exactly 1, alive), so the wumpus can only be on the line x = 2 between them
    old = list(pc.WALLS)
    try:
        w = pc.maze_world('sketch')
        for rule in ('exact', 'cover'):
            k = pc.Knowledge(w.n, w.half, rule=rule)
            for x, y in ((0.5, 0.5), (2.0, 1.4), (1.0, 3.0), (3.0, 3.0)):
                assert w.touches_wumpus(x, y) is None
                k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
            assert [r['stench'] for r in k.readings] == [False, False, True, True]
            assert w.touches_wumpus(2.0, 2.3) is not None
            assert not k.clear((2.0, 2.3), 'stench'), rule                  # the robot would die there
        places = {f'v{i}': {'xy': (r['x'], r['y']), 'kind': 'visited'} for i, r in enumerate(k.readings)}
        places['f0'] = {'xy': (2.0, 2.3), 'kind': 'frontier'}
        n, pos, reach, block = arms._zones(k, 'stench', places, [('v1', 'f0'), ('f0', 'v1')])
        both = set(pos['v2']) & set(pos['v3'])
        assert both & set(block[('v1', 'f0')]), (pos, block)                # LW1 sees the drive up may die
    finally:
        pc.WALLS = old


def test_a_wumpus_on_the_board_edge_edge_to_edge_with_the_robot_stays_possible():
    # review of 3 Dec (fixes): the wumpus flush with the left edge (centre x 0.5), the robot edge to edge with it
    w = pc.ClassicWorld(5, (0.5, 3.0), (4.5, 0.5), (4.5, 4.5))
    k = pc.Knowledge(w.n, w.half, rule='exact')
    for x, y in ((0.5, 0.5), (1.5, 3.0)):
        k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
    assert [r['stench'] for r in k.readings] == [False, True]
    assert w.touches_wumpus(1.0, 3.0) is not None and not k.clear((1.0, 3.0), 'stench')
    assert k.clear((1.5, 3.0), 'stench')                                    # where it stood stays safe
    places = {'v0': {'xy': (0.5, 0.5), 'kind': 'visited'}, 'v1': {'xy': (1.5, 3.0), 'kind': 'visited'},
              'f0': {'xy': (1.0, 3.0), 'kind': 'frontier'}}
    n, pos, reach, block = arms._zones(k, 'stench', places, [('v1', 'f0'), ('f0', 'v1')])
    assert set(pos['v1']) & set(block[('v1', 'f0')]), (pos, block)       # LW1 too: the wumpus fits, the step kills


def test_lw1_alones_squares_are_exact_at_reach_1_5():
    # the smell and kill sets of LW1 alone's points against the world's own tests, boxes of 1 (review of 3 Dec)
    import math
    import random
    rng = random.Random(5)
    for n in (6, 10):
        m, xy, smell, kill = arms.alone_grid(n)
        pitch = arms.alone_pitch()
        sq = lambda v: min(max(int(math.floor((v - 0.5) / pitch)) + 1, 0), m)   # noqa: E731
        for _ in range(3000):
            i, j = rng.randrange(m), rng.randrange(m)
            h = (rng.uniform(0.5, n - 0.5), rng.uniform(0.5, n - 0.5))
            if min(abs((v - 0.5) / pitch - round((v - 0.5) / pitch)) for v in h) < 1e-6:
                continue                                                    # on a square's edge
            c, p = (sq(h[0]), sq(h[1])), xy(i, j)                          # the world's tests, as ClassicWorld's
            assert (pc.bdist(p, h) <= 1.5 + pc.EPS) == (c in smell(i, j)), (n, i, j, h)
            assert (pc.bdist(p, h) < pc.contact() - pc.EPS) == (c in kill(i, j)), (n, i, j, h)


def test_ours_grid_on_the_sketch_keeps_out_of_the_walls():
    old = list(pc.WALLS)
    try:
        w = pc.maze_world('sketch')
        k = pc.Knowledge(w.n, w.half)
        k.add(0.5, 0.5, False, False, None)
        places, moves, _ = arms.grid_places(k, w.n, w.half)
        corridor = [p for p in places.values() if p['xy'][0] <= 3.5 and p['xy'][1] <= 4.5]
        assert len(corridor) == 7 * 9                                       # points 0.5 apart, x 0.5..3.5, y 0.5..4.5
        assert all(not pc.wall_hit(p['xy'][0], p['xy'][1], pc.SIDE / 2, pc.WALLS) for p in places.values())
        assert all(pc.wall_free_line(places[a]['xy'], places[b]['xy'], pc.SIDE / 2, pc.WALLS) for a, b in moves)
        assert all(pc.bdist(places[a]['xy'], places[b]['xy']) == pytest.approx(0.5) for a, b in moves)
    finally:
        pc.WALLS = old


def test_a_grid_drive_of_half_a_box_is_covered_by_the_robot_boxes_at_its_two_ends():
    import random
    rng = random.Random(4)
    pitch = arms.alone_pitch()
    for _ in range(4000):
        a = (rng.uniform(1, 9), rng.uniform(1, 9))
        d = rng.choice(((pitch, 0), (-pitch, 0), (0, pitch), (0, -pitch)))
        b = (a[0] + d[0], a[1] + d[1])
        h = (rng.uniform(0, 10), rng.uniform(0, 10))
        if pc.bdist(a, h) >= pc.contact() and pc.bdist(b, h) >= pc.contact():
            for t in [s / 20 for s in range(21)]:
                assert pc.bdist((a[0] + t * d[0], a[1] + t * d[1]), h) >= pc.contact() - 1e-9

def test_a_recalled_stench_reading_names_every_wumpus_value_for_lw1s_ac3():
    # LW1's AC3 makes its group for the wumpus variable only when every value is an atom the problem names
    # (probe of 4 Dec: with one value named nowhere it ended "there is no group to filter observation")
    import re
    old = list(pc.WALLS)
    try:
        w = pc.maze_world('sketch')
        k = pc.Knowledge(w.n, w.half, rule='exact')
        for x, y in ((0.5, 0.5), (0.902, 0.5), (0.5, 0.905), (0.755, 1.314), (1.075, 0.921), (1.453, 0.77),
                     (1.795, 1.179), (2.175, 1.188), (2.555, 1.459), (2.372, 1.842)):
            k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
        assert [r['name'] for r in k.readings if r['stench']] == ['v9']
        places, moves = arms.lw1_places(k, (2.372, 1.842))
        domain, problem, hidden, table, meta = arms.lw1_problem(k, places, moves, arms._here(places, (2.372, 1.842)))
        values = set(re.findall(r'\(wumpus-in (w\d+)\)', re.search(r'\(:variable wumpus-pos (.*)\)', domain).group(1)))
        assert len(values) == meta['wumpus_values'] >= 2
        rc0 = domain[domain.index('(:action rc0'):domain.index('(:action', domain.index('(:action rc0') + 1)]
        yes, no = [x for x in rc0.splitlines() if 'model-for (stench-var v9)' in x]
        in_reach, out_of_reach = set(re.findall(r'wumpus-in (w\d+)', yes)), set(re.findall(r'wumpus-in (w\d+)', no))
        assert in_reach and out_of_reach and not (in_reach & out_of_reach)
        assert in_reach | out_of_reach == values                            # every value is named
        assert '(not (stench v9)) (or ' in no or len(out_of_reach) == 1     # "no stench" = "in a box out of reach"
        assert '(not (wumpus-in' not in no
        # the same for a reading still to be made (a drive to an offered place), for the wumpus and for the pit
        for obs, pred, var in (('stench', 'wumpus-in', 'wumpus-pos'), ('breeze', 'pit-in', 'pit-pos')):
            vals = set(re.findall(rf'\({pred} (\w+)\)', re.search(rf'\(:variable {var} (.*)\)', domain).group(1)))
            offered = [x for x in places if places[x]['kind'] == 'frontier']
            lines = [x for x in domain.splitlines() if any(f'model-for ({obs}-var {f})' in x for f in offered)]
            assert offered and lines and len(lines) % 2 == 0, (offered, len(lines))
            for a, b in zip(lines[0::2], lines[1::2]):
                assert set(re.findall(rf'{pred} (\w+)', a)) | set(re.findall(rf'{pred} (\w+)', b)) == vals, (a, b)
    finally:
        pc.WALLS = old


def test_a_readings_two_models_split_the_values_and_keep_the_not_form_only_when_none_is_out_of_reach():
    # review of 4 Dec (REVIEW_LW1_MODELS.md, NIT 2): the edge branches of the reading models; plain lists, no map
    W = ['w0', 'w1', 'w2']
    yes, no = [x.strip() for x in arms._reading_models('stench', 'v3', 'wumpus-in', [1], W)]
    assert yes == '(model-for (stench-var v3) (stench v3) (wumpus-in w1))'
    assert no == '(model-for (stench-var v3) (not (stench v3)) (or (wumpus-in w0) (wumpus-in w2)))'
    yes, no = [x.strip() for x in arms._reading_models('stench', 'v3', 'wumpus-in', [0, 2], W)]
    assert yes == '(model-for (stench-var v3) (stench v3) (or (wumpus-in w0) (wumpus-in w2)))'
    assert no == '(model-for (stench-var v3) (not (stench v3)) (wumpus-in w1))'
    # every value in reach: "no breeze" cannot happen there; the (not ..) form, so LW1 still gets its two models
    yes, no = [x.strip() for x in arms._reading_models('breeze', 'f0', 'pit-in', [0, 1], ['q0', 'q1'])]
    assert yes == '(model-for (breeze-var f0) (breeze f0) (or (pit-in q0) (pit-in q1)))'
    assert no == '(model-for (breeze-var f0) (not (breeze f0)) (and (not (pit-in q0)) (not (pit-in q1))))'
    yes, no = [x.strip() for x in arms._reading_models('breeze', 'f0', 'pit-in', [0], ['q0'])]
    assert (yes, no) == ('(model-for (breeze-var f0) (breeze f0) (pit-in q0))',
                         '(model-for (breeze-var f0) (not (breeze f0)) (not (pit-in q0)))')
    # no value in reach: no model, the reading tells LW1 nothing
    assert arms._reading_models('stench', 'f1', 'wumpus-in', [], W) == []
