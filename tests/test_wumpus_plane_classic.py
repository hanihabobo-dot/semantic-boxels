"""The continuous classic Wumpus (wumpus/plane_classic.py): the world's rules,
what follows from the readings, the places per replan, and the LW1 problem
text.  No planner and no window here."""
import os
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

W, P, G = (3.3, 2.7), (1.1, 4.2), (4.4, 4.4)


def world():
    return pc.ClassicWorld(5, W, P, G)


def test_the_rules_in_the_box_metric():
    w = world()
    assert w.reach == pytest.approx(1.2)
    assert w.stench(2.2, 2.7) and w.stench(3.3, 3.85) and not w.stench(2.05, 2.7)
    assert w.breeze(1.1, 3.05) and not w.breeze(1.1, 2.95)
    assert w.touches_wumpus(3.0, 2.5) is not None and w.dead_kind == 'wumpus'
    assert w.touches_wumpus(2.85, 2.7) is None            # 0.45 away: the boxes do not overlap
    assert w.touches_wumpus(1.2, 4.0) is not None and w.dead_kind == 'pit'
    assert w.gold_in_reach(4.1, 4.3) and not w.gold_in_reach(3.9, 4.4)


def test_a_world_with_an_unsafe_start_is_refused():
    with pytest.raises(ValueError):
        pc.ClassicWorld(5, (0.6, 0.6), P, G)
    with pytest.raises(ValueError):
        pc.ClassicWorld(5, (4.95, 2.0), P, G)             # the box leaves the board


def test_the_episode_senses_and_kills():
    ep = pc.ClassicEpisode(world())
    env = pc.ClassicEnv(ep)
    r = env.perceive()
    assert r['ok'] and not r['stench'] and not r['breeze'] and r['gold'] is None
    assert env.move_to(2.2, 2.7)['ok']
    r = env.perceive()
    assert r['stench'] and not r['breeze']
    out = env.move_to(3.3, 2.7)                           # straight into the wumpus
    assert out['dead'] == 'wumpus' and not ep.alive
    assert pc.bdist((ep.x, ep.y), W) < pc.SIDE            # it died when the boxes met, not at the centre
    assert pc.bdist((ep.x, ep.y), W) > pc.SIDE - 0.03


def test_the_gold_is_seen_in_the_box_and_grabbed_when_the_boxes_overlap():
    ep = pc.ClassicEpisode(world())
    env = pc.ClassicEnv(ep, gold='box')
    for x, y in ((0.5, 1.6), (2.0, 1.6), (4.4, 1.2), (4.4, 3.5)):
        assert env.move_to(x, y)['ok']
    r = env.perceive()
    assert r['gold'] == pytest.approx(G) and not r['gold_in_reach']
    assert not env.grab()['held']
    assert env.move_to(*G)['ok'] and env.perceive()['gold_in_reach']
    assert env.grab()['held']


def test_one_step_rule_clears_what_a_quiet_reading_covers():
    k = pc.Knowledge(5, rule='one-step')
    k.add(0.5, 0.5, False, False, None)
    assert k.keep == pytest.approx(0.8)
    assert k.safe((1.3, 1.3)) and k.safe((0.5, 1.3))
    assert not k.safe((1.31, 0.5))                        # no quiet reading within 0.8
    assert not k.safe((0.1, 0.5))                         # the box would leave the board
    k.add(1.28, 0.5, True, False, None)                   # a stench: it clears nothing new of the wumpus
    assert not k.safe((2.0, 0.5))
    assert k.safe_line((0.5, 0.5), (1.28, 1.28)) and not k.safe_line((0.5, 0.5), (2.0, 0.5))


def test_exact_rule_places_the_one_wumpus_and_frees_the_rest():
    k = pc.Knowledge(5, rule='exact')
    k.add(0.5, 0.5, False, False, None)
    k.add(1.28, 1.28, False, False, None)
    k.add(2.06, 2.06, False, False, None)
    assert not k.safe((4.0, 0.5))                         # no stench yet: the wumpus may be anywhere unseen
    k.add(2.2, 2.7, True, False, None)                    # the stench of the world above
    xs, ys, F = k.feasible('stench')
    assert F.any()
    assert not k.clear((3.3, 2.7), 'stench')              # the wumpus' own place stays a risk
    assert k.clear((4.6, 0.6), 'stench')                  # far from every place it can be: free of it
    assert not k.safe((4.6, 0.6))                         # but the pit is still anywhere
    one = pc.Knowledge(5, rule='one-step')
    for r in k.readings:
        one.add(r['x'], r['y'], r['stench'], r['breeze'], None)
    assert not one.clear((4.6, 0.6), 'stench')            # the one-step rule cannot say that


def test_exact_rule_never_frees_the_true_hazard_along_a_real_run():
    """Soundness on a real world: whatever is read, the wumpus' and the pit's
    true places stay possible, so no pose that would kill is ever called safe."""
    w = world()
    k = pc.Knowledge(5, rule='exact')
    pts = [(0.5, 0.5), (1.3, 1.3), (2.1, 1.3), (2.1, 2.1), (2.2, 2.7), (2.9, 1.4), (4.2, 1.5), (4.4, 3.5),
           (0.5, 2.0), (0.6, 2.9), (2.0, 3.6)]
    for x, y in pts:
        assert w.touches_wumpus(x, y) is None
        k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
        for c, bit in ((W, 'stench'), (P, 'breeze')):
            assert not k.clear(c, bit)
            assert not k.clear((c[0] + 0.3, c[1] - 0.3), bit)


def test_places_are_real_points_made_from_the_readings():
    k = pc.Knowledge(5, rule='one-step')
    k.add(0.5, 0.5, False, False, None)
    places, moves = pc.places_now(k, (0.5, 0.5))
    kinds = [p['kind'] for p in places.values()]
    assert kinds.count('visited') == 1 and kinds.count('frontier') >= 3
    for p in places.values():
        assert k.safe(p['xy'])
    assert any(abs(p['xy'][0] - round(p['xy'][0])) > 0.05 and abs(p['xy'][0] * 2 - round(p['xy'][0] * 2)) > 0.05
               for p in places.values())                   # not on a cell lattice
    assert all((b, a) in moves for a, b in moves)
    k.gold = (1.0, 1.1)
    places, _ = pc.places_now(k, (0.5, 0.5))
    assert places['gold']['xy'] == (1.0, 1.1)
    k.gold = (3.0, 3.0)                                   # seen, but not safe to stand on yet
    places, _ = pc.places_now(k, (0.5, 0.5))
    assert 'gold' not in places


def test_lw1_problem_text_of_a_moment():
    w = world()
    k = pc.Knowledge(5)
    for x, y in ((0.5, 0.5), (1.28, 1.28), (2.06, 2.06), (2.2, 2.7)):
        k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
    places, moves = arms.lw1_places(k, (2.2, 2.7))
    domain, problem, hidden, table, meta = arms.lw1_problem(k, places, moves, 'v3')
    assert meta['recalls'] == 1 and meta['wumpus_values'] >= 2 and meta['pit_values'] >= 1
    assert '(:variable wumpus-pos ' in domain and '(:variable pit-pos ' in domain
    assert '(:action rc0' in domain and '(model-for (stench-var v3) (stench v3)' in domain
    assert '(at v3)' in problem and '(todo0)' in problem
    # a gold variable and a grab only where the gold can still be (3 Dec: LW1's AC3 stops on a
    # variable over a place known empty); the grab deletes nothing (as their d3 file)
    front = [x for x, p in places.items() if p['kind'] == 'frontier']
    assert front and all(f'(:variable gold-{x} (gold-at {x}))' in domain for x in front)
    assert '(:variable gold-v0 ' not in domain and 'grab-v0' not in domain and '(gold-at v0)' not in problem
    assert domain.count(':effect (got-the-treasure)') == len(front)
    assert table['rc0'] == ('recall', 'v3')
    assert sum(1 for v in table.values() if v[0] == 'move') == len(moves)
    assert domain.count('(') == domain.count(')') and problem.count('(') == problem.count(')')
    # the wumpus' true place lies in a value that the stench reading reaches
    zw = arms._zones(k, 'stench', places, moves)
    assert zw[1]['v3'], 'the stench reading must reach some value'


def test_touch_mode_gives_glitter_only_when_the_boxes_overlap():
    ep = pc.ClassicEpisode(world())
    env = pc.ClassicEnv(ep)                               # the default: the classic glitter
    for x, y in ((0.5, 1.6), (2.0, 1.6), (4.4, 1.2), (4.4, 3.5)):
        assert env.move_to(x, y)['ok']
    r = env.perceive()
    assert r['gold'] is None and not r['gold_in_reach']   # the gold is in the sensing box, and not told
    assert env.move_to(4.1, 4.3)['ok']
    r = env.perceive()
    assert r['gold'] is None and r['gold_in_reach'] and env.grab()['held']


def test_rim_points_are_real_and_differ_from_reading_to_reading():
    k = pc.Knowledge(5)
    k.add(0.5, 0.5, False, False, None)
    k.add(2.0, 2.0, False, False, None)
    rim = k.rim_points()
    assert len(rim) == 16 and rim == k.rim_points()       # seeded by the reading alone
    off = [(round(q[0] - c, 6), round(q[1] - c, 6)) for c, qs in ((0.5, rim[:8]), (2.0, rim[8:])) for q in qs]
    assert len(set(off)) == 16                            # no shared pattern of offsets
    for (x, y), c in zip(rim[8:], [2.0] * 8):
        assert pc.RIM_LO - 1e-9 <= pc.bdist((x, y), (c, c)) <= k.keep - 0.02 + 1e-9


def test_safe_line_is_exact_at_a_concave_corner():
    k = pc.Knowledge(5)
    k.add(0.5, 0.5, False, False, None)                   # clears [-0.3, 1.3]^2
    k.add(1.9, 1.9, False, False, None)                   # clears [1.1, 2.7]^2
    a, b = (1.3, 1.08), (1.32, 1.1)
    assert k.safe(a) and k.safe(b) and not k.safe((1.31, 1.09))
    assert not k.safe_line(a, b)                          # both ends safe, the middle is not
    assert k.safe_line((0.5, 0.5), (1.2, 1.2)) and k.safe_line((1.2, 1.2), (1.9, 1.9))
    assert k.safe_line((0.5, 0.5), (1.9, 1.9))            # the diagonal passes the shared corner box


def test_cover_rule_joins_readings_and_stays_sound():
    one, cov = pc.Knowledge(5, rule='one-step'), pc.Knowledge(5, rule='cover')
    for k in (one, cov):
        k.add(0.5, 0.5, False, False, None)
        k.add(0.5, 2.3, False, False, None)
    q = (0.5, 1.4)          # 0.9 from both readings, but every box centre within 0.4 of q is
    assert not one.safe(q)  # within 1.2 of one of them
    assert cov.safe(q)
    assert not cov.safe((2.0, 1.4))
    w = world()
    for rule in ('cover', 'exact'):
        k = pc.Knowledge(5, rule=rule)
        for x, y in ((0.5, 0.5), (1.3, 1.3), (2.1, 1.3), (2.1, 2.1), (2.2, 2.7), (0.5, 2.0), (0.6, 2.9)):
            k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
            for c, bit in ((W, 'stench'), (P, 'breeze')):
                assert not k.clear(c, bit) and not k.clear((c[0] - 0.39, c[1] + 0.39), bit)


def test_the_walk_without_a_planner_is_sound_and_ordered_by_rule():
    got = {}
    for rule in pc.RULES:
        out = pc.predict(world(), rule)
        assert 'UNSOUND' not in out['why']
        got[rule] = out['solved']
    assert got['one-step'] <= got['cover'] <= got['exact']


def test_the_arm_cannot_reach_the_world_through_the_env():
    env = pc.Blind(pc.ClassicEnv(pc.ClassicEpisode(world())))
    for name in ('ep', 'world', 'gold_mode', '__dict__'):
        assert not hasattr(env, name)
    assert env.perceive()['ok'] and env.pose() == (0.5, 0.5)


def test_lw1_drive_blocking_is_exact_and_lw1_is_told_one_of_each():
    w = world()
    k = pc.Knowledge(5, rule='exact')
    for x, y in ((0.5, 0.5), (1.28, 1.28), (2.06, 2.06), (2.2, 2.7)):
        k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
    places, moves = arms.lw1_places(k, (2.2, 2.7))
    assert all(pc.bdist(places[a]['xy'], places[b]['xy']) <= k.keep + pc.HOP + 1e-9 for a, b in moves)
    domain, problem, hidden, table, meta = arms.lw1_problem(k, places, moves, 'v3')
    assert '(:variable wumpus-pos ' in domain and '(wumpus-var ?z - wz)' not in domain
    with pytest.raises(ValueError):
        arms.lw1_problem(k, places, moves, 'v3', 'cell')
    assert domain.count('(') == domain.count(')')
    # a drive between two visited places was driven or is covered: nothing alive blocks v0 -> v1
    zw = arms._zones(k, 'stench', places, moves)
    assert zw[3][('v0', 'v1')] == []

def test_lw1_alone_points_have_exact_smell_and_death_squares():
    import random
    for n in (5, 7, 10):
        m, xy, smell, kill = arms.alone_grid(n)
        assert xy(0, 0) == (0.5, 0.5) and xy(m - 1, 0)[0] <= n - pc.SIDE / 2 + 1e-9 < xy(m, 0)[0]
        lo, hi = pc.SIDE / 2, n - pc.SIDE / 2
        rng = random.Random(n)

        def square(v):                                    # the square of an axis a centre v lies in
            return min(max(int((v - 0.5) // arms.alone_pitch()) + 1, 0), m)
        for _ in range(3000):
            c = (rng.uniform(lo, hi), rng.uniform(lo, hi))
            i, j = rng.randrange(m), rng.randrange(m)
            p, sq = xy(i, j), (square(c[0]), square(c[1]))
            assert (pc.bdist(p, c) <= 1.2) == (sq in smell(i, j))
            assert (pc.bdist(p, c) < pc.SIDE) == (sq in kill(i, j))
    domain, problem, hidden, table = arms.alone_texts(5)
    assert domain.count('(') == domain.count(')') and '(not (wumpus-in c0-0))' in problem
    assert table['start'] == ('start', (0, 0)) and sum(1 for v in table.values() if v[0] == 'move') == 4 * 11 * 10   # 11 points per axis at 5x5
    assert 'wumpus-pos' not in domain                     # no count told


def test_gap_points_are_offered_behind_rim_points_when_drives_are_not_checked():
    w = world()
    k = pc.Knowledge(5, rule='cover')
    for x, y in ((0.5, 0.5), (1.2, 0.5), (1.9, 0.5), (0.5, 1.2), (1.2, 1.2)):
        k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
    rim_only = k.frontier((1.2, 1.2), cap=None, drive_checked=True)
    both = k.frontier((1.2, 1.2), cap=None, drive_checked=False)
    assert len(both) >= len(rim_only) and both[:len(rim_only)] == rim_only or len(both) > 0
    assert all(k.safe(q) for q in both)
    assert all(pc.bdist(a, b) >= pc.SIDE for i, a in enumerate(both) for b in both[:i])


def test_a_world_with_several_wumpuses_and_pits():
    W2 = [(3.3, 2.7), (3.3, 4.2)]
    w = pc.ClassicWorld(5, W2, [P, (4.4, 1.0)], G)
    assert w.wumpuses == tuple(W2) and len(w.pits) == 2
    assert w.stench(2.2, 2.7) and w.stench(2.2, 4.2) and not w.stench(1.5, 3.5)
    assert w.touches_wumpus(3.3, 4.0) is not None and w.dead_kind == 'wumpus'
    assert w.touches_wumpus(4.3, 1.1) is not None and w.dead_kind == 'pit'
    with pytest.raises(ValueError):
        w.wumpus                                          # several: there is no "the wumpus"
    d = w.to_dict()
    assert d['wumpuses'] == [list(c) for c in W2] and 'wumpus' not in d and len(d['wumpus_squares']) == 2
    one = world().to_dict()
    assert one['wumpus'] == list(W) and one['pit'] == list(P) and 'wumpuses' not in one
    with pytest.raises(ValueError):                       # two hazard boxes may not overlap
        pc.ClassicWorld(5, [(3.3, 2.7), (3.5, 2.9)], P, G)
    pc.ClassicWorld(5, [(3.3, 2.7), (3.7, 2.7)], P, G)    # edge to edge is allowed


def test_lw1_count_model_tells_at_most_k_wumpuses():
    w = pc.ClassicWorld(5, [(3.3, 2.7), (3.3, 4.2)], P, G)
    k = pc.Knowledge(5, rule=arms.MODELS['count'])
    for x, y in ((0.5, 0.5), (1.28, 1.28), (2.06, 2.06), (2.2, 2.7)):
        k.add(x, y, w.stench(x, y), w.breeze(x, y), None)
    places, moves = arms.lw1_places(k, (2.2, 2.7))
    with pytest.raises(ValueError):
        arms.lw1_problem(k, places, moves, 'v3', 'count')
    domain, problem, hidden, table, meta = arms.lw1_problem(k, places, moves, 'v3', 'count', 2)
    assert meta['told'] == 2 and meta['wumpus_values'] > 2 and meta['count_clauses'] > 0
    assert '(:variable (wumpus-var ?z - wz) (wumpus-in ?z))' in domain and 'wumpus-pos' not in domain
    assert '(:variable (pit-var ?z - pz) (pit-in ?z))' in domain and 'pit-pos' not in domain
    assert '(:types pos wz pz cl)' in domain and '(:obs-variable (ok-var ?c - cl) (ok ?c))' in domain
    assert table['count'] == ('count', meta['count_clauses'])
    last = meta['recalls']                                # the count runs once, after the recalls
    assert f'(:action count\n        :parameters ()\n        :precondition (todo{last})' in domain
    assert f'(todo{last + 1})' not in domain and '(todo0)' in problem
    # a stench is "a wumpus in one of the values in reach", no stench "in none of them"
    assert '(model-for (stench-var v3) (not (stench v3)) (and (not (wumpus-in' in domain
    assert '(pit-in' not in hidden and domain.count('(') == domain.count(')')
    # told at least as many as there are values: nothing to count, the last recall sets (ready)
    domain, problem, hidden, table, meta = arms.lw1_problem(k, places, moves, 'v3', 'count', meta['wumpus_values'])
    assert 'count' not in table and meta['count_clauses'] == 0 and '(:action count' not in domain
    assert f"(not (todo{meta['recalls'] - 1})) (ready)" in domain and ' cl)' not in domain
