"""
Hani, 30 Nov 2026 (tracks/shadows/STATE.md):
  - a free cell fits a body when its base fits; its height does not count
    (seed 139: no free cell held red's height);
  - a shadow region a look clears leaves the model and the registry is
    marked dirty, so the loop's next reboxelize cuts free cells into it;
  - in a detected dead end (no plan, a goal pick blocked, no blocker given
    up) the free space is cut again with a shuffled merge, at most twice.
"""

from types import SimpleNamespace

import numpy as np

from planning.streams import BoxelStreams
from sensing import look_action
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType


def _box(reg, bid, kind, lo, hi):
    b = BoxelData(id=bid, min_corner=np.array(lo, float), max_corner=np.array(hi, float),
                  boxel_type=kind)
    reg.boxels[bid] = b
    return b


def _fits(reg, obj, dest):
    streams = BoxelStreams.__new__(BoxelStreams)
    streams.registry = reg
    return streams.test_boxel_fits(obj, dest)


def test_a_low_free_cell_with_room_for_the_base_fits():
    reg = BoxelRegistry()
    _box(reg, 'obj_red', BoxelType.OBJECT, [0, 0, 0], [0.05, 0.05, 0.15])
    _box(reg, 'free_low', BoxelType.FREE_SPACE, [0.2, 0.2, 0], [0.30, 0.30, 0.04])
    _box(reg, 'free_narrow', BoxelType.FREE_SPACE, [0.4, 0.4, 0], [0.44, 0.50, 0.30])
    assert _fits(reg, 'obj_red', 'free_low')
    assert not _fits(reg, 'obj_red', 'free_narrow')


def test_a_tall_body_in_a_low_cell_aims_at_its_resting_centre():
    """Review V1 (agents/base1_review.md): red, 15 cm, into a 6.25 cm cell;
    the kin target must not take the cell's centre (that drives red into
    the table); a cell as tall as the body keeps its centre."""
    reg = BoxelRegistry()
    _box(reg, 'obj_red', BoxelType.OBJECT, [0, 0, 0.62], [0.05, 0.05, 0.77])
    low = _box(reg, 'free_low', BoxelType.FREE_SPACE, [0.2, 0.2, 0.62], [0.3, 0.3, 0.6825])
    tall = _box(reg, 'free_tall', BoxelType.FREE_SPACE, [0.4, 0.4, 0.62], [0.5, 0.5, 0.82])
    shadow = _box(reg, 'shadow_low', BoxelType.SHADOW, [0.6, 0.6, 0.62], [0.7, 0.7, 0.6825])
    streams = BoxelStreams.__new__(BoxelStreams)
    streams.registry = reg
    got = streams.place_centre('obj_red', low)
    assert np.allclose(got, [0.25, 0.25, 0.62 + 0.075])
    assert np.allclose(streams.place_centre('obj_red', tall), tall.center)
    assert np.allclose(streams.place_centre('obj_red', shadow), shadow.center)


def test_the_kin_target_and_the_reach_gate_use_it():
    import inspect
    from planning import pddlstream_planner
    assert 'self.place_centre(obj_id, boxel) + grasp.position' in inspect.getsource(
        BoxelStreams.compute_kin_solution)
    assert 'self.streams.place_centre(o, _b)' in inspect.getsource(pddlstream_planner)


def test_a_shadow_still_needs_the_height():
    reg = BoxelRegistry()
    _box(reg, 'obj_red', BoxelType.OBJECT, [0, 0, 0], [0.05, 0.05, 0.15])
    _box(reg, 'shadow_low', BoxelType.SHADOW, [0.2, 0.2, 0], [0.30, 0.30, 0.04])
    assert not _fits(reg, 'obj_red', 'shadow_low')


def _cells(n):
    return [BoxelData(boxel_type=BoxelType.FREE_SPACE,
                      min_corner=np.array([0.1 * i, 0.1 * j, 0.0]),
                      max_corner=np.array([0.1 * i + 0.1, 0.1 * j + 0.1, 0.1]))
            for i in range(n) for j in range(n)]


def _key(cells):
    return sorted(tuple(np.round(np.r_[c.min_corner, c.max_corner], 6)) for c in cells)


def test_a_shuffled_merge_covers_the_same_space_with_other_cells():
    from world.cell_merger import merge_free_space_cells
    ordered = merge_free_space_cells(_cells(3))
    vol = lambda cs: sum(float(np.prod(c.max_corner - c.min_corner)) for c in cs)
    shuffled = [merge_free_space_cells(_cells(3), rng=np.random.default_rng(s))
                for s in range(8)]
    assert all(abs(vol(s) - vol(ordered)) < 1e-9 for s in shuffled)
    assert any(_key(s) != _key(ordered) for s in shuffled)
    assert _key(merge_free_space_cells(_cells(3))) == _key(ordered)   # no rng: as before


def _dead_end_state(blockers_init, giveups=(), tries=0, switch=True, plan=None):
    reg = BoxelRegistry()
    setup = SimpleNamespace(pick_blockers=switch, planner_target_objects=['t'],
                            planner=SimpleNamespace(last_init=blockers_init,
                                                    last_no_plan_binding_death=None),
                            registry=reg, boxel_centers={}, viz=None)
    return SimpleNamespace(round=SimpleNamespace(plan=plan), setup=setup,
                           opts=SimpleNamespace(show_free=False),
                           strikes=SimpleNamespace(dead_end_reboxels=tries,
                                                   pick_giveup_objects=set(giveups)))


BLOCKED = [('obj_at_boxel', 't', 't'), ('obj_at_boxel', 'b', 'b'),
           ('blocks_pick', 'b', 'b', 't', 't')]


def test_a_dead_end_reboxelizes_at_most_twice(monkeypatch):
    import pathlib
    import test_full_pipeline as tfp
    calls = []
    monkeypatch.setattr(tfp, 'reboxelize_free_space',
                        lambda *a, **k: calls.append(k.get('rng')))
    env = SimpleNamespace(use_uniform_grid=False)
    st = _dead_end_state(BLOCKED)
    assert tfp.dead_end_reboxelize(st, env) and tfp.dead_end_reboxelize(st, env)
    assert not tfp.dead_end_reboxelize(st, env)
    assert len(calls) == 2 and all(r is not None for r in calls)
    for st in (_dead_end_state(BLOCKED, giveups=('b',)),        # blocker given up: a pick fail
               _dead_end_state(BLOCKED, giveups=('t',)),        # goal object given up
               _dead_end_state(BLOCKED, switch=False),
               _dead_end_state(BLOCKED, plan=['a plan']),
               _dead_end_state(BLOCKED[:2])):                    # nothing blocks
        assert not tfp.dead_end_reboxelize(st, env)
    before = np.random.get_state()
    before = (before[1].copy(), before[2])
    assert not tfp.dead_end_reboxelize(_dead_end_state(BLOCKED),
                                       SimpleNamespace(use_uniform_grid=True))
    assert not tfp.dead_end_reboxelize(_dead_end_state(BLOCKED[:2]), env)
    after = np.random.get_state()
    assert np.array_equal(after[1], before[0]) and after[2] == before[1]   # no draw outside a dead end
    assert len(calls) == 2
    src = pathlib.Path(tfp.__file__).read_text(encoding='utf-8')
    loop = src[src.index('while not _loop_done(st):'):]
    assert loop.index('dead_end_reboxelize(st, env)') < loop.index('no_plan_ends_episode(st)')


def test_a_cleared_region_marks_the_registry_dirty():
    reg = BoxelRegistry()
    _box(reg, 'shadow_1', BoxelType.SHADOW, [0, 0, 0], [0.1, 0.1, 0.1])
    reg.mark_clean()
    belief = SimpleNamespace(mark_sensed=lambda sid, found: None)
    shadows = ['shadow_1']
    look_action._remove_fragment('shadow_1', reg, belief, None, shadows, {}, {})
    assert 'shadow_1' not in reg.boxels and shadows == []
    assert reg.dirty
