"""--hidden-min-side-mm in mode grow (Hani 9 Dec 2026): a lateral hidden
region is never smaller than the run's minimum on x and y, at the first
observation (grow_small), after a look's cut (hold_min_side) and after a body
registered later casts its regions (grow_new).  No hidden volume is lost and
no table point is in two hidden regions."""
import itertools
from types import SimpleNamespace

import numpy as np
import pytest

from sensing.belief import BeliefState
from world import hidden_grow as hg
from world import shadow_calculator
from world import uniform_grid as ug
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType

TABLE_Z = 0.6
SIDE = 0.13
LOW, HIGH = (-0.10, -0.40), (0.70, 0.40)     # columns on x: -0.10, 0.03, ... 0.55, the last to 0.70


def _env():
    return SimpleNamespace(use_uniform_grid=False, table_surface_height=TABLE_Z,
                           _SAFE_TABLE_X_RANGE=(LOW[0], HIGH[0]),
                           _SAFE_TABLE_Y_RANGE=(LOW[1], HIGH[1]))


def _box(kind, lo, hi, **kw):
    return BoxelData(boxel_type=kind, min_corner=np.array(lo, float),
                     max_corner=np.array(hi, float), **kw)


def _shadow(lo_xy, hi_xy, z=(0.0, 0.12), **kw):
    return _box(BoxelType.SHADOW, (*lo_xy, TABLE_Z + z[0]), (*hi_xy, TABLE_Z + z[1]), **kw)


@pytest.fixture(autouse=True)
def _flags():
    shadow_calculator.HIDDEN_MIN_SIDE_M = SIDE
    shadow_calculator.HIDDEN_MIN_SIDE_MODE = 'grow'
    shadow_calculator.HIDDEN_MIN_SIDE_AXES = 2
    yield
    shadow_calculator.HIDDEN_MIN_SIDE_M = None
    shadow_calculator.HIDDEN_MIN_SIDE_MODE = 'grow'
    shadow_calculator.HIDDEN_MIN_SIDE_AXES = 2
    ug.configure('free')


def _sound(regions, before):
    """No small side, no shared volume, nothing of ``before`` lost."""
    boxes = hg._corners(regions)
    for lo, hi in boxes:
        assert np.all((hi - lo)[:2] >= SIDE - 1e-9)
    for a, b in itertools.combinations(boxes, 2):
        assert hg._common(*a, *b) < 1e-12
    assert hg.lost_volume(before, boxes) < 1e-12


def test_first_observation_grows_a_small_region_into_columns():
    block = _box(BoxelType.OBJECT, (0.30, -0.03, TABLE_Z), (0.36, 0.03, TABLE_Z + 0.14),
                 id='red_object', object_name='red_object')
    small = _shadow((0.36, -0.03), (0.50, 0.03), id='shadow_of_red_object',
                    created_by_boxel_id='red_object', created_by_object='red_object')
    unseen = _shadow((0.55, 0.12), (0.70, 0.40), z=(0.0, 0.04), id='unseen_000', on_surface='table')
    before = hg._corners([small, unseen])
    out = hg.grow_small([block, small, unseen], SIDE, LOW, HIGH)
    hidden = [b for b in out if b.boxel_type == BoxelType.SHADOW]
    _sound(hidden, before)
    assert any(b is block for b in out)
    for b in hidden:                                  # nothing past the window
        assert np.all(b.min_corner[:2] >= np.array(LOW) - 1e-9)
        assert np.all(b.max_corner[:2] <= np.array(HIGH) + 1e-9)
    assert block.shadow_boxel_ids == [b.id for b in hidden if b.created_by_boxel_id == 'red_object']
    big_only = [block, unseen]
    assert hg.grow_small(big_only, SIDE, LOW, HIGH) is big_only       # nothing small: as it comes


def test_a_looks_cut_is_no_smaller_than_the_minimum():
    region = _shadow((0.10, -0.20), (0.40, 0.10), id='shadow_of_red_object')
    lo, hi = hg.hold_min_side(region, np.array([0.38, -0.05, TABLE_Z]),
                              np.array([0.40, 0.10, TABLE_Z + 0.05]))
    assert hi[0] - lo[0] == pytest.approx(SIDE) and hi[0] == pytest.approx(0.40)   # pushed inside
    assert (lo[1], hi[1]) == (-0.05, 0.10)                                         # wide enough: as cut
    assert (lo[2], hi[2]) == (TABLE_Z, TABLE_Z + 0.05)                             # the height is not tested
    lo, hi = hg.hold_min_side(region, np.array([0.20, -0.10, TABLE_Z]),
                              np.array([0.22, -0.08, TABLE_Z + 0.12]))
    assert lo[0] <= 0.20 and hi[0] >= 0.22 and hi[0] - lo[0] == pytest.approx(SIDE)  # around the cut
    assert lo[1] <= -0.10 and hi[1] >= -0.08 and hi[1] - lo[1] == pytest.approx(SIDE)
    thin = _shadow((0.10, -0.20), (0.40, -0.10), id='unseen_000')                  # 10 cm on y already
    lo, hi = hg.hold_min_side(thin, np.array([0.10, -0.18, TABLE_Z]),
                              np.array([0.40, -0.12, TABLE_Z + 0.12]))
    assert (lo[1], hi[1]) == (-0.20, -0.10)                                        # its whole side
    cut = (np.array([0.38, -0.05, TABLE_Z]), np.array([0.40, 0.10, TABLE_Z + 0.05]))
    interior = _shadow((0.10, -0.20), (0.40, 0.10), id='interior_of_cup', region_kind='interior')
    assert hg.hold_min_side(interior, *cut) is not None and hg.hold_min_side(interior, *cut)[0] is cut[0]
    shadow_calculator.HIDDEN_MIN_SIDE_M = None
    assert hg.hold_min_side(region, *cut)[0] is cut[0]                             # no flag: as cut


def _later_scene():
    reg = BoxelRegistry()
    red = _box(BoxelType.OBJECT, (0.30, -0.03, TABLE_Z), (0.36, 0.03, TABLE_Z + 0.14),
               id='red_object', object_name='red_object',
               shadow_boxel_ids=['shadow_of_red_object'])
    r1 = _shadow((0.36, -0.14), (0.68, 0.12), id='shadow_of_red_object',
                 created_by_boxel_id='red_object', created_by_object='red_object')
    r2 = _shadow((0.03, -0.27), (0.16, -0.14), z=(0.0, 0.04), id='unseen_000', on_surface='table')
    blue = _box(BoxelType.OBJECT, (0.05, -0.36, TABLE_Z), (0.11, -0.30, TABLE_Z + 0.14),
                id='blue_object', object_name='blue_object')
    for b in (red, r1, r2, blue):
        reg.add_boxel(b)
    parts = [_shadow((0.05, -0.25), (0.10, -0.20), z=(0.04, 0.12), created_by_object='blue_object'),
             _shadow((0.30, 0.03), (0.36, 0.10), created_by_object='blue_object'),
             _shadow((-0.10, -0.40), (0.03, -0.14), created_by_object='blue_object')]
    belief = BeliefState(['shadow_of_red_object', 'unseen_000'], 'green_object')
    belief.mark_unresolved('shadow_of_red_object')
    lists = dict(shadows=['shadow_of_red_object', 'unseen_000'],
                 shadow_occluder_map={'shadow_of_red_object': ['red_object'], 'unseen_000': []},
                 boxel_centers={'shadow_of_red_object': r1.center, 'unseen_000': r2.center})
    return reg, red, r1, r2, parts, belief, lists


def test_a_later_cast_grows_over_the_registry():
    reg, red, r1, r2, parts, belief, lists = _later_scene()
    before = hg._corners([r1, r2] + parts)
    out = hg.grow_new(parts, 'blue_object', env=_env(), registry=reg, belief=belief,
                      viz=None, **lists)
    # blue keeps its one big part; its two small ones went into columns of other casters
    assert len(out) == 1 and out[0].created_by_boxel_id == 'blue_object'
    assert np.allclose(out[0].min_corner[:2], (-0.10, -0.40))
    assert np.allclose(out[0].max_corner[:2], (0.03, -0.14))
    # the region a column holds whole is gone, from the registry, the belief and the lists
    assert reg.get_boxel('unseen_000') is None
    assert 'unseen_000' not in belief.shadow_status
    assert 'unseen_000' not in lists['shadows'] and 'unseen_000' not in lists['boxel_centers']
    # the cut region keeps its id and its status on the largest piece left
    assert reg.get_boxel('shadow_of_red_object') is r1
    assert np.allclose(r1.min_corner[:2], (0.42, -0.14)) and np.allclose(r1.max_corner[:2], (0.68, 0.12))
    assert belief.shadow_status['shadow_of_red_object'] == 'unresolved'
    new = [b for b in reg.get_shadow_boxels() if b is not r1]
    assert len(new) == 2
    by_owner = {b.created_by_boxel_id: b for b in new}
    assert set(by_owner) == {None, 'red_object'}
    assert np.allclose(by_owner[None].min_corner, (0.03, -0.27, TABLE_Z))           # the column, as high
    assert np.allclose(by_owner[None].max_corner, (0.16, -0.14, TABLE_Z + 0.12))    # as what it holds
    assert np.allclose(by_owner['red_object'].min_corner[:2], (0.29, -0.14))        # two columns merged
    assert np.allclose(by_owner['red_object'].max_corner[:2], (0.42, 0.12))
    for b in new:
        assert belief.shadow_status[b.id] == 'unknown'
        assert b.id in lists['shadows'] and b.id in lists['boxel_centers']
    assert red.shadow_boxel_ids == ['shadow_of_red_object', by_owner['red_object'].id]
    assert reg.dirty
    _sound(reg.get_shadow_boxels() + out, before)


def test_a_later_cast_with_nothing_small_or_no_grow_comes_as_it_is():
    reg, red, r1, r2, parts, belief, lists = _later_scene()
    big = parts[2:]
    assert hg.grow_new(big, 'blue_object', env=_env(), registry=reg, belief=belief,
                       viz=None, **lists) is big
    shadow_calculator.HIDDEN_MIN_SIDE_M = None
    assert hg.grow_new(parts, 'blue_object', env=_env(), registry=reg, belief=belief,
                       viz=None, **lists) is parts
    shadow_calculator.HIDDEN_MIN_SIDE_M = SIDE
    ug.configure('all')                                # the whole grid: its cells are whole already
    env = _env()
    env.use_uniform_grid = True
    assert hg.grow_new(parts, 'blue_object', env=env, registry=reg, belief=belief,
                       viz=None, **lists) is parts
    assert reg.get_boxel('unseen_000') is r2 and len(reg.get_shadow_boxels()) == 2


def test_check_reports_a_small_side_and_shared_volume():
    reg = BoxelRegistry()
    reg.add_boxel(_shadow((0.10, -0.20), (0.40, 0.10), id='shadow_of_red_object'))
    reg.add_boxel(_shadow((0.38, 0.00), (0.45, 0.20), id='unseen_000'))
    reg.add_boxel(_box(BoxelType.FREE_SPACE, (0.44, 0.10, TABLE_Z), (0.60, 0.30, TABLE_Z + 0.12)))
    got = hg.check(reg)
    assert got['n_lateral_hidden'] == 2 and got['under_min'] == ['unseen_000']
    assert got['smallest_side_m'] == pytest.approx(0.07)
    assert got['shared_by_two_hidden_l'] == pytest.approx(0.02 * 0.10 * 0.12 * 1000)
    assert got['hidden_in_free_l'] == pytest.approx(0.01 * 0.10 * 0.12 * 1000)
