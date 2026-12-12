"""--grid-merge on (Hani 11 Dec 2026): the arm "voxels boxelized".  The full
grid's cells (--grid-scope cells) merged and split the boxel way into
boxels of whole cells, one unit everywhere: the registry holds the boxels,
the full grid's fact builders and its set-down read them, and a look cuts
a hidden boxel as ours' cuts a region.  With the switch off every result
is the full grid's (FACTS C8)."""
import itertools
import pathlib
import random
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from world import cell_boxels as cb
from world import uniform_grid as ug
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType

TABLE_Z = 0.6
SIDE = 0.13
RED_BOXEL = 'cell_3_2_0_to_4_3_0'        # the shadow of red_object in _scene, one boxel
UNSEEN_BOXEL = 'cell_5_4_0_to_5_5_0'     # the unseen slab in _scene, one boxel


def _grid(side=SIDE):
    return ug.UniformGridGenerator(TABLE_Z, cell_size=side,
                                   table_x_range=(-0.1, 0.70),
                                   table_y_range=(-0.40, 0.40))


def _annotate(boxels):
    """BoxelTestEnv.annotate_free_space_surface on this lattice (it lies in
    the safe table range): on the table when its bottom is."""
    for b in boxels:
        b.on_surface = 'table' if b.min_corner[2] <= TABLE_Z + 0.01 else None
        b.surface_z = TABLE_Z


def _env(merge='on', side=SIDE):
    ug.configure('cells')
    ug.configure_merge(merge)
    return SimpleNamespace(use_uniform_grid=True, uniform_grid_generator=_grid(side),
                           annotate_free_space_surface=_annotate)


def _box(kind, lo, hi, **kw):
    return BoxelData(boxel_type=kind, min_corner=np.array(lo, float),
                     max_corner=np.array(hi, float), **kw)


def _scene():
    """tests/test_grid_cells.py's scene: a block in cells (3, 2..3, 0..1), its
    shadow in (3..4, 2..3, 0), an unseen slab in (5, 4..5, 0)."""
    block = _box(BoxelType.OBJECT, (0.30, -0.03, TABLE_Z), (0.36, 0.03, TABLE_Z + 0.14),
                 id='red_object', object_name='red_object')
    shadow = _box(BoxelType.SHADOW, (0.36, -0.05, TABLE_Z), (0.52, 0.05, TABLE_Z + 0.12),
                  id='shadow_of_red_object', created_by_boxel_id='red_object',
                  created_by_object='red_object')
    unseen = _box(BoxelType.SHADOW, (0.55, 0.20, TABLE_Z), (0.70, 0.40, TABLE_Z + 0.04),
                  id='unseen_000', on_surface='table')
    return block, shadow, unseen


def _refree(env, reg, viz=None):
    """The free cells cut again as world/reboxelize.py cuts them (the uniform
    grid: one free record per free cell), then the labels."""
    for b in reg.get_free_space_boxels():
        reg.remove_boxel(b.id)
    known = [b for b in reg.boxels.values()
             if b.boxel_type in (BoxelType.OBJECT, BoxelType.SHADOW)]
    fresh = env.uniform_grid_generator.generate(known)
    _annotate(fresh)
    for f in fresh:
        reg.add_boxel(f)
    ug.label_cells(env, reg, viz)


def _registry(env, scene=None):
    """The first image, as world/world_setup.py makes it."""
    reg = BoxelRegistry()
    for b in ug.to_unknown_cells(env, list(scene if scene is not None else _scene())):
        reg.add_boxel(b)
    _refree(env, reg)
    return reg


def _held(env, reg):
    """index -> the one record that holds the cell."""
    g = env.uniform_grid_generator
    out = {}
    for b in reg.boxels.values():
        for idx in ug.record_cells(g, b):
            assert idx not in out, (idx, b.id, out[idx].id)      # one record per cell
            out[idx] = b
    return out


class _Viz:
    def __init__(self):
        self.drawn, self.removed = [], []

    def draw_boxel_data(self, bd):
        self.drawn.append(bd.id)

    def remove_boxel_viz(self, name):
        self.removed.append(name)


@pytest.fixture(autouse=True)
def _reset():
    yield
    ug.configure('free')
    ug.configure_cell(None)
    ug.configure_merge(None)


# --- the switch ---------------------------------------------------------

def test_the_switch_is_off_by_default_and_takes_on_or_off():
    assert ug.MERGE is False
    ug.configure_merge('on')
    assert ug.MERGE is True
    ug.configure_merge('OFF')
    assert ug.MERGE is False
    ug.configure_merge('on')
    ug.configure_merge(None)
    assert ug.MERGE is False
    with pytest.raises(ValueError):
        ug.configure_merge('yes')


# The full grid's helpers as they are at the base (1cf393a1), for C8.
def _base_cell_records(registry, grid):
    out = {}
    for b in registry.boxels.values():
        if b.boxel_type == BoxelType.FREE_SPACE:
            out[grid.index_at(b.center)] = b
        elif b.boxel_type in (BoxelType.SHADOW, BoxelType.OCCUPIED):
            idx = grid.index_of_name(b.id)
            if idx is not None:
                out[idx] = b
    return out


def _base_handle_cell(registry, obj_id):
    cells = ug.cells_with(registry, obj_id)
    if not cells:
        return None
    own = registry.get_boxel(str(obj_id))
    grid = getattr(registry, 'cell_grid', None)
    if own is not None and grid is not None:
        name = grid.cell_name(grid.index_at(own.center))
        for b in cells:
            if b.id == name:
                return b
    return cells[0]


def _base_covered_table_cells(registry, obj_id):
    grid = registry.cell_grid
    records = _base_cell_records(registry, grid)
    mine = []
    for b in ug.cells_with(registry, obj_id):
        idx = grid.index_of_name(b.id)
        if idx is not None:
            mine.append(idx)
    return [records[idx].id for idx in ug.table_cells(mine) if idx in records]


def test_with_the_switch_off_the_full_grid_is_as_it_was():
    """FACTS C8: the helpers the arm changed give the base's results."""
    env = _env('off')
    reg = _registry(env)
    g = env.uniform_grid_generator
    assert not any(ug.BOXEL_RANGE in b.id for b in reg.boxels.values())
    assert ({k: v.id for k, v in ug.cell_records(reg, g).items()}
            == {k: v.id for k, v in _base_cell_records(reg, g).items()})
    assert ug.handle_cell(reg, 'red_object') is _base_handle_cell(reg, 'red_object')
    assert ug.handle_cell(reg, 'red_object').id == 'cell_3_3_0'
    assert (ug.covered_table_cells(reg, 'red_object')
            == _base_covered_table_cells(reg, 'red_object') == ['cell_3_2_0', 'cell_3_3_0'])
    for b in reg.boxels.values():
        assert ug.starts_unknown(b) == ug.keeps_whole(b) == b.id.startswith('cell_')
    assert len(reg.get_shadow_boxels()) == 6
    assert len(reg.get_boxels_by_type(BoxelType.OCCUPIED)) == 2


# --- the grouping (FACTS C1) -------------------------------------------------

def test_an_all_free_lattice_is_one_boxel():
    keys = {idx: cb.FREE for idx in itertools.product(range(5), range(5), range(3))}
    assert cb.boxelize((5, 5, 3), keys, 0.16) == [(cb.FREE, (0, 0, 0), (5, 5, 3))]


def test_unknown_cells_of_one_caster_keep_to_the_hidden_limit():
    """4 x 4 x 2 cells of 0.20 m; the table layer's 2 x 3 cells (0..1, 0..2,
    0) unknown, cast by one block; the hidden merge limit 0.40 m."""
    unk = ('unknown', frozenset({'a'}))
    keys = {idx: cb.FREE for idx in itertools.product(range(4), range(4), range(2))}
    for idx in itertools.product(range(2), range(3), (0,)):
        keys[idx] = unk
    out = cb.boxelize((4, 4, 2), keys, 0.20, limit=0.40)
    assert len(out) == 5 and set(out) == {
        (unk, (0, 0, 0), (2, 2, 1)), (unk, (0, 2, 0), (2, 3, 1)),
        (cb.FREE, (0, 0, 1), (2, 4, 2)), (cb.FREE, (2, 0, 0), (4, 4, 2)),
        (cb.FREE, (0, 3, 0), (2, 4, 1))}


def test_one_occupied_corner_cell_octree_then_merge():
    """5 x 5 x 3 cells of 0.16 m, the corner cell occupied (FACTS C1)."""
    occ = ('occupied', frozenset({'a'}))
    keys = {idx: cb.FREE for idx in itertools.product(range(5), range(5), range(3))}
    keys[(0, 0, 0)] = occ
    out = cb.boxelize((5, 5, 3), keys, 0.16)
    assert len(out) == 7 and set(out) == {
        (cb.FREE, (0, 0, 1), (2, 5, 3)), (cb.FREE, (0, 2, 0), (5, 5, 1)),
        (cb.FREE, (2, 0, 0), (5, 2, 3)), (cb.FREE, (2, 2, 1), (5, 5, 3)),
        (cb.FREE, (0, 1, 0), (2, 2, 1)), (cb.FREE, (1, 0, 0), (2, 1, 1)),
        (occ, (0, 0, 0), (1, 1, 1))}


def test_an_unknown_node_over_the_limit_is_halved_on_cell_boundaries():
    unk = ('unknown', frozenset())
    keys = {(i, 0, 0): unk for i in range(5)}
    assert cb.boxelize((5, 1, 1), keys, 0.15, limit=0.40) == [
        (unk, (0, 0, 0), (2, 1, 1)), (unk, (2, 0, 0), (3, 1, 1)), (unk, (3, 0, 0), (5, 1, 1))]
    assert cb.boxelize((5, 1, 1), keys, 0.15) == [(unk, (0, 0, 0), (5, 1, 1))]
    big = {(0, 0, 0): unk, (1, 0, 0): unk}                  # a cell longer than the limit
    assert cb.boxelize((2, 1, 1), big, 0.50, limit=0.40) == [
        (unk, (0, 0, 0), (1, 1, 1)), (unk, (1, 0, 0), (2, 1, 1))]


@pytest.mark.parametrize('seed', range(6))
def test_any_labels_give_boxels_of_whole_cells_of_one_key(seed):
    rnd = random.Random(seed)
    shape = (rnd.randint(1, 7), rnd.randint(1, 7), rnd.randint(1, 4))
    cs = rnd.choice([0.05, 0.13, 0.16])
    choices = [cb.FREE, ('occupied', frozenset({'a'})), ('occupied', frozenset({'a', 'b'})),
               ('unknown', frozenset()), ('unknown', frozenset({'a'})), None]
    keys = {}
    for idx in itertools.product(*(range(n) for n in shape)):
        k = rnd.choice(choices)
        if k is not None:
            keys[idx] = k
    seen = {}
    for key, lo, hi in cb.boxelize(shape, keys, cs, limit=0.40):
        cells = list(itertools.product(*(range(lo[a], hi[a]) for a in range(3))))
        assert cells
        for idx in cells:
            assert idx not in seen                  # every cell in one boxel
            assert keys.get(idx) == key             # of the boxel's key
            seen[idx] = key
        if key[0] == 'unknown' and len(cells) > 1:
            assert all((hi[a] - lo[a]) * cs <= 0.40 + 1e-9 for a in (0, 1))
    assert seen == keys                             # the boxels give the labels back


def test_hidden_cells_group_by_the_blocks_whose_shadow_they_lie_in():
    """FACTS C1b."""
    env = _env()
    g = env.uniform_grid_generator

    def region(first, last, by=None):
        return _box(BoxelType.SHADOW, g.cell_box(first)[0] + 0.01, g.cell_box(last)[1] - 0.01,
                    created_by_boxel_id=by, created_by_object=by)

    out = cb.hidden_boxels(g, [region((0, 0, 0), (0, 0, 0), 'a'),
                               region((1, 0, 0), (1, 0, 0), 'b'),
                               region((0, 2, 0), (1, 2, 0)),
                               region((3, 0, 0), (3, 0, 0), 'a'),
                               region((3, 0, 0), (4, 0, 0), 'b')])
    held = {idx: b.id for b in out for idx in ug.record_cells(g, b)}
    assert held[(0, 0, 0)] != held[(1, 0, 0)]                   # other caster
    assert held[(0, 2, 0)] == held[(1, 2, 0)] == 'cell_0_2_0_to_1_2_0'   # unseen: together
    assert held[(3, 0, 0)] == 'cell_3_0_0' != held[(4, 0, 0)]   # {a, b} only with {a, b}
    assert all(b.boxel_type == BoxelType.SHADOW for b in out)


def test_the_first_image_gives_the_full_grids_labels_in_fewer_records():
    """Every cell is in exactly one boxel, with the full grid's label."""
    full = _registry(_env('off'))
    g = full.cell_grid
    labels = {idx: b.boxel_type for idx, b in ug.cell_records(full, g).items()}
    env = _env('on')
    block, shadow, unseen = _scene()
    reg = _registry(env, [block, shadow, unseen])
    held = _held(env, reg)
    assert set(held) == set(labels) == set(g.indices())
    assert all(held[idx].boxel_type == labels[idx] for idx in held)
    assert len(reg.boxels) < len(full.boxels)
    assert sorted(b.id for b in reg.get_shadow_boxels()) == [RED_BOXEL, UNSEEN_BOXEL]
    red, unseen_b = reg.get_boxel(RED_BOXEL), reg.get_boxel(UNSEEN_BOXEL)
    assert red.created_by_boxel_id == 'red_object' and unseen_b.created_by_boxel_id is None
    assert block.shadow_boxel_ids == [RED_BOXEL]
    assert red.occupied_by == ['red_object'] and unseen_b.occupied_by == []
    assert np.allclose(red.min_corner, g.cell_box((3, 2, 0))[0] + ug.CELL_INSET)
    assert np.allclose(red.max_corner, g.cell_box((4, 3, 0))[1] - ug.CELL_INSET)


# --- names (FACTS C3) and the labels ----------------------------------------

def test_the_same_cells_give_the_same_names_and_a_left_over_cell_its_own():
    env = _env()
    a, b = _registry(env), _registry(env)
    ranged = lambda reg: sorted(x.id for x in reg.boxels.values() if ug.BOXEL_RANGE in x.id)
    assert ranged(a) == ranged(b) and ranged(a)
    occ = a.get_boxels_by_type(BoxelType.OCCUPIED)
    assert [(x.id, x.occupied_by) for x in occ] == [('cell_3_2_1_to_3_3_1', ['red_object'])]
    blk = a.get_boxel('red_object')                      # moved: it stands in y = 2 only
    blk.min_corner = np.array([0.30, -0.10, TABLE_Z])
    blk.max_corner = np.array([0.36, -0.03, TABLE_Z + 0.14])
    _refree(env, a)
    occ = a.get_boxels_by_type(BoxelType.OCCUPIED)
    assert [(x.id, x.occupied_by) for x in occ] == [('cell_3_2_1', ['red_object'])]
    assert a.get_boxel('cell_3_2_1_to_3_3_1') is None
    assert _held(env, a)[(3, 3, 1)].boxel_type == BoxelType.FREE_SPACE


def test_labelling_again_keeps_every_record_and_draws_nothing():
    env = _env()
    reg = _registry(env)
    before = dict(reg.boxels)
    viz = _Viz()
    ug.label_cells(env, reg, viz)
    assert set(reg.boxels) == set(before) and all(reg.boxels[k] is before[k] for k in before)
    assert viz.drawn == [] and viz.removed == []


# --- a block bigger than a cell (FACTS C4) and the fact builders (R6) ---------

def _c4():
    """Cells of 0.05 m, a block 0.07 x 0.07 x 0.14 m, all seen."""
    env = _env('on', side=0.05)
    blk = _box(BoxelType.OBJECT, (0.105, -0.195, TABLE_Z), (0.175, -0.125, TABLE_Z + 0.14),
               id='red_object', object_name='red_object')
    return env, _registry(env, [blk])


def test_a_block_bigger_than_a_cell_is_one_occupied_boxel():
    env, reg = _c4()
    occ = reg.get_boxels_by_type(BoxelType.OCCUPIED)
    assert [(b.id, b.occupied_by) for b in occ] == [('cell_4_4_0_to_5_5_2', ['red_object'])]
    assert sorted(ug.record_cells(env.uniform_grid_generator, occ[0])) == sorted(
        itertools.product((4, 5), (4, 5), (0, 1, 2)))
    assert ug.handle_cell(reg, 'red_object') is occ[0]
    assert ug.covered_table_cells(reg, 'red_object') == ['cell_4_4_0_to_5_5_2']


def test_the_full_grids_fact_builders_name_the_block_by_its_boxel():
    from planning.pddlstream_planner import PDDLStreamPlanner
    _env_, reg = _c4()
    init, shadows = [], []
    PDDLStreamPlanner._facts_registry(SimpleNamespace(registry=reg), init, shadows, [], [],
                                      None, None, False, True, lambda b: True)
    name = 'cell_4_4_0_to_5_5_2'
    assert ('obj_at_boxel', 'red_object', name) in init
    assert [f for f in init if f[0] == 'place_covers'] == [('place_covers', 'red_object', name, name)]
    told = [f[1] for f in init if f[0] == 'Boxel']
    assert len(told) == len(set(told)) == len(reg.boxels) - 1      # the block's record is no place


def test_a_hidden_boxel_over_free_table_cells_does_not_take_them():
    """covered_table_cells counts the cells the block's box meets: a hidden
    boxel that names the block holds other cells too, and the free table
    cells under those stay free for a place (cells_domain.py: cell_taken)."""
    env = _env()
    g = env.uniform_grid_generator
    blk = _box(BoxelType.OBJECT, g.cell_box((0, 0, 0))[0] + 0.01, g.cell_box((0, 0, 1))[1] - 0.01,
               id='b', object_name='b')
    hid = _box(BoxelType.SHADOW, g.cell_box((0, 0, 1))[0] + 0.02, g.cell_box((2, 0, 1))[1] - 0.02,
               created_by_boxel_id='x', created_by_object='x')
    reg = _registry(env, [blk, hid])
    h = reg.get_boxel('cell_0_0_1_to_2_0_1')
    assert h is not None and h.occupied_by == ['b']
    assert ug.covered_table_cells(reg, 'b') == ['cell_0_0_0']
    records = ug.cell_records(reg, g)
    assert all(records[(i, 0, 0)].boxel_type == BoxelType.FREE_SPACE for i in (1, 2))


# --- hidden boxels are made once (FACTS C2) ---------------------------------

def test_new_fragments_leave_the_cells_a_hidden_boxel_holds():
    env = _env()
    reg = _registry(env)
    _block, shadow, _unseen = _scene()
    assert ug.new_unknown_cells(env, reg, [shadow]) == []              # all held already
    far = _box(BoxelType.SHADOW, (0.0, -0.35, TABLE_Z), (0.02, -0.30, TABLE_Z + 0.05),
               created_by_boxel_id='blue_object')
    assert [b.id for b in ug.new_unknown_cells(env, reg, [far])] == ['cell_0_0_0']
    wide = _box(BoxelType.SHADOW, (0.29, -0.14, TABLE_Z), (0.68, 0.12, TABLE_Z + 0.12),
                created_by_boxel_id='blue_object')                    # over the red boxel and on
    new = ug.new_unknown_cells(env, reg, [wide])
    assert [b.id for b in new] == ['cell_5_2_0_to_5_3_0']


def test_a_hidden_boxel_is_never_merged_again():
    """A parked or eliminated boxel stays as it is: no later making merges it."""
    env = _env()
    reg = _registry(env)
    h = reg.get_boxel(RED_BOXEL)
    lo, hi = h.min_corner.copy(), h.max_corner.copy()
    side = _box(BoxelType.SHADOW, (0.55, -0.14, TABLE_Z), (0.68, 0.12, TABLE_Z + 0.12),
                created_by_boxel_id='red_object')                     # beside it, the same caster
    new = ug.new_unknown_cells(env, reg, [side])
    assert [b.id for b in new] == ['cell_5_2_0_to_5_3_0']
    for b in new:
        reg.add_boxel(b)
    _refree(env, reg)
    _refree(env, reg)
    assert reg.get_boxel(RED_BOXEL) is h
    assert np.array_equal(h.min_corner, lo) and np.array_equal(h.max_corner, hi)


# --- the look is ours' (R8, FACTS C9) ----------------------------------------

def test_a_look_cuts_a_hidden_boxel_as_ours_cuts_a_region():
    from acting import execution
    env = _env()
    reg = _registry(env)
    g = env.uniform_grid_generator
    h = reg.get_boxel(RED_BOXEL)
    assert not ug.keeps_whole(h) and ug.starts_unknown(h)
    assert not ug.starts_unknown(reg.get_boxel('red_object'))
    still = np.array(h.max_corner)
    still[0] = g.cell_box((3, 0, 0))[1][0]                # the x = 4 cells were seen
    assert execution._shrink_shadow_fragment(reg, h, h.min_corner, still, None, {})
    assert reg.get_boxel(RED_BOXEL) is h and reg.dirty
    assert sorted(ug.record_cells(g, h)) == [(3, 2, 0), (3, 3, 0)]
    ug.configure_merge('off')
    assert ug.keeps_whole(h)                              # the full grid never cuts a cell


def test_a_cut_boxel_keeps_the_cells_it_reaches_and_frees_the_others():
    """A look cuts the red boxel, then the plan call cuts the free space and
    labels again (FACTS C13): a cell the boxel still shares volume with stays
    its cell (seen in part: hidden), a cell it no longer reaches is in a free
    boxel again, every cell is in one record, and the boxel keeps its record
    and its name."""
    from acting import execution
    env = _env()
    reg = _registry(env)
    g = env.uniform_grid_generator
    h = reg.get_boxel(RED_BOXEL)
    still = np.array(h.max_corner)
    still[0] = 0.47                                       # 5 cm into the cells of x = 4
    assert execution._shrink_shadow_fragment(reg, h, h.min_corner, still, None, {})
    _refree(env, reg)
    assert sorted(ug.record_cells(g, h)) == sorted(itertools.product((3, 4), (2, 3), (0,)))
    assert all(_held(env, reg)[(4, y, 0)] is h for y in (2, 3))
    still[0] = 0.40                                       # inside the cells of x = 3
    assert execution._shrink_shadow_fragment(reg, h, h.min_corner, still, None, {})
    _refree(env, reg)
    held = _held(env, reg)
    assert set(held) == set(g.indices())
    assert reg.get_boxel(RED_BOXEL) is h and held[(3, 2, 0)] is h and held[(3, 3, 0)] is h
    assert all(held[(4, y, 0)].boxel_type == BoxelType.FREE_SPACE for y in (2, 3))


def test_seen_cells_beside_a_cut_are_free_and_cells_under_a_cover_are_not():
    """A look cuts the red boxel 0.5 mm past the edge of the cells of x = 4:
    the boxel no longer holds them (it shares 1 mm or less with them), and
    the free space's cut leaves them out too (generate() counts the touch).
    They are seen and no block stands in them, so they are free.  A cell a
    hidden region that is no boxel lies in (the space under a cover) stays
    occupied with no block, as in the full grid."""
    from acting import execution
    env = _env()
    reg = _registry(env)
    g = env.uniform_grid_generator
    h = reg.get_boxel(RED_BOXEL)
    still = np.array(h.max_corner)
    still[0] = g.cell_box((4, 0, 0))[0][0] + 0.0005
    assert execution._shrink_shadow_fragment(reg, h, h.min_corner, still, None, {})
    reg.add_boxel(_box(BoxelType.SHADOW, (0.05, -0.25, TABLE_Z), (0.10, -0.20, TABLE_Z + 0.05),
                       id='interior_of_x', region_kind='interior'))
    for _again in range(2):                               # the cut, then the next plan call
        _refree(env, reg)
        held = _held(env, reg)
        assert set(held) == set(g.indices())
        assert reg.get_boxel(RED_BOXEL) is h
        assert sorted(ug.record_cells(g, h)) == [(3, 2, 0), (3, 3, 0)]
        assert all(held[(4, y, 0)].boxel_type == BoxelType.FREE_SPACE for y in (2, 3))
        under = held[(1, 1, 0)]
        assert under.boxel_type == BoxelType.OCCUPIED and under.occupied_by == []


# --- the set-down is the full grid's (FACTS C5, C6, C11) -----------------------

def test_the_set_down_is_the_full_grids_on_boxels_each_cover_fact_once():
    """The full grid's rule (uniform_grid.place_cells), the anchors being the
    free boxels on the table: the block is put down at the middle of the
    boxel, its box there must stay inside the lattice and meet only seen
    cells, and every table boxel under that box is named once.  The big
    boxel: fits, and it lies under all four table cells of the box.  The low
    one: a hidden boxel is above it.  The one cell: the cells around it are
    in no record."""
    from planning.pddlstream_planner import PDDLStreamPlanner
    from planning.streams import BoxelStreams
    env = _env(side=0.05)
    g = env.uniform_grid_generator
    reg = BoxelRegistry()
    reg.cell_grid = g
    blk = _box(BoxelType.OBJECT, (0.0, 0.0, TABLE_Z), (0.07, 0.07, TABLE_Z + 0.14),
               id='red_object', object_name='red_object')
    big = _box(BoxelType.FREE_SPACE, g.cell_box((8, 8, 0))[0], g.cell_box((11, 11, 2))[1],
               id=ug.boxel_name(ug.FREE_PREFIX, (8, 8, 0), (11, 11, 2)), on_surface='table')
    low = _box(BoxelType.FREE_SPACE, g.cell_box((8, 2, 0))[0], g.cell_box((11, 5, 0))[1],
               id=ug.boxel_name(ug.FREE_PREFIX, (8, 2, 0), (11, 5, 0)), on_surface='table')
    above = _box(BoxelType.SHADOW, g.cell_box((8, 2, 1))[0] + ug.CELL_INSET,
                 g.cell_box((11, 5, 2))[1] - ug.CELL_INSET,
                 id=ug.boxel_name(ug.CELL_PREFIX, (8, 2, 1), (11, 5, 2)))
    small = _box(BoxelType.FREE_SPACE, *g.cell_box((2, 12, 0)), id='free_007', on_surface='table')
    for b in (blk, big, low, above, small):
        reg.add_boxel(b)
    streams = BoxelStreams.__new__(BoxelStreams)
    streams.registry = reg
    streams._robot_base_xy = np.zeros(2)
    streams.reach_limit_m = 10.0
    streams._reach_center = np.zeros(3)
    streams.reach_sphere_r_m = 10.0
    me = SimpleNamespace(registry=reg, streams=streams)
    init = []
    PDDLStreamPlanner._facts_boxel_fits(me, init, [], True)
    assert sorted(f for f in init if f[0] in ('boxel_fits', 'place_covers')) == [
        ('boxel_fits', 'red_object', big.id),
        ('place_covers', 'red_object', big.id, big.id)]


def test_after_a_place_the_free_space_is_boxelized_again():
    env = _env()
    reg = _registry(env)
    g = env.uniform_grid_generator
    p = max((b for b in reg.get_free_space_boxels() if b.on_surface == 'table'),
            key=lambda b: len(ug.record_cells(g, b)))
    p_cells = set(ug.record_cells(g, p))
    size = reg.get_boxel('red_object').max_corner - reg.get_boxel('red_object').min_corner
    placed_min = np.array([p.center[0] - size[0] / 2, p.center[1] - size[1] / 2, TABLE_Z])
    reg.update_after_place(p.id, 'red_object', placed_min, placed_min + size, TABLE_Z)
    assert reg.get_boxel(p.id) is None and reg.dirty
    _refree(env, reg)
    held = _held(env, reg)
    assert set(held) == set(g.indices())
    met = set(g.meets(placed_min, placed_min + size)[0])
    hidden = {idx for b in reg.get_shadow_boxels() for idx in ug.record_cells(g, b)}
    for idx in met - hidden:
        assert held[idx].boxel_type == BoxelType.OCCUPIED
        assert held[idx].occupied_by == ['red_object']
    assert all(held[idx].boxel_type == BoxelType.FREE_SPACE for idx in p_cells - met)
    assert reg.get_boxel(RED_BOXEL).occupied_by == []      # the block left its shadow's cells


# --- what the user sees (R10) and the switches (R1) ---------------------------

def test_the_counts_name_boxels_and_the_cells_they_hold():
    env = _env()
    reg = _registry(env)
    n = ug.boxel_counts(reg, env.uniform_grid_generator)
    assert n['unknown'] == [2, 6] and n['occupied'] == [1, 2] and n['other'] == 0
    assert n['free'][1] == 6 * 6 * 3 - 8 and n['free'][0] == len(reg.get_free_space_boxels())


def test_the_flag_parses_on_and_off():
    from pipeline_args import parse_pipeline_args
    assert parse_pipeline_args(['--no-gui']).grid_merge == 'off'
    assert parse_pipeline_args(['--no-gui', '--grid-merge', 'on']).grid_merge == 'on'
    with pytest.raises(SystemExit):
        parse_pipeline_args(['--no-gui', '--grid-merge', 'yes'])


def test_the_driver_sets_the_switch_every_run_and_records_it_only_when_on():
    src = (pathlib.Path(__file__).resolve().parents[1] / 'test_full_pipeline.py').read_text(
        encoding='utf-8')
    assert "uniform_grid.configure_merge(getattr(args, 'grid_merge', 'off'))" in src
    assert '"--grid-merge on needs --baseline uniform --grid-scope cells"' in src
    assert 'run_config["grid_merge"] = "on"' in src
    # the full grid's other switch is refused with this arm, which would not follow it
    assert "if uniform_grid.MERGE and getattr(args, 'grid_hidden_rule', 'any') != 'any':" in src
    assert '"--grid-merge on does not take --grid-hidden-rule 5pct"' in src
    assert "if uniform_grid.MERGE and getattr(args, 'grid_look', 'cell') != 'cell':" in src
    assert '"--grid-merge on does not take --grid-look group"' in src


def _batch():
    pytest.importorskip('fcntl')       # batch.py runs in WSL and on the cluster, not on Windows
    path = str(pathlib.Path(__file__).resolve().parents[1] / 'tampura_on_sb')
    if path not in sys.path:
        sys.path.insert(0, path)
    import batch
    return batch


def test_batch_arm_v_is_arm_c_with_its_cells_grouped():
    batch = _batch()
    assert batch.ARM_FLAGS['V'] == batch.ARM_FLAGS['C'] + ['--grid-merge', 'on']
    assert batch.ARMS == ('S', 'U', 'G', 'C', 'V', 'T')
    assert '--grid-merge' in batch.GRID_FLAGS


def test_batch_takes_the_cell_size_when_every_arm_is_c_or_v(tmp_path, monkeypatch):
    batch = _batch()
    for arms in ('V', 'C,V'):
        monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                          '--arms', arms, '--sb-extra-args=--grid-cell-cm 5'])
        seen = []
        monkeypatch.setattr(batch, 'preflight', lambda a, arms: seen.append(list(arms)) or ['stop here'])
        with pytest.raises(SystemExit) as e:
            batch.main()
        assert str(e.value) == 'nothing started, missing: stop here' and seen == [arms.split(',')]
    for arms in ('S,V', 'V,T', 'U,V'):
        monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                          '--arms', arms, '--sb-extra-args=--grid-cell-cm 5'])
        with pytest.raises(SystemExit) as e:
            batch.main()
        assert 'is the cell size of arm C alone' in str(e.value)
    monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                      '--arms', 'S,V', '--sb-extra-args=--grid-merge on'])
    with pytest.raises(SystemExit) as e:
        batch.main()
    assert "would set arm S's grid as well as U's" in str(e.value)
    assert not (tmp_path / 'o').exists()
