"""--grid-merge on (Hani 12 Dec 2026): voxbox.  "Cells merge when they have
the same type and the merged region is a box" (world/voxbox.py).  The planner
and the executor read the plan's places from the boxels; without the flag
they read the registry itself.  The scene is the one of test_grid_cells.py."""
from types import SimpleNamespace

import numpy as np
import pytest

from sensing import look_action
from world import uniform_grid as ug
from world import voxbox
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType

TABLE_Z = 0.6
SIDE = 0.13
KINDS = {BoxelType.FREE_SPACE: 'free', BoxelType.SHADOW: 'unknown',
         BoxelType.OCCUPIED: 'occupied'}


def _box(kind, lo, hi, **kw):
    return BoxelData(boxel_type=kind, min_corner=np.array(lo, float),
                     max_corner=np.array(hi, float), **kw)


def _box_points(bd):
    """Stage 2 (Hani 13 Dec 2026, voxel info): a block's depth points, a lattice
    about 1 cm apart through its box, inside it by a hair (so a cell the box
    only touches holds none)."""
    lo = np.asarray(bd.min_corner, dtype=float) + 1e-6
    hi = np.asarray(bd.max_corner, dtype=float) - 1e-6
    axes = [np.linspace(a, b, min(40, int(np.ceil((b - a) / 0.01)) + 1)) for a, b in zip(lo, hi)]
    return np.stack(np.meshgrid(*axes, indexing='ij'), -1).reshape(-1, 3)


def _scene():
    """A block in cells (3, 2..3, 0..1), its shadow in (3..4, 2..3, 0), and an
    unseen slab past the lattice's far x and far y edge; 6 x 6 x 3 cells."""
    ug.configure('cells')
    grid = ug.UniformGridGenerator(TABLE_Z, cell_size=SIDE,
                                   table_x_range=(-0.1, 0.70),
                                   table_y_range=(-0.40, 0.40))
    env = SimpleNamespace(use_uniform_grid=True, uniform_grid_generator=grid,
                          points_of=_box_points, objects={})   # objects: no class declares a cavity
    block = _box(BoxelType.OBJECT, (0.30, -0.03, TABLE_Z), (0.36, 0.03, TABLE_Z + 0.14),
                 id='red_object', object_name='red_object')
    shadow = _box(BoxelType.SHADOW, (0.36, -0.05, TABLE_Z), (0.52, 0.05, TABLE_Z + 0.12),
                  id='shadow_of_red_object', created_by_boxel_id='red_object',
                  created_by_object='red_object')
    unseen = _box(BoxelType.SHADOW, (0.55, 0.20, TABLE_Z), (0.70, 0.40, TABLE_Z + 0.04),
                  id='unseen_000', on_surface='table')
    reg = BoxelRegistry()
    for b in ug.to_unknown_cells(env, [block, shadow, unseen]):
        reg.add_boxel(b)
    known = [b for b in reg.boxels.values()
             if b.boxel_type in (BoxelType.OBJECT, BoxelType.SHADOW)]
    for f in grid.generate(known):
        reg.add_boxel(f)
    ug.label_cells(env, reg, None)
    return grid, reg


@pytest.fixture(autouse=True)
def _reset():
    yield
    voxbox.configure('off')
    ug.configure('free')
    ug.configure_cell(None)


def test_the_flag_takes_on_or_off():
    voxbox.configure('on')
    assert voxbox.ON
    voxbox.configure(None)
    assert not voxbox.ON
    with pytest.raises(ValueError):
        voxbox.configure('auto')


def test_without_the_flag_the_planner_reads_the_registry_itself():
    grid, reg = _scene()
    assert voxbox.regions(reg, grid) is reg
    assert voxbox.names(reg, ['cell_4_2_0']) == ['cell_4_2_0']
    assert voxbox.cells_of(reg, 'cell_4_2_0') == ['cell_4_2_0']
    assert voxbox.cells_of(reg, 'red_object') == ['red_object']
    viz = _Viz([b.id for b in reg.boxels.values()])
    voxbox.draw(viz, reg, reg)
    assert viz.drawn == viz.removed == []


def test_boxes_grow_along_x_then_y_then_z_in_lattice_order():
    free, occ = ('free',), ('occupied', frozenset({'b'}))
    types = {(x, y, 0): free for x in range(3) for y in range(2)}
    types[(1, 1, 0)] = occ
    assert voxbox.grow(types, types) == [((0, 0, 0), (2, 0, 0), free),
                                         ((0, 1, 0), (0, 1, 0), free),
                                         ((1, 1, 0), (1, 1, 0), occ),
                                         ((2, 1, 0), (2, 1, 0), free)]
    # One type everywhere: one box.
    types = {(x, y, z): free for x in range(3) for y in range(2) for z in range(2)}
    assert voxbox.grow(types, types) == [((0, 0, 0), (2, 1, 1), free)]


def test_every_cell_is_in_exactly_one_boxel_of_one_type():
    grid, reg = _scene()
    voxbox.configure('on')
    boxes, records = voxbox.boxels(reg, grid)
    cells = [c for b in boxes for c in voxbox.cells_in(b)]
    assert len(cells) == len(set(cells)) == len(records)
    assert set(cells) == set(grid.indices())
    for box in boxes:
        assert {voxbox.cell_type(records[c], set()) for c in voxbox.cells_in(box)} == {box[2]}
    assert len(boxes) < len(records)


def test_the_type_is_the_kind_and_by_whom():
    grid, reg = _scene()
    records = ug.cell_records(reg, grid)
    assert voxbox.cell_type(records[(0, 0, 0)], set()) == ('free',)
    assert voxbox.cell_type(records[(3, 2, 1)], set()) == ('occupied', frozenset({'red_object'}))
    hidden = records[(4, 2, 0)]
    assert voxbox.cell_type(hidden, set()) == ('unknown', frozenset(), frozenset({'red_object'}), False)
    assert voxbox.cell_type(hidden, {hidden.id})[3] is True


def test_the_same_labels_give_the_same_boxels():
    grid, reg = _scene()
    voxbox.configure('on')
    assert sorted(voxbox.regions(reg, grid).boxels) == sorted(voxbox.regions(reg, grid).boxels)


def test_the_planner_gets_the_blocks_as_they_are_and_the_cells_merged():
    grid, reg = _scene()
    voxbox.configure('on')
    view = voxbox.regions(reg, grid)
    assert view is not reg and view.cell_grid is grid
    assert view.get_boxel('red_object') is reg.get_boxel('red_object')
    merged = [b for b in view.boxels.values() if b.id.startswith(voxbox.BOX_PREFIX)]
    assert merged
    for b in merged:
        lo, _ = grid.cell_box(b.cell_idx[0])
        _, hi = grid.cell_box(b.cell_idx[-1])
        inset = ug.CELL_INSET if b.boxel_type == BoxelType.SHADOW else 0.0
        assert np.allclose(b.min_corner, lo + inset) and np.allclose(b.max_corner, hi - inset)
        assert len(b.cells) == len(b.cell_idx) > 1
        assert b.id == (voxbox.BOX_PREFIX + '_'.join(map(str, b.cell_idx[0])) + '_to_'
                        + '_'.join(map(str, b.cell_idx[-1])))
        assert voxbox.cells_of(view, b.id) == b.cells
    # A boxel of one cell is the cell's own record.
    for b in view.boxels.values():
        if b.boxel_type != BoxelType.OBJECT and not b.id.startswith(voxbox.BOX_PREFIX):
            assert reg.get_boxel(b.id) is b
    # Every cell is in exactly one region of the view.
    assert set(ug.cell_records(view, grid)) == set(grid.indices())


def test_known_empty_cells_become_the_regions_they_fill():
    grid, reg = _scene()
    voxbox.configure('on')
    unknown = sorted(b.id for b in reg.get_shadow_boxels())
    view = voxbox.regions(reg, grid, unknown)
    got = voxbox.names(view, unknown)
    assert sorted(c for n in got for c in voxbox.cells_of(view, n)) == unknown
    # A cell the look gave up on does not merge with one it did not.
    view = voxbox.regions(reg, grid, unknown[:1])
    assert voxbox.names(view, unknown[:1]) == unknown[:1]


def test_a_block_is_picked_from_the_region_that_holds_the_cell_under_its_centre():
    grid, reg = _scene()
    voxbox.configure('on')
    view = voxbox.regions(reg, grid)
    at = grid.index_at(reg.get_boxel('red_object').center)
    cell = ug.handle_cell(view, 'red_object')
    assert cell is not None and 'red_object' in cell.occupied_by
    assert cell.id == grid.cell_name(at) or at in cell.cell_idx
    covered = ug.covered_table_cells(view, 'red_object')
    assert covered and len(covered) == len(set(covered))


def test_counts_give_the_boxels_and_the_cells_they_hold_per_kind():
    grid, reg = _scene()
    voxbox.configure('on')
    counts = voxbox.counts(voxbox.regions(reg, grid))
    cells = {k: 0 for k in KINDS.values()}
    for b in reg.boxels.values():
        if b.boxel_type in KINDS:
            cells[KINDS[b.boxel_type]] += 1
    assert {k: v[1] for k, v in counts.items()} == cells
    assert all(0 < n <= c for n, c in counts.values())


class _Viz:
    def __init__(self, drawn=()):
        self.tracked, self.drawn, self.removed = set(drawn), [], []

    def tracks_boxel(self, bid):
        return bid in self.tracked

    def remove_boxel_viz(self, bid):
        self.removed.append(bid)
        self.tracked.discard(bid)

    def draw_boxel_data(self, bd):
        self.drawn.append(bd.id)
        self.tracked.add(bd.id)


def test_the_window_shows_the_places_the_planner_got():
    grid, reg = _scene()
    voxbox.configure('on')
    view = voxbox.regions(reg, grid)
    viz = _Viz([b.id for b in reg.boxels.values()])
    voxbox.draw(viz, view, reg)
    assert 'red_object' not in viz.removed
    assert sorted(viz.drawn) == sorted(
        b.id for b in view.boxels.values()
        if b.boxel_type not in (BoxelType.OBJECT, BoxelType.FREE_SPACE))
    viz2 = _Viz()
    voxbox.draw(viz2, view, reg, show_free=True)
    assert sorted(viz2.drawn) == sorted(b.id for b in view.boxels.values()
                                        if b.boxel_type != BoxelType.OBJECT)


def test_the_look_strikes_every_cell_of_the_planned_boxel():
    reg = BoxelRegistry()
    cells = ['cell_1_0_0', 'cell_2_0_0']
    assert look_action._struck(cells, set(cells), reg) == cells
