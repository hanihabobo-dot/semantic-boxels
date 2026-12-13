"""--grid-scope all (Hani 8 Dec 2026): the uniform grid over the whole
workspace.  Hidden regions become whole lattice cells (one per cell, fixed
names), free cells are the rest, objects' cells are occupied, and the old
free-only grid is the default.  --grid-hidden-rule 5pct (Hani 11 Dec 2026):
a cell is unknown only when more than 5 % of its volume is hidden."""
import itertools
from types import SimpleNamespace

import numpy as np
import pytest

import pipeline_args
from sensing.perception import SENSE_MARGINAL_BLOCKED_FRACTION
from world import uniform_grid as ug
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType

TABLE_Z = 0.6
SIDE = 0.13


def _grid():
    return ug.UniformGridGenerator(TABLE_Z, cell_size=SIDE,
                                   table_x_range=(-0.1, 0.70),
                                   table_y_range=(-0.40, 0.40))


def _env(scope='all'):
    ug.configure(scope)
    return SimpleNamespace(use_uniform_grid=True, uniform_grid_generator=_grid(),
                           points_of=_box_points)

def _box_points(bd):
    """Stage 2 (Hani 13 Dec 2026, voxel info): a block's depth points, a lattice
    about 1 cm apart through its box, inside it by a hair (so a cell the box
    only touches holds none)."""
    lo = np.asarray(bd.min_corner, dtype=float) + 1e-6
    hi = np.asarray(bd.max_corner, dtype=float) - 1e-6
    axes = [np.linspace(a, b, min(40, int(np.ceil((b - a) / 0.01)) + 1)) for a, b in zip(lo, hi)]
    return np.stack(np.meshgrid(*axes, indexing='ij'), -1).reshape(-1, 3)


def _box(kind, lo, hi, **kw):
    return BoxelData(boxel_type=kind, min_corner=np.array(lo, float),
                     max_corner=np.array(hi, float), **kw)


def _scene():
    block = _box(BoxelType.OBJECT, (0.30, -0.03, TABLE_Z), (0.36, 0.03, TABLE_Z + 0.14),
                 id='red_object', object_name='red_object')
    shadow = _box(BoxelType.SHADOW, (0.36, -0.05, TABLE_Z), (0.52, 0.05, TABLE_Z + 0.12),
                  id='shadow_of_red_object', created_by_boxel_id='red_object',
                  created_by_object='red_object')
    unseen = _box(BoxelType.SHADOW, (0.55, 0.20, TABLE_Z), (0.70, 0.40, TABLE_Z + 0.04),
                  id='unseen_000', on_surface='table')
    return block, shadow, unseen


@pytest.fixture(autouse=True)
def _reset():
    yield
    ug.configure('free')
    ug.configure_hidden_rule('any')


def _vol_in(lo, hi, cells):
    tot = 0.0
    for c in cells:
        tot += float(np.prod(np.clip(np.minimum(hi, c.max_corner)
                                     - np.maximum(lo, c.min_corner), 0, None)))
    return tot


def test_free_is_the_default_and_all_needs_the_grid():
    ug.configure(None)
    assert ug.SCOPE == 'free'
    env = _env('free')
    assert not ug.whole(env)
    scene = list(_scene())
    out = ug.to_unknown_cells(env, scene)
    assert len(out) == len(scene) and all(a is b for a, b in zip(out, scene))
    ug.configure('all')
    assert not ug.whole(SimpleNamespace(use_uniform_grid=False))
    with pytest.raises(ValueError):
        ug.configure('some')


def test_hidden_regions_become_whole_cells_that_cover_them():
    env = _env()
    block, shadow, unseen = _scene()
    out = ug.to_unknown_cells(env, [block, shadow, unseen])
    cells = [b for b in out if b.boxel_type == BoxelType.SHADOW]
    assert any(b is block for b in out)
    assert not any(b is shadow or b is unseen for b in out)
    for r in (shadow, unseen):                      # every hidden point is in a cell (up to the inset)
        lo, hi = np.asarray(r.min_corner), np.asarray(r.max_corner)
        assert abs(_vol_in(lo, hi, cells) / np.prod(hi - lo) - 1.0) < 1e-3
    for c in cells:                                 # whole cells of the lattice (cut at its edge, Hani 13 Dec)
        ext = c.max_corner - c.min_corner
        idx = ug.UniformGridGenerator.index_of_name(c.id)
        lo, hi = env.uniform_grid_generator.cell_box(idx)
        assert np.allclose(ext, (hi - lo) - 2 * ug.CELL_INSET)
        assert np.allclose(c.min_corner, lo + ug.CELL_INSET)
    assert len({c.id for c in cells}) == len(cells)  # one region per cell
    for a, b in itertools.combinations(cells, 2):
        assert np.any(np.minimum(a.max_corner, b.max_corner)
                      - np.maximum(a.min_corner, b.min_corner) <= 0)
    assert block.shadow_boxel_ids and all(
        c.created_by_boxel_id == 'red_object' for c in cells if c.id in block.shadow_boxel_ids)


def test_names_are_fixed_and_round_trip():
    g = _grid()
    for idx in [(0, 0, 0), (3, 5, 1), (-1, 2, 0), (6, -2, 3)]:
        assert g.index_of_name(g.cell_name(idx)) == idx
    a = ug.to_unknown_cells(_env(), list(_scene()))
    b = ug.to_unknown_cells(_env(), list(_scene()))
    assert [c.id for c in a] == [c.id for c in b]


def test_free_cells_are_the_rest_and_next_to_unknown_stay_free():
    env = _env()
    block, shadow, unseen = _scene()
    known = ug.to_unknown_cells(env, [block, shadow, unseen])
    cells = [b for b in known if b.boxel_type == BoxelType.SHADOW]
    free = env.uniform_grid_generator.generate(known)
    for f in free:                                   # no free cell holds an object or unknown space
        for k in known:
            ov = np.minimum(f.max_corner, k.max_corner) - np.maximum(f.min_corner, k.min_corner)
            assert np.any(ov <= 1e-6), (f.center, k.id)
    n = env.uniform_grid_generator.n_cells()
    occupied = env.uniform_grid_generator.occupied([block])
    g = env.uniform_grid_generator
    dims = [int(np.ceil((g.ws_max[a] - g.ws_min[a]) / SIDE - 1e-6)) for a in range(3)]    # rounded up (Hani 13 Dec)
    assert np.prod(dims) == n
    in_window = [c for c in cells
                 if all(0 <= i < d for i, d in zip(g.index_of_name(c.id), dims))]
    # every lattice cell is free, unknown or occupied (a cell may be both of the last two)
    labelled = {g.cell_name(g.index_at(f.center))   # index_at: a cut cell's centre is not on the whole-cell lattice
                for f in free} | {c.id for c in in_window} | set(occupied)
    assert len(labelled) == n


def test_a_look_never_cuts_a_cell():
    """The partial-look cut (acting/execution.py _shrink_shadow_fragment)
    asks keeps_whole first: a grid cell is never cut, any other region is."""
    env = _env()
    cells = [b for b in ug.to_unknown_cells(env, list(_scene()))
             if b.boxel_type == BoxelType.SHADOW]
    assert cells and all(ug.keeps_whole(c) for c in cells)
    other = _box(BoxelType.SHADOW, (0, 0, 0), (0.1, 0.1, 0.1), id='shadow_of_x')
    assert not ug.keeps_whole(other)
    ug.configure('free')
    assert not any(ug.keeps_whole(c) for c in cells)   # thesis grid: unchanged


def test_occupied_names_the_objects():
    block, _, _ = _scene()
    occ = _grid().occupied([block])
    assert occ and all(v == ['red_object'] for v in occ.values())


def test_new_fragments_skip_cells_already_unknown():
    env = _env()
    block, shadow, unseen = _scene()
    reg = BoxelRegistry()
    for b in ug.to_unknown_cells(env, [block, shadow, unseen]):
        reg.add_boxel(b)
    again = ug.new_unknown_cells(env, reg, [shadow])
    assert again == []
    far = _box(BoxelType.SHADOW, (0.0, -0.35, TABLE_Z), (0.02, -0.30, TABLE_Z + 0.05),
               created_by_boxel_id='blue_object')
    new = ug.new_unknown_cells(env, reg, [far])
    assert len(new) == 1 and new[0].id.startswith('cell_')
    ug.configure('free')
    assert ug.new_unknown_cells(env, reg, [far]) == [far]


def _layer(g, idx, low, high, **kw):
    """A hidden region over the whole floor of cell ``idx``, from ``low`` to
    ``high`` of its height, so it holds ``high - low`` of the cell's volume."""
    lo, hi = g.cell_box(idx)
    return _box(BoxelType.SHADOW, (lo[0], lo[1], lo[2] + low * SIDE),
                (hi[0], hi[1], lo[2] + high * SIDE), **kw)


def test_any_is_the_default_hidden_rule_and_5pct_is_the_looks_share():
    ug.configure_hidden_rule(None)
    assert ug.HIDDEN_SHARE is None
    ug.configure_hidden_rule('5pct')
    assert ug.HIDDEN_SHARE == SENSE_MARGINAL_BLOCKED_FRACTION == 0.05
    ug.configure_hidden_rule('any')
    assert ug.HIDDEN_SHARE is None
    with pytest.raises(ValueError):
        ug.configure_hidden_rule('10pct')
    assert pipeline_args.parse_pipeline_args(['--no-gui']).grid_hidden_rule == 'any'
    assert pipeline_args.parse_pipeline_args(
        ['--no-gui', '--grid-hidden-rule', '5pct']).grid_hidden_rule == '5pct'
    with pytest.raises(SystemExit):
        pipeline_args.parse_pipeline_args(['--no-gui', '--grid-hidden-rule', '10pct'])


def test_5pct_a_cell_hidden_by_at_most_5_percent_counts_as_seen():
    g = _env('cells').uniform_grid_generator
    idx = (2, 3, 0)
    thin = _layer(g, idx, 0.0, 0.049, created_by_boxel_id='red_object')
    thick = _layer(g, idx, 0.0, 0.051, created_by_boxel_id='red_object')
    assert [c.id for c in g.unknown_cells([thin])] == [g.cell_name(idx)]    # any: unknown
    ug.configure_hidden_rule('5pct')
    assert g.unknown_cells([thin]) == []
    assert [c.id for c in g.unknown_cells([thick])] == [g.cell_name(idx)]


def test_51pct_a_cell_hidden_by_at_most_51_percent_counts_as_seen():
    # Hani 13 Dec 2026: "and also a 51% percent rule"
    g = _env('cells').uniform_grid_generator
    idx = (2, 3, 0)
    half = _layer(g, idx, 0.0, 0.50, created_by_boxel_id='red_object')
    most = _layer(g, idx, 0.0, 0.52, created_by_boxel_id='red_object')
    ug.configure_hidden_rule('51pct')
    assert ug.HIDDEN_SHARE == 0.51
    assert g.unknown_cells([half]) == []
    assert [c.id for c in g.unknown_cells([most])] == [g.cell_name(idx)]
    ug.configure_hidden_rule('5pct')
    assert [c.id for c in g.unknown_cells([half])] == [g.cell_name(idx)]
    assert pipeline_args.parse_pipeline_args(
        ['--no-gui', '--grid-hidden-rule', '51pct']).grid_hidden_rule == '51pct'


def test_5pct_adds_up_the_regions_in_a_cell():
    g = _env('cells').uniform_grid_generator
    idx = (2, 3, 0)
    a = _layer(g, idx, 0.00, 0.03, id='shadow_of_red_object', created_by_boxel_id='red_object')
    b = _layer(g, idx, 0.03, 0.06, id='unseen_000')
    ug.configure_hidden_rule('5pct')
    assert g.unknown_cells([a]) == [] and g.unknown_cells([b]) == []
    assert [c.id for c in g.unknown_cells([a, b])] == [g.cell_name(idx)]  # 3 % and 3 %


def test_5pct_judges_each_cell_of_a_region_on_its_own():
    g = _env('cells').uniform_grid_generator
    idx, nxt = (2, 3, 0), (3, 3, 0)
    lo, hi = g.cell_box(idx)
    # 10 % of cell idx (its whole floor, a tenth of its height) and 2 % of the
    # next cell in x (a fifth of its length at the same height)
    r = _box(BoxelType.SHADOW, lo, (hi[0] + 0.2 * SIDE, hi[1], lo[2] + 0.1 * SIDE),
             created_by_boxel_id='red_object')
    assert sorted(c.id for c in g.unknown_cells([r])) == sorted([g.cell_name(idx),
                                                                g.cell_name(nxt)])
    ug.configure_hidden_rule('5pct')
    assert [c.id for c in g.unknown_cells([r])] == [g.cell_name(idx)]


def test_5pct_holds_for_the_hidden_parts_of_a_later_block():
    env = _env('cells')
    g = env.uniform_grid_generator
    reg = BoxelRegistry()
    idx = (2, 3, 0)
    ug.configure_hidden_rule('5pct')
    small = _layer(g, idx, 0.0, 0.04, created_by_boxel_id='blue_object')
    assert ug.new_unknown_cells(env, reg, [small]) == []
    big = _layer(g, idx, 0.0, 0.10, created_by_boxel_id='blue_object')
    assert [c.id for c in ug.new_unknown_cells(env, reg, [big])] == [g.cell_name(idx)]


def test_5pct_a_cell_counted_as_seen_is_free_or_occupied():
    env = _env('cells')
    g = env.uniform_grid_generator
    block = _box(BoxelType.OBJECT, (0.30, -0.03, TABLE_Z), (0.36, 0.03, TABLE_Z + 0.14),
                 id='red_object', object_name='red_object')
    # 4 % of a cell no block stands in, 3.9 % of a cell the block stands in, 10 % of a third
    thin = _layer(g, (2, 3, 0), 0.0, 0.04, id='shadow_of_red_object__00',
                  created_by_boxel_id='red_object')
    beside = _box(BoxelType.SHADOW, (0.36, 0.03, TABLE_Z), (0.42, 0.12, TABLE_Z + 0.016),
                  id='shadow_of_red_object__01', created_by_boxel_id='red_object')
    thick = _layer(g, (4, 3, 0), 0.0, 0.10, id='shadow_of_red_object__02',
                   created_by_boxel_id='red_object')
    ug.configure_hidden_rule('5pct')
    known = ug.to_unknown_cells(env, [block, thin, beside, thick])
    unknown = [b.id for b in known if b.boxel_type == BoxelType.SHADOW]
    assert unknown == [g.cell_name((4, 3, 0))] == block.shadow_boxel_ids
    reg = BoxelRegistry()
    for b in known + g.generate(known):
        reg.add_boxel(b)
    ug.label_cells(env, reg)
    free = {g.index_at(b.center) for b in reg.get_free_space_boxels()}
    occupied = {b.id: b.occupied_by for b in reg.get_boxels_by_type(BoxelType.OCCUPIED)}
    assert (2, 3, 0) in free                                    # seen and free
    assert occupied[g.cell_name((3, 3, 0))] == ['red_object']   # seen, the block's cell
    assert (4, 3, 0) not in free and g.cell_name((4, 3, 0)) not in occupied
