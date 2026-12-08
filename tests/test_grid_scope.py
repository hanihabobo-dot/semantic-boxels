"""--grid-scope all (Hani 8 Dec 2026): the uniform grid over the whole
workspace.  Hidden regions become whole lattice cells (one per cell, fixed
names), free cells are the rest, objects' cells are occupied, and the old
free-only grid is the default."""
import itertools
from types import SimpleNamespace

import numpy as np
import pytest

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
    return SimpleNamespace(use_uniform_grid=True, uniform_grid_generator=_grid())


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
    for c in cells:                                 # whole cells of the lattice
        ext = c.max_corner - c.min_corner
        assert np.allclose(ext, SIDE - 2 * ug.CELL_INSET)
        idx = ug.UniformGridGenerator.index_of_name(c.id)
        lo, hi = env.uniform_grid_generator.cell_box(idx)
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
    dims = [int(np.floor((g.ws_max[a] - g.ws_min[a]) / SIDE + 1e-9)) for a in range(3)]
    assert np.prod(dims) == n
    in_window = [c for c in cells
                 if all(0 <= i < d for i, d in zip(g.index_of_name(c.id), dims))]
    # every lattice cell is free, unknown or occupied (a cell may be both of the last two)
    labelled = {env.uniform_grid_generator.cell_name(
        tuple(int(round(v)) for v in (f.center - env.uniform_grid_generator.ws_min - SIDE / 2) / SIDE))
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
