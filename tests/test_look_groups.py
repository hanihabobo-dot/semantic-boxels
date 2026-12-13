"""The full grid's group look (--grid-scope cells with --grid-look group; Hani
11 Dec 2026: "for the full grid we need to change look such that it can target
multiple boxels at the same time", "make it 20", and an arm of its own: "it
runs alongside full grid single voxel look").  The unknown cells that share a
face are one look goal, no group wider than 20 cm in x or y; a view counts for
a group only when it reveals every cell of it, and a cell such a view reveals
clear gets no one-cell view.  The default (--grid-look cell) is the one-cell
look of every run.  The pure functions first, then the twin world of
test_look_views."""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sensing import look_views  # noqa: E402
from world import uniform_grid  # noqa: E402
from world.boxel_data import BoxelType  # noqa: E402
from test_look_views import _boxel, _facts, world  # noqa: E402,F401

S = 0.05            # the cell side of these tests


def _cell(ix, iy, iz, x0=0.0, y0=0.0, z0=0.0, s=S):
    """An unknown cell as uniform_grid.unknown_cells makes it: named by its
    index, inset by CELL_INSET."""
    name = uniform_grid.UniformGridGenerator.cell_name((ix, iy, iz))
    lo = np.array([x0 + ix * s, y0 + iy * s, z0 + iz * s]) + uniform_grid.CELL_INSET
    hi = np.array([x0 + (ix + 1) * s, y0 + (iy + 1) * s, z0 + (iz + 1) * s]) - uniform_grid.CELL_INSET
    return _boxel(name, BoxelType.SHADOW, lo, hi)


def _goals(*idx):
    return [look_views.region_goal(_cell(*i)) for i in idx]


def _names(*idx):
    """The cells' names in the order a group lists them: by name."""
    return sorted(uniform_grid.UniformGridGenerator.cell_name(i) for i in idx)


def _ids(groups):
    return [[g.id for g in grp] for grp in groups]


LIMIT = look_views.LOOK_GROUP_MAX_SIDE_M


# ----- the switch and the groups -----------------------------------------------

def test_the_limit_is_20_cm():
    assert LIMIT == pytest.approx(0.20)


def test_the_switch_is_the_one_cell_look_unless_a_run_says_group(monkeypatch):
    monkeypatch.setattr(look_views, 'GRID_LOOK', look_views.GRID_LOOK)   # put back after
    assert look_views.GRID_LOOK == 'cell'
    look_views.configure_grid_look(' Group ')
    assert look_views.GRID_LOOK == 'group'
    look_views.configure_grid_look(None)
    assert look_views.GRID_LOOK == 'cell'
    with pytest.raises(ValueError):
        look_views.configure_grid_look('cells')


def test_cells_that_share_a_face_are_one_group_and_an_edge_or_a_corner_is_not():
    goals = _goals((0, 0, 0), (1, 0, 0), (1, 1, 0),        # an L: faces
                   (3, 3, 0),                              # alone
                   (5, 0, 0), (5, 0, 1),                   # one on the other
                   (6, 1, 0),                              # only an edge with (5, 0, 0)
                   (8, 0, 0), (9, 1, 1))                   # only a corner
    assert _ids(look_views.cell_groups(goals, LIMIT)) == [
        _names((0, 0, 0), (1, 0, 0), (1, 1, 0)),
        _names((5, 0, 0), (5, 0, 1))]


def test_a_group_over_the_limit_is_cut_into_blocks_that_fit():
    row = [(i, 0, 0) for i in range(12)]                  # 60 cm of 5 cm cells
    groups = look_views.cell_groups(_goals(*row), LIMIT)
    assert _ids(groups) == [_names(*row[:4]), _names(*row[4:8]), _names(*row[8:])]
    square = [(i, j, 0) for i in range(10) for j in range(10)]
    groups = look_views.cell_groups(_goals(*square), LIMIT)
    assert sorted(len(g) for g in groups) == [4, 8, 8, 8, 8, 16, 16, 16, 16]
    for g in groups:
        aim = look_views.group_goal(g)
        assert np.all((aim.hi - aim.lo)[:2] <= LIMIT + 1e-6)
    assert sorted(c.id for g in groups for c in g) == sorted(_names(*square))


def test_a_group_within_the_limit_is_never_cut_wherever_it_starts():
    row = [(i, 0, 0) for i in range(6, 10)]               # 20 cm, from index 6
    assert _ids(look_views.cell_groups(_goals(*row), LIMIT)) == [_names(*row)]


def test_a_block_that_falls_apart_is_one_group_per_piece():
    """Limit 10 cm: blocks of 2 by 2 cells.  The block at the lowest index
    holds two columns of two cells that meet only through cells outside it."""
    a = [(1, 0, 0), (1, 0, 1)]
    b = [(0, 1, 0), (0, 1, 1)]
    path = [(2, 0, 0), (2, 1, 0), (2, 2, 0), (1, 2, 0), (0, 2, 0)]
    groups = look_views.cell_groups(_goals(*(a + b + path)), 0.10)
    assert _ids(groups) == [_names(*b), _names(*a),
                            _names((0, 2, 0), (1, 2, 0)),
                            _names((2, 0, 0), (2, 1, 0))]  # (2, 2, 0) alone in its block


def test_a_lattice_whose_cell_is_wider_than_the_limit_has_no_groups():
    goals = _goals((0, 0, 0), (1, 0, 0), (0, 0, 1))
    assert look_views.cell_groups(goals, 0.04) == []          # 5 cm cells, a 4 cm limit


def test_cells_at_a_negative_index_are_grouped_too():
    goals = _goals((-1, 0, 0), (0, 0, 0), (-1, -1, 0))
    assert _ids(look_views.cell_groups(goals, LIMIT)) == [
        _names((-1, -1, 0), (-1, 0, 0), (0, 0, 0))]


def test_regions_that_are_no_cells_and_objects_are_never_grouped():
    shadow = look_views.region_goal(_boxel('shadow_a', BoxelType.SHADOW,
                                           [S, 0, 0], [2 * S, S, S]))
    # A body named like the cell beside (0, 0, 0): an object goal, so no cell.
    body = look_views.object_goal(_boxel(_names((1, 0, 0))[0], BoxelType.OBJECT,
                                         [S, 0, 0], [2 * S, S, S]))
    goals = _goals((0, 0, 0)) + [shadow, body]
    assert look_views.cell_groups(goals, LIMIT) == []


def test_the_aim_of_a_group_is_the_box_around_its_cells_with_every_cells_endpoints():
    members = _goals((0, 0, 0), (1, 0, 0), (1, 1, 0))
    aim = look_views.group_goal(members)
    assert aim.id == look_views.GROUP_PREFIX + members[0].id and aim.kind == 'region'
    assert np.allclose(aim.lo, members[0].lo) and np.allclose(aim.hi, members[2].hi)
    assert len(aim.slices) == sum(len(m.slices) for m in members)
    assert aim.tol == look_views.LOOK_TOL_REGION and aim.margin_px == 0


def test_with_a_height_the_free_cell_nearest_it_comes_first_among_equally_near_ones():
    """Review r1, B1: the full grid's free space is single cells, so the boxels
    nearest a goal are one column, lowest first by id.  With the camera height
    that frames a group, the cell holding that height comes first; without it
    (every other look) the order is as before."""
    lv = look_views.LookViews(SimpleNamespace(env=None, client=None, robot=None))
    goal = _goals((0, 0, 0))[0]
    column = [_boxel(f'free_col_{k}', BoxelType.FREE_SPACE, [0.0, 0.0, k * S],
                     [S, S, (k + 1) * S]) for k in range(1, 9)]       # z 0.05 to 0.45
    far = _boxel('free_far', BoxelType.FREE_SPACE, [0.2, 0.2, 0.30], [0.25, 0.25, 0.35])
    free = column + [far]
    assert [b.id for b in lv._rank(goal, free, set())] == [b.id for b in column] + ['free_far']
    ranked = [b.id for b in lv._rank(goal, free, {'free_col_7'}, 0.33)]
    assert ranked[:4] == ['free_col_6', 'free_col_5', 'free_col_8', 'free_col_4']
    assert ranked[-1] == 'free_far' and 'free_col_7' not in ranked


# ----- the facts, in the twin --------------------------------------------------

@pytest.fixture
def full_grid(world, monkeypatch):
    """The full grid with the group look (--grid-scope cells --grid-look group)."""
    saved = uniform_grid.SCOPE
    uniform_grid.configure('cells')
    world.env.use_uniform_grid = True
    # The run's grid, 50 cm high: no space above it for camera spots (the height
    # limit, Hani 13 Dec 2026: test_camera_spots), so the views here are found
    # from the free cells these tests register.
    world.env.uniform_grid_generator = uniform_grid.UniformGridGenerator(0.0, cell_size=S)
    monkeypatch.setattr(look_views, 'GRID_LOOK', 'group')
    yield world
    uniform_grid.configure(saved)


# Four cells of 5 cm behind the fixture's occluder, where shadow_a is.
SQUARE = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)]


def _add(world, idx, x0=0.16, y0=-0.05, z0=0.0):
    """Register the cells; their names in the order given."""
    for i in idx:
        world.reg.add_boxel(_cell(*i, x0=x0, y0=y0, z0=z0))
    return [uniform_grid.UniformGridGenerator.cell_name(i) for i in idx]


def _revealed_by(facts, cell):
    return {f[1].name for f in facts if f[0] == 'reveals' and f[2] == cell}


def test_the_full_grid_looks_at_the_group_and_every_cell_counts_it(full_grid):
    cells = _add(full_grid, SQUARE)
    facts, stats = _facts(full_grid, regions=cells, objects=())
    assert stats['groups'] == 1 and stats['group_views'] >= 1
    assert stats['group_cells'] == 4 and stats['no_view'] == []
    head = 'look_' + look_views.GROUP_PREFIX + sorted(cells)[0] + '_'
    configs = [f[1].name for f in facts if f[0] == 'Config']
    assert configs and all(n.startswith(head) for n in configs), configs
    for c in cells:
        assert _revealed_by(facts, c) & set(configs), c


def test_a_20_cm_group_is_framed_from_a_column_of_free_cells(full_grid):
    """The full grid's free space is single cells: here only a column of 5 cm
    free cells beside the centre of a 20 by 20 cm group (4 by 4 cells), ids
    rising with height as the lattice makes them."""
    w = full_grid
    for b in [b.id for b in w.reg.get_boxels_by_type(BoxelType.FREE_SPACE)]:
        w.reg.remove_boxel(b)
    cells = _add(w, [(i, j, 0) for i in range(4) for j in range(4)], x0=0.16, y0=-0.30)
    for k in range(1, 9):                                  # z 0.05 to 0.45
        w.reg.add_boxel(_boxel(f'free_col_{k}', BoxelType.FREE_SPACE,
                               [0.26, -0.20, k * S], [0.31, -0.15, (k + 1) * S]))
    facts, stats = _facts(w, regions=cells, objects=())
    assert stats['groups'] == 1 and stats['group_views'] >= 1, stats
    assert stats['group_cells'] == 16 and stats['no_view'] == []


def test_the_group_views_are_deterministic(full_grid):
    cells = _add(full_grid, SQUARE)
    a, _ = _facts(full_grid, regions=cells, objects=())
    b, _ = _facts(full_grid, regions=cells, objects=())
    key = lambda fs: [(f[0],) + tuple(getattr(x, 'name', x) for x in f[1:]) for f in fs]
    assert key(a) == key(b)


def test_the_limit_is_read_when_the_facts_are_built(full_grid, monkeypatch):
    """At a 5 cm limit a block is one 5 cm cell wide, so the square makes no
    group."""
    monkeypatch.setattr(look_views, 'LOOK_GROUP_MAX_SIDE_M', 0.05)
    cells = _add(full_grid, SQUARE)
    _, stats = _facts(full_grid, regions=cells, objects=())
    assert stats['groups'] == 0 and stats['group_views'] == 0


def test_the_full_grid_keeps_the_one_cell_look_unless_the_run_says_group(full_grid, monkeypatch):
    """The arm beside it: --grid-look cell (the default) is today's full grid."""
    monkeypatch.setattr(look_views, 'GRID_LOOK', 'cell')
    cells = _add(full_grid, SQUARE)
    facts, stats = _facts(full_grid, regions=cells, objects=())
    assert stats['groups'] == 0 and stats['group_views'] == 0
    names = [f[1].name for f in facts if f[0] == 'Config']
    assert names and not any(n.startswith('look_' + look_views.GROUP_PREFIX) for n in names)


@pytest.mark.parametrize('scope', ['free', 'all'])
def test_any_other_run_keeps_the_one_cell_look_even_with_the_switch(world, scope, monkeypatch):
    saved = uniform_grid.SCOPE
    uniform_grid.configure(scope)
    world.env.use_uniform_grid = True
    monkeypatch.setattr(look_views, 'GRID_LOOK', 'group')
    try:
        cells = _add(world, SQUARE)
        facts, stats = _facts(world, regions=cells, objects=())
    finally:
        uniform_grid.configure(saved)
    assert stats['groups'] == 0 and stats['group_views'] == 0
    names = [f[1].name for f in facts if f[0] == 'Config']
    assert names and not any(n.startswith('look_' + look_views.GROUP_PREFIX) for n in names)


def test_a_group_no_view_holds_whole_falls_back_to_the_one_cell_aim(full_grid):
    """One cell over the table, the one under it below the table: every ray
    to the lower one meets the plane first, so no view reveals the group and
    the upper cell gets its own one-cell view."""
    up, down = _add(full_grid, [(0, 0, 0), (0, 0, -1)])
    facts, stats = _facts(full_grid, regions=[up, down], objects=())
    assert stats['groups'] == 1 and stats['group_views'] == 0 and stats['group_cells'] == 0
    assert down in stats['no_view'] and up not in stats['no_view']
    assert any(n.startswith('look_' + up + '_') for n in _revealed_by(facts, up))
