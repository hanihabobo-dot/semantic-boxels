"""--grid-scope cells (Hani 9 Dec 2026): the grid of cells only.  Every cell
is exactly the cell size, the lattice starts at the workspace's low corner
and has no cell outside the workspace; a cell is free, occupied or unknown;
occupied and unknown cells name the seen blocks standing in them; a block has
no place of its own.  The other scopes are untouched."""
import os
from types import SimpleNamespace

import numpy as np
import pytest

from planning import cells_domain, look_domain
from world import uniform_grid as ug
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType

TABLE_Z = 0.6
SIDE = 0.13
SHAPE = (7, 7, 4)          # 0.80 / 0.13, 0.80 / 0.13, 0.50 / 0.13, rounded up: the last cell of an axis is
                           # cut at the workspace's edge (Hani 13 Dec 2026)


def _grid():
    return ug.UniformGridGenerator(TABLE_Z, cell_size=SIDE,
                                   table_x_range=(-0.1, 0.70),
                                   table_y_range=(-0.40, 0.40))


def _env(scope='cells'):
    ug.configure(scope)
    return SimpleNamespace(use_uniform_grid=True, uniform_grid_generator=_grid(),
                           points_of=_box_points, objects={})   # objects: no class declares a cavity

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
    """A block in cells (3, 2..3, 0..1), its shadow in (3..4, 2..3, 0), and an
    unseen slab that reaches past the lattice's far x and far y edge."""
    block = _box(BoxelType.OBJECT, (0.30, -0.03, TABLE_Z), (0.36, 0.03, TABLE_Z + 0.14),
                 id='red_object', object_name='red_object')
    shadow = _box(BoxelType.SHADOW, (0.36, -0.05, TABLE_Z), (0.52, 0.05, TABLE_Z + 0.12),
                  id='shadow_of_red_object', created_by_boxel_id='red_object',
                  created_by_object='red_object')
    unseen = _box(BoxelType.SHADOW, (0.55, 0.20, TABLE_Z), (0.70, 0.40, TABLE_Z + 0.04),
                  id='unseen_000', on_surface='table')
    return block, shadow, unseen


def _refree(env, reg, viz=None):
    """The free cells cut again, as world/reboxelize.py does it."""
    for b in reg.get_free_space_boxels():
        reg.remove_boxel(b.id)
    known = [b for b in reg.boxels.values()
             if b.boxel_type in (BoxelType.OBJECT, BoxelType.SHADOW)]
    for f in env.uniform_grid_generator.generate(known):
        reg.add_boxel(f)
    ug.label_cells(env, reg, viz)


def _registry(env):
    reg = BoxelRegistry()
    for b in ug.to_unknown_cells(env, list(_scene())):
        reg.add_boxel(b)
    _refree(env, reg)
    return reg


def _labels(env, reg):
    """index -> 'free' | 'unknown' | 'occupied' for every record of a cell."""
    g = env.uniform_grid_generator
    out = {}
    for b in reg.boxels.values():
        if b.boxel_type == BoxelType.OBJECT:
            continue
        idx = (g.index_at(b.center) if b.boxel_type == BoxelType.FREE_SPACE
               else g.index_of_name(b.id))
        assert idx not in out, idx                    # one record per cell
        out[idx] = {BoxelType.FREE_SPACE: 'free', BoxelType.SHADOW: 'unknown',
                    BoxelType.OCCUPIED: 'occupied'}[b.boxel_type]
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


def test_cells_is_a_scope_of_the_grid_baseline():
    env = _env()
    assert ug.SCOPE == 'cells' and ug.whole(env) and ug.cells_only(env)
    assert not ug.cells_only(SimpleNamespace(use_uniform_grid=False))
    ug.configure('all')
    assert ug.whole(env) and not ug.cells_only(env)
    ug.configure('free')
    assert not ug.whole(env) and not ug.cells_only(env)


def test_every_cell_is_the_cell_size_and_none_is_outside_the_workspace():
    env = _env()
    g = env.uniform_grid_generator
    assert g.indices() == [(x, y, z) for x in range(7) for y in range(7) for z in range(4)]
    assert len(g.indices()) == g.n_cells() == int(np.prod(SHAPE))
    reg = _registry(env)
    labels = _labels(env, reg)
    assert set(labels) == set(g.indices())             # every cell once, no other cell
    for b in reg.boxels.values():
        if b.boxel_type == BoxelType.OBJECT:
            continue
        inset = ug.CELL_INSET if b.boxel_type == BoxelType.SHADOW else 0.0
        lo, hi = g.cell_box(g.index_at(b.center))      # a cut cell at the edge is smaller (Hani 13 Dec)
        assert np.allclose(b.max_corner - b.min_corner, (hi - lo) - 2 * inset)
        assert np.all(b.min_corner >= g.ws_min - 1e-9)
        assert np.all(b.max_corner <= g.ws_max + 1e-9)
    # The leftover past the last whole cell (2 cm in x and y here) is a cut cell of its own (Hani 13 Dec:
    # "the grid in bothbasline should represent the workspace full"), so no part of the workspace is in no cell.
    assert g.cells_of((0.69, 0.39, TABLE_Z), (0.70, 0.40, TABLE_Z + 0.05)) == [(6, 6, 0)]
    ug.configure('all')                                 # grid + bounding boxels: as before
    assert g.cells_of((0.69, 0.39, TABLE_Z), (0.70, 0.40, TABLE_Z + 0.05)) == [(6, 6, 0)]


def test_a_cell_is_free_occupied_or_unknown_and_names_its_blocks():
    env = _env()
    reg = _registry(env)
    labels = _labels(env, reg)
    block_cells = {(3, 2, 0), (3, 3, 0), (3, 2, 1), (3, 3, 1)}
    # Part of the block's cells on the table lie in its shadow: unknown, and
    # they still name the block.  The two above are seen: occupied.
    assert all(labels[c] == 'unknown' for c in [(3, 2, 0), (3, 3, 0), (4, 2, 0), (4, 3, 0)])
    assert {c for c, l in labels.items() if l == 'occupied'} == {(3, 2, 1), (3, 3, 1)}
    g = env.uniform_grid_generator
    with_block = ug.cells_with(reg, 'red_object')
    assert {g.index_of_name(c.id) for c in with_block} == block_cells
    for b in reg.boxels.values():
        if b.boxel_type == BoxelType.FREE_SPACE:
            assert b.occupied_by == []
        elif b.boxel_type != BoxelType.OBJECT:
            want = ['red_object'] if g.index_of_name(b.id) in block_cells else []
            assert b.occupied_by == want, b.id
    assert reg.get_boxel('red_object').boxel_type == BoxelType.OBJECT   # the block's record stays
    assert reg.get_boxel('red_object').occupied_by == []


def test_labels_follow_the_blocks():
    env = _env()
    reg = _registry(env)
    before = {b.id: (b.boxel_type, list(b.occupied_by)) for b in reg.boxels.values()
              if b.boxel_type != BoxelType.FREE_SPACE}
    viz = _Viz()
    ug.label_cells(env, reg, viz)                       # nothing changed: nothing drawn
    assert viz.drawn == [] and viz.removed == []
    assert before == {b.id: (b.boxel_type, list(b.occupied_by)) for b in reg.boxels.values()
                      if b.boxel_type != BoxelType.FREE_SPACE}
    # The block is put down in seen space: cell (1, 1, 0) alone.
    block = reg.get_boxel('red_object')
    block.min_corner = np.array([0.05, -0.25, TABLE_Z])
    block.max_corner = np.array([0.11, -0.19, TABLE_Z + 0.06])
    viz = _Viz()
    _refree(env, reg, viz)
    g = env.uniform_grid_generator
    assert sorted(viz.drawn) == [g.cell_name(c) for c in [(1, 1, 0), (3, 2, 0), (3, 3, 0)]]
    assert set(viz.removed) == {g.cell_name((3, 2, 1)), g.cell_name((3, 3, 1))}
    labels = _labels(env, reg)
    assert set(labels) == set(g.indices())
    assert {c for c, l in labels.items() if l == 'occupied'} == {(1, 1, 0)}
    assert [c.id for c in ug.cells_with(reg, 'red_object')] == [g.cell_name((1, 1, 0))]
    assert labels[(3, 2, 1)] == 'free' and labels[(3, 2, 0)] == 'unknown'
    assert reg.get_boxel(g.cell_name((3, 2, 0))).occupied_by == []
    viz = _Viz()
    block.max_corner = np.array([0.11, -0.19, TABLE_Z + 0.14])   # now two cells high
    _refree(env, reg, viz)
    assert viz.drawn == [g.cell_name((1, 1, 1))] and viz.removed == []
    assert {g.index_of_name(c.id) for c in ug.cells_with(reg, 'red_object')} == {(1, 1, 0), (1, 1, 1)}


def test_a_newly_hidden_occupied_cell_becomes_unknown():
    env = _env()
    reg = _registry(env)
    g = env.uniform_grid_generator
    name = g.cell_name((3, 2, 1))
    assert reg.get_boxel(name).boxel_type == BoxelType.OCCUPIED
    part = _box(BoxelType.SHADOW, (0.30, -0.10, TABLE_Z + 0.14), (0.40, -0.02, TABLE_Z + 0.25),
                created_by_boxel_id='blue_object')
    new = ug.new_unknown_cells(env, reg, [part])
    assert [c.id for c in new] == [name]
    for c in new:
        reg.add_boxel(c)
    _refree(env, reg)
    assert reg.get_boxel(name).boxel_type == BoxelType.SHADOW
    assert reg.get_boxel(name).occupied_by == ['red_object']
    assert set(_labels(env, reg)) == set(g.indices())


def test_the_other_scopes_get_no_labels():
    for scope in ('all', 'free'):
        env = _env(scope)
        reg = BoxelRegistry()
        for b in ug.to_unknown_cells(env, list(_scene())):
            reg.add_boxel(b)
        n = len(reg.boxels)
        ug.label_cells(env, reg)
        assert len(reg.boxels) == n
        assert not reg.get_boxels_by_type(BoxelType.OCCUPIED)
        assert all(b.occupied_by == [] for b in reg.boxels.values())
        assert ug.cells_with(reg, 'red_object') == []


def test_occupied_by_is_saved_only_when_set():
    plain = _box(BoxelType.SHADOW, (0, 0, 0), (1, 1, 1), id='cell_0_0_0')
    assert 'occupied_by' not in plain.to_dict()         # the other runs' files: unchanged
    plain.occupied_by = ['red_object']
    d = plain.to_dict()
    assert d['occupied_by'] == ['red_object']
    assert BoxelData.from_dict(d).occupied_by == ['red_object']
    occ = _box(BoxelType.OCCUPIED, (0, 0, 0), (1, 1, 1), id='cell_0_0_1',
               occupied_by=['red_object'])
    back = BoxelData.from_dict(occ.to_dict())
    assert back.boxel_type == BoxelType.OCCUPIED and back.occupied_by == ['red_object']


# ---------------------------------------------------------------------------
# The arm's domain file.
# ---------------------------------------------------------------------------
LIVE = look_domain.read(look_domain.LIVE_FILE)
LOOK_TEXT = look_domain.generate(LIVE, 'boxel')
CELLS_TEXT = look_domain.generate(LIVE, 'boxel', False, True)


def _action(text, name):
    start = text.index(f'(:action {name}\n')
    end = text.find('(:action ', start + 1)
    return text[start:end if end > 0 else len(text)]


def test_the_cells_file_is_up_to_date_and_the_other_files_are_not_touched():
    assert look_domain.read(look_domain.CELLS_FILE) == CELLS_TEXT
    assert look_domain.read(look_domain.GENERATED_FILE) == LOOK_TEXT
    assert look_domain.CELLS_FILE not in look_domain.GENERATED_FILES.values()
    assert look_domain.CELLS_FILE != look_domain.PICKBLOCK_FILE
    assert look_domain.domain_file('boxel', True, False, True) == look_domain.CELLS_FILE
    assert look_domain.domain_file('boxel', True) == look_domain.GENERATED_FILE
    assert look_domain.domain_file('boxel', True, False, False) == look_domain.GENERATED_FILE


def test_cells_needs_the_boxel_look_without_pick_blockers():
    for look in ('off', 'centred'):
        with pytest.raises(ValueError):
            look_domain.domain_file(look, True, False, True)
        with pytest.raises(ValueError):
            look_domain.generate(LIVE, 'centred', False, True)
    with pytest.raises(ValueError):
        look_domain.domain_file('boxel', True, True, True)
    with pytest.raises(ValueError):
        look_domain.generate(LIVE, 'boxel', True, True)


def _code(text):
    """The text without its comments."""
    return '\n'.join(line.split(';', 1)[0].rstrip() for line in text.splitlines())


def _effect(text, name):
    """The action's effect without its comments, cut out by its parentheses."""
    code = _code(_action(text, name))
    i = code.index('(', code.index(':effect'))
    depth = 0
    for j in range(i, len(code)):
        depth += (code[j] == '(') - (code[j] == ')')
        if depth == 0:
            return ' '.join(code[i:j + 1].split())
    raise AssertionError(f'{name}: the effect is not closed')


def test_the_delta_is_the_listed_replacements_and_nothing_else():
    assert len(cells_domain.EDITS) == 7
    body = LOOK_TEXT
    for old, new in cells_domain.EDITS:
        assert body.count(old) == 1
        body = body.replace(old, new)
    assert CELLS_TEXT.startswith(cells_domain.HEADER)
    assert body == look_domain.HEADER + CELLS_TEXT[len(cells_domain.HEADER):]
    code = _code(CELLS_TEXT)
    assert code.count('(') == code.count(')')
    # look is the boxel look's; the other actions carry the delta.
    assert _action(CELLS_TEXT, 'look') == _action(LOOK_TEXT, 'look')
    for name in ('move', 'pick', 'place', 'place_hiding', 'stack'):
        assert _action(CELLS_TEXT, name) != _action(LOOK_TEXT, name)
    # No action got an effect over cells: the cells a block stands over follow
    # its one obj_at_boxel fact (cell_taken), which the live effects move.
    for name in ('move', 'place', 'place_hiding', 'stack', 'look'):
        assert _effect(CELLS_TEXT, name) == _effect(LOOK_TEXT, name), name
        assert _effect(CELLS_TEXT, name).startswith('(and ')
    assert 'forall' not in ''.join(new for _old, new in cells_domain.EDITS)


def test_pick_takes_the_block_from_its_one_cell_and_from_the_place_a_pose_look_named():
    live, mine = _effect(LOOK_TEXT, 'pick'), _effect(CELLS_TEXT, 'pick')
    assert '(not (obj_at_boxel ?o ?b))' in live and '(not (obj_at_boxel ?o ?o))' not in live
    # The one delete more: a pose look's effect is (obj_at_boxel ?o ?o), which
    # is the block's own place in every other run and a second fact here.
    assert mine == live.replace('(not (obj_at_boxel ?o ?b))',
                                '(not (obj_at_boxel ?o ?b)) (not (obj_at_boxel ?o ?o))')
    assert '(obj_at_boxel ?o ?h)' in _effect(CELLS_TEXT, 'look')


@pytest.mark.parametrize('name', ['place', 'place_hiding'])
def test_a_place_asks_that_no_block_stands_over_a_cell_under_the_block(name):
    live, mine = _code(_action(LOOK_TEXT, name)), _code(_action(CELLS_TEXT, name))
    assert '(not (place_blocked ?o ?b))' in mine and 'place_blocked' not in live
    # Nothing of the live action is taken away (the anchor is a free cell of
    # the table layer that fits, as before), and that one line is all it gets.
    extra = [line for line in mine.splitlines() if line not in live.splitlines()]
    assert [line.strip() for line in extra] == ['(not (place_blocked ?o ?b))']
    for line in live.splitlines():
        assert line in mine.splitlines(), line


def test_the_two_derived_predicates_say_when_a_place_is_blocked():
    code = ' '.join(_code(CELLS_TEXT).split())
    assert ('(:derived (cell_taken ?c) (exists (?x ?b) (and (obj_at_boxel ?x ?b) '
            '(place_covers ?x ?b ?c))))') in code
    assert ('(:derived (place_blocked ?o ?b) (exists (?c) (and (place_covers ?o ?b ?c) '
            '(cell_taken ?c))))') in code
    assert 'cell_taken' not in LOOK_TEXT and 'place_covers' not in LOOK_TEXT
    declared = set(look_domain.declared_predicates(CELLS_TEXT))
    assert {'place_covers', 'cell_taken', 'place_blocked'} <= declared
    assert declared - {'place_covers', 'cell_taken', 'place_blocked'} \
        == set(look_domain.declared_predicates(LOOK_TEXT))


def test_a_stack_onto_a_block_can_be_reached_but_not_onto_itself():
    # move no longer asks (Boxel ?b): the configuration of a stack is for the
    # block under it, and a block is no place in this run.
    move_live, move = _code(_action(LOOK_TEXT, 'move')), _code(_action(CELLS_TEXT, 'move'))
    assert '(Boxel ?b)' in move_live and '(Boxel ?b)' not in move
    assert '(config_for_boxel ?q2 ?b)' in move
    stack = _code(_action(CELLS_TEXT, 'stack'))
    assert '(obj_at_boxel ?o ?o)' in stack           # still the live effect (cells_domain.py)
    # Not onto itself: the live action allows it (there it puts the block back
    # at its own place); here it would take the block off every cell.
    assert '(not (= ?o ?on_obj))' in stack
    assert '(not (= ?o ?on_obj))' not in _action(LOOK_TEXT, 'stack')


def test_a_changed_shared_line_stops_the_generation():
    with pytest.raises(ValueError):
        cells_domain.apply(LOOK_TEXT.replace(cells_domain.PLACE_PRE_OLD, ''), '')
    with pytest.raises(ValueError):
        cells_domain.apply(LOOK_TEXT + cells_domain.PLACE_PRE_OLD, '')
    assert os.path.basename(cells_domain.GENERATED_FILE) == 'domain_pddlstream_look_cells.pddl'


# ---------------------------------------------------------------------------
# Hani 10 Dec 2026: the cell size as a parameter (--grid-cell-cm); a block
# covers several cells.
# ---------------------------------------------------------------------------
BLOCK = (0.065, 0.065, 0.12)


def _fine(side=0.05):
    ug.configure('cells')
    grid = ug.UniformGridGenerator(TABLE_Z, cell_size=side, table_x_range=(-0.1, 0.70),
                                   table_y_range=(-0.40, 0.40))
    return SimpleNamespace(use_uniform_grid=True, uniform_grid_generator=grid,
                           points_of=_box_points, objects={})


def _fine_registry(env):
    """5 cm cells.  A block of 6.5 x 6.5 x 12 cm centred on cell (4, 8): it
    meets cells (3..5, 7..9, 0..2).  Its shadow, behind it in x, makes cells
    (5..7, 7..9, 0..1) unknown."""
    block = _box(BoxelType.OBJECT, (0.0925, -0.0075, TABLE_Z), (0.1575, 0.0575, TABLE_Z + 0.12),
                 id='red_object', object_name='red_object')
    shadow = _box(BoxelType.SHADOW, (0.1575, -0.0075, TABLE_Z), (0.30, 0.0575, TABLE_Z + 0.10),
                  id='shadow_of_red_object', created_by_boxel_id='red_object',
                  created_by_object='red_object')
    reg = BoxelRegistry()
    for b in ug.to_unknown_cells(env, [block, shadow]):
        reg.add_boxel(b)
    _refree(env, reg)
    return reg


def test_the_cell_size_is_a_parameter_in_cm():
    assert ug.CELL_M is None                              # the default: the automatic size
    ug.configure_cell(5)
    assert ug.CELL_M == pytest.approx(0.05)
    ug.configure_cell('2')
    assert ug.CELL_M == pytest.approx(0.02)
    ug.configure_cell(None)
    assert ug.CELL_M is None
    ug.configure_cell(80)                                # the size series' largest cell
    assert ug.CELL_M == pytest.approx(0.80)
    ug.configure_cell(None)
    for bad in (0, -3, 81):
        with pytest.raises(ValueError):
            ug.configure_cell(bad)


@pytest.mark.parametrize('side, shape', [(0.02, (40, 40, 25)), (0.05, (16, 16, 10)),
                                         (0.08, (10, 10, 7)), (0.11, (8, 8, 5))])    # rounded up (Hani 13 Dec)
def test_the_lattice_at_the_sizes_of_the_sweep(side, shape):
    grid = _fine(side).uniform_grid_generator
    assert grid._shape == shape and grid.n_cells() == int(np.prod(shape))


@pytest.mark.parametrize('side, n_known, pairs', [(0.02, 6, 2_000_000), (0.05, 40, 2_000_000),
                                                  (0.11, 40, 100), (SIDE, 40, 100)])
def test_the_free_cells_are_those_of_one_cell_and_one_obstacle_at_a_time(side, n_known, pairs,
                                                                          monkeypatch):
    """generate() tests a block of cells against every obstacle at once.  The
    cells it gives, and their order, are those of the loop it replaced, which
    is written out here; with 100 pairs a block, the lattice goes through in
    many blocks."""
    monkeypatch.setattr(ug, 'GENERATE_PAIRS', pairs)
    grid = _fine(side).uniform_grid_generator
    rng = np.random.default_rng(7)
    known = []
    for _ in range(n_known):
        lo = rng.uniform((-0.15, -0.45, TABLE_Z - 0.02), (0.65, 0.35, TABLE_Z + 0.30))
        known.append(_box(BoxelType.SHADOW, lo, lo + rng.uniform(0.01, 0.20, 3)))
    lo, hi = grid.cell_box((2, 3, 0))                    # exactly one cell: its neighbours touch it
    known.append(_box(BoxelType.OBJECT, lo, hi))
    want = []
    for centre, half in zip(grid._cell_centres, grid._cell_half):     # a cut cell's own size (Hani 13 Dec)
        c_lo, c_hi = centre - half, centre + half
        if not any(np.all(c_hi >= b.min_corner) and np.all(c_lo <= b.max_corner) for b in known):
            want.append(centre)
    got = grid.generate(known)
    assert 0 < len(got) < grid.n_cells() and len(got) == len(want)
    assert all(np.allclose(g.center, w, atol=1e-12) for g, w in zip(got, want))
    assert len(grid.generate([])) == grid.n_cells()


@pytest.mark.parametrize('side', [0.02, 0.05, 0.08, 0.11, SIDE])
def test_meets_is_the_test_the_labels_use(side):
    grid = _fine(side).uniform_grid_generator
    lo = np.array([0.0925, -0.0075, TABLE_Z])
    for hi in (lo + np.array(BLOCK), lo + np.array([0.03, 0.03, 0.03])):
        cells, inside = grid.meets(lo, hi)
        want = [idx for idx in grid.indices()
                if np.all(grid.cell_box(idx)[1] >= lo) and np.all(grid.cell_box(idx)[0] <= hi)]
        assert inside and cells == want and cells


def test_meets_counts_a_shared_face_and_knows_the_lattices_edge():
    grid = _fine(0.05).uniform_grid_generator
    lo, hi = grid.cell_box((4, 8, 1))                    # a box that is exactly one cell
    cells, inside = grid.meets(lo, hi)
    assert inside and len(cells) == 27                   # the cell and every cell that touches it
    cells, inside = grid.meets((0.68, 0.0, TABLE_Z), (0.72, 0.03, TABLE_Z + 0.05))
    assert not inside and cells and all(c[0] == 15 for c in cells)
    cells, inside = grid.meets((-0.12, 0.0, TABLE_Z), (-0.08, 0.03, TABLE_Z + 0.05))
    assert not inside


def test_a_block_bigger_than_a_cell_is_in_every_cell_it_meets():
    env = _fine(0.05)
    reg = _fine_registry(env)
    grid = env.uniform_grid_generator
    assert reg.cell_grid is grid                          # label_cells hands the lattice on
    labels = _labels(env, reg)
    assert set(labels) == set(grid.indices())             # still one record per cell
    mine = {grid.index_of_name(c.id) for c in ug.cells_with(reg, 'red_object')}
    assert mine == {(x, y, z) for x in (3, 4, 5) for y in (7, 8, 9) for z in (0, 1, 2)}
    assert {c for c in mine if labels[c] == 'unknown'} == {(5, y, z) for y in (7, 8, 9)
                                                           for z in (0, 1)}
    assert all(labels[c] == 'occupied' for c in mine if c[0] < 5 or c[2] == 2)
    # The plan picks it from one cell, the one under its centre.
    assert ug.handle_cell(reg, 'red_object').id == grid.cell_name((4, 8, 1))
    assert ug.handle_cell(reg, 'blue_object') is None
    # It stands over nine table cells, seen or not.
    assert set(ug.covered_table_cells(reg, 'red_object')) == {
        grid.cell_name((x, y, 0)) for x in (3, 4, 5) for y in (7, 8, 9)}
    assert ug.covered_table_cells(reg, 'blue_object') == []


def test_where_a_block_bigger_than_a_cell_may_be_put_down():
    env = _fine(0.05)
    reg = _fine_registry(env)
    grid = env.uniform_grid_generator
    records = ug.cell_records(reg, grid)
    assert set(records) == set(grid.indices())

    def at(ix, iy):
        anchor = records[(ix, iy, 0)]
        assert anchor.boxel_type == BoxelType.FREE_SPACE
        cells, ok = ug.place_cells(grid, records, anchor, BLOCK)
        return {c for c in ug.table_cells(cells)}, ok

    # In open, seen space: nine table cells under it, three layers high.
    under, ok = at(10, 3)
    assert ok and under == {(x, y, 0) for x in (9, 10, 11) for y in (2, 3, 4)}
    anchor = records[(10, 3, 0)]
    lo, hi = ug.place_box(anchor, BLOCK)
    assert np.allclose((lo + hi)[:2] / 2.0, anchor.center[:2]) and lo[2] == pytest.approx(TABLE_Z)
    assert len(ug.place_cells(grid, records, anchor, BLOCK)[0]) == 27
    # Next to unknown cells: refused, the block would stand in unseen space.
    assert at(6, 6) == ({(x, y, 0) for x in (5, 6, 7) for y in (5, 6, 7)}, False)
    # Next to the standing block: the cells are seen, so the labels allow it;
    # the plan keeps it off while red stands over cell (3, 8) (cells_domain.py).
    under, ok = at(2, 8)
    assert ok and grid.cell_name((3, 8, 0)) in ug.covered_table_cells(reg, 'red_object')
    assert (3, 8, 0) in under
    # At the lattice's edge the block would leave the lattice: refused.
    assert at(0, 3)[1] is False and at(15, 3)[1] is False
    # A block that fits one cell stands over that cell alone (the automatic size).
    small = (0.03, 0.03, 0.03)
    cells, ok = ug.place_cells(grid, records, anchor, small)
    assert ok and cells == [(10, 3, 0)]


# ----- the plans the cells domain gives (FastDownward through pddlstream) -----
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PDDLSTREAM = os.environ.get('PDDLSTREAM_PATH', os.path.join(os.path.dirname(ROOT), 'pddlstream_lib'))
needs_solver = pytest.mark.skipif(
    os.name == 'nt' or not os.path.isdir(os.path.join(PDDLSTREAM, 'downward', 'builds')),
    reason="FastDownward is not built (its build is a Linux binary)")


def _solve(init, goal, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)                    # pddlstream writes ./temp
    monkeypatch.syspath_prepend(PDDLSTREAM)
    from pddlstream.algorithms.meta import solve
    from pddlstream.language.constants import PDDLProblem
    from pddlstream.language.generator import from_gen_fn
    stream_map = {
        'sample-grasp': from_gen_fn(lambda o: iter([('g_' + o,)])),
        'plan-motion': from_gen_fn(lambda q1, q2: iter([(f't_{q1}_{q2}',)])),
        'compute-kin': from_gen_fn(lambda o, b, g: iter([(f'q_{o}_{b}',)])),
        'compute-stack-kin': from_gen_fn(lambda o, on, g: iter([(f'qs_{o}_{on}',)])),
    }
    stream_text = look_domain.read(os.path.join(ROOT, 'pddl', 'stream.pddl'))
    problem = PDDLProblem(CELLS_TEXT, {}, stream_text, stream_map, init, goal)
    plan, _cost, _cert = solve(problem, algorithm='adaptive', max_time=60, verbose=False)
    return None if plan is None else [(a.name, tuple(a.args)) for a in plan]


def _steps(plan):
    """The plan without its moves: (action, object, place)."""
    return [(name, args[0], args[1]) for name, args in plan if name != 'move']


def _toy(extra=()):
    """The arm at q0 over home.  Blocks a and b stand on the cells ha and hb
    (posed, clear, on the table) and are no places themselves.  Three free
    cells c1, c2, c3 on the table."""
    init = [('Boxel', 'home'), ('Config', 'q0'), ('at_config', 'q0'), ('handempty',),
            ('config_for_boxel', 'q0', 'home')]
    for c in ('ha', 'hb', 'c1', 'c2', 'c3'):
        init.append(('Boxel', c))
    for c in ('c1', 'c2', 'c3'):
        init += [('is_free_space', c), ('on_surface', c)]
    for o, h in (('a', 'ha'), ('b', 'hb')):
        init += [('Obj', o), ('obj_at_boxel', o, h), ('obj_at_boxel_KIF', o, h),
                 ('obj_pose_known', o), ('clear', o), ('on_table', o), ('place_covers', o, h, h)]
    return init + list(extra)


def _fits(o, anchor, *under):
    return [('boxel_fits', o, anchor)] + [('place_covers', o, anchor, c) for c in under]


@needs_solver
def test_one_plan_does_not_put_two_blocks_on_cells_that_overlap(tmp_path, monkeypatch):
    # a on c1 stands over c1 and c2; b on c2 stands over c2 and c3.
    init = _toy(_fits('a', 'c1', 'c1', 'c2') + _fits('b', 'c2', 'c2', 'c3'))
    goal = ('and', ('obj_at_boxel', 'a', 'c1'), ('obj_at_boxel', 'b', 'c2'))
    assert _solve(init, goal, tmp_path, monkeypatch) is None
    # b on c3 stands over c3 alone: both fit.
    init = _toy(_fits('a', 'c1', 'c1', 'c2') + _fits('b', 'c3', 'c3'))
    goal = ('and', ('obj_at_boxel', 'a', 'c1'), ('obj_at_boxel', 'b', 'c3'))
    plan = _solve(init, goal, tmp_path, monkeypatch)
    assert plan is not None
    assert sorted(_steps(plan)) == [('pick', 'a', 'ha'), ('pick', 'b', 'hb'),
                                    ('place', 'a', 'c1'), ('place', 'b', 'c3')]


@needs_solver
def test_a_cell_is_taken_while_a_block_stands_over_it_and_free_once_it_is_picked(tmp_path, monkeypatch):
    # b on c1 would stand over ha, where a stands: a has to go first.
    init = _toy(_fits('b', 'c1', 'c1', 'ha') + _fits('a', 'c3', 'c3'))
    plan = _solve(init, ('obj_at_boxel', 'b', 'c1'), tmp_path, monkeypatch)
    assert plan is not None
    assert _steps(plan) == [('pick', 'a', 'ha'), ('place', 'a', 'c3'),
                            ('pick', 'b', 'hb'), ('place', 'b', 'c1')]
    # With nowhere to put a, there is no plan: a cannot be stacked onto itself
    # (the step that took it off its cells before the stack asked ?o != ?on_obj),
    # and under b it would keep b from being picked.
    init = _toy(_fits('b', 'c1', 'c1', 'ha'))
    assert _solve(init, ('obj_at_boxel', 'b', 'c1'), tmp_path, monkeypatch) is None
    # A block put down in the plan is picked again from its anchor.
    init = _toy(_fits('a', 'c1', 'c1', 'c2') + _fits('b', 'c2', 'c2'))
    goal = ('and', ('obj_at_boxel', 'b', 'c2'), ('holding', 'a'))
    plan = _solve(init, goal, tmp_path, monkeypatch)
    assert plan is not None and ('place', 'a', 'c1') not in _steps(plan)


@needs_solver
def test_a_stack_onto_a_block_is_planned_and_takes_the_cells_of_its_support(tmp_path, monkeypatch):
    plan = _solve(_toy(), ('on', 'a', 'b'), tmp_path, monkeypatch)
    assert plan is not None and _steps(plan) == [('pick', 'a', 'ha'), ('stack', 'a', 'b')]
    moves = [args for name, args in plan if name == 'move']
    assert moves[-1][2] == 'b'                      # the move's place is the block under the stack
    # The cell a left is free once it is stacked: d on c2 would stand over ha,
    # so d is put down there after the stack, not before.
    block_d = [('Boxel', 'hd'), ('Obj', 'd'), ('obj_at_boxel', 'd', 'hd'), ('obj_at_boxel_KIF', 'd', 'hd'),
               ('obj_pose_known', 'd'), ('clear', 'd'), ('on_table', 'd'), ('place_covers', 'd', 'hd', 'hd')]
    init = _toy(block_d + _fits('d', 'c2', 'c2', 'ha'))
    plan = _solve(init, ('and', ('on', 'a', 'b'), ('obj_at_boxel', 'd', 'c2')), tmp_path, monkeypatch)
    assert plan is not None
    assert _steps(plan) == [('pick', 'a', 'ha'), ('stack', 'a', 'b'), ('pick', 'd', 'hd'), ('place', 'd', 'c2')]
    # c on c1 would stand over hb: refused while the stack stands there.
    init = _toy([('Obj', 'c'), ('holding', 'c')] + _fits('c', 'c1', 'c1', 'hb'))
    init.remove(('handempty',))
    assert _solve(init, ('obj_at_boxel', 'c', 'c1'), tmp_path, monkeypatch) is None


def test_the_grid_window_is_cut_at_the_arms_flat_reach():
    """Hani 13 Dec 2026: the working space "seems to be extend too far back",
    "reduce it bya resonable amount".  The window is cut where the planner's
    flat reach ends (0.80 m from the robot base); the edge cut then fills it."""
    # Our table, base at (-0.4, 0): the far edge moves from 0.70 to 0.40; y stays.
    x, y = ug.flat_reach_ranges((-0.10, 0.70), (-0.40, 0.40), (-0.4, 0.0), 0.80)
    assert x == pytest.approx((-0.10, 0.40)) and y == pytest.approx((-0.40, 0.40))
    # A window within reach is unchanged.
    x, y = ug.flat_reach_ranges((0.35, 0.74), (-0.28, 0.34), (0.0, 0.0), 0.80)
    assert x == pytest.approx((0.35, 0.74)) and y == pytest.approx((-0.28, 0.34))
    # A base off to the side cuts y too: the box around the window's part in reach.
    x, y = ug.flat_reach_ranges((-0.10, 0.70), (-0.40, 0.40), (0.3, -1.0), 0.80)
    assert y == pytest.approx((-0.40, -0.20)) and x == pytest.approx((-0.10, 0.70))
    # No part of the window within reach: the window as it is.
    assert ug.flat_reach_ranges((2.0, 3.0), (-0.4, 0.4), (0.0, 0.0), 0.80) == ((2.0, 3.0), (-0.4, 0.4))
    # The grid on our cut window at 10 cm: 5 x 8 x 5 whole cells.
    g = ug.UniformGridGenerator(0.325, cell_size=0.10, table_x_range=(-0.10, 0.40),
                                table_y_range=(-0.40, 0.40))
    assert tuple(int(n) for n in g._shape) == (5, 8, 5)

def test_a_hollow_bodys_cavity_is_unknown_and_its_cells_never_name_it():
    """Hani 13 Dec 2026, the TAMPURA env: a cup's cavity skips the ray test (its
    cells are unknown, the cup their occluder), and a hidden cell does not name a
    hollow body, so the cup is picked from an occupied cell only.  A solid block
    (our own table) changes nothing."""
    env = _env('cells')
    g = env.uniform_grid_generator
    env.objects = {'cup': SimpleNamespace(cavity=(0.05, 0.048, 0.059)),
                   'blk': SimpleNamespace(cavity=None)}
    c0 = np.array([0.30, 0.0, TABLE_Z])
    cup = BoxelData(id='cup', boxel_type=BoxelType.OBJECT,
                    min_corner=c0 + [-0.033, -0.033, 0.0], max_corner=c0 + [0.033, 0.033, 0.068])
    blk = BoxelData(id='blk', boxel_type=BoxelType.OBJECT,
                    min_corner=c0 + [0.15, 0.0, 0.0], max_corner=c0 + [0.19, 0.04, 0.04])
    cells = ug.with_cavity_cells(env, [], [cup, blk])
    assert cells and all(c.boxel_type == BoxelType.SHADOW and c.created_by_object == 'cup'
                         for c in cells)
    lo, hi = c0 + [-0.025, -0.024, 0.0], c0 + [0.025, 0.024, 0.059]
    want = {g.cell_name(i) for i in g.cells_of(lo, hi)
            if np.all(np.minimum(hi, g.cell_box(i)[1]) - np.maximum(lo, g.cell_box(i)[0]) > 0)}
    assert {c.id for c in cells} == want
    assert ug.with_cavity_cells(env, [], [blk]) == []
    assert ug._hollow(env, 'cup') and not ug._hollow(env, 'blk')
