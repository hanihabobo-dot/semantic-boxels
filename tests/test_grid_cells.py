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
SHAPE = (6, 6, 3)          # 0.80 / 0.13, 0.80 / 0.13, 0.50 / 0.13, floored


def _grid():
    return ug.UniformGridGenerator(TABLE_Z, cell_size=SIDE,
                                   table_x_range=(-0.1, 0.70),
                                   table_y_range=(-0.40, 0.40))


def _env(scope='cells'):
    ug.configure(scope)
    return SimpleNamespace(use_uniform_grid=True, uniform_grid_generator=_grid())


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
    assert g.indices() == [(x, y, z) for x in range(6) for y in range(6) for z in range(3)]
    assert len(g.indices()) == g.n_cells() == int(np.prod(SHAPE))
    reg = _registry(env)
    labels = _labels(env, reg)
    assert set(labels) == set(g.indices())             # every cell once, no other cell
    for b in reg.boxels.values():
        if b.boxel_type == BoxelType.OBJECT:
            continue
        inset = ug.CELL_INSET if b.boxel_type == BoxelType.SHADOW else 0.0
        assert np.allclose(b.max_corner - b.min_corner, SIDE - 2 * inset)
        assert np.all(b.min_corner >= g.ws_min - 1e-9)
        assert np.all(b.max_corner <= g.ws_max + 1e-9)
    # The leftover past the last whole cell (2 cm in x and y here) is in no cell.
    assert g.cells_of((0.69, 0.39, TABLE_Z), (0.70, 0.40, TABLE_Z + 0.05)) == []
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


def test_the_delta_is_one_replacement_and_nothing_else():
    assert len(cells_domain.EDITS) == 1
    body = LOOK_TEXT
    for old, new in cells_domain.EDITS:
        assert body.count(old) == 1
        body = body.replace(old, new)
    assert CELLS_TEXT.startswith(cells_domain.HEADER)
    assert body == look_domain.HEADER + CELLS_TEXT[len(cells_domain.HEADER):]
    assert _action(CELLS_TEXT, 'pick') != _action(LOOK_TEXT, 'pick')
    pick = _action(CELLS_TEXT, 'pick')
    assert '(not (obj_at_boxel ?o ?b))' not in pick
    assert '(when (obj_at_boxel ?o ?c)' in pick and '(not (obj_at_boxel ?o ?c))' in pick
    code = '\n'.join(line.split(';', 1)[0] for line in CELLS_TEXT.splitlines())
    assert code.count('(') == code.count(')')
    # Every other action is the boxel look's.  A stack onto a block is not
    # built for this run (cells_domain.py): move still asks (Boxel ?b), and
    # stack still names the object's own place.
    for name in ('look', 'move', 'place', 'place_hiding', 'stack'):
        assert _action(CELLS_TEXT, name) == _action(LOOK_TEXT, name)
    assert '(Boxel ?b)' in _action(CELLS_TEXT, 'move')
    assert '(obj_at_boxel ?o ?o)' in _action(CELLS_TEXT, 'stack')


def test_a_changed_shared_line_stops_the_generation():
    with pytest.raises(ValueError):
        cells_domain.apply(LOOK_TEXT.replace(cells_domain.PICK_OLD, ''), '')
    with pytest.raises(ValueError):
        cells_domain.apply(LOOK_TEXT + cells_domain.PICK_OLD, '')
    assert os.path.basename(cells_domain.GENERATED_FILE) == 'domain_pddlstream_look_cells.pddl'
