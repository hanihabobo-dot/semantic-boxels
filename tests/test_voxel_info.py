"""
Stage 2 of the voxbox rebuild (Hani 12-13 Dec 2026, --grid-scope cells, both
the full grid and voxbox): labels from voxel information only, without a
simulator.

  * uniform_grid.point_cells / point_cell_boxes: occupied means a cell holds
    some of a block's depth points ("the voxels that hold the block's depth
    points"; a box around them "shouldnt even exist");
  * uniform_grid.ray_unknown_cells: a cell is unknown when a point of it is
    outside the image or a surface of the depth image stands before it ("if
    the voxel is partial hidden, i.e. some ray got blocked before it reached
    it that that boxel is hidden"), any point by default, more than 5 % of a
    slice with --grid-hidden-rule 5pct; its occluder is the named object that
    stopped most of its rays, none when no named object stopped one.  No ray
    is traced in the simulated scene (Daniel's mail; Hani: "he is correct");
  * look_action._hidden / look_views: the look judges with the same rule, and
    no body is a region's content.
"""

from types import SimpleNamespace

import numpy as np

from sensing import look_action, look_views
from world import uniform_grid
from world.boxel_data import BoxelType


class _Grid:
    """The lattice API ray_unknown_cells and point_cells use, borrowed from
    UniformGridGenerator."""
    cell_box = uniform_grid.UniformGridGenerator.cell_box
    cell_name = staticmethod(uniform_grid.UniformGridGenerator.cell_name)
    indices = uniform_grid.UniformGridGenerator.indices

    def __init__(self, shape, cell=0.1, ws_min=(0.0, 0.0, 0.0)):
        self._shape = tuple(shape)
        self.cell_size = float(cell)
        self.ws_min = np.asarray(ws_min, dtype=float)
        self._cut = (None, None, None)          # whole cells only (the edge cut, Hani 13 Dec, cuts none here)


def _env(grid, points=None):
    objects = {'table': SimpleNamespace(object_id=1),
               'red_object': SimpleNamespace(object_id=7),
               'blue_object': SimpleNamespace(object_id=8)}
    return SimpleNamespace(uniform_grid_generator=grid, objects=objects,
                           points_of=lambda bd: (points or {}).get(bd.id))


# ----- occupied: the cells that hold depth points ---------------------------------

def test_point_cells_are_the_cells_with_depth_points():
    pts = np.array([[0.05, 0.05, 0.01], [0.06, 0.04, 0.02],     # cell (0, 0, 0)
                    [0.15, 0.05, 0.01],                          # cell (1, 0, 0)
                    [0.31, 0.05, 0.01], [-0.01, 0.05, 0.01]])    # outside the lattice
    env = _env(_Grid((3, 3, 2)), {'b': pts})
    assert uniform_grid.point_cells(env, SimpleNamespace(id='b')) == [(0, 0, 0), (1, 0, 0)]


def test_a_block_without_points_holds_no_cell():
    env = _env(_Grid((3, 3, 2)), {})
    assert uniform_grid.point_cells(env, SimpleNamespace(id='b')) == []


def test_point_cell_boxes_are_whole_cells_a_hair_smaller():
    pts = np.array([[0.05, 0.05, 0.01], [0.15, 0.05, 0.01]])
    env = _env(_Grid((3, 3, 2)), {'b': pts})
    boxes = uniform_grid.point_cell_boxes(env, [SimpleNamespace(id='b')])
    assert len(boxes) == 2
    assert all(b.boxel_type == BoxelType.OCCUPIED for b in boxes)
    assert np.allclose(boxes[1].min_corner, [0.1 + uniform_grid.CELL_INSET,
                                             uniform_grid.CELL_INSET, uniform_grid.CELL_INSET])
    assert np.allclose(boxes[1].max_corner, [0.2, 0.1, 0.1], atol=1e-5)


def test_every_detection_keeps_the_points_it_saw(monkeypatch):
    from sensing import perception
    from world.boxel_env import BoxelTestEnv
    me = SimpleNamespace(depth_points={})
    det = SimpleNamespace(points=np.ones((3, 3)), est_center=np.zeros(3))
    monkeypatch.setattr(perception, 'VOXEL_INFO', False)
    BoxelTestEnv.keep_points(me, {'b': det})
    assert me.depth_points == {}
    monkeypatch.setattr(perception, 'VOXEL_INFO', True)
    BoxelTestEnv.keep_points(me, {'b': det, 'c': SimpleNamespace(points=None, est_center=None)})
    assert set(me.depth_points) == {'b'}
    # where the belief has the block now: moved as far as its box moved
    box = SimpleNamespace(object_name='b', id='b', center=np.array([0.1, 0.0, 0.0]))
    assert np.allclose(BoxelTestEnv.points_of(me, box), np.ones((3, 3)) + [0.1, 0.0, 0.0])


# ----- unknown: the first image's rays ----------------------------------------------

N_PTS = 40


def _stub_rays(monkeypatch):
    """One slice of 40 points along x in each 10 cm cell.  A point with
    0.1975 <= x < 0.3 has a surface in front of it (blue below x = 0.215, red
    above); a point with x >= 0.3 lies outside the image."""
    off = np.zeros((N_PTS, 3))
    off[:, 0] = (np.arange(N_PTS) + 0.5) / N_PTS * 0.1
    off[:, 1] = off[:, 2] = 0.05
    monkeypatch.setattr(uniform_grid, 'sense_ray_slices',
                        lambda lo, hi: ([SimpleNamespace(points=off)], False))

    def interceptors(points, depth_m, seg, view, proj):
        x = np.asarray(points, dtype=float).reshape(-1, 3)[:, 0]
        icp = (x >= 0.1975) & (x < 0.3)
        hids = np.where(icp, np.where(x < 0.215, 8, 7), -1)
        return icp, hids, x < 0.3
    monkeypatch.setattr(uniform_grid, 'first_surface_interceptors', interceptors)
    # The surfaces stand before the cells, never in a point's own cell (own_surface;
    # tests/test_hidden_rule.py renders that case).
    monkeypatch.setattr(uniform_grid, 'own_surface',
                        lambda env, pts, *a: np.zeros(len(pts), dtype=bool))


def test_any_hidden_point_makes_a_cell_unknown(monkeypatch):
    _stub_rays(monkeypatch)
    monkeypatch.setattr(uniform_grid, 'HIDDEN_SHARE', None)
    env = _env(_Grid((4, 1, 1)))
    cells = uniform_grid.ray_unknown_cells(env, None, None, None, None)
    by_id = {c.id: c for c in cells}
    names = [_Grid.cell_name(i) for i in [(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)]]
    assert names[0] not in by_id                      # every point seen
    assert set(by_id) == set(names[1:])               # 1 of 40, all, out of the image
    assert by_id[names[1]].created_by_object == 'blue_object'   # its one hidden point
    # most of cell 2's rays stop at red, 6 of 40 at blue
    assert by_id[names[2]].created_by_object == 'red_object'
    assert by_id[names[2]].created_by_boxel_id == 'red_object'
    # outside the image: unknown, and no object stopped a ray
    assert by_id[names[3]].created_by_object is None
    for c in cells:
        assert c.boxel_type == BoxelType.SHADOW
        assert c.on_surface == 'table'


def test_the_5pct_arm_lets_a_cell_with_one_hidden_point_be_seen(monkeypatch):
    _stub_rays(monkeypatch)
    monkeypatch.setattr(uniform_grid, 'HIDDEN_SHARE', uniform_grid.SENSE_MARGINAL_BLOCKED_FRACTION)
    env = _env(_Grid((4, 1, 1)))
    ids = {c.id for c in uniform_grid.ray_unknown_cells(env, None, None, None, None)}
    assert _Grid.cell_name((1, 0, 0)) not in ids      # 1 of 40 = 2.5 %
    assert {_Grid.cell_name((2, 0, 0)), _Grid.cell_name((3, 0, 0))} <= ids


def test_the_table_and_the_robot_are_never_occluders(monkeypatch):
    _stub_rays(monkeypatch)
    monkeypatch.setattr(uniform_grid, 'HIDDEN_SHARE', None)

    def by_table(points, depth_m, seg, view, proj):
        n = len(np.asarray(points).reshape(-1, 3))
        return np.ones(n, dtype=bool), np.full(n, 1), np.ones(n, dtype=bool)
    monkeypatch.setattr(uniform_grid, 'first_surface_interceptors', by_table)
    cells = uniform_grid.ray_unknown_cells(_env(_Grid((2, 1, 1))), None, None, None, None)
    assert len(cells) == 2 and all(c.created_by_object is None for c in cells)


def test_upper_layers_are_not_on_the_table(monkeypatch):
    _stub_rays(monkeypatch)
    monkeypatch.setattr(uniform_grid, 'HIDDEN_SHARE', None)
    cells = uniform_grid.ray_unknown_cells(_env(_Grid((4, 1, 2))), None, None, None, None)
    upper = [c for c in cells if c.id.endswith('_1')]
    assert upper and all(c.on_surface is None for c in upper)


# ----- the look: the same rule ------------------------------------------------------

REGION = SimpleNamespace(id='cell', min_corner=np.array([0.0, 0.0, 0.325]),
                         max_corner=np.array([0.10, 0.10, 0.40]))
BODY = 7


def _stub_look(monkeypatch, hidden_from_x):
    def interceptors(points, depth_m, seg, view, proj):
        pts = np.asarray(points, dtype=float).reshape(-1, 3)
        icp = pts[:, 0] >= hidden_from_x
        return icp, np.where(icp, BODY, -1), np.ones(len(pts), dtype=bool)
    monkeypatch.setattr(look_action, 'first_surface_interceptors', interceptors)
    return (None, None, None, None)


def test_a_body_in_the_cell_hides_the_points_behind_its_surface(monkeypatch):
    render = _stub_look(monkeypatch, 0.06)
    inside = {BODY: (np.array([-1.0, -1.0, 0.0]), np.array([1.0, 1.0, 1.0]))}
    # The old rule: the body's own box counts as seen.
    assert look_action._hidden(REGION, render, set(), inside, None)[0] == 0.0
    # The label rule: any surface before a point hides it.
    frac, box = look_action._hidden(REGION, render, set(), inside, None, any_surface=True)
    assert frac > 0.0 and box is not None


def test_a_cell_seen_whole_stays_seen_under_the_label_rule(monkeypatch):
    render = _stub_look(monkeypatch, 1.0)
    assert look_action._hidden(REGION, render, set(), {}, None, any_surface=True) == (0.0, None)


def test_a_region_goal_takes_the_label_rules_tolerance(monkeypatch):
    monkeypatch.setattr(uniform_grid, 'SCOPE', 'cells')
    monkeypatch.setattr(uniform_grid, 'HIDDEN_SHARE', None)
    assert look_views.region_goal(REGION).tol == 0.0
    monkeypatch.setattr(uniform_grid, 'HIDDEN_SHARE', 0.05)
    assert look_views.region_goal(REGION).tol == 0.05
    monkeypatch.setattr(uniform_grid, 'SCOPE', 'free')
    assert look_views.region_goal(REGION).tol == look_views.LOOK_TOL_REGION


def test_no_body_is_a_regions_content_in_the_grid_of_cells(monkeypatch):
    block = SimpleNamespace(id='blue_object', min_corner=np.array([0.02, 0.02, 0.325]),
                            max_corner=np.array([0.05, 0.05, 0.36]))
    registry = SimpleNamespace(get_boxel=lambda bid: block if bid == 'blue_object' else None)
    goal = look_views.region_goal(REGION)
    monkeypatch.setattr(look_views.interior_regions, 'standing_cover_of', lambda reg, bd: None)
    monkeypatch.setattr(uniform_grid, 'SCOPE', 'free')
    assert set(look_views.LookViews._content(goal, {BODY: 'blue_object'}, registry)) == {BODY}
    monkeypatch.setattr(uniform_grid, 'SCOPE', 'cells')
    assert look_views.LookViews._content(goal, {BODY: 'blue_object'}, registry) == {}
