"""The hidden rule of the grid of cells (the full grid and voxbox), Hani 13 Dec
2026: "if the voxel is partial hidden, i.e. some ray got blocked before it
reached it that that boxel is hidden"; "touching never leads to any cell
swithcing type"; "if a voxel is big enough to contain a portaion of a block
and the block but theeres still a hidden part (or hidden is more than 5% or
51% in those scnarios), then the bloxk is hidden. the only thing i asked for.
is that when we hit an object. we dont somehow try to asl test points inside
it if they are blocked or not"; "okay but not inlcuding the block. so based on
that model of the pbejct".  A small camera rendered here (boxes and the table,
no simulator) looks at blocks on the table."""
from types import SimpleNamespace

import numpy as np
import pytest

from sensing import look_action
from world import uniform_grid as ug
from world.boxel_data import BoxelData, BoxelType

T = 0.6                                   # table top
EYE = np.array([0.0, 0.0, T + 0.5])       # the camera, in front of the table and above it
AIM = np.array([0.45, 0.0, T])
W, H, FOV, NEAR, FAR = 320, 240, 60.0, 0.01, 5.0
TABLE_ID, BLOCK_ID = 1, 5
SMALL = (np.array([0.405, 0.005, T]), np.array([0.445, 0.045, T + 0.04]))   # inside cell (2, 3, 0)
BIG = (np.array([0.395, -0.005, T]), np.array([0.455, 0.055, T + 0.06]))    # holds cell (2, 3, 0)
OWN, BEHIND = (2, 3, 0), (3, 3, 0)


def _grid(side=0.05):
    return ug.UniformGridGenerator(T, cell_size=side, table_x_range=(0.30, 0.60),
                                   table_y_range=(-0.15, 0.15))


def _camera():
    f = (AIM - EYE) / np.linalg.norm(AIM - EYE)
    s = np.cross(f, [0.0, 0.0, 1.0])
    s /= np.linalg.norm(s)
    u = np.cross(s, f)
    rot = np.array([s, u, -f])
    view = np.eye(4)
    view[:3, :3] = rot
    view[:3, 3] = -rot @ EYE
    k = 1.0 / np.tan(np.radians(FOV / 2.0))
    proj = np.array([[k * H / W, 0, 0, 0], [0, k, 0, 0],
                     [0, 0, (FAR + NEAR) / (NEAR - FAR), 2 * FAR * NEAR / (NEAR - FAR)],
                     [0, 0, -1, 0]])
    return rot, view.ravel(order='F'), proj.ravel(order='F')


def _render(boxes):
    """(depth along the view axis in m, label image, view, proj, world point of
    every pixel): the table and ``boxes`` [(lo, hi, label)], first surface per
    pixel centre."""
    rot, view, proj = _camera()
    t = np.tan(np.radians(FOV / 2.0))
    c, r = np.meshgrid(np.arange(W), np.arange(H))
    x = (2.0 * (c + 0.5) / W - 1.0) * t * W / H
    y = (1.0 - 2.0 * (r + 0.5) / H) * t
    d = np.stack([x, y, -np.ones_like(x)], -1) @ rot   # world direction; its view depth is 1
    depth = np.full((H, W), FAR)
    seg = np.full((H, W), -1)
    with np.errstate(divide='ignore', invalid='ignore'):
        tt = (T - EYE[2]) / d[..., 2]
    hit = tt > 0
    depth[hit], seg[hit] = tt[hit], TABLE_ID
    for lo, hi, label in boxes:
        with np.errstate(divide='ignore', invalid='ignore'):
            ta = (lo - EYE) / d
            tb = (hi - EYE) / d
        near = np.nanmax(np.minimum(ta, tb), axis=-1)
        far = np.nanmin(np.maximum(ta, tb), axis=-1)
        hit = (near <= far) & (far > 0) & (near < depth)
        depth[hit], seg[hit] = near[hit], label
    return depth, seg, view, proj, EYE + depth[..., None] * d


def _setup(block, side=0.05, label=BLOCK_ID, **info):
    """(env, the block's record, render): the block seen by the camera; its depth
    points are the pixels labelled with it (env.points_of)."""
    depth, seg, view, proj, world = _render([(block[0], block[1], label)])
    pts = world[seg == BLOCK_ID]
    objects = {'table': SimpleNamespace(object_id=TABLE_ID),
               'robot': SimpleNamespace(object_id=0),
               'green': SimpleNamespace(object_id=BLOCK_ID, size=block[1] - block[0], **info)}
    env = SimpleNamespace(uniform_grid_generator=_grid(side), objects=objects,
                          points_of=lambda bd: pts if bd.object_name == 'green' else None)
    lo, hi = (pts.min(axis=0), pts.max(axis=0)) if len(pts) else block
    bd = BoxelData(id='green', boxel_type=BoxelType.OBJECT, object_name='green',
                   min_corner=np.array(lo, dtype=float), max_corner=np.array(hi, dtype=float))
    return env, bd, (depth, seg, view, proj)


def _unknown(env, bd, render, objects=True):
    g = env.uniform_grid_generator
    cells = ug.ray_unknown_cells(env, *render, objects=[bd] if objects else [])
    return {g.index_of_name(c.id): c for c in cells}


@pytest.fixture(autouse=True)
def _reset():
    yield
    ug.configure_hidden_rule('any')


def test_the_block_s_model_is_placed_from_its_depth_points():
    env, bd, _ = _setup(BIG)
    centre, yaw, half = ug.solid_model(env, bd)
    assert np.allclose(centre, (BIG[0] + BIG[1]) / 2.0, atol=0.004)
    assert np.allclose(half, (BIG[1] - BIG[0]) / 2.0)
    assert abs(np.sin(2.0 * yaw)) < 0.05                # the block stands square to the axes


def test_a_cell_wholly_inside_a_seen_block_is_not_tested_and_holds_it():
    env, bd, render = _setup(BIG)
    assert OWN in _unknown(env, bd, render, objects=False)    # before: behind the block's faces
    assert OWN not in _unknown(env, bd, render)
    assert OWN in ug.point_cells(env, bd)               # occupied by the block, never free


def test_a_point_behind_the_block_in_its_own_cell_is_still_hidden():
    # The 4 cm block leaves a strip of its 5 cm cell behind it, which it hides.
    env, bd, render = _setup(SMALL)
    cells = _unknown(env, bd, render)
    assert OWN in cells and cells[OWN].created_by_object == 'green'
    ug.configure_hidden_rule('51pct')                   # the strip is far less than half
    assert OWN not in _unknown(env, bd, render)


def test_the_cell_behind_the_block_stays_hidden_and_names_it():
    env, bd, render = _setup(SMALL)
    cells = _unknown(env, bd, render)
    assert BEHIND in cells and cells[BEHIND].created_by_object == 'green'


def test_a_big_cell_holding_a_block_and_its_shadow_is_hidden():
    env, bd, render = _setup(SMALL, side=0.20)
    g = env.uniform_grid_generator
    big = g.index_at((SMALL[0] + SMALL[1]) / 2.0)
    assert big == g.index_at(SMALL[1] + [0.02, 0.0, -0.02])   # its shadow is in the same cell
    cells = _unknown(env, bd, render)
    assert big in cells and cells[big].created_by_object == 'green'


def test_a_hollow_or_unnamed_object_gets_no_model():
    env, bd, render = _setup(BIG, is_tray=True)
    assert ug.solid_model(env, bd) is None and OWN in _unknown(env, bd, render)
    env, bd, render = _setup(BIG, cavity=(0.05, 0.05, 0.05))     # a Find Die cup's class
    assert ug.solid_model(env, bd) is None and OWN in _unknown(env, bd, render)
    env, bd, render = _setup(BIG, label=-3)             # own_eye.UNIDENTIFIED: no depth points
    assert ug.solid_model(env, bd) is None and OWN in _unknown(env, bd, render)


def test_a_top_face_seen_in_part_gives_no_model():
    env, bd, _ = _setup(BIG)
    pts = env.points_of(bd)
    half = pts[pts[:, 0] < 0.42]                        # the far part of the top face unseen
    env.points_of = lambda b: half
    assert ug.solid_model(env, bd) is None


@pytest.mark.parametrize('leaves', [True, False])
def test_hidden_20_inside_30_free_50_is_occupied_under_51pct(monkeypatch, leaves):
    """Hani 13 Dec 2026: "if the hidden part is 20%, free 50%, occlupied 30% then
    rule of 51% say occupied, right?"  One slice of ten points in a cell: two
    hidden, three inside the block's model, five seen."""
    env, bd, _ = _setup(BIG)
    lo, _hi = env.uniform_grid_generator.cell_box((0, 0, 0))
    off = np.zeros((10, 3))
    off[:, 0] = (np.arange(10) + 0.5) * 0.005
    off[:, 1] = off[:, 2] = 0.025
    monkeypatch.setattr(ug, 'sense_ray_slices', lambda a, b: ([SimpleNamespace(points=off)], False))

    def rays(points, depth_m, seg, view, proj):
        x = np.asarray(points, dtype=float)[:, 0] - lo[0]
        icp = x < 0.010                                 # points 0 and 1: behind something
        return icp, np.where(icp, BLOCK_ID, -1), np.ones(len(x), dtype=bool)
    monkeypatch.setattr(ug, 'first_surface_interceptors', rays)
    model = (lo + [0.0175, 0.025, 0.025], 0.0, np.array([0.0075, 0.01, 0.01]))  # points 2 to 4
    monkeypatch.setattr(ug, 'solid_model', lambda e, b: model)
    monkeypatch.setattr(ug, 'INSIDE_LEAVES_SHARE', leaves)
    assert ug.inside_models([model], lo + off).sum() == 3
    ug.configure_hidden_rule('51pct')
    assert (0, 0, 0) not in _unknown(env, bd, (None, None, None, None))
    ug.configure_hidden_rule('5pct')
    assert (0, 0, 0) in _unknown(env, bd, (None, None, None, None))
    ug.configure_hidden_rule('any')
    assert (0, 0, 0) in _unknown(env, bd, (None, None, None, None))


def test_the_share_is_over_the_whole_cell(monkeypatch):
    """Hani 13 Dec 2026 (15:0x): 5pct and 51pct take the share over the whole
    cell, not per slice.  Two slices of ten points: six hidden in the first, none
    in the second, so 30 % of the cell (one slice alone would be 60 %)."""
    env, bd, _ = _setup(BIG)
    lo, _hi = env.uniform_grid_generator.cell_box((0, 0, 0))
    a = np.zeros((10, 3))
    a[:, 0] = (np.arange(10) + 0.5) * 0.005
    a[:, 1], a[:, 2] = 0.025, 0.01
    b = a.copy()
    b[:, 2] = 0.04
    monkeypatch.setattr(ug, 'sense_ray_slices', lambda p, q: ([SimpleNamespace(points=a),
                                                               SimpleNamespace(points=b)], False))

    def rays(points, depth_m, seg, view, proj):
        p = np.asarray(points, dtype=float) - lo
        icp = (p[:, 0] < 0.030) & (p[:, 2] < 0.02)       # the first slice's first six points
        return icp, np.where(icp, BLOCK_ID, -1), np.ones(len(p), dtype=bool)
    monkeypatch.setattr(ug, 'first_surface_interceptors', rays)
    ug.configure_hidden_rule('51pct')
    assert (0, 0, 0) not in _unknown(env, bd, (None, None, None, None), objects=False)
    monkeypatch.setattr(ug, 'SHARE_PER_SLICE', True)    # the worst slice: 60 %
    assert (0, 0, 0) in _unknown(env, bd, (None, None, None, None), objects=False)


def test_a_look_does_not_test_the_points_inside_the_block():
    env, bd, render = _setup(BIG)
    lo, hi = env.uniform_grid_generator.cell_box(OWN)
    region = BoxelData(boxel_type=BoxelType.SHADOW, min_corner=lo + ug.CELL_INSET,
                       max_corner=hi - ug.CELL_INSET)
    before, _ = look_action._hidden(region, render, [], {}, 0, any_surface=True)
    after, _ = look_action._hidden(region, render, [], {}, 0, any_surface=True,
                                   models=[ug.solid_model(env, bd)])
    assert before > 0.0 and after == 0.0


def test_no_sample_point_lies_on_a_cell_face(monkeypatch):
    seen = []

    def fake(pts, depth_m, seg, view, proj):
        seen.append(np.asarray(pts, dtype=float))
        n = len(pts)
        return np.zeros(n, bool), np.full(n, -1), np.ones(n, bool)

    monkeypatch.setattr(ug, 'first_surface_interceptors', fake)
    env, _bd, _ = _setup(SMALL)
    g = env.uniform_grid_generator
    assert ug.ray_unknown_cells(env, *_render([])[:4]) == []
    pts = np.vstack(seen)
    u = (pts - g.ws_min) / g.cell_size
    dist = np.abs(u - np.round(u)) * g.cell_size        # to the nearest lattice plane
    assert dist[:, :2].min() > 5e-7                     # x and y: CELL_INSET in from every face
    assert dist[:, 2].min() > 1e-3                      # z slices sit inside the cell
