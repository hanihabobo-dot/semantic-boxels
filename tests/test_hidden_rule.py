"""The hidden rule of the grid of cells (the full grid and voxbox), Hani 13 Dec
2026: "if the voxel is partial hidden, i.e. some ray got blocked before it
reached it that that boxel is hidden"; "touching never leads to any cell
swithcing type"; "if a voxel is big enough to contain a portaion of a block
and the block but theeres still a hidden part (or hidden is more than 5% or
51% in those scnarios), then the bloxk is hidden".  A small camera rendered
here (boxes and the table, no simulator) looks at one block standing in one
cell."""
from types import SimpleNamespace

import numpy as np
import pytest

from world import uniform_grid as ug

T = 0.6                                   # table top
EYE = np.array([0.0, 0.0, T + 0.5])       # the camera, in front of the table and above it
AIM = np.array([0.45, 0.0, T])
W, H, FOV, NEAR, FAR = 320, 240, 60.0, 0.01, 5.0
TABLE_ID, BLOCK_ID = 1, 5
BLOCK = (np.array([0.405, 0.005, T]), np.array([0.445, 0.045, T + 0.04]))   # inside cell (2, 3, 0)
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
    """(depth along the view axis in m, label image, view, proj): the table and
    ``boxes`` [(lo, hi, label)], first surface per pixel centre."""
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
    return depth, seg, view, proj


def _env(side=0.05):
    objects = {'table': SimpleNamespace(object_id=TABLE_ID),
               'robot': SimpleNamespace(object_id=0),
               'green': SimpleNamespace(object_id=BLOCK_ID)}
    return SimpleNamespace(uniform_grid_generator=_grid(side), objects=objects)


def _unknown(env):
    depth, seg, view, proj = _render([(BLOCK[0], BLOCK[1], BLOCK_ID)])
    g = env.uniform_grid_generator
    return {g.index_of_name(c.id): c for c in ug.ray_unknown_cells(env, depth, seg, view, proj)}


@pytest.fixture(autouse=True)
def _reset():
    yield
    ug.configure_hidden_rule('any')


def test_the_cell_behind_the_block_stays_hidden_and_names_it():
    cells = _unknown(_env())
    assert BEHIND in cells
    assert cells[BEHIND].created_by_object == 'green'


def test_a_big_cell_holding_a_block_and_its_shadow_is_hidden():
    # One 20 cm cell holds the block and the space behind it that the block hides.
    env = _env(side=0.20)
    big = env.uniform_grid_generator.index_at((BLOCK[0] + BLOCK[1]) / 2.0)
    assert big == env.uniform_grid_generator.index_at(BLOCK[1] + [0.02, 0.0, -0.02])
    cells = _unknown(env)
    assert big in cells and cells[big].created_by_object == 'green'


def _two_slices(monkeypatch, module, lo=np.zeros(3)):
    """Two slices of ten points in a cell at ``lo``, six hidden in the first and
    none in the second: 30 % of the cell, 60 % of the worst slice."""
    a = np.zeros((10, 3))
    a[:, 0] = (np.arange(10) + 0.5) * 0.005
    a[:, 1], a[:, 2] = 0.025, 0.01
    b = a.copy()
    b[:, 2] = 0.04
    pads = dict(spacing_x=0.005, spacing_y=0.005, pad_z_down=0.0, pad_z_up=0.0)
    monkeypatch.setattr(module, 'sense_ray_slices', lambda p, q: ([SimpleNamespace(points=a, **pads),
                                                                   SimpleNamespace(points=b, **pads)], False))

    def rays(points, depth_m, seg, view, proj):
        p = np.asarray(points, dtype=float) - lo
        icp = (p[:, 0] < 0.030) & (p[:, 2] < 0.02)       # the first slice's first six points
        return icp, np.where(icp, BLOCK_ID, -1), np.ones(len(p), dtype=bool)
    monkeypatch.setattr(module, 'first_surface_interceptors', rays)


def test_the_share_is_over_the_whole_cell(monkeypatch):
    """Hani 13 Dec 2026 (15:0x): 5pct and 51pct take the share over the whole
    cell, not per slice: 30 % of the cell (one slice alone would be 60 %)."""
    env = _env()
    _two_slices(monkeypatch, ug, env.uniform_grid_generator.cell_box((0, 0, 0))[0])
    ug.configure_hidden_rule('51pct')
    assert (0, 0, 0) not in _unknown(env)
    monkeypatch.setattr(ug, 'SHARE_PER_SLICE', True)    # the worst slice: 60 %
    assert (0, 0, 0) in _unknown(env)


def test_a_look_takes_the_share_over_the_whole_region_too(monkeypatch):
    from sensing import look_action
    _two_slices(monkeypatch, look_action)
    region = SimpleNamespace(min_corner=np.zeros(3), max_corner=np.full(3, 0.05))
    render = (None, None, None, None)
    assert look_action._hidden(region, render, [], {}, 0, any_surface=True)[0] == pytest.approx(0.3)
    monkeypatch.setattr(ug, 'SHARE_PER_SLICE', True)
    assert look_action._hidden(region, render, [], {}, 0, any_surface=True)[0] == pytest.approx(0.6)


def test_no_sample_point_lies_on_a_cell_face(monkeypatch):
    seen = []

    def fake(pts, depth_m, seg, view, proj):
        seen.append(np.asarray(pts, dtype=float))
        n = len(pts)
        return np.zeros(n, bool), np.full(n, -1), np.ones(n, bool)

    monkeypatch.setattr(ug, 'first_surface_interceptors', fake)
    env = _env()
    g = env.uniform_grid_generator
    assert ug.ray_unknown_cells(env, *_render([])) == []
    pts = np.vstack(seen)
    u = (pts - g.ws_min) / g.cell_size
    dist = np.abs(u - np.round(u)) * g.cell_size        # to the nearest lattice plane
    assert dist[:, :2].min() > 5e-7                     # x and y: CELL_INSET in from every face
    assert dist[:, 2].min() > 1e-3                      # z slices sit inside the cell
