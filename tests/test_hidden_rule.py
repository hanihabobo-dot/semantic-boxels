"""The hidden rule of the grid of cells (the full grid and voxbox), Hani 13 Dec
2026: "if the voxel is partial hidden, i.e. some ray got blocked before it
reached it that that boxel is hidden"; "touching never leads to any cell
swithcing type"; "for objects being blocked by yourself doesnt make you hidden
for non hollow object".  A small camera rendered here (boxes and the table, no
simulator) looks at one block standing in one cell."""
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
BLOCK = (np.array([0.405, 0.005, T]), np.array([0.445, 0.045, T + 0.04]))   # inside cell (2, 3, 0)
OWN, BEHIND = (2, 3, 0), (3, 3, 0)


def _grid():
    return ug.UniformGridGenerator(T, cell_size=0.05, table_x_range=(0.30, 0.60),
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


def _env(name='green', tray=False):
    objects = {'table': SimpleNamespace(object_id=TABLE_ID),
               'robot': SimpleNamespace(object_id=0),
               name: SimpleNamespace(object_id=BLOCK_ID, is_tray=tray)}
    return SimpleNamespace(uniform_grid_generator=_grid(), objects=objects)


def _unknown(env, label=BLOCK_ID):
    depth, seg, view, proj = _render([(BLOCK[0], BLOCK[1], label)])
    g = env.uniform_grid_generator
    return {g.index_of_name(c.id): c for c in ug.ray_unknown_cells(env, depth, seg, view, proj)}


@pytest.fixture(autouse=True)
def _reset():
    yield
    ug.configure_hidden_rule('any')


def test_the_scene_hides_the_block_s_cell_without_the_own_object_rule(monkeypatch):
    # The camera sees the block, and every point behind its front face in its
    # own cell is behind a surface: the old rule made that cell unknown.
    monkeypatch.setattr(ug, 'own_surface', lambda env, pts, *a: np.zeros(len(pts), bool))
    assert OWN in _unknown(_env())


@pytest.mark.parametrize('rule', ['any', '5pct', '51pct'])
def test_a_solid_block_does_not_hide_its_own_cell(rule):
    ug.configure_hidden_rule(rule)
    assert OWN not in _unknown(_env())


def test_the_cell_behind_the_block_stays_hidden_and_names_it():
    cells = _unknown(_env())
    assert BEHIND in cells
    assert cells[BEHIND].created_by_object == 'green'


def test_an_unnamed_surface_still_hides_its_own_cell():
    assert OWN in _unknown(_env(), label=-3)            # own_eye.UNIDENTIFIED


def test_a_hollow_object_still_hides_its_own_cell():
    assert OWN in _unknown(_env(name='tray', tray=True))
    cup = _env(name='cup')
    cup.objects['cup'].cavity = (0.03, 0.03, 0.035)     # a class with a declared cavity
    assert OWN in _unknown(cup)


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


def test_a_look_at_the_block_s_cell_is_not_hidden_by_the_block():
    env = _env()
    lo, hi = env.uniform_grid_generator.cell_box(OWN)
    region = BoxelData(boxel_type=BoxelType.SHADOW, min_corner=lo + ug.CELL_INSET,
                       max_corner=hi - ug.CELL_INSET)
    render = _render([(BLOCK[0], BLOCK[1], BLOCK_ID)])
    before, _ = look_action._hidden(region, render, [], {}, 0, any_surface=True)
    after, _ = look_action._hidden(region, render, [], {}, 0, any_surface=True, env=env)
    assert before > 0.0 and after == 0.0
