"""cc_segfix: the method's own segmentation (sensing/own_segmentation.py,
world/own_eye.py) against the simulator's id mask on a rendered scene, and
its naming rules on synthetic clusters."""
import sys
from pathlib import Path

import numpy as np
import pybullet as p
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sensing import arm_eye, own_segmentation as own  # noqa: E402
from sensing.perception import DETECTION_MIN_PIXELS, detect_objects_from_render  # noqa: E402
from world.boxel_env import BoxelTestEnv  # noqa: E402
from world.own_eye import OwnEye  # noqa: E402
from world.world_scenes import scalability_scene  # noqa: E402


@pytest.fixture
def env():
    cfg = scalability_scene(n_occluders=3, n_targets=1, n_hidden=0, seed=3)
    e = BoxelTestEnv(gui=False, scene_config=cfg)
    arm_eye.place_arm(e, arm_eye.TABLE_START_JOINTS)
    e.step_simulation(50)
    arm_eye.use_start_view(e)
    yield e
    e.close()


def _render(env):
    view, proj = env._view_and_projection_matrices()
    W, H = env.image_width, env.image_height
    _, _, rgb, depth, seg = p.getCameraImage(
        width=W, height=H, viewMatrix=view, projectionMatrix=proj,
        renderer=p.ER_TINY_RENDERER, physicsClientId=env.client_id)
    return (np.asarray(rgb, dtype=np.uint8).reshape((H, W, 4))[:, :, :3],
            np.asarray(depth, dtype=float).reshape((H, W)),
            np.asarray(seg).reshape((H, W)), view, proj)


def test_own_label_matches_the_oracle_on_a_rendered_scene(env):
    rgb, buf, seg, view, proj = _render(env)
    names = {i.object_id: n for n, i in env.objects.items()
             if n not in ('plane', 'table', 'robot')}
    target = env.scene_config.targets[0].name
    eye = OwnEye(env)
    own_mask = eye.label(rgb, buf, seg, view, proj)
    cam = env.camera_position[:2]
    d_or = detect_objects_from_render(seg, buf, view, proj, names, cam, env.table_surface_height)
    d_own = detect_objects_from_render(own_mask, buf, view, proj, names, cam, env.table_surface_height)
    big = {n for n, d in d_or.items() if d.pixel_count >= 20 * DETECTION_MIN_PIXELS}
    assert big and big <= set(d_own)
    for n in big:
        assert np.linalg.norm(d_or[n].est_center - d_own[n].est_center) < 0.005
    # The target is seen here and named by its color.
    assert target in d_or and target in d_own
    assert eye.stats['model'] >= 1 and eye.stats['unnamed'] == 0


def test_table_plane_is_fitted(env):
    rgb, buf, seg, view, proj = _render(env)
    S = own.segment(buf, rgb, view, proj, seg == env.objects['robot'].object_id,
                    env.table_surface_height)
    assert S.table_fitted
    assert abs(S.table_z - env.table_surface_height) < 0.002


def test_components_numpy_and_scipy_agree():
    rng = np.random.default_rng(1)
    valid = rng.random((40, 50)) < 0.7
    jr = valid[:, :-1] & valid[:, 1:] & (rng.random((40, 49)) < 0.8)
    jd = valid[:-1, :] & valid[1:, :] & (rng.random((39, 50)) < 0.8)
    a = own._components(valid, jr, jd)
    import builtins
    real = builtins.__import__

    def no_scipy(name, *args, **kw):
        if name.startswith('scipy'):
            raise ImportError
        return real(name, *args, **kw)
    builtins.__import__ = no_scipy
    try:
        b = own._components(valid, jr, jd)
    finally:
        builtins.__import__ = real
    # Same partition: a label pair maps one to one.
    pairs = set(zip(a[valid].tolist(), b[valid].tolist()))
    assert len(pairs) == len(set(a[valid].tolist())) == len(set(b[valid].tolist()))


def _cluster(lo, hi, chroma=None):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    pts = np.array([lo, hi])
    return own.Cluster(np.zeros(2, int), np.zeros(2, int), pts,
                       None if chroma is None else np.asarray(chroma, float), lo, hi)


def test_naming_rules():
    red = own.color_chroma([0.85, 0.20, 0.20])
    blue = own.color_chroma([0.20, 0.35, 0.90])
    green = own.color_chroma([0.15, 0.75, 0.20])
    # Two blue models (4 cm and 12 cm tall), one red, one green (held).
    models = {'t': (red, 0.04), 'a': (blue, 0.04), 'b': (blue, 0.12), 'h': (green, 0.04)}
    known = {'a': (np.array([0.0, 0.0, 0.3]), np.array([0.04, 0.04, 0.34]))}
    c_red = _cluster([0.3, 0.0, 0.3], [0.34, 0.04, 0.34], red)
    c_known = _cluster([0.01, 0.0, 0.3], [0.05, 0.04, 0.34], blue)   # moved 1 cm
    c_tall = _cluster([0.6, 0.0, 0.3], [0.64, 0.04, 0.42], blue)     # 12 cm top
    c_held = _cluster([0.2, 0.2, 0.5], [0.24, 0.24, 0.54], green)
    c_grey = _cluster([0.8, 0.0, 0.3], [0.84, 0.04, 0.34], [1 / 3, 1 / 3, 1 / 3])
    out = own.associate([c_red, c_known, c_tall, c_held, c_grey], models, known,
                        'h', np.array([0.22, 0.22, 0.53]), 0.30)
    got = {id(c): (n, r) for c, n, r in out}
    assert got[id(c_held)] == ('h', 'held')
    assert got[id(c_red)] == ('t', 'model')          # one model has its color
    assert got[id(c_known)] == ('a', 'known')        # shared color: the belief's box
    assert got[id(c_tall)] == ('b', 'height')        # shared color: the height
    assert got[id(c_grey)] == (None, 'unnamed')


def test_depth_noise_grows_with_distance():
    own.DEPTH_NOISE = 'kinect'
    try:
        own.seed_noise(0)
        near, far = 0.01, 10.0
        z = np.array([0.5, 1.5])
        buf = (far - far * near / z) / (far - near)
        bufs = np.tile(buf, (20000, 1))
        out = own.add_depth_noise(bufs, near, far)
        zn = far * near / (far - (far - near) * out)
        s = zn.std(axis=0)
        assert 0.0008 < s[0] < 0.002 and s[1] > 2 * s[0]
    finally:
        own.DEPTH_NOISE = 'off'
