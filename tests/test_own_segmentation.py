"""cc_segfix: the method's own segmentation (sensing/own_segmentation.py,
world/own_eye.py) against the simulator's id mask on a rendered scene, the
self filter against the robot's pixels of a mask, both masks rendered by the
test itself; its rules on synthetic clusters and on a synthetic
straight-down image (no simulator: the image is made with numpy); the twin
rule at the task's setup (test_full_pipeline.choose_target_and_goal, compiled
from the source and run with stand-ins)."""
import ast
import contextlib
import inspect
import random
import sys
import types
import typing
from pathlib import Path

import numpy as np
import pybullet as p
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from acting import robot_utils  # noqa: E402
from episode_state import EARLY_FALSE  # noqa: E402
from planning.episode_goals import build_stack_goal  # noqa: E402
from sensing import arm_eye, observe_views, own_segmentation as own  # noqa: E402
from sensing.perception import (DETECTION_MIN_PIXELS, detect_objects_from_render,  # noqa: E402
                                unproject_depth_pixels)
from world import own_eye, world_eye  # noqa: E402
from world.boxel_env import BoxelTestEnv  # noqa: E402
from world.own_eye import UNIDENTIFIED, OwnEye  # noqa: E402
from world.world_scenes import SceneConfig, random_pairs_scene, scalability_scene  # noqa: E402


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
    own_mask = eye.label(rgb, buf, view, proj)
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


# Cameras beside the table, with the arm camera's image size and lens: not
# cameras of the pipeline, a way to have the whole arm in an image (the arm
# camera of our table shows no arm pixel at its start view).
BESIDE = {'from the far side, low': ([1.25, 0.0, 0.55], [-0.4, 0.0, 0.50]),
          'from the side': ([0.1, -1.3, 0.9], [-0.1, 0.0, 0.55]),
          'from above the far side': ([1.1, 0.6, 1.5], [-0.2, 0.0, 0.45])}


def _beside(env, name):
    """The view from a camera beside the table: (rgb, depth buffer, mask,
    view, proj), the mask rendered here for the test's judgement only."""
    eye, target = BESIDE[name]
    W, H = robot_utils.WRIST_CAMERA_WIDTH, robot_utils.WRIST_CAMERA_HEIGHT
    view = p.computeViewMatrix(eye, target, [0, 0, 1])
    proj = p.computeProjectionMatrixFOV(robot_utils.WRIST_CAMERA_FOV_DEG, W / H,
                                        robot_utils.WRIST_CAMERA_NEAR, robot_utils.WRIST_CAMERA_FAR)
    _, _, rgb, depth, seg = p.getCameraImage(
        width=W, height=H, viewMatrix=view, projectionMatrix=proj,
        renderer=p.ER_TINY_RENDERER, physicsClientId=env.client_id)
    return (np.asarray(rgb, dtype=np.uint8).reshape((H, W, 4))[:, :, :3],
            np.asarray(depth, dtype=float).reshape((H, W)),
            np.asarray(seg).reshape((H, W)), view, proj)


def _agrees(mine, truth):
    """The self filter against the robot's pixels of the mask: at most 1 %
    extra and 5 % missing, on an image with thousands of arm pixels."""
    n = int(np.count_nonzero(truth))
    assert n >= 1000, n
    assert np.count_nonzero(mine & ~truth) <= 0.01 * n
    assert np.count_nonzero(truth & ~mine) <= 0.05 * n


def _before_the_arm(env, view_name, frac=0.8):
    """A point ``frac`` of the way from a camera beside the table to the arm
    pixel nearest the middle of the arm's pixels (the test's own mask)."""
    rgb, buf, seg, view, proj = _beside(env, view_name)
    rows, cols = np.nonzero(seg == env.objects['robot'].object_id)
    k = int(np.argmin((rows - rows.mean()) ** 2 + (cols - cols.mean()) ** 2))
    H, W = buf.shape
    on_arm = unproject_depth_pixels(rows[k:k + 1], cols[k:k + 1], buf[rows[k:k + 1], cols[k:k + 1]],
                                    view, proj, W, H)[0]
    eye = np.asarray(BESIDE[view_name][0], dtype=float)
    return (eye + frac * (on_arm - eye)).tolist()


def _box(client, centre, half, rgba=(0.9, 0.9, 0.9, 1.0)):
    return p.createMultiBody(
        0.0, p.createCollisionShape(p.GEOM_BOX, halfExtents=half, physicsClientId=client),
        p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=list(rgba),
                            physicsClientId=client),
        basePosition=centre, physicsClientId=client)


@pytest.mark.parametrize('view_name', list(BESIDE))
def test_the_self_filter_finds_the_arm_from_beside_the_table(env, view_name):
    """B, case 1: the filter's pixels are the robot's pixels of the mask."""
    rgb, buf, seg, view, proj = _beside(env, view_name)
    _agrees(own_eye.robot_pixels(env, buf, view, proj), seg == env.objects['robot'].object_id)


def test_a_believed_object_before_the_arm_hides_nothing_from_the_self_filter(env):
    """B, case 2: a believed object stands in front of the arm in the plan
    twin only (a block's twin moved onto the camera's line of sight to the
    arm): the filter renders the robot alone, so the result is case 1's."""
    name = env.scene_config.occluders[0].name
    twin = env.plan_body_id(env.objects[name].object_id)
    p.resetBasePositionAndOrientation(twin, _before_the_arm(env, 'from the side'), [0, 0, 0, 1],
                                      physicsClientId=env.plan_client_id)
    rgb, buf, seg, view, proj = _beside(env, 'from the side')
    truth = seg == env.objects['robot'].object_id
    # The plan twin's own render: the believed object covers arm pixels there.
    W, H = buf.shape[1], buf.shape[0]
    plan_seg = np.asarray(p.getCameraImage(
        width=W, height=H, viewMatrix=view, projectionMatrix=proj,
        renderer=p.ER_TINY_RENDERER, physicsClientId=env.plan_client_id)[4]).reshape(H, W)
    assert np.count_nonzero(truth & (plan_seg == twin)) >= 100
    _agrees(own_eye.robot_pixels(env, buf, view, proj), truth)


def test_a_real_block_before_the_arm_is_not_called_robot(env):
    """B, case 3: a block the robot has not seen (no entry of env.objects)
    stands in front of the arm in the executing world: the model shows the
    arm there, the camera measured the block, nearer: not robot."""
    block = _box(env.client_id, _before_the_arm(env, 'from the side'), [0.03, 0.03, 0.03])
    rgb, buf, seg, view, proj = _beside(env, 'from the side')
    mine = own_eye.robot_pixels(env, buf, view, proj)
    outline = own_eye.robot_pixels(env, np.ones_like(buf), view, proj)   # the model's whole outline
    in_front = outline & (seg == block)
    assert np.count_nonzero(in_front) >= 100
    assert not (mine & (seg == block)).any()
    _agrees(mine, seg == env.objects['robot'].object_id)


def test_the_arm_camera_of_our_table_sees_no_arm_at_its_start_view(env):
    """B, case 4: the env fixture's arm camera at the table's start view."""
    rgb, buf, seg, view, proj = _render(env)
    assert not own_eye.robot_pixels(env, buf, view, proj).any()
    assert not (seg == env.objects['robot'].object_id).any()


def test_the_self_filter_leaves_the_plan_twin_alone(env, monkeypatch):
    """No joint reset and no render in the plan client: the robot's model
    stands alone in the eye's own client, which holds nothing else."""
    plan = env.plan_client_id
    joints = [0.1 * (j % 3) for j in range(p.getNumJoints(env.plan_robot_id, physicsClientId=plan))]
    for j, q in enumerate(joints):
        p.resetJointState(env.plan_robot_id, j, q, physicsClientId=plan)
    joints = [p.getJointState(env.plan_robot_id, j, physicsClientId=plan)[0]
              for j in range(len(joints))]               # a fixed joint keeps 0
    clients = []
    real = p.getCameraImage

    def spy(*args, **kwargs):
        clients.append(kwargs.get('physicsClientId'))
        return real(*args, **kwargs)
    monkeypatch.setattr(p, 'getCameraImage', spy)
    rgb, buf, seg, view, proj = _beside(env, 'from the side')
    own_eye.robot_pixels(env, buf, view, proj)
    model = env._own_robot_model
    assert clients == [env.client_id, model.client]
    assert [p.getJointState(env.plan_robot_id, j, physicsClientId=plan)[0]
            for j in range(len(joints))] == pytest.approx(joints)
    assert p.getNumBodies(physicsClientId=model.client) == 1


def test_the_robot_model_opens_at_the_first_image_and_goes_with_the_env(env):
    """The eye's client opens at the first image; reset() drops the eye and
    the model (the next image builds both for the world then in the env);
    close() closes the client."""
    assert getattr(env, '_own_robot_model', None) is None
    rgb, buf, seg, view, proj = _beside(env, 'from the side')
    own_eye.robot_pixels(env, buf, view, proj)
    first = env._own_robot_model
    assert p.isConnected(first.client) and first.robot == env.objects['robot'].object_id
    own_eye.eye_of(env)
    env.reset()
    assert env._own_robot_model is None and env._own_eye is None
    assert not p.isConnected(first.client)
    rgb, buf, seg, view, proj = _beside(env, 'from the side')
    _agrees(own_eye.robot_pixels(env, buf, view, proj), seg == env.objects['robot'].object_id)
    second = env._own_robot_model
    assert second.robot == env.objects['robot'].object_id
    env.close()
    assert not p.isConnected(second.client) and env._own_robot_model is None


def test_no_robot_model_stops_the_first_image(env):
    """C: a world with a robot and no model for it stops at the first image
    with a message that names the cause; it never runs without the filter."""
    rgb, buf, seg, view, proj = _beside(env, 'from the side')
    robot = env.objects['robot'].object_id
    load = env._urdf_loads.pop(robot)
    with pytest.raises(RuntimeError, match='recorded no URDF load for the robot'):
        OwnEye(env).label(rgb, buf, view, proj)
    env._urdf_loads[robot] = (('no_such_robot.urdf',) + tuple(load[0][1:]), load[1])
    with pytest.raises(RuntimeError, match='did not load'):
        OwnEye(env).label(rgb, buf, view, proj)
    assert getattr(env, '_own_robot_model', None) is None


def test_a_model_that_does_not_load_leaves_no_client_open(monkeypatch):
    """Whatever the robot's load raises, the eye's client is closed again:
    PyBullet's own error becomes the RuntimeError that names the cause, any
    other error (here an argument loadURDF does not know) passes on as it
    is."""
    opened = []
    real = p.connect

    def connect(*args, **kwargs):
        opened.append(real(*args, **kwargs))
        return opened[-1]
    monkeypatch.setattr(p, 'connect', connect)
    load = (('franka_panda/panda.urdf', [-0.4, 0.0, 0.0]), {'useFixedBase': True})
    for (args, kwargs), error, words in (
            ((('no_such_robot.urdf',) + load[0][1:], load[1]), RuntimeError, 'did not load'),
            ((load[0], dict(load[1], no_such_argument=1)), TypeError, 'no_such_argument')):
        world = types.SimpleNamespace(objects={'robot': types.SimpleNamespace(object_id=1)},
                                      _urdf_loads={1: (args, kwargs)})
        with pytest.raises(error, match=words):
            own_eye.SelfFilterModel(world)
    assert len(opened) == 2 and not any(p.isConnected(c) for c in opened)


def test_a_world_without_a_robot_has_no_robot_pixels():
    """C, the other side: no robot in the world, no arm in its images: no
    robot pixels and no error."""
    world = types.SimpleNamespace(objects={'table': types.SimpleNamespace(object_id=1)},
                                  client_id=None)
    view = p.computeViewMatrix([0, 0, 1.3], [0, 0, 0.3], [0, 1, 0])
    proj = p.computeProjectionMatrixFOV(60, 1.0, 0.01, 10.0)
    mine = own_eye.robot_pixels(world, np.full((8, 8), 0.5), view, proj)
    assert mine.shape == (8, 8) and not mine.any()


class _Untouchable:
    """A mask slot no code may read."""
    def __array__(self, *args, **kwargs):
        raise AssertionError('the mask slot was read')

    def __len__(self):
        raise AssertionError('the mask slot was read')

    def __getitem__(self, key):
        raise AssertionError('the mask slot was read')

    def __iter__(self):
        raise AssertionError('the mask slot was read')


def test_own_mode_asks_for_no_mask_and_reads_no_slot(env, monkeypatch):
    """G.3: the executing world's renders (the two perception renders and
    the window's two display renders) pass ER_NO_SEGMENTATION_MASK, and no
    code reads their mask slot (a slot that fails when read); OwnEye.label
    takes no mask."""
    flags = []
    real = p.getCameraImage

    def spy(*args, **kwargs):
        cid = kwargs.get('physicsClientId')
        if cid is not None and cid != env.client_id:
            return real(*args, **kwargs)             # the eye's own client
        flags.append(kwargs.get('flags'))
        if cid is None:                              # a display render: nothing drawn here
            w, h = kwargs['width'], kwargs['height']
            return w, h, np.zeros((h, w, 4), np.uint8), np.ones((h, w)), _Untouchable()
        out = real(*args, **kwargs)
        return tuple(out[:4]) + (_Untouchable(),)
    monkeypatch.setattr(p, 'getCameraImage', spy)
    robot = env.objects['robot'].object_id
    _dets, _rgb, _buf, seg = env.detect_objects()
    assert seg.shape == (env.image_height, env.image_width)
    observe_views.wrist_observation(env, robot)
    monkeypatch.setattr(env, '_gui', True)          # the window's two display renders
    env.refresh_debug_camera_views()
    env.get_camera_observation()
    assert len(flags) == 5 and set(flags) == {p.ER_NO_SEGMENTATION_MASK}
    assert list(inspect.signature(OwnEye.label).parameters) == ['self', 'rgb', 'depth_buffer',
                                                                 'view', 'proj']


def test_an_environment_that_opts_out_renders_and_reads_as_before(env, monkeypatch):
    """G.2: the find_dice bridge's way: no flag added, and its image is the
    simulator's mask, as the render returned it."""
    kwargs_seen = []
    real = p.getCameraImage

    def spy(*args, **kwargs):
        kwargs_seen.append(dict(kwargs))
        return real(*args, **kwargs)
    monkeypatch.setattr(env, 'OWN_SEGMENTATION', False, raising=False)
    assert own_eye.render_flags(env) == {}
    rgb, buf, seg, view, proj = _render(env)
    monkeypatch.setattr(p, 'getCameraImage', spy)
    _dets, _rgb, depth_buffer, label = env.detect_objects()
    assert len(kwargs_seen) == 1 and 'flags' not in kwargs_seen[0]
    assert np.array_equal(label, seg) and np.array_equal(depth_buffer, buf)


# ----- the run log's own look (world_eye.snapshot) and the eye's state


@pytest.fixture
def fits(monkeypatch):
    """The seed of every table fit, in order.  One fit per image and seed, so
    an image taken again with its seed gets its plane again: Open3D's RANSAC
    runs in threads and does not promise that for every input (see
    test_table_fit_is_open3d_seeded_and_refuses_a_tilted_plane).  The run's
    noise and counts start again for the tests after."""
    seeds, planes = [], {}
    real = own._fit_table

    def fit(pts, ok, table_z_prior, seed):
        seeds.append(int(seed))
        key = (int(seed), float(table_z_prior), pts.tobytes(), ok.tobytes())
        if key not in planes:
            planes[key] = real(pts, ok, table_z_prior, seed)
        return planes[key]
    monkeypatch.setattr(own, '_fit_table', fit)
    yield seeds
    own.seed_noise(0)


def _log(env, tmp_path):
    """The run log's world eye on the env."""
    return world_eye.WorldEye(tmp_path, env, env.objects['robot'].object_id,
                              {info.object_id: n for n, info in env.objects.items()})


def _state(env):
    """The method's perception state as its next image reads it: the run's
    counts (the image count gives the table fit's seed), the noise
    generator, the eye, its memory and its last label image."""
    eye = getattr(env, '_own_eye', None)
    return {'counts': dict(own.RUN_STATS), 'noise': own._NOISE_RNG.bit_generator.state, 'eye': eye,
            'memory': None if eye is None else {n: (a.tolist(), b.tolist())
                                                for n, (a, b) in eye.memory.items()},
            'last_label': None if eye is None else eye.last_label}


def _assert_as_it_was(env, before):
    now = _state(env)
    assert now['counts'] == before['counts']
    assert now['noise'] == before['noise']
    assert now['eye'] is before['eye'] and now['memory'] == before['memory']
    assert now['last_label'] is before['last_label']


@pytest.mark.parametrize('noise', ['off', 'kinect'])
@pytest.mark.parametrize('look', [{'with_view': True}, {'save_image': True}],
                         ids=['with_view', 'save_image, images wanted'])
def test_the_logs_own_look_leaves_the_eye_as_it_was_and_shows_what_it_showed(
        env, fits, tmp_path, monkeypatch, noise, look):
    """A snapshot that looks for itself (the initial and the final one; with
    --save-screenshots on also those after a place and a stack): afterwards
    the eye's state is what it was before, and the record holds the view and
    the detections the same look gives without no_trace."""
    monkeypatch.setattr(own, 'DEPTH_NOISE', noise)
    monkeypatch.setattr(world_eye, 'SAVE_IMAGES', True)
    monkeypatch.delenv('BOXEL_EYE_IMAGES', raising=False)
    own.seed_noise(0)
    env.detect_objects()                                 # the method's first image
    before = _state(env)
    log = _log(env, tmp_path)
    try:
        rec = log.snapshot('plan#1 after place(x, y)', **look)
        _assert_as_it_was(env, before)
        assert rec['view'] is not None and any('detected' in o for o in rec['objects'])
        assert rec['images'] == (['eye_001_camera.png'] if 'save_image' in look else [])
        monkeypatch.setattr(own_eye, 'no_trace', contextlib.nullcontext)   # the same look without it
        plain = log.snapshot('plan#1 after place(x, y)', **look)
        assert plain['view'] == rec['view'] and plain['objects'] == rec['objects']
    finally:
        log.close()


@pytest.mark.parametrize('noise', ['off', 'kinect'])
@pytest.mark.parametrize('first', [True, False], ids=['after an image', 'before any image'])
def test_after_the_logs_own_look_the_next_image_is_the_one_without_it(
        env, fits, tmp_path, monkeypatch, noise, first):
    """The image the method takes after a snapshot that looked for itself is,
    bit for bit, the one it takes without that snapshot: the same table-fit
    seed, depth noise and memory.  Before the first image there is no eye,
    and after the snapshot there is none either."""
    monkeypatch.setattr(own, 'DEPTH_NOISE', noise)
    log = _log(env, tmp_path)
    got = []
    try:
        for logged in (False, True):
            own_eye.close(env)                           # a run's start: no eye, no robot model
            own.seed_noise(0)
            if first:
                env.detect_objects()
            had = getattr(env, '_own_eye', None)
            if logged:
                assert log.snapshot('look', with_view=True)['view'] is not None
                assert getattr(env, '_own_eye', None) is had
            n = len(fits)
            _dets, _rgb, buf, lab = env.detect_objects()
            memory = {k: (a.tolist(), b.tolist()) for k, (a, b) in own_eye.eye_of(env).memory.items()}
            got.append((lab, buf, fits[n:], dict(own.RUN_STATS), memory))
    finally:
        log.close()
    (lab, buf, seeds, counts, memory), (lab_l, buf_l, seeds_l, counts_l, memory_l) = got
    assert lab_l.dtype == lab.dtype and np.array_equal(lab_l, lab)
    assert np.array_equal(buf_l, buf)                    # the depth noise
    assert seeds_l == seeds == [2 if first else 1]
    assert counts_l == counts and memory_l == memory


def test_a_log_look_that_raises_leaves_the_eye_as_it_was(env, fits, tmp_path, monkeypatch):
    """The snapshot's look raises inside the eye after it drew the depth
    noise, added to the counts and wrote the memory: all is put back, and
    the snapshot is written without a view, as for any look that fails (the
    run goes on)."""
    monkeypatch.setattr(own, 'DEPTH_NOISE', 'kinect')
    own.seed_noise(0)
    env.detect_objects()
    before = _state(env)
    seen = []

    def fails(self, *args):
        seen.append(own.RUN_STATS['images'])
        raise RuntimeError('the look fails here')
    monkeypatch.setattr(OwnEye, '_slivers', fails)
    log = _log(env, tmp_path)
    try:
        rec = log.snapshot('final', with_view=True)
    finally:
        log.close()
    assert seen == [2] and rec['view'] is None
    assert not any('detected' in o for o in rec['objects'])
    _assert_as_it_was(env, before)


def test_an_environment_that_opts_out_logs_its_look_with_the_same_calls_and_record(
        env, tmp_path, monkeypatch):
    """The find_dice bridge's way: the run log's own look makes the same
    PyBullet calls in the same order and writes the same record (the
    simulator's mask as its view) as the look without no_trace; the one
    count it adds (oracle_images, which the run record does not show) is
    put back."""
    monkeypatch.setattr(env, 'OWN_SEGMENTATION', False, raising=False)
    calls = []
    for name in dir(p):
        fn = getattr(p, name)
        if name.startswith('_') or isinstance(fn, type) or not callable(fn):
            continue

        def noted(*args, _name=name, _fn=fn, **kwargs):
            calls.append(_name)
            return _fn(*args, **kwargs)
        monkeypatch.setattr(p, name, noted)
    own.seed_noise(0)
    env.detect_objects()                                 # the method's first image
    before = dict(own.RUN_STATS)
    log = _log(env, tmp_path)
    try:
        del calls[:]
        rec = log.snapshot('initial observation (phase 2-4)', with_view=True)
        rec_calls = list(calls)
        assert dict(own.RUN_STATS) == before == {'oracle_images': 1}
        monkeypatch.setattr(own_eye, 'no_trace', contextlib.nullcontext)   # the same look without it
        del calls[:]
        plain = log.snapshot('initial observation (phase 2-4)', with_view=True)
        plain_calls = list(calls)
        assert dict(own.RUN_STATS) == {'oracle_images': 2}
    finally:
        log.close()
        own.seed_noise(0)
    assert rec_calls == plain_calls and rec_calls.count('getCameraImage') == 1
    assert rec['view'] == plain['view'] == log._view(_render(env)[2])
    assert rec['objects'] == plain['objects']


def test_table_plane_is_fitted(env):
    rgb, buf, seg, view, proj = _render(env)
    S = own.segment(buf, rgb, view, proj, seg == env.objects['robot'].object_id,
                    env.table_surface_height)
    assert S.table_fitted
    assert abs(S.table_z - env.table_surface_height) < 0.002


# ----- no simulator below: synthetic clusters and a numpy-made image -----

RED = own.color_chroma([0.85, 0.20, 0.20])
BLUE = own.color_chroma([0.20, 0.35, 0.90])
GREEN = own.color_chroma([0.15, 0.75, 0.20])
TZ = 0.30


def _cluster(lo, hi, chroma=None, cut=False, n=5):
    """A box-shaped cluster: its points on a lattice through the box."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    g = [np.linspace(lo[k], hi[k], n) for k in range(3)]
    pts = np.array([[x, y, z] for x in g[0] for y in g[1] for z in g[2]])
    return own.Cluster(np.zeros(len(pts), int), np.zeros(len(pts), int), pts,
                       None if chroma is None else np.asarray(chroma, float), lo, hi, cut)


def _flat_scene(boxes, W=160, H=160, cam_z=1.3, robot=None):
    """A straight-down camera over a grey table at TZ; ``boxes``: (x0, x1,
    y0, y1, top z, rgb) flat tops; ``robot``: (pixel mask, z) a surface
    of the robot at that height.  Returns rgb, depth buffer, view, proj."""
    view = p.computeViewMatrix([0, 0, cam_z], [0, 0, TZ], [0, 1, 0])
    proj = p.computeProjectionMatrixFOV(60, W / H, 0.01, 10.0)

    def b(z):
        return (10.0 - 10.0 * 0.01 / (cam_z - z)) / (10.0 - 0.01)
    rr, cc = np.mgrid[0:H, 0:W]
    buf = np.full((H, W), b(TZ))
    rgb = np.full((H, W, 3), 200, np.uint8)
    for x0, x1, y0, y1, top, colour in boxes:
        pts = unproject_depth_pixels(rr.ravel(), cc.ravel(), np.full(H * W, b(top)),
                                     view, proj, W, H).reshape(H, W, 3)
        inside = ((pts[..., 0] >= x0) & (pts[..., 0] <= x1)
                  & (pts[..., 1] >= y0) & (pts[..., 1] <= y1))
        buf[inside] = b(top)
        rgb[inside] = colour
    if robot is not None:
        buf[robot[0]] = b(robot[1])
        rgb[robot[0]] = 40
    return rgb, buf, view, proj


def _stub_eye(models, reach):
    # No robot in this world: its numpy-made images hold no arm, so the self
    # filter finds no robot pixels.
    objs = {'plane': 0, 'table': 1, 'red': 5, 'blue': 6, 'green': 7}
    env = types.SimpleNamespace(
        objects={n: types.SimpleNamespace(object_id=i) for n, i in objs.items()},
        table_surface_height=TZ, client_id=None)
    eye = OwnEye(env)
    eye._models, eye.reach = models, reach
    return eye


def test_unnamed_clusters_and_slivers_are_unidentified_not_robot_or_table():
    eye = _stub_eye({'red': (RED, 0.04)}, {'red': float(np.hypot(0.04, 0.04))})
    rgb, buf, view, proj = _flat_scene([
        (-0.12, -0.08, -0.02, 0.02, TZ + 0.04, (217, 51, 51)),     # red: a model
        (0.06, 0.10, -0.02, 0.02, TZ + 0.04, (90, 90, 90)),        # grey: no model
        (0.0, 0.006, 0.10, 0.106, TZ + 0.03, (90, 90, 90))])       # a sliver
    lab = eye.label(rgb, buf, view, proj)
    ids = lambda m: set(np.unique(lab[m]).tolist())                # noqa: E731
    P = unproject_depth_pixels(*np.mgrid[0:160, 0:160].reshape(2, -1), buf.ravel(),
                               view, proj, 160, 160).reshape(160, 160, 3)
    up = P[..., 2] > TZ + 0.01
    assert ids(up & (P[..., 0] < 0)) == {5}
    assert ids(up & (P[..., 0] > 0.05)) == {UNIDENTIFIED}
    assert ids(up & (P[..., 1] > 0.09)) == {UNIDENTIFIED}
    # Table, the red model and the unidentified: nothing is painted as a
    # robot (-2 in a world without one) or as anything else.
    assert ids(np.ones_like(up)) == {1, 5, UNIDENTIFIED} and eye.stats['unnamed'] >= 1


def test_slivers_join_a_named_cluster_only_within_reach_and_join_distance():
    eye = _stub_eye({}, {})
    out = np.full((1, 8), 1, dtype=np.int32)
    named = np.zeros((1, 8), bool)
    out[0, 0], named[0, 0] = 5, True
    rest = np.zeros((1, 8), bool)
    rest[0, [1, 2, 5]] = True
    P = np.zeros((1, 8, 3))
    P[0, :, 0] = np.arange(8) * 0.004
    P[0, 2, 2] = 0.02                                   # a 2 cm step: another surface
    eye._slivers(out, named, rest, P)
    assert out[0, 1] == 5                               # 1 px and 4 mm away: joins
    assert out[0, 2] == UNIDENTIFIED                    # within reach, beyond the join distance
    assert out[0, 5] == UNIDENTIFIED                    # 5 px away: beyond reach


def test_a_cluster_is_cut_by_the_image_edge_and_by_a_nearer_surface():
    W = H = 160
    strip = np.zeros((H, W), bool)
    strip[:, 68:72] = True                              # the arm, 30 cm above the red box's middle
    rgb, buf, view, proj = _flat_scene([
        (-0.12, -0.04, -0.02, 0.02, TZ + 0.04, (217, 51, 51)),     # half under the arm
        (0.06, 0.10, -0.02, 0.02, TZ + 0.04, (51, 51, 217)),       # alone
        (0.40, 0.70, -0.02, 0.02, TZ + 0.04, (51, 200, 51))],      # past the image edge
        robot=(strip, TZ + 0.30))
    S = own.segment(buf, rgb, view, proj, strip, TZ)
    by_colour = {int(np.argmax(c.chroma)): c.cut for c in S.clusters}
    assert by_colour == {0: True, 2: False, 1: True}


def test_table_fit_is_open3d_seeded_and_refuses_a_tilted_plane(capsys):
    rng = np.random.default_rng(0)
    xy = rng.uniform(-0.4, 0.4, (4000, 2))
    flat = np.column_stack([xy, TZ + rng.normal(0, 0.001, 4000)])
    ok = np.ones(4000, bool)
    a = own._fit_table(flat, ok, TZ, 7)
    b = own._fit_table(flat, ok, TZ, 7)
    # Open3D's RANSAC runs in threads: one seed gives the same plane to
    # about 1e-5 here, not bit for bit.
    assert a is not None and np.allclose(a[0], b[0], atol=1e-3) and abs(a[1] - b[1]) < 1e-4
    assert abs(a[1] / a[0][2] - TZ) < 0.002
    tilted = np.column_stack([xy, TZ + 0.18 * xy[:, 0]])         # about 10 degrees
    assert own._fit_table(tilted, ok, TZ, 7) is None
    W = H = 40
    view = p.computeViewMatrix([0, 0, 1.3], [0, 0, TZ], [0, 1, 0])
    proj = p.computeProjectionMatrixFOV(60, 1.0, 0.01, 10.0)
    S = own.segment(np.ones((H, W)), np.zeros((H, W, 3), np.uint8), view, proj,
                    np.zeros((H, W), bool), TZ)
    assert not S.table_fitted and abs(S.table_z - TZ) < 1e-9
    assert 'no table plane in this image' in capsys.readouterr().out


def test_components_partition():
    valid = np.array([[1, 1, 0, 1], [0, 1, 0, 1], [1, 0, 0, 1]], bool)
    jr = valid[:, :-1] & valid[:, 1:]
    jd = valid[:-1, :] & valid[1:, :]
    lab = own._components(valid, jr, jd)
    assert (lab[~valid] == -1).all()
    assert lab[0, 0] == lab[0, 1] == lab[1, 1]
    assert lab[0, 3] == lab[1, 3] == lab[2, 3] != lab[0, 0]
    assert len({lab[0, 0], lab[0, 3], lab[2, 0]}) == 3


def test_naming_rules():
    # Two blue models (4 cm and 12 cm tall), one red, one green (held).
    models = {'t': (RED, 0.04), 'a': (BLUE, 0.04), 'b': (BLUE, 0.12), 'h': (GREEN, 0.04)}
    known = {'a': (np.array([0.0, 0.0, 0.3]), np.array([0.04, 0.04, 0.34]))}
    c_red = _cluster([0.3, 0.0, 0.3], [0.34, 0.04, 0.34], RED)
    c_known = _cluster([0.01, 0.0, 0.3], [0.05, 0.04, 0.34], BLUE)   # moved 1 cm
    c_tall = _cluster([0.6, 0.0, 0.3], [0.64, 0.04, 0.42], BLUE)     # 12 cm top
    c_held = _cluster([0.2, 0.2, 0.5], [0.24, 0.24, 0.54], GREEN)
    c_grey = _cluster([0.8, 0.0, 0.3], [0.84, 0.04, 0.34], [1 / 3, 1 / 3, 1 / 3])
    out = own.associate([c_red, c_known, c_tall, c_held, c_grey], models, known,
                        'h', np.array([0.22, 0.22, 0.53]), 0.30)
    got = {id(c): (n, r) for c, n, r in out}
    assert got[id(c_held)] == ('h', 'held')
    assert got[id(c_red)] == ('t', 'model')          # one model has its color
    assert got[id(c_known)] == ('a', 'known')        # shared color: the belief's box
    assert got[id(c_tall)] == ('b', 'height')        # shared color: the height
    assert got[id(c_grey)] == (None, 'unnamed')


def _name(c, models, known=None, held=None, grasp=None, reach=None):
    return own.associate([c], models, known or {}, held, grasp, TZ, reach)[0][1:]


def test_the_held_rule_asks_for_the_held_color():
    models = {'block': (BLUE, 0.12), 'h': (GREEN, 0.04)}
    grasp = np.array([0.20, 0.03, TZ + 0.085])
    blue = _cluster([0.23, 0.0, TZ + 0.004], [0.29, 0.06, TZ + 0.12], BLUE)   # a face 3 cm away
    green = _cluster([0.18, 0.01, TZ + 0.06], [0.22, 0.05, TZ + 0.10], GREEN)
    assert _name(blue, models, held='h', grasp=grasp) == ('block', 'model')
    assert _name(green, models, held='h', grasp=grasp) == ('h', 'held')
    # The held model's color away from the hand: it may have slipped out.
    far = _cluster([0.5, 0.0, TZ + 0.004], [0.54, 0.04, TZ + 0.04], GREEN)
    assert _name(far, models, held='h', grasp=grasp) == (None, 'unnamed')


RED_PAIR = {'block': (RED, 0.148), 'tgt': (RED, 0.035)}
REACH = {'block': float(np.hypot(0.06, 0.06)), 'tgt': float(np.hypot(0.04, 0.04))}
BLOCK = (np.array([0.30, 0.0, TZ]), np.array([0.36, 0.06, TZ + 0.148]))


def test_red_pair_a_cut_low_piece_has_no_height_to_name_it_by():
    piece = _cluster([0.30, 0.0, TZ + 0.004], [0.36, 0.06, TZ + 0.035], RED, cut=True)
    assert _name(piece, RED_PAIR, reach=REACH) == (None, 'cut')
    assert _name(piece, RED_PAIR, {'block': BLOCK}, reach=REACH) == ('block', 'known')
    whole = _cluster([0.30, 0.0, TZ + 0.004], [0.34, 0.04, TZ + 0.035], RED)
    assert _name(whole, RED_PAIR, reach=REACH) == ('tgt', 'height')


def test_red_pair_the_target_beside_the_believed_block_is_the_target():
    tgt = _cluster([0.31, 0.075, TZ + 0.004], [0.35, 0.115, TZ + 0.035], RED)  # 1.5 cm behind
    assert _name(tgt, RED_PAIR, {'block': BLOCK}, reach=REACH) == ('tgt', 'height')
    assert _name(tgt, RED_PAIR, {'block': BLOCK}) == ('block', 'known')    # without the footprint
    moved = _cluster([0.31, 0.0, TZ + 0.004], [0.37, 0.06, TZ + 0.148], RED)
    assert _name(moved, RED_PAIR, {'block': BLOCK}, reach=REACH) == ('block', 'known')


def test_red_pair_a_moved_target_keeps_its_name_by_its_height():
    # The belief holds only the small target, 15 cm from where it now
    # stands; the block was never seen.  The whole cluster's top is 4 cm.
    moved = _cluster([0.45, 0.0, TZ + 0.004], [0.49, 0.04, TZ + 0.04], RED)
    believed = {'tgt': (np.array([0.30, 0.0, TZ]), np.array([0.34, 0.04, TZ + 0.035]))}
    assert _name(moved, RED_PAIR, believed, reach=REACH) == ('tgt', 'height')


def test_red_pair_while_the_block_is_held():
    grasp = np.array([0.0, 0.0, TZ + 0.3])
    tall = _cluster([0.5, 0.0, TZ + 0.004], [0.56, 0.06, TZ + 0.14], RED)   # the block, slipped
    low = _cluster([0.5, 0.2, TZ + 0.004], [0.54, 0.24, TZ + 0.035], RED)   # the target
    assert _name(tall, RED_PAIR, {'block': BLOCK}, 'block', grasp, REACH) == (None, 'unnamed')
    assert _name(low, RED_PAIR, {'block': BLOCK}, 'block', grasp, REACH) == ('tgt', 'height')


def test_red_pair_a_cut_low_piece_wider_than_the_target_is_the_block():
    """E: size in naming.  A low piece of the tall block, cut by the arm,
    8 cm wide: wider than the small target's footprint diagonal (5.7 cm)
    plus JOIN_DIST, so only the block fits it, even before the block is
    believed.  Without the footprint it stays unnamed (the 'cut' rule)."""
    wide = _cluster([0.30, 0.0, TZ + 0.004], [0.38, 0.06, TZ + 0.035], RED, cut=True)
    assert _name(wide, RED_PAIR, reach=REACH) == ('block', 'height')
    assert _name(wide, RED_PAIR) == (None, 'cut')
    # 6 cm wide fits the target's footprint diagonal: still nothing names it.
    narrow = _cluster([0.30, 0.0, TZ + 0.004], [0.36, 0.06, TZ + 0.035], RED, cut=True)
    assert _name(narrow, RED_PAIR, reach=REACH) == (None, 'cut')


def test_the_summary_says_what_the_images_used():
    from console.run_logger import _own_seg_stats
    own.seed_noise(0)
    try:
        bridge = types.SimpleNamespace(OWN_SEGMENTATION=False)
        own_eye.perceive(bridge, None, np.ones((2, 2)), np.zeros((2, 2), int), None, None, 0.01, 10.0)
        s = _own_seg_stats()
        assert s['mode'] == 'oracle (env opts out)' and 'oracle_images' not in s
        own.RUN_STATS.clear()
        assert _own_seg_stats()['mode'] == 'own'
        own.RUN_STATS['images'] += 1
        assert _own_seg_stats()['mode'] == 'own'
    finally:
        own.seed_noise(0)


def test_a_sense_and_a_look_do_not_see_through_an_unidentified_surface():
    from acting.execution import sense_shadow_from_render
    from sensing.look_action import _hidden
    W = H = 64
    view = p.computeViewMatrix([0, -0.5, 0.9], [0, 0, TZ], [0, 0, 1])
    proj = p.computeProjectionMatrixFOV(60, 1.0, 0.01, 10.0)
    region = types.SimpleNamespace(min_corner=np.array([-0.03, -0.03, TZ]),
                                   max_corner=np.array([0.03, 0.03, TZ + 0.06]))
    near = np.full((H, W), 0.05)                       # a surface 5 cm in front of the camera
    seen = {}
    for name, label in (('unidentified', UNIDENTIFIED), ('table', 1)):
        seg = np.full((H, W), label)
        seen[name] = sense_shadow_from_render(region, 99, near, seg, view, proj,
                                              occluder_pybullet_ids=[], robot_id=2,
                                              support_body_ids=[1])[0]
        seen[name + '_look'] = _hidden(region, (near, seg, view, proj), [], {}, 2)[0]
    assert seen['unidentified'] == 'still_blocked' and seen['table'] == 'clear_but_empty'
    assert seen['unidentified_look'] == 1.0 and seen['table_look'] == 0.0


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


# ----- the twin rule (10 Dec 2026): own_segmentation.twins and the
# ----- task's setup, test_full_pipeline.choose_target_and_goal

BLUE_RGB = [0.20, 0.35, 0.90]


def _model(rgb, sides):
    return own.color_chroma(rgb), sides


def test_twins_are_one_color_and_every_side_within_the_join_distance():
    models = {'a': _model(BLUE_RGB, (0.040, 0.050, 0.040)),
              'b': _model([0.22, 0.35, 0.90], (0.049, 0.041, 0.045)),   # turned, 5 mm taller
              'c': _model(BLUE_RGB, (0.040, 0.050, 0.052)),             # 1.2 cm taller than a
              'd': _model([0.85, 0.20, 0.20], (0.040, 0.050, 0.040)),   # another color
              'e': _model(BLUE_RGB, None)}                              # no size
    assert own.same_color(models['a'][0], models['b'][0])              # associate's color test
    assert own.twins(models) == {'a': ['b'], 'b': ['a', 'c'], 'c': ['b'], 'd': [], 'e': []}


def _scene_models(cfg):
    """The object models of a scene description: color and full size."""
    return {s.name: (own.color_chroma(s.color), s.full_extents)
            for s in list(cfg.occluders) + list(cfg.targets)}


@pytest.mark.parametrize('blocks, seed, pair', [
    (10, 34551, ('blue_object_2', 'blue_object_3')),
    (9, 34624, ('orange_object_2', 'orange_object_3'))])
def test_the_twins_of_two_scenes_of_the_generator(blocks, seed, pair):
    cfg = random_pairs_scene(n_occluders=blocks, extra_distractors=0, seed=seed)
    twins = own.twins(_scene_models(cfg))
    a, b = pair
    assert twins[a] == [b] and twins[b] == [a]
    # A block and a target of one color are never twins (the block is taller).
    assert not [(o.name, t.name) for o in cfg.occluders for t in cfg.targets if t.name in twins[o.name]]


def test_the_eye_gives_the_twins_of_the_environments_models():
    """OwnEye.twins reads the models as models() does (the visual shape's
    color, the model size): the scene description's twins.  The world holds
    the twin pair of a generator scene and one more of its objects, at given
    places (the env cannot place the scene's ten blocks on the table)."""
    cfg = random_pairs_scene(n_occluders=10, extra_distractors=0, seed=34551)
    keep = ('blue_object_2', 'blue_object_3', cfg.targets[0].name)
    occ = [s for s in cfg.occluders if s.name in keep]
    tgt = [s for s in cfg.targets if s.name in keep]
    xy = iter([[0.05, -0.15], [0.05, 0.15], [0.20, 0.0]])
    small = SceneConfig(occluders=occ, targets=tgt, occluder_positions=[next(xy) for _ in occ],
                        target_positions=[next(xy) for _ in tgt], seed=0)
    env = BoxelTestEnv(gui=False, scene_config=small)
    try:
        twins = OwnEye(env).twins()
        assert twins == own.twins(_scene_models(small))
        assert twins['blue_object_2'] == ['blue_object_3'] and twins['blue_object_3'] == ['blue_object_2']
    finally:
        env.close()


PIPELINE = ROOT / 'test_full_pipeline.py'


def _setup_function(rng):
    """choose_target_and_goal and the two tray-stack helpers it calls,
    compiled from the source, with ``rng`` as the file's ``random`` and
    stand-ins for the simulator side of the oracle phases."""
    tree = ast.parse(PIPELINE.read_text(encoding='utf-8'))
    fns = [n for n in tree.body if isinstance(n, ast.FunctionDef)
           and n.name in ('choose_target_and_goal', 'tray_stack_roles', 'tray_stack_pick')]
    names = {'np': np, 'sys': sys, 'Dict': typing.Dict, 'random': rng, 'EARLY_FALSE': EARLY_FALSE,
             'p': types.SimpleNamespace(getAABB=lambda body: ((0.0, 0.0, 0.0), (0.1, 0.1, 0.1))),
             'arm_eye': types.SimpleNamespace(following=lambda env: False),
             'build_stack_goal': build_stack_goal}
    exec(compile(ast.Module(body=fns, type_ignores=[]), str(PIPELINE), 'exec'), names)
    return names['choose_target_and_goal']


def _task_world(targets, hidden=(), twins=None, opts_out=False):
    """A stand-in world for the task's setup: its targets, the ones the
    oracle phases call hidden, the eye's twins, an environment that opts out
    of the own segmentation (as the find_dice bridge does) or not."""
    objs = {n: types.SimpleNamespace(object_id=i, is_occluder=False, is_tray=False,
                                     position=(0.0, 0.0, 0.0))
            for i, n in enumerate(targets, start=5)}
    env = types.SimpleNamespace(
        objects=objs, closed=0,
        oracle_detect_objects=lambda: ([t for t in targets if t not in hidden], {}),
        _own_eye=types.SimpleNamespace(twins=lambda: {n: list((twins or {}).get(n, []))
                                                      for n in targets}))
    env.close = lambda: setattr(env, 'closed', env.closed + 1)
    if opts_out:
        env.OWN_SEGMENTATION = False
    boxels = {n: types.SimpleNamespace(object_name=n, id='boxel_' + n) for n in targets}
    st = types.SimpleNamespace(
        opts=types.SimpleNamespace(oracle_phases=True, goal_kind='holding', stack_height=2),
        setup=types.SimpleNamespace(target_name=None, shadows=[], registry=types.SimpleNamespace(
            boxels=boxels, get_boxel=lambda n: boxels.get(n))))
    return env, st


TARGETS = ['t1', 't2', 't3', 't4']
TWIN_PAIR = {'t2': ['t4'], 't4': ['t2']}


@pytest.mark.parametrize('hidden', [(), ('t2', 't4')], ids=['none hidden', 'two hidden'])
def test_without_twins_the_draw_is_what_it_was(hidden, capsys):
    """D.1: no twins in the scene: the list and the draw are today's."""
    for seed in range(6):
        env, st = _task_world(TARGETS, hidden)
        assert _setup_function(random.Random(seed))(st, env) is None
        assert st.setup.target_name == random.Random(seed).choice(list(hidden) or TARGETS)
        assert st.setup.goal == ('holding', st.setup.target_name) and env.closed == 0
    assert 'REFUSED' not in capsys.readouterr().err


def test_an_environment_that_opts_out_draws_as_before_among_twins():
    """D: the find_dice bridge's way: nothing changes, twins or not."""
    for seed in range(6):
        env, st = _task_world(TARGETS, ('t2', 't4'), TWIN_PAIR, opts_out=True)
        assert _setup_function(random.Random(seed))(st, env) is None
        assert st.setup.target_name == random.Random(seed).choice(['t2', 't4'])


@pytest.mark.parametrize('hidden', [(), TARGETS], ids=['none hidden', 'all hidden'])
def test_the_draw_names_only_targets_without_a_twin(hidden, capsys):
    """D.1: both draws choose among the targets without a twin, in the same
    order, with the same random.choice."""
    for seed in range(6):
        env, st = _task_world(TARGETS, hidden, TWIN_PAIR)
        assert _setup_function(random.Random(seed))(st, env) is None
        assert st.setup.target_name == random.Random(seed).choice(['t1', 't3'])
    assert 'REFUSED' not in capsys.readouterr().err


def _refusal(capsys):
    (line,) = capsys.readouterr().err.strip().splitlines()
    assert line.startswith('REFUSED at setup: ')
    assert line.endswith('the same colour and every side within 1 cm, so the segmentation '
                         'cannot tell them apart.')
    return line


def test_a_goal_object_named_by_the_caller_with_a_twin_is_refused(capsys):
    """D.2 (a)."""
    env, st = _task_world(TARGETS, (), TWIN_PAIR)
    st.setup.target_name = 't4'
    assert _setup_function(random.Random(0))(st, env) is EARLY_FALSE and env.closed == 1
    assert 'a goal object has a twin (t4: t2)' in _refusal(capsys)
    env, st = _task_world(TARGETS, (), TWIN_PAIR)
    st.setup.target_name = 't3'
    assert _setup_function(random.Random(0))(st, env) is None and env.closed == 0


@pytest.mark.parametrize('targets, hidden', [(['t1', 't2', 't4'], ('t2', 't4')), (['t2', 't4'], ())],
                         ids=['the hidden draw', 'the draw among all'])
def test_a_draw_without_a_target_without_a_twin_is_refused(targets, hidden, capsys):
    """D.2 (b)."""
    env, st = _task_world(targets, hidden, TWIN_PAIR)
    assert _setup_function(random.Random(0))(st, env) is EARLY_FALSE and env.closed == 1
    assert 'the draw may name has a twin (t2: t4; t4: t2)' in _refusal(capsys)
    assert st.setup.target_name is None


def test_a_stack_goal_that_names_an_object_with_a_twin_is_refused(capsys):
    """D.2 (c), the stack goal: its objects chosen as always, then judged."""
    env, st = _task_world(['t2', 't4'], (), TWIN_PAIR)
    st.opts.goal_kind = 'stack'
    assert _setup_function(random.Random(0))(st, env) is EARLY_FALSE and env.closed == 1
    assert 'a goal object has a twin (t2: t4; t4: t2)' in _refusal(capsys)


def test_a_tray_stack_goal_that_names_an_object_with_a_twin_is_refused(capsys):
    """D.2 (c), the tray-stack goal: the base is drawn among the cubes the
    first image registered, here the two twins."""
    env, st = _task_world(TARGETS, (), TWIN_PAIR)
    env.objects['tray'] = types.SimpleNamespace(object_id=20, is_occluder=False, is_tray=True,
                                                position=(0.0, 0.0, 0.0))
    env.scene_config = types.SimpleNamespace(
        targets=[types.SimpleNamespace(name=n) for n in TARGETS], n_hidden_targets=1)
    st.setup.registry.get_boxel = lambda n: object() if n in ('t2', 't4') else None
    st.opts.goal_kind = 'find-and-tray-stack'
    assert _setup_function(random.Random(0))(st, env) is EARLY_FALSE and env.closed == 1
    line = _refusal(capsys)
    assert 'a goal object has a twin (' in line and ('t2: t4' in line or 't4: t2' in line)
