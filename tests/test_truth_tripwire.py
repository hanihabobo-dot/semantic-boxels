"""The truth tripwire (console/truth_tripwire.py): which code may ask the
simulator for the true state of the executing world.

Small worlds for the rules; then one whole episode of our table in strict
mode with the method's own segmentation (marked simulator: a minute or two).
"""
import ast
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pybullet as p
import pytest

from console import truth_tripwire as tw
from world.boxel_types import ObjectInfo

REPO = Path(__file__).resolve().parents[1]
ME = 'tests/test_truth_tripwire.py'
FIXED = ('plane', 'table', 'robot')


def _box(cid, pos, rgba):
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.03] * 3, physicsClientId=cid)
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.03] * 3, rgbaColor=rgba,
                              physicsClientId=cid)
    return p.createMultiBody(0.1, col, vis, pos, physicsClientId=cid)


@pytest.fixture
def world():
    """An executing world with the fixed scene, the robot and two task
    objects (each a small box), and a plan twin with one body."""
    real, twin = p.connect(p.DIRECT), p.connect(p.DIRECT)
    names = FIXED + ('red_object', 'blue_object')
    ids = {n: _box(real, [0.15 * k, 0.0, 0.03], [1, 0, 0, 1]) for k, n in enumerate(names)}
    env = SimpleNamespace(client_id=real, objects={
        n: ObjectInfo(i, n, np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]), np.full(3, 0.06),
                      True, False) for n, i in ids.items()})
    try:
        yield SimpleNamespace(env=env, real=real, twin=twin, ids=ids,
                              twin_body=_box(twin, [0.0, 0.0, 0.03], [0, 1, 0, 1]))
    finally:
        tw.disarm()
        p.disconnect(real)
        p.disconnect(twin)


def _pose(body, cid):
    return p.getBasePositionAndOrientation(body, physicsClientId=cid)


def _pose_for_the_log(body, cid):
    return p.getBasePositionAndOrientation(body, physicsClientId=cid), p.getAABB(body, physicsClientId=cid)


def _phase(body, cid):
    return _pose(body, cid)


def _render(cid):
    view = p.computeViewMatrix([0.3, -0.7, 0.4], [0.3, 0.0, 0.03], [0, 0, 1])
    proj = p.computeProjectionMatrixFOV(60.0, 4.0 / 3.0, 0.05, 3.0)
    return p.getCameraImage(64, 48, view, proj, renderer=p.ER_TINY_RENDERER, physicsClientId=cid)


def _record(info):
    return info.position


def test_off_wraps_nothing(world):
    raw = p.getAABB
    tw.arm(world.env, 'off')
    assert p.getAABB is raw and 'position' not in ObjectInfo.__dict__
    assert tw.summary() == {'mode': 'off'}


def test_an_undeclared_read_of_a_task_object_is_counted_and_in_strict_mode_an_error(world):
    tw.arm(world.env, 'count')
    _pose(world.ids['red_object'], world.real)
    got = tw.summary()
    assert got['mode'] == 'count' and got['declared'] == {} and got['open'] == {} and got['unlisted'] == 1
    (site,) = got['unlisted_sites']
    assert site.startswith(f"getBasePositionAndOrientation from {ME}:") and site.endswith("in _pose x1")
    tw.arm(world.env, 'strict')
    with pytest.raises(tw.TruthReadError, match=rf"getBasePositionAndOrientation from {ME}:\d+ in _pose"):
        _pose(world.ids['red_object'], world.real)
    assert tw.summary()['unlisted'] == 1          # recorded too, should the error be swallowed


def test_the_robot_the_fixed_scene_and_the_plan_twin_are_no_truth_reads(world):
    tw.arm(world.env, 'strict')
    for name in FIXED:
        _pose(world.ids[name], world.real)
    _pose(world.twin_body, world.twin)
    p.getContactPoints(bodyA=world.ids['robot'], bodyB=world.ids['table'], physicsClientId=world.real)
    assert tw.summary()['declared'] == {} and tw.summary()['unlisted'] == 0


def test_a_body_that_joins_the_scene_later_is_judged_and_a_tray_is_no_fixed_scene(world):
    tw.arm(world.env, 'count')
    tray = _box(world.real, [0.0, 0.4, 0.03], [0, 0, 1, 1])
    world.env.objects['tray'] = ObjectInfo(tray, 'tray', np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]),
                                           np.full(3, 0.06), True, False, is_tray=True)
    _pose(tray, world.real)
    _pose(world.ids['table'], world.real)
    got = tw.summary()
    assert got['unlisted'] == 1 and ' in _pose x1' in got['unlisted_sites'][0]


def test_a_known_truth_read_that_is_still_in_the_method_is_listed_apart(world, monkeypatch):
    monkeypatch.setitem(tw.SITES, (ME, '_pose'), {'pose': 'shadow_rays'})
    assert 'shadow_rays' in tw.OPEN
    tw.arm(world.env, 'strict')
    _pose(world.ids['red_object'], world.real)                 # declared, so no error
    got = tw.summary()
    assert got['declared'] == {} and got['open'] == {'shadow_rays': 1} and got['unlisted'] == 0


def test_a_contact_query_that_leaves_a_body_open_asks_about_every_body(world):
    tw.arm(world.env, 'count')
    p.getContactPoints(bodyA=world.ids['robot'], physicsClientId=world.real)
    p.getContactPoints(physicsClientId=world.real)
    assert tw.summary()['unlisted'] == 2


def test_a_declared_site_counts_under_its_label_for_its_kind_only(world, monkeypatch):
    monkeypatch.setitem(tw.SITES, (ME, '_pose_for_the_log'), {'pose': 'logs'})
    tw.arm(world.env, 'count')
    _pose_for_the_log(world.ids['red_object'], world.real)
    got = tw.summary(sites=True)
    assert got['declared'] == {'logs': 1}                  # the pose
    assert got['unlisted'] == 1 and ' in _pose_for_the_log' in got['unlisted_sites'][0]   # the box
    assert list(got['declared_sites']) == [f"logs: getBasePositionAndOrientation in {ME} _pose_for_the_log"]


def test_a_declared_context_covers_the_calls_below_it(world, monkeypatch):
    monkeypatch.setitem(tw.CONTEXTS, (ME, '_phase'), 'scene_construction')
    tw.arm(world.env, 'strict')
    _phase(world.ids['blue_object'], world.real)
    assert tw.summary()['declared'] == {'scene_construction': 1}
    with pytest.raises(tw.TruthReadError):
        _pose(world.ids['blue_object'], world.real)        # the same read outside the phase


def test_strict_leaves_no_id_mask_in_a_declared_render(world, monkeypatch):
    out = _render(world.real)
    raw = np.array(out[4])
    assert world.ids['robot'] in raw and world.ids['red_object'] in raw     # the camera sees both
    assert set(tw.MASK_POLICY.values()) == {'none'}
    for label in tw.MASK_POLICY:                               # camera, image_only, display
        monkeypatch.setitem(tw.SITES, (ME, '_render'), {'image': label})
        tw.arm(world.env, 'count')
        assert np.array_equal(np.array(_render(world.real)[4]), raw)   # count mode changes nothing
        assert tw.summary()['declared'] == {label: 1} and tw.summary()['open'] == {}
        tw.arm(world.env, 'strict')
        strict = _render(world.real)
        assert set(np.unique(np.array(strict[4]))) == {-1}     # no mask at all
        assert np.array_equal(np.array(strict[2]), np.array(out[2]))   # the color image stays
        assert np.array_equal(np.array(strict[3]), np.array(out[3]))   # and the depth image
        assert tw.summary()['declared'] == {label: 1} and tw.summary()['open'] == {}
    monkeypatch.delitem(tw.SITES, (ME, '_render'))
    tw.arm(world.env, 'strict')
    with pytest.raises(tw.TruthReadError, match="getCameraImage"):
        _render(world.real)                                    # a render from undeclared code
    assert np.array_equal(np.array(_render(world.twin)[4]) >= -1, np.ones((48, 64), dtype=bool))   # the twin's image


def test_the_records_of_true_poses_are_guarded(world, monkeypatch):
    red, table = world.env.objects['red_object'], world.env.objects['table']
    tw.arm(world.env, 'count')
    _record(red)
    _record(table)                                             # the fixed scene
    red.position = np.ones(3)                                  # a write passes
    got = tw.summary()
    assert got['unlisted'] == 1 and got['unlisted_sites'][0].startswith(f"ObjectInfo.position from {ME}:")
    tw.arm(world.env, 'strict')
    with pytest.raises(tw.TruthReadError, match="ObjectInfo.position"):
        _record(red)
    monkeypatch.setitem(tw.SITES, (ME, '_record'), {'record': 'logs'})
    tw.arm(world.env, 'strict')
    assert np.allclose(_record(red), 1.0)
    tw.disarm()
    assert 'position' not in ObjectInfo.__dict__ and np.allclose(red.position, 1.0)


def test_strict_refuses_an_environment_that_opts_out_and_count_names_its_mask_reads(world, monkeypatch):
    with pytest.raises(ValueError, match="needs an environment that uses the own segmentation"):
        tw.arm(world.env, 'strict', own_segmentation=False)
    monkeypatch.setitem(tw.SITES, (ME, '_render'), {'image': 'camera'})
    tw.arm(world.env, 'count', own_segmentation=False)
    assert world.ids['red_object'] in np.array(_render(world.real)[4])    # the whole mask
    assert tw.summary()['declared'] == {} and tw.summary()['open'] == {'id_mask': 1}


def test_the_self_filter_reads_joints_and_renders_in_a_client_of_its_own():
    """The own segmentation's self filter (world/own_eye.robot_pixels) reads
    the robot's joints on the executing client and renders the robot's model
    in a DIRECT client of its own: in strict mode no read of it is judged."""
    from world import own_eye
    from world.boxel_env import BoxelTestEnv
    env = BoxelTestEnv(gui=False)
    try:
        tw.arm(env, 'strict', own_segmentation=own_eye.uses_own(env))
        view = p.computeViewMatrix([1.25, 0.0, 0.55], [-0.4, 0.0, 0.50], [0, 0, 1])
        proj = p.computeProjectionMatrixFOV(60.0, 4.0 / 3.0, 0.01, 5.0)
        mine = own_eye.robot_pixels(env, np.ones((240, 320)), view, proj)
        got = tw.summary()
        assert mine.any()
        assert got['declared'] == {} and got['open'] == {} and got['unlisted'] == 0
    finally:
        tw.disarm()
        env.close()


def test_disarm_puts_pybullet_back(world):
    raw = {name: getattr(p, name) for name in tw._READS}
    tw.arm(world.env, 'strict')
    assert all(getattr(p, name) is not fn for name, fn in raw.items())
    tw.disarm()
    assert all(getattr(p, name) is fn for name, fn in raw.items())
    assert tw.summary()['mode'] == 'strict'                    # what ran stays readable


def _functions(path):
    """The functions and methods of a file, as the tripwire names them."""
    found = set()

    def walk(node, prefix):
        for child in ast.iter_child_nodes(node):
            if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)):
                found.add(prefix + child.name)
            elif isinstance(child, ast.ClassDef):
                walk(child, prefix + child.name + '.')
    walk(ast.parse(path.read_text(encoding='utf-8')), '')
    return found


def test_every_declared_place_exists_and_has_a_known_label():
    """A function that was renamed or deleted must not stay declared."""
    labels = set(tw.LABELS) | set(tw.OPEN)
    assert not set(tw.LABELS) & set(tw.OPEN) and set(tw.MASK_POLICY) <= labels
    for (path, func), label in list(tw.CONTEXTS.items()) + [
            (key, lab) for key, kinds in tw.SITES.items() for lab in kinds.values()]:
        assert (REPO / path).is_file(), path
        assert func == '*' or func in _functions(REPO / path), (path, func)
        assert label in labels, (path, func, label)
    assert all(kind in {k for k, _, _ in tw._READS.values()} | {'record'}
               for kinds in tw.SITES.values() for kind in kinds)


# What an episode writes relative to its working directory, the checkout: a
# run folder inside each of the first two, and the last two themselves.
_RUN_FOLDERS = ('logs', 'temp')
_RUN_FILES = ('statistics', 'boxel_data.json')


def _harvest(before, into):
    """Move what the episode wrote into the checkout to ``into``."""
    for name in _RUN_FOLDERS:
        for new in sorted(set(os.listdir(REPO / name)) - before[name]) if (REPO / name).is_dir() else ():
            (into / name).mkdir(exist_ok=True)
            shutil.move(str(REPO / name / new), str(into / name / new))
        if (REPO / name).is_dir() and not before[name] and not os.listdir(REPO / name):
            os.rmdir(REPO / name)
    for name in _RUN_FILES:
        if (REPO / name).exists():
            shutil.move(str(REPO / name), str(into / name))


@pytest.mark.simulator
def test_a_whole_episode_with_the_own_segmentation_reads_no_undeclared_truth(tmp_path):
    """Our table, the paper's setup, one instance the robot solves with a look
    and a pick, each pick closing on the object the plan named (the method
    takes the held object's name from the plan): in strict mode any truth
    read from undeclared code ends the run with an error that names the file
    and the line.  The record then holds the declared reads per label and no
    unlisted one.

    The episode runs in the checkout, as under the launcher (the pipeline
    writes its run folder relative to its working directory); what it wrote
    is moved to tmp_path afterwards.  Not for a checkout another episode is
    running in."""
    lib = os.environ.get('PDDLSTREAM_PATH')
    if not lib and not any((REPO / d / 'pddlstream_lib').is_dir() for d in ('', '..')):
        pytest.skip('no PDDLStream checkout (PDDLSTREAM_PATH)')
    left = [name for name in _RUN_FILES if (REPO / name).exists()]
    if left:
        pytest.skip(f"{left} of another run in the checkout: the episode would not start clean")
    before = {name: set(os.listdir(REPO / name)) if (REPO / name).is_dir() else set()
              for name in _RUN_FOLDERS}
    cmd = [sys.executable, str(REPO / 'test_full_pipeline.py'), '--no-gui',
           '--scene', 'random-pairs', '--seed', '33179', '--goal', 'holding', '--n-occluders', '1-4',
           '--look', 'boxel', '--eye', 'arm', '--interior-regions', 'on', '--hide-from', 'arm',
           '--grasp-width-outline', 'top', '--pick-blockers', 'off',
           '--no-telemetry', '--truth-tripwire', 'strict']
    try:
        done = subprocess.run(cmd, cwd=REPO, env=dict(os.environ, PYTHONHASHSEED='0'),
                              capture_output=True, text=True, timeout=900)
    finally:
        _harvest(before, tmp_path)
    tail = (done.stdout[-3000:], done.stderr[-3000:])
    assert 'TruthReadError' not in done.stdout + done.stderr, tail
    assert done.returncode == 0, tail                          # the episode succeeded
    (record,) = tmp_path.glob('logs/*/timing_summary.json')
    summary = json.loads(record.read_text(encoding='utf-8'))
    reads = summary['truth_reads']
    assert summary['run_config']['truth_tripwire'] == 'strict' and reads['mode'] == 'strict'
    assert reads['unlisted'] == 0 and reads['unlisted_sites'] == []
    # The oracle reads still in the method, by name; nothing else may be open.
    # shadow_rays: until the rays are cast in the robot's own model of the
    # world.  The robot's camera: its color and depth image, no id mask.
    assert set(reads['open']) <= {'shadow_rays'}
    assert reads['declared'].get('camera', 0) >= 1
    # the episode went through a plan, a look and a pick (the holding goal was reached)
    assert summary['success'] is True and summary['plan_count'] >= 1
    assert summary['m8']['n_look_actions'] >= 1
    assert summary['own_segmentation']['images'] >= 2
