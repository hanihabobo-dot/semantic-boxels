"""The glue's scene loader and the scene family (tampura_on_sb.sb_scene.
load_sb_scene, hide_from): 'fixed', the default, hides from our env's own
camera; 'arm' is the scene our own runs build (`run boxels`, --hide-from arm),
read as our driver has it at its first image: the arm at its start joints,
the 50 settle steps, the env's camera the arm camera at that start.

No window, no episode, no planner; TAMPURA is not imported (it runs in arm O's
venv and in arm T's).
"""
import random

import numpy as np
import pybullet as p
import pytest

from sensing import arm_eye
from tampura_on_sb import sb_scene
from world import boxel_env
from world import hide_from as hide_rule
from world.world_scenes import random_pairs_scene


@pytest.fixture(autouse=True)
def no_world_left_open():
    """The generator casts its rays on PyBullet's default client (0)."""
    assert not any(p.isConnected(c) for c in range(8))
    yield
    for c in range(32):
        if p.isConnected(c):
            p.disconnect(c)


def as_rows(scene):
    return [(o.name, o.role, o.extents, o.position, o.orientation, o.visible)
            for o in scene.objects]


def test_the_default_is_the_family_hidden_from_the_envs_own_camera():
    a = sb_scene.load_sb_scene(seed=3)
    b = sb_scene.load_sb_scene(seed=3, hide_from='fixed')
    assert a.hide_from == 'fixed' and b.hide_from == 'fixed'
    assert as_rows(a) == as_rows(b)
    assert (a.target, a.target_source, a.hidden, a.notes) == \
           (b.target, b.target_source, b.hidden, b.notes)
    assert a.target in a.hidden
    assert a.start_joints is None and a.arm_camera_pose is None      # the arm family's alone


def test_the_arm_family_is_read_as_our_driver_has_it_at_its_first_image():
    scene = sb_scene.load_sb_scene(seed=3, hide_from='arm')
    assert scene.hide_from == 'arm'
    assert scene.start_joints == [float(q) for q in arm_eye.TABLE_START_JOINTS]
    # the same by hand, in the driver's order (world/world_setup.py, build_world)
    cfg = random_pairs_scene(n_occluders=2, extra_distractors=0, seed=3)
    cfg.hide_from = 'arm'
    cfg.hide_from_joints = None
    env = boxel_env.BoxelTestEnv(gui=False, scene_config=cfg)
    try:
        arm_eye.place_arm(env, hide_rule.start_joints(cfg))
        for _ in range(50):
            env.step_simulation()
        env.update_object_positions()
        view = arm_eye.use_start_view(env)
        visible, poses = env.oracle_detect_objects()
        seg = np.asarray(env.detect_objects()[3])
        pixels = {name: int(np.sum(seg == env.objects[name].object_id)) for name in poses}
    finally:
        env.close()
    for o in scene.objects:
        assert np.allclose(o.position, poses[o.name][0], atol=1e-9), o.name
        assert np.allclose(o.orientation, poses[o.name][1], atol=1e-9), o.name
        assert o.visible == (o.name in visible), o.name
    assert np.allclose(scene.arm_camera_pose, np.asarray(view['camera_pose']), atol=1e-12)
    assert scene.hidden_by_generator == [s.name for s in cfg.targets[:int(cfg.n_hidden_targets)]]
    assert scene.target in scene.hidden_by_generator
    assert scene.our_first_pixels == pixels
    assert any('arm camera' in n for n in scene.notes)


@pytest.mark.parametrize('seed', [3, 197, 198])
def test_no_hidden_target_has_a_pixel_in_our_first_image(seed):
    scene = sb_scene.load_sb_scene(seed=seed, hide_from='arm')
    assert scene.hidden_by_generator and set(scene.hidden_by_generator) <= set(scene.our_first_pixels)
    assert [scene.our_first_pixels[t] for t in scene.hidden_by_generator] == \
        [0] * len(scene.hidden_by_generator)
    assert scene.hidden == scene.hidden_by_generator        # the ray oracle agrees from that view


def test_with_two_hidden_targets_the_goal_is_the_replica_of_our_drivers_draw():
    scene = sb_scene.load_sb_scene(seed=197, hide_from='arm')
    assert scene.hidden_by_generator == ['orange_object', 'blue_object']
    assert scene.replica_target == sb_scene.sb_draw(197, scene.hidden_by_generator) == 'orange_object'
    assert (scene.target, scene.target_source) == ('orange_object', 'replicated_draw')


def test_a_given_target_is_taken_and_the_replica_stays_beside_it():
    scene = sb_scene.load_sb_scene(seed=197, hide_from='arm', target='blue_object')
    assert (scene.target, scene.target_source, scene.replica_target) == \
        ('blue_object', 'given', 'orange_object')
    assert any('not the replica draw' in n for n in scene.notes)
    assert scene.categories().count('dice') == 1
    assert scene.categories()[scene.index('blue_object')] == 'dice'
    with pytest.raises(ValueError, match='not a target'):
        sb_scene.load_sb_scene(seed=197, hide_from='arm', target='red_object')


def test_with_one_hidden_target_that_target_is_the_goal():
    scene = sb_scene.load_sb_scene(seed=198, hide_from='arm')
    assert scene.hidden_by_generator == ['orange_object']
    assert (scene.target, scene.target_source, scene.replica_target) == \
        ('orange_object', 'only_hidden', 'orange_object')


def test_the_callers_random_streams_are_left_alone_with_arm():
    random.seed(11)
    np.random.seed(11)
    want = (random.random(), float(np.random.rand()))
    random.seed(11)
    np.random.seed(11)
    sb_scene.load_sb_scene(seed=3, hide_from='arm')
    assert (random.random(), float(np.random.rand())) == want
