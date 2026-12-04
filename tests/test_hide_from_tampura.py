"""Our arm camera against TAMPURA's own hand camera, on their robot: at their
home joints and at the start joints of our table (the level start pose, where
both arms of the comparison on our table start), the point and the viewing
direction our forward kinematics gives are where their camera_frame link
stands.  Needs TAMPURA's venv (tampura_environments, pybullet); under any
other interpreter the module is skipped:

  PYTHONPATH=<this checkout> /root/tampura-work/.venv/bin/python -m pytest \\
      tests/test_hide_from_tampura.py
"""
import os
import sys

import numpy as np
import pybullet as p
import pytest
from scipy.spatial.transform import Rotation as R

pytest.importorskip('tampura_environments.panda_utils.robot')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import tampura_environments.panda_utils.pb_utils as pbu  # noqa: E402
from tampura_environments.panda_utils.robot import (ARM_GROUP, CAMERA_FRAME,  # noqa: E402
                                                    DEFAULT_ARM_POS)

from sensing import arm_eye  # noqa: E402
from tampura_on_sb import sb_robot, sb_scene  # noqa: E402
from world import boxel_env  # noqa: E402
from world import hide_from as hide_rule  # noqa: E402
from world.world_scenes import random_pairs_scene  # noqa: E402


@pytest.fixture(autouse=True)
def no_world_left_open():
    assert not any(p.isConnected(c) for c in range(8))
    yield
    for c in range(32):
        if p.isConnected(c):
            p.disconnect(c)


def test_their_home_joints_are_the_ones_our_code_keeps_as_a_literal():
    assert tuple(float(v) for v in DEFAULT_ARM_POS) == tuple(arm_eye.TAMPURA_HOME_JOINTS)


@pytest.mark.parametrize('name, joints', [('their home', tuple(DEFAULT_ARM_POS)),
                                          ('our table start', tuple(arm_eye.TABLE_START_JOINTS))])
def test_our_arm_camera_is_where_their_camera_frame_link_stands(name, joints):
    # theirs: their Panda at our base pose (the glue's frame)
    robot, client = sb_robot.setup_sb_robot(
        False, sb_robot.camera_pose_from(sb_scene.shifted((0.1, -0.8, 0.7)),
                                         sb_scene.shifted((0.1, 0.0, 0.5))),
        sb_robot.camera_matrix_for(60.0, 640, 480),
        (sb_scene.shifted(sb_scene.OUR_ROBOT_BASE), (0, 0, 0, 1)), camera_mode='hand')
    try:
        pbu.set_joint_positions(robot, robot.get_group_joints(ARM_GROUP, client=client),
                                list(joints), client=client)
        link = pbu.link_from_name(robot.body, CAMERA_FRAME, client=client)
        point, quat = pbu.get_link_pose(robot.body, link, client=client)
        assert np.allclose(robot.hand_camera.get_pose(client=client)[0], point)
        theirs_at = np.array(point, dtype=float) - np.asarray(sb_scene.SHIFT, dtype=float)
        theirs_axis = R.from_quat(quat).as_matrix()[:, 2]
    finally:
        client.disconnect()
    # ours: our Panda in our env, by forward kinematics on the plan twin
    env = boxel_env.BoxelTestEnv(gui=False, scene_config=random_pairs_scene(
        n_occluders=2, extra_distractors=0, seed=3))
    try:
        ours = hide_rule.arm_start_pose(env.plan_robot_id, env.plan_client_id, list(joints))
    finally:
        env.close()
    gap_mm = 1000.0 * float(np.linalg.norm(ours[:3, 3] - theirs_at))
    cos = float(np.clip(np.dot(ours[:3, 2] / np.linalg.norm(ours[:3, 2]), theirs_axis), -1.0, 1.0))
    gap_deg = float(np.degrees(np.arccos(cos)))
    print(f"start views at {name}: position gap {gap_mm:.4f} mm, optical axis gap {gap_deg:.4f} deg")
    assert gap_mm < 0.05, (name, ours[:3, 3], theirs_at)
    assert gap_deg < 0.01, (name, ours[:3, 2], theirs_axis)
