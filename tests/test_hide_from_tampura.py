"""SceneConfig.hide_from = "arm" against TAMPURA's own robot: the start joints
are their home configuration and the point our forward kinematics gives is
where their camera_frame link stands.  Needs TAMPURA's venv
(tampura_environments, pybullet); under any other interpreter the module is
skipped:

  PYTHONPATH=<this checkout> /root/tampura-work/.venv/bin/python -m pytest \\
      tests/test_hide_from_tampura.py
"""
import os
import sys

import numpy as np
import pytest

pytest.importorskip('tampura_environments.panda_utils.robot')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import tampura_environments.panda_utils.pb_utils as pbu  # noqa: E402
from tampura_environments.panda_utils.robot import (ARM_GROUP, CAMERA_FRAME,  # noqa: E402
                                                    DEFAULT_ARM_POS)

import boxel_env  # noqa: E402
import robot_utils  # noqa: E402
from tampura_on_sb import sb_robot, sb_scene  # noqa: E402


def test_the_start_joints_are_tampuras_home_configuration():
    assert tuple(float(v) for v in DEFAULT_ARM_POS) == robot_utils.ARM_CAMERA_START_JOINTS


def test_our_point_is_where_their_camera_frame_link_stands():
    # theirs: their Panda at our base pose (the mirror's frame), arm at home
    eye0, tgt0 = boxel_env._DEFAULT_SEMANTIC_EYE, boxel_env._DEFAULT_SEMANTIC_TARGET
    robot, client = sb_robot.setup_sb_robot(
        False, sb_robot.camera_pose_from(sb_scene.shifted(eye0), sb_scene.shifted(tgt0)),
        sb_robot.camera_matrix_for(60.0, 640, 480),
        (sb_scene.shifted(sb_scene.OUR_ROBOT_BASE), (0, 0, 0, 1)), camera_mode='hand')
    try:
        pbu.set_joint_positions(robot, robot.get_group_joints(ARM_GROUP, client=client),
                                DEFAULT_ARM_POS, client=client)
        link = pbu.link_from_name(robot.body, CAMERA_FRAME, client=client)
        theirs = np.array(pbu.get_link_pose(robot.body, link, client=client)[0], dtype=float)
        theirs_in_our_frame = theirs - np.asarray(sb_scene.SHIFT, dtype=float)
    finally:
        client.disconnect()
    # ours: our Panda in our env, by forward kinematics on the plan twin
    env = boxel_env.BoxelTestEnv(gui=False, scene_config=boxel_env.SceneConfig(
        occluders=[], targets=[], seed=0))
    try:
        ours = robot_utils.arm_camera_start_eye(env.plan_robot_id, env.plan_client_id)
    finally:
        env.close()
    assert np.allclose(ours, theirs_in_our_frame, atol=1e-6), (ours, theirs_in_our_frame)
