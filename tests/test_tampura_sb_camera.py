"""tampura_on_sb/sb_robot.py: which camera renders (config `sb_camera`; `hand` is
Hani's pick D2 a).  Needs TAMPURA's venv (tampura_environments, pybullet); under any
other interpreter the module is skipped:

  PYTHONPATH=<this checkout> /root/tampura-work/.venv/bin/python -m pytest \\
      tests/test_tampura_sb_camera.py
"""
import os
import sys

import numpy as np
import pytest

pytest.importorskip('tampura_environments.panda_utils.robot')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import tampura_environments.panda_utils.pb_utils as pbu  # noqa: E402
from tampura_environments.panda_utils.robot import (ARM_GROUP, CAMERA_FRAME,  # noqa: E402
                                                    CAMERA_MATRIX, DEFAULT_ARM_POS)

from tampura_on_sb import sb_robot  # noqa: E402

FOV = 60.0                                       # our camera's vertical fov
EYE, TARGET = (0.5, -0.8, 0.4), (0.5, 0.0, 0.2)
BASE = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
F_FIXED = 240.0 / np.tan(np.radians(FOV) / 2)    # our focal length in pixels (415.7)
F_HAND = float(CAMERA_MATRIX[0, 0])              # TAMPURA's hand camera (525.0)


def make(mode):
    matrix = sb_robot.camera_matrix_for(FOV, 640, 480)
    pose = sb_robot.camera_pose_from(EYE, TARGET)
    return sb_robot.setup_sb_robot(False, pose, matrix, BASE, camera_mode=mode)


def move(robot, client, conf):
    pbu.set_joint_positions(robot, robot.get_group_joints(ARM_GROUP, client=client),
                            conf, client=client)


def away(dq=0.3):
    conf = list(DEFAULT_ARM_POS)
    conf[0] += dq
    return conf


def shot(robot, client):
    """(focal length in pixels, camera position) of the image the robot takes now."""
    img = robot.get_image(client=client)
    return float(img.camera_matrix[0, 0]), np.array(img.camera_pose[0], dtype=float)


def hand_link_position(robot, client):
    link = pbu.link_from_name(robot.body, CAMERA_FRAME, client=client)
    return np.array(pbu.get_link_pose(robot.body, link, client=client)[0], dtype=float)


def test_fixed_mode_images_come_from_our_camera_at_every_conf():
    robot, client = make('fixed')
    assert robot.camera is robot.fixed_camera
    for conf in (DEFAULT_ARM_POS, away(), away(-0.5)):
        move(robot, client, conf)
        f, pos = shot(robot, client)
        assert f == pytest.approx(F_FIXED, rel=1e-6)
        assert np.allclose(pos, EYE, atol=1e-9)


def test_hand_mode_images_come_from_their_hand_camera_at_every_conf_home_included():
    robot, client = make('hand')
    assert robot.camera is not robot.fixed_camera
    for conf in (DEFAULT_ARM_POS, away(), away(-0.5)):
        move(robot, client, conf)
        f, pos = shot(robot, client)
        assert f == pytest.approx(F_HAND, rel=1e-6)                  # their intrinsics
        assert np.allclose(pos, hand_link_position(robot, client), atol=1e-6)
        assert np.linalg.norm(pos - np.array(EYE)) > 0.05            # never our camera


def test_hand_looks_at_home_is_our_camera():
    robot, client = make('hand_looks')
    move(robot, client, DEFAULT_ARM_POS)
    f, pos = shot(robot, client)
    assert f == pytest.approx(F_FIXED, rel=1e-6)
    assert np.allclose(pos, EYE, atol=1e-9)


def test_hand_looks_away_from_home_is_their_hand_camera():
    robot, client = make('hand_looks')
    for conf in (away(), away(-0.5)):
        move(robot, client, conf)
        f, pos = shot(robot, client)
        assert f == pytest.approx(F_HAND, rel=1e-6)                  # their intrinsics
        assert np.allclose(pos, hand_link_position(robot, client), atol=1e-6)
        assert np.linalg.norm(pos - np.array(EYE)) > 0.05            # not our camera


def test_hand_looks_follows_the_arm_there_and_back():
    robot, client = make('hand_looks')
    seen = []
    for conf in (DEFAULT_ARM_POS, away(), DEFAULT_ARM_POS):
        move(robot, client, conf)
        seen.append(round(shot(robot, client)[0], 3))
    assert seen == [round(F_FIXED, 3), round(F_HAND, 3), round(F_FIXED, 3)]


def test_world_and_belief_robots_choose_each_for_itself():
    world, wclient = make('hand_looks')       # the executing world's robot, at home
    sim, sclient = make('hand_looks')         # the belief's sim robot, at a look conf
    move(world, wclient, DEFAULT_ARM_POS)
    move(sim, sclient, away())
    assert shot(world, wclient)[0] == pytest.approx(F_FIXED, rel=1e-6)
    assert shot(sim, sclient)[0] == pytest.approx(F_HAND, rel=1e-6)


def test_home_tolerance():
    robot, client = make('hand_looks')
    move(robot, client, DEFAULT_ARM_POS)
    assert robot.camera.at_home(client=client)
    move(robot, client, away(1e-7))
    assert robot.camera.at_home(client=client)          # inside HOME_ATOL
    move(robot, client, away(1e-3))
    assert not robot.camera.at_home(client=client)


def test_the_report_picture_camera_stays_ours_in_every_mode():
    for mode in ('fixed', 'hand', 'hand_looks'):
        robot, client = make(mode)
        move(robot, client, away())
        img = robot.fixed_camera.get_image(client=client)
        assert float(img.camera_matrix[0, 0]) == pytest.approx(F_FIXED, rel=1e-6)
        assert np.allclose(np.array(img.camera_pose[0]), EYE, atol=1e-9)


def test_an_unknown_mode_is_refused():
    with pytest.raises(ValueError):
        make('wrist')


class _Act:
    def __init__(self, name, text):
        self.name, self.text = name, text

    def __str__(self):
        return self.text


def test_look_log_names_what_each_look_showed():
    from types import SimpleNamespace as NS
    from tampura_on_sb import score
    env = NS(sb_scene=NS(objects=[NS(name='red_object'), NS(name='green_object'),
                                  NS(name='orange_object')]),
             sim_world=NS(objects=['o_ph_0', 'o_ph_1', 'o_ph_2']), target_symbol='o_ph_2')
    history = NS(
        actions=[_Act('look', 'look(o_ph_2,o_ph_0,q1)'), _Act('pick', 'pick(o_ph_0,g1)'),
                 _Act('look', 'look(o_ph_2,o_ph_1,q2)'), _Act('no-op', 'no-op'), None],
        observations=[NS(poses={'o_ph_0': 1, 'o_ph_2': 2}), NS(poses={}),
                      NS(poses={'o_ph_1': 3}), None, None])
    assert score.look_log(env, history) == [
        {'step': 0, 'action': 'look(o_ph_2,o_ph_0,q1)', 'seen': ['orange_object', 'red_object'],
         'target_seen': True},
        {'step': 2, 'action': 'look(o_ph_2,o_ph_1,q2)', 'seen': ['green_object'],
         'target_seen': False}]
