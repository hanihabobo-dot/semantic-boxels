"""--eye-start-tilt (sensing/start_tilt.py): the arm camera's start view at
an exact tilt below the horizon, aimed straight along +x, horizon level.
DIRECT clients only, no window, no episode."""
import argparse
import sys
from pathlib import Path

import numpy as np
import pybullet as p
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from console import run_logger  # noqa: E402
from sensing import arm_eye, start_tilt  # noqa: E402
from world import hide_from  # noqa: E402
from world.boxel_env import BoxelTestEnv  # noqa: E402
from world.world_scenes import random_pairs_scene  # noqa: E402


@pytest.mark.parametrize('deg', [-10.0, 0.0, 10.0, 25.0, 40.0, 51.5, 70.0, 85.0, 90.0])
def test_the_joints_give_the_tilt_straight_and_level_in_the_env(deg):
    """The joints found on the solver's own Panda give the same view on the
    env's plan twin: the tilt asked for, heading 0, roll 0; only joints 1, 6
    and 7 differ from TAMPURA's home, and the camera rises as the view flattens."""
    q = start_tilt.tilt_joints(deg)
    home = list(arm_eye.TAMPURA_HOME_JOINTS)
    assert {k for k in range(7) if abs(q[k] - home[k]) > 1e-12} <= {0, 5, 6}
    cfg = random_pairs_scene(n_occluders=2, extra_distractors=0, seed=3)
    env = BoxelTestEnv(gui=False, scene_config=cfg)
    try:
        pose = hide_from.arm_start_pose(env.plan_robot_id, env.plan_client_id, q)
        tilt, roll, heading = start_tilt.camera_angles(pose)
        assert abs(tilt - deg) < 0.01 and abs(roll) < 0.01 and abs(heading) < 0.01
        # only the wrist moves the camera: higher as the view flattens (0.44 m over the
        # table at 0 degrees, home's 0.26 m at 51.5), lower towards straight down
        home_pose = hide_from.arm_start_pose(env.plan_robot_id, env.plan_client_id, home)
        assert -0.12 < pose[2, 3] - home_pose[2, 3] < 0.22
    finally:
        env.close()
    assert not any(p.isConnected(c) for c in range(16))   # the solver's client is closed


def test_home_tilt_is_close_to_tampuras_home():
    q = start_tilt.tilt_joints(51.488)
    assert np.allclose(q, arm_eye.TAMPURA_HOME_JOINTS, atol=0.08)


@pytest.mark.parametrize('deg', [-30.0, 95.0])
def test_a_tilt_outside_the_range_is_refused(deg):
    with pytest.raises(ValueError, match='--eye-start-tilt'):
        start_tilt.tilt_joints(deg)


def test_the_flag_parses_and_fills_the_start_joints(capsys):
    args = run_logger.parse_pipeline_args(['--no-gui', '--look', 'boxel', '--eye', 'arm',
                                           '--eye-start-tilt', '30'])
    assert args.eye_start_tilt == 30.0
    q = start_tilt.apply(args)
    assert arm_eye.parse_joints(args.eye_start_joints) == q
    assert 'start tilt 30 deg' in capsys.readouterr().out
    assert run_logger.parse_pipeline_args(['--no-gui']).eye_start_tilt is None


def test_the_flag_needs_the_arm_camera_and_no_joints():
    with pytest.raises(SystemExit, match='--eye arm'):
        start_tilt.apply(argparse.Namespace(eye='fixed', eye_start_joints='', eye_start_tilt=30.0))
    with pytest.raises(SystemExit, match='pass one'):
        start_tilt.apply(argparse.Namespace(eye='arm', eye_start_joints='0,0,0,-1,0,1,0',
                                            eye_start_tilt=30.0))


def test_our_table_start_is_the_solvers_thirty_degrees():
    """arm_eye.TABLE_START_JOINTS, the literal the runs use, is the solver's
    start for TABLE_START_TILT_DEG (Hani, 1 Dec 2026: 30 degrees)."""
    assert arm_eye.TABLE_START_TILT_DEG == 30.0
    q = start_tilt.tilt_joints(arm_eye.TABLE_START_TILT_DEG)
    assert np.allclose(q, arm_eye.TABLE_START_JOINTS, rtol=0, atol=1e-6)
