"""TAMPURA's Panda (their URDF, their PandaRobot) at our base pose, looking
through our one fixed camera, through their own hand camera for every image, or
(a variant) through their hand camera whenever the arm is away from home.

find_dice's camera is a link on the hand (robot.py:83-125, `camera_frame`); our
env has one fixed camera and our arm carries none.  The glue replaces the
Camera of the robot and nothing else: `get_image` renders from our camera's
pose with our intrinsics, through the very pb_utils.get_image_at_pose their
hand camera uses.  The `camera_frame` link stays on the robot, so their
look-conf sampler (find_dice/env.py:584-680) runs as it does; the arm still
moves to the sampled conf, the image comes from our camera.

Three camera modes (PLAN section 11, Q1; the config key `sb_camera`):

  fixed        every image from our fixed camera (batch 1, 2026-11-06; option A).
  hand         their hand camera (their Camera on the `camera_frame` link, their
               intrinsics CAMERA_MATRIX) for EVERY image, the first one at the
               home conf included: find_dice as released (option C).  Hani,
               2026-11-07: "it should be able to run exactly like it did in
               their env, and sense its standard anyway".  A sensor our own
               pipeline does not have; for the comparison on our table it is
               Hani's pick D2 a (C2_SETUP.md 4b).
  hand_looks   a variant (option B, run on five seeds before Hani's words above
               reached the session): our fixed camera while the arm is at its
               home conf, their hand camera at every other conf.  find_dice
               takes its first image at home (env.initialize) and every look
               image at the look conf, so the first observation is the one of
               batch 1 and every look is TAMPURA's own: the world robot
               (look_execute_fn) and the belief's sim robot (look_effects_fn)
               choose alike, as both call the robot's get_image with the arm at
               the look conf.

`fixed_camera` stays on the robot in every mode: the report's pictures are
always taken through it.  It is our env's own camera as the env is built, the
one our runs used until they took the arm camera (22 Nov 2026); since then it
is a picture for the report only.  `hand_camera` stays on the robot in every
mode too: the record reads their hand camera's pose at the start conf.
"""
import numpy as np
from scipy.spatial.transform import Rotation as R

import tampura_environments.panda_utils.pb_utils as pbu
from tampura_environments.panda_utils.panda_env_utils import setup_robot_pybullet
from tampura_environments.panda_utils.robot import (ARM_GROUP, DEFAULT_ARM_POS,
                                                    Camera, PandaRobot)

CAMERA_MODES = ('fixed', 'hand', 'hand_looks')
HOME_ATOL = 1e-6      # rad; the home conf is read back from the sim exactly


def camera_matrix_for(fov_deg: float, width: int, height: int):
    """pb_utils.get_camera_matrix with the focal length of a vertical fov (the
    projection pybullet's computeProjectionMatrixFOV uses, as our env does)."""
    f = (height / 2.0) / np.tan(np.radians(fov_deg) / 2.0)
    return pbu.get_camera_matrix(width, height, f, f)


def camera_pose_from(eye, target):
    """A pb_utils camera pose (optical frame: z forward, x right, y down) at
    the eye, looking at the target.  get_image_at_pose reads the position and
    the +z axis and fixes the up vector to world z, as our env does."""
    eye = np.asarray(eye, dtype=float)
    fwd = np.asarray(target, dtype=float) - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(fwd, right)
    rot = np.stack([right, down, fwd], axis=1)
    return tuple(float(v) for v in eye), tuple(float(v) for v in R.from_matrix(rot).as_quat())


class FixedCamera(Camera):
    """Their Camera class with a pose that never moves."""

    def __init__(self, robot, pose, camera_matrix, max_depth=2.5, **kwargs):
        super().__init__(robot, link=None, optical_frame=None,
                         camera_matrix=camera_matrix, max_depth=max_depth, **kwargs)
        self.pose = pose

    def get_pose(self, **kwargs):
        return self.pose


class HandLooksCamera(Camera):
    """Mode `hand_looks`: our fixed camera while the arm is at its home conf,
    their hand camera at any other.  Each of the two renders exactly as in its
    own mode (the choice is made per call, from the arm's current joints)."""

    def __init__(self, robot, fixed, hand):
        super().__init__(robot, link=None, optical_frame=None,
                         camera_matrix=fixed.camera_matrix, max_depth=fixed.max_depth)
        self.fixed = fixed
        self.hand = hand

    def at_home(self, **kwargs) -> bool:
        joints = self.robot.get_group_joints(ARM_GROUP, **kwargs)
        conf = pbu.get_joint_positions(self.robot.body, joints, **kwargs)
        return bool(np.allclose(conf, DEFAULT_ARM_POS, rtol=0.0, atol=HOME_ATOL))

    def active(self, **kwargs) -> Camera:
        return self.fixed if self.at_home(**kwargs) else self.hand

    def get_pose(self, **kwargs):
        return self.active(**kwargs).get_pose(**kwargs)

    def get_image(self, segment=True, segment_links=False, **kwargs):
        return self.active(**kwargs).get_image(
            segment=segment, segment_links=segment_links, **kwargs)


class SbPandaRobot(PandaRobot):
    """PandaRobot with our fixed camera in place of the hand camera (mode
    `fixed`), with their hand camera as released (mode `hand`), or with the hand
    camera back for every conf but home (mode `hand_looks`)."""

    def __init__(self, robot_body, camera_pose, camera_matrix, camera_mode='fixed',
                 **kwargs):
        if camera_mode not in CAMERA_MODES:
            raise ValueError(f"camera_mode {camera_mode!r} not in {CAMERA_MODES}")
        super().__init__(robot_body, **kwargs)        # their hand Camera, their intrinsics
        hand = self.camera
        self.hand_camera = hand                       # in every mode: the record reads its pose
        self.fixed_camera = FixedCamera(self, camera_pose, camera_matrix)
        self.camera_mode = camera_mode
        if camera_mode == 'fixed':
            self.camera = self.fixed_camera
        elif camera_mode == 'hand':
            self.camera = hand                        # PandaRobot's own, untouched
        else:
            self.camera = HandLooksCamera(self, self.fixed_camera, hand)


def setup_sb_robot(vis, camera_pose, camera_matrix, base_pose, camera_mode='fixed'):
    """setup_robot (panda_env_utils.py:322-331) with our base pose and camera."""
    robot_body, client = setup_robot_pybullet(gui=vis)
    pbu.set_pose(robot_body, base_pose, client=client)
    robot = SbPandaRobot(robot_body, camera_pose=camera_pose, camera_matrix=camera_matrix,
                         camera_mode=camera_mode, client=client)
    return robot, client
