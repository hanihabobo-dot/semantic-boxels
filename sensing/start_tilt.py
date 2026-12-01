"""The arm camera's start tilt on our table (--eye-start-tilt DEG).

Hani, 1 Dec 2026: the start view's angle is an open question, so the run
command takes the exact tilt in degrees.  A tilt is the angle of the arm
camera's optical axis below the horizon at the start configuration.  The
start configuration for a tilt is TAMPURA's home joints
(arm_eye.TAMPURA_HOME_JOINTS, the start today) with three joints turned:
the wrist bend (joint 6) sets the tilt, the base turn (joint 1) aims the
camera straight along +x (heading 0), and the hand turn (joint 7) makes the
image's horizon level (roll 0).  Only the wrist moves the camera: it is
0.26 m above the table top at home's tilt (51.5 degrees) and rises as the
view flattens, 0.34 m at 30 degrees and 0.44 m at 0.

The joints are found by forward kinematics on a Panda of our own in a
PyBullet DIRECT client (no window), at the base pose the env loads it at, so
they are known before the scene is built: the pipeline then treats them as
if --eye-start-joints had given them (q_home, the first image, and the eye
point --hide-from arm hides targets from).
"""
import math
from typing import List, Sequence, Tuple

import numpy as np
import pybullet as p
import pybullet_data

from acting import robot_utils

# The env's Panda (world/boxel_env.py _setup_scene: franka_panda/panda.urdf at
# robot_pos, upright, fixed base).
ROBOT_URDF = 'franka_panda/panda.urdf'
ROBOT_POS = (-0.4, 0.0, 0.0)
# Joint indices (of the 7 arm joints) the solver turns: heading, tilt, roll.
YAW_JOINT, TILT_JOINT, ROLL_JOINT = 0, 5, 6
TOLERANCE_DEG = 1e-3
MAX_STEPS = 50


def camera_angles(pose: np.ndarray) -> Tuple[float, float, float]:
    """(tilt, roll, heading) in degrees of a camera pose (project's
    convention: +z the optical axis, +x image right): tilt is the optical
    axis below the horizon, roll the image's right axis out of the horizontal
    plane, heading the direction the camera faces in the table plane from +x.
    The heading is read off the image's right axis (a camera facing heading h
    has its right axis at (sin h, -cos h)), which stays defined at a tilt of
    90 degrees, where the optical axis has no part in the table plane."""
    fwd = pose[:3, 2]
    right = pose[:3, 0]
    tilt = math.degrees(math.asin(max(-1.0, min(1.0, -float(fwd[2])))))
    roll = math.degrees(math.asin(max(-1.0, min(1.0, float(right[2])))))
    heading = math.degrees(math.atan2(float(right[0]), -float(right[1])))
    return tilt, roll, heading


def _pose_at(robot: int, client: int, arm: Sequence[int], joints: Sequence[float]) -> np.ndarray:
    for j, q in zip(arm, joints):
        p.resetJointState(robot, j, float(q), physicsClientId=client)
    return np.array(robot_utils.wrist_camera_pose(robot, client), dtype=float)


def tilt_joints(degrees: float, base: Sequence[float] = None) -> List[float]:
    """The start configuration whose arm camera looks ``degrees`` below the
    horizon, straight along +x, with a level horizon.  ``base`` (default
    TAMPURA's home joints) gives the other four joints and the solver's start.
    Raises ValueError for a tilt the wrist cannot reach within its limits."""
    if base is None:
        from sensing import arm_eye
        base = arm_eye.TAMPURA_HOME_JOINTS
    degrees = float(degrees)
    if not -10.0 <= degrees <= 90.0:
        raise ValueError(f"--eye-start-tilt takes degrees below the horizon from -10 "
                         f"to 90, not {degrees}")
    client = p.connect(p.DIRECT)
    robot = None
    try:
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=client)
        robot = p.loadURDF(ROBOT_URDF, list(ROBOT_POS), [0, 0, 0, 1], useFixedBase=True,
                           physicsClientId=client)
        arm = robot_utils.resolve_robot_model(robot, client).arm_joints
        q = np.array([float(v) for v in base])
        targets = np.array([0.0, degrees, 0.0])            # heading, tilt, roll
        which = (YAW_JOINT, TILT_JOINT, ROLL_JOINT)

        def error(qv):
            t, r, h = camera_angles(_pose_at(robot, client, arm, qv))
            return np.array([h, t, r]) - targets

        for _ in range(MAX_STEPS):
            e = error(q)
            if np.all(np.abs(e) < TOLERANCE_DEG):
                break
            jac = np.zeros((3, 3))
            for c, k in enumerate(which):
                dq = q.copy()
                dq[k] += 1e-4
                jac[:, c] = (error(dq) - e) / 1e-4
            q[list(which)] -= np.linalg.lstsq(jac, e, rcond=None)[0]
        e = error(q)
        lo, hi = robot_utils.JOINT_LIMITS_LOW, robot_utils.JOINT_LIMITS_HIGH
        if not np.all(np.abs(e) < 0.01) or np.any(q < lo) or np.any(q > hi):
            raise ValueError(f"--eye-start-tilt {degrees}: no start configuration within "
                             f"the joint limits looks that far below the horizon")
        return [float(v) for v in q]
    finally:
        p.disconnect(client)
        # robot_utils keeps the hand link per (body, client): forget this
        # closed client's, so a later world on the same ids reads its own
        if robot is not None:
            robot_utils._hand_links.pop((robot, client), None)


def joints_text(joints: Sequence[float]) -> str:
    """The joints as --eye-start-joints takes them."""
    return ','.join(repr(float(v)) for v in joints)


def apply(args) -> List[float]:
    """--eye-start-tilt on parsed pipeline arguments: refused without --eye
    arm or beside --eye-start-joints; else the tilt's joints are written into
    args.eye_start_joints (so q_home, the first image, the hiding eye point
    and the run record all take them) and said on the console."""
    if getattr(args, 'eye', 'fixed') != 'arm':
        raise SystemExit("--eye-start-tilt needs --eye arm")
    if str(getattr(args, 'eye_start_joints', '') or '').strip():
        raise SystemExit("--eye-start-tilt and --eye-start-joints both give the start; "
                         "pass one")
    try:
        joints = tilt_joints(args.eye_start_tilt)
    except ValueError as exc:
        raise SystemExit(str(exc)) from None
    args.eye_start_joints = joints_text(joints)
    print(f"  [eye] start tilt {args.eye_start_tilt:g} deg below the horizon: joints "
          f"{', '.join(f'{v:.4f}' for v in joints)}", flush=True)
    return joints
