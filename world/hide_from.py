"""The eye point a scene hides its hidden targets from.

A scene with hidden targets (``SceneConfig.n_hidden_targets``) puts each of
them directly behind a block as seen from one eye point, all eight corners
covered (``WorldPlacement._hidden_xy_positions``).  ``SceneConfig.hide_from``
names that eye point:

  fixed  the world's own camera position, as before: every scene is what it
         was;
  arm    the arm camera at the arm's start configuration, where a run with
         ``--eye arm`` takes its first image.  The blocks stand where they
         stand under ``fixed`` (their draw does not read the switch); only
         the hidden targets' places differ.

This module holds the switch's values, the eye point of each value and the
box clearance the ``arm`` family adds.  It reads no object of the scene: the
eye point comes from the arm's forward kinematics on the plan twin.
"""
from typing import List, Optional, Sequence, Tuple

import numpy as np
import pybullet as p

from acting import robot_utils
from world.world_scenes import SCENE_SCALE   # Hani 8 Dec: crowded scenes

HIDE_FROM_CHOICES = ('fixed', 'arm')


def check(mode: str) -> str:
    """The switch's rule: one of HIDE_FROM_CHOICES."""
    if mode not in HIDE_FROM_CHOICES:
        raise ValueError(f"hide_from is one of {HIDE_FROM_CHOICES}, not {mode!r}")
    return mode


def start_joints(scene_config) -> List[float]:
    """The arm's start configuration the ``arm`` family hides from: the
    scene's own (``SceneConfig.hide_from_joints``, what ``--eye-start-joints``
    gave), else the start configuration of ``--eye arm``
    (``arm_eye.TABLE_START_JOINTS``)."""
    joints = getattr(scene_config, 'hide_from_joints', None)
    if joints is not None:
        return [float(q) for q in joints]
    from sensing import arm_eye   # here, not at the top: arm_eye imports world
    return [float(q) for q in arm_eye.TABLE_START_JOINTS]


def arm_start_pose(robot_id: int, physics_client: int,
                   joints: Sequence[float]) -> np.ndarray:
    """Pose (4 x 4) of the arm camera with the arm at ``joints``, by
    forward kinematics.  The arm joints are set for the one read and set
    back, so the robot is left as it was: call it on the plan twin, which
    never steps."""
    arm = robot_utils.robot_model().arm_joints
    if len(joints) != len(arm):
        raise ValueError(f"the start configuration has {len(joints)} joints, "
                         f"the arm has {len(arm)}")
    keep = [p.getJointState(robot_id, j, physicsClientId=physics_client)[0]
            for j in arm]
    try:
        for j, angle in zip(arm, joints):
            p.resetJointState(robot_id, j, float(angle),
                              physicsClientId=physics_client)
        return np.array(robot_utils.wrist_camera_pose(robot_id, physics_client),
                        dtype=float)
    finally:
        for j, angle in zip(arm, keep):
            p.resetJointState(robot_id, j, angle,
                              physicsClientId=physics_client)


def viewpoint(env) -> np.ndarray:
    """The eye point ``_hidden_xy_positions`` hides targets from.  ``fixed``
    returns ``env.camera_position`` itself, so the default path reads exactly
    what it always read.  ``arm`` returns the arm camera's position at the
    start configuration (the plan twin is loaded when targets are placed)."""
    mode = check(getattr(env.scene_config, 'hide_from', 'fixed'))
    if mode == 'fixed':
        return env.camera_position
    return arm_start_eye(env.plan_robot_id, env.plan_client_id,
                         start_joints(env.scene_config))


def box_clearance(scene_config) -> bool:
    """Whether a hidden target's clearance from a block is also tested box
    against box (``boxes_apart``): in every family but ``fixed``.

    The centre-distance test of ``_hidden_xy_positions`` (block half width +
    target half width + buffer) is exact only when the target lies along a
    box axis from its block.  From the fixed camera the blocks stand at most
    about 10 degrees off the y axis and the test is enough.  From the arm
    camera's start point they stand up to about 44 degrees off an axis, and
    the centre test alone let a target's box into its block's box by a few
    millimetres on about one hidden target in six.  ``fixed`` skips the box
    test, so its scenes are what they were."""
    return getattr(scene_config, 'hide_from', 'fixed') != 'fixed'


# How often the blocks are drawn again before a scene is given up
# (redraw_blocks).
REDRAW_LAYOUTS = 200


def redraws_blocks(scene_config) -> bool:
    """Whether the blocks are drawn again when the targets cannot be hidden
    behind them as first drawn (``redraw_blocks``): in every family but
    ``fixed``, whose scenes stay what they were, seeds that cannot build
    included."""
    return getattr(scene_config, 'hide_from', 'fixed') != 'fixed'


def redraw_blocks(env, rng, n_hidden: int, occluder_info, reserved_xys,
                  hidden_margin: float = 0.10 * SCENE_SCALE):   # Hani 8 Dec: crowded scenes
    """Draw the blocks' places again until the scene's hidden targets can be
    hidden behind them: ``(hidden_xys, occluder_info, reserved_xys)`` of the
    first layout that works, with the blocks standing there in both clients;
    ``(None, occluder_info, reserved_xys)`` as given when none of
    ``REDRAW_LAYOUTS`` layouts works.

    The first draw of the blocks does not ask whether anything can hide
    behind them.  Each hidden target needs a place behind a block of its own,
    as seen from the eye point, that lies on the table window, inside the
    arm's reach and clear of the other bodies; a block near the far edge of
    that window has no such place.  So a seed could end at "Could not place N
    hidden targets" although the table has room.  Here the same seed goes on:
    new places for the blocks from the targets' own random stream (``rng``),
    the same rules as the first draw (``_block_xy_positions``), then the
    hidden places again (``_hidden_xy_positions``).  A scene stays a function
    of its seed, and a seed whose first draw works is what it was.  The
    number of redraws is kept on the env (``hide_from_redraws``)."""
    cfg = env.scene_config
    blocks = [info for info in env.objects.values() if info.is_occluder]
    tray = [list(env._tray_xy)] if env._tray_xy is not None else []
    for redraw in range(1, REDRAW_LAYOUTS + 1):
        try:
            # the first draw's rule (_block_xy_positions: the damage or middle
            # layout under SB_BLOCK_LAYOUT), from the targets' stream
            xys = env._block_xy_positions(
                len(blocks), rng, constrain_to_reach=cfg.constrain_to_reach,
                reserved_xys=tray or None,
                extents=[tuple(float(v) for v in info.size) for info in blocks])
        except RuntimeError:
            continue
        for info, (x, y) in zip(blocks, xys):
            # on the table top, as _create_occluders stands a block
            pos = [float(x), float(y), float(env.table_surface_height) + float(info.size[2]) / 2.0]
            p.resetBasePositionAndOrientation(info.object_id, pos, [0, 0, 0, 1],
                                              physicsClientId=env.client_id)
            p.resetBasePositionAndOrientation(env.plan_body_id(info.object_id), pos, [0, 0, 0, 1],
                                              physicsClientId=env.plan_client_id)
            info.position = np.array(pos)
        new_info = [((float(x), float(y)), float(max(info.size[0], info.size[1]) / 2.0))
                    for info, (x, y) in zip(blocks, xys)]
        new_reserved = [list(xy) for xy, _ in new_info] + tray
        found = env._hidden_xy_positions(
            target_specs=cfg.targets[:n_hidden], occluder_info=new_info, rng=rng,
            hidden_margin=hidden_margin, reserved_xys=new_reserved,
            constrain_to_reach=cfg.constrain_to_reach)
        if found is not None:
            env.hide_from_redraws = redraw
            print(f"  [scene] the blocks were drawn again {redraw} time(s) before the "
                  f"targets could be hidden behind them (seed {cfg.seed})")
            return found, new_info, new_reserved
    return None, occluder_info, reserved_xys


def boxes_apart(tx: float, ty: float, hx: float, hy: float,
                occluder_info: Sequence[Tuple[Tuple[float, float], float]],
                buffer: float) -> bool:
    """True when the target's footprint (centre ``tx, ty``, half widths
    ``hx, hy``) keeps ``buffer`` from every block's footprint on at least one
    axis.  ``occluder_info`` is ``_hidden_xy_positions``' own input: each
    block's centre and its larger half width, taken for both axes (exact for
    square blocks, on the safe side otherwise)."""
    return not any(abs(tx - qx) < q_half + hx + buffer
                   and abs(ty - qy) < q_half + hy + buffer
                   for (qx, qy), q_half in occluder_info)


def arm_start_eye(robot_id: int, physics_client: int,
                  joints: Sequence[float]) -> np.ndarray:
    """World position of the arm camera with the arm at ``joints``
    (``arm_start_pose``'s translation)."""
    return arm_start_pose(robot_id, physics_client, joints)[:3, 3]


def seen_in_first_image(scene_config) -> bool:
    """Whether the targets a scene declares as seen are drawn inside the arm
    camera's first image (``seen_xy_positions``): in every family but
    ``fixed``, in a scene that hides no target.

    Such a scene (the stack scene: every cube is to be picked or stacked on)
    means every target to be known from the start.  Its targets were drawn
    anywhere on the table within reach; the fixed camera sees the whole table,
    the arm camera's first image only a part of it, so a cube could stand
    wholly outside the image, get no box, and leave the goal without a plan.
    A scene that hides targets is left as it is: a target outside the first
    image is there one more thing the search finds."""
    return (getattr(scene_config, 'hide_from', 'fixed') != 'fixed'
            and int(getattr(scene_config, 'n_hidden_targets', 0)) == 0)


# Places tried per seen target in one layout (seen_xy_positions), as many as
# _random_xy_positions tries per object.
SEEN_DRAWS = 400


def _box_on_table(x: float, y: float, half: Sequence[float],
                  table_z: float) -> Tuple[np.ndarray, np.ndarray]:
    """The box of a body with half extents ``half`` standing on the table top
    at (x, y)."""
    return (np.array([x - half[0], y - half[1], table_z]),
            np.array([x + half[0], y + half[1], table_z + 2.0 * half[2]]))


def _crosses(a: np.ndarray, b: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> bool:
    """True when the straight line from ``a`` to ``b`` passes through the box
    [lo, hi] (slab test)."""
    d = b - a
    t0, t1 = 0.0, 1.0
    for k in range(3):
        if abs(d[k]) < 1e-12:
            if a[k] < lo[k] or a[k] > hi[k]:
                return False
            continue
        u0, u1 = sorted(((lo[k] - a[k]) / d[k], (hi[k] - a[k]) / d[k]))
        t0, t1 = max(t0, u0), min(t1, u1)
        if t0 > t1:
            return False
    return True


def _hides(eye: np.ndarray, front, back) -> bool:
    """True when the box ``front`` stands between the eye and one of the
    eight corners of the box ``back``."""
    lo, hi = back
    return any(_crosses(eye, np.array([x, y, z]), front[0], front[1])
               for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2]))


def seen_xy_positions(env, rng, specs, occluder_info, reserved_xys) -> List[List[float]]:
    """Places for the targets ``specs`` a scene declares as seen, each seen
    whole in the arm camera's first image: its box inside the image with twice
    the frame margin the checks after an action ask for
    (``arm_eye.FRAME_MARGIN_PX``), and no block and no other of these targets
    between the camera and one of its corners.

    Each place is drawn by the generator's own rule, one at a time
    (``_random_xy_positions`` for one place: the table window, the reach, the
    spacing from the reserved places and from the places already taken), from
    the targets' own random stream, with the rule's 400 tries for that place.
    A place that is not seen whole is refused and the target draws again, up
    to ``SEEN_DRAWS`` places in one layout.  A target finds no place in a
    layout when that many of its places are refused, or when one of its draws
    finds no place in its 400 tries (``_random_xy_positions`` raises
    RuntimeError); the layout then starts again from the first target, up to
    ``REDRAW_LAYOUTS`` layouts, after which the scene is refused
    (RuntimeError).

    The count kept on the env (``hide_from_seen_refused``, set when every
    target has its place) adds the places refused and the draws that found no
    place, over all layouts: 0 says that each target took the first place its
    draw gave and that no layout started again.  A scene stays a function of
    its seed, and a seed whose count is 0 is what the plain draw gives
    (``_random_xy_positions`` for all the targets at once, with the same
    reserved places): each place is then the first the rule accepts after the
    place before it, from the same stream, and as each of the n targets took
    at most 400 tries, all of them took at most n times 400, the tries the
    plain draw shares among n targets.  A seed whose count is not 0 may stand
    elsewhere."""
    from sensing import arm_eye   # here, not at the top: arm_eye imports world
    cfg = env.scene_config
    pose = arm_start_pose(env.plan_robot_id, env.plan_client_id, start_joints(cfg))
    eye = pose[:3, 3]
    margin_px = 2 * arm_eye.FRAME_MARGIN_PX
    table_z = float(env.table_surface_height)
    blocks = [_box_on_table(x, y, [float(v) for v in spec.aabb_half_extents], table_z)
              for spec, ((x, y), _) in zip(cfg.occluders, occluder_info)]
    refused = 0
    for _ in range(REDRAW_LAYOUTS):
        places: List[List[float]] = []
        boxes: list = []
        for spec in specs:
            half = [float(v) for v in spec.aabb_half_extents]
            found = None
            for _ in range(SEEN_DRAWS):
                try:
                    (x, y), = env._random_xy_positions(
                        1, rng, constrain_to_reach=cfg.constrain_to_reach,
                        reserved_xys=list(reserved_xys) + places)
                except RuntimeError:
                    # no place in the rule's tries: counted with the refused
                    # places, and the layout starts again
                    refused += 1
                    break
                box = _box_on_table(float(x), float(y), half, table_z)
                if (arm_eye.box_in_frame(pose, box[0], box[1], margin_px)
                        and not any(_hides(eye, other, box) for other in blocks + boxes)
                        and not any(_hides(eye, box, other) for other in boxes)):
                    found = ([float(x), float(y)], box)
                    break
                refused += 1
            if found is None:
                break
            places.append(found[0])
            boxes.append(found[1])
        if len(places) == len(specs):
            env.hide_from_seen_refused = refused
            if refused:
                print(f"  [scene] {refused} draw(s) for the targets the scene shows gave no "
                      f"place seen whole in the arm camera's first image and were drawn "
                      f"again (seed {cfg.seed})")
            return places
    raise RuntimeError(
        f"Could not place {len(specs)} targets inside the arm camera's first image "
        f"at seed={cfg.seed}.")
