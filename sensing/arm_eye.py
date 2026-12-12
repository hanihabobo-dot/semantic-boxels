"""Path 9: ours with the arm camera only (--eye arm).

Design: archive/tampura_bridge_plan_2026-10-25/tracks/look/ARM_ONLY_DESIGN.md.
The overview camera of this mode is the arm camera: at the arm's start
configuration for the first image, and where the arm stands for every later
image.  Hani, 2026-11-14 04:40, via the coordinator (verbatim): "so look
should be an eyle in the hand. no need for a third option".  The look
manager, 2026-11-14: "the first image, the regions and every check come from
the arm camera, and the fixed camera feeds nothing to the robot."

This module holds the switch's rule, the start of an arm-camera run and the
geometry of the mode.  Wired (steps 1 to 3, 2026-11-14): the switch, the
first image, the part of the table that image does not show, and every later
image taken where the arm stands and judged only on what it holds wholly.

  check_mode         the switch's rule: --eye arm needs a look;
  parse_joints       a start configuration from the command line;
  TAMPURA_HOME_JOINTS  TAMPURA's home joints, the bridge's start;
  TABLE_START_JOINTS the start configuration (and q_home) on our table when
                     neither the caller nor the command line gives one: a
                     level first view 30 degrees below the horizon;
  place_arm          scene construction in a world of our own: the arm stands
                     at the start configuration before the first image;
  use_start_view     the env's observation camera becomes the arm camera at
                     the arm's current joints;
  follow_arm         from the first image on, every env render takes
                     use_start_view's camera again first, so it is the arm
                     camera where the arm stands; marks the env;
  following          whether an env is so marked: the one name every path of
                     step 3 outside main() reads the switch through;
  start_camera       the env's observation-camera attributes for the arm
                     camera at the arm's current joints (the hand's forward
                     kinematics times the declared mount: proprioception,
                     never a simulator object read);
  project            world points to pixels of a camera pose, the convention
                     of robot_utils.wrist_camera_matrices;
  box_in_frame       whether a box lies wholly inside the image with a margin;
  view_pose          the camera pose a render's view matrix was made from;
  in_frame           whether boxes lie wholly in a render's image: what a
                     check after an action may judge;
  min_boxel_side     the smallest boxel side of the env's free space: the
                     minimum the hidden regions' split stops at too;
  unseen_height      how high the unseen regions reach over the table top;
  frame_planes       the image's frame with the margin as five half-spaces:
                     box_in_frame's test, as planes;
  hide_side          the side of the cube the seen rule hides: the scene's
                     declared least object side, or None (rule off);
  SeenRule           the seen rule on the first picture: a partly seen voxel
                     the minimum keeps whole counts as seen when its part out
                     of sight cannot hold that cube wholly; it is then taken
                     out whole, from the hidden regions and the first free
                     space;
  seen_rule          the first picture's SeenRule, or None;
  unseen_pieces      the part of a box the first image does not show, as
                     octree pieces: a node is split only where it is partly
                     seen (its whole volume is not inside the image), never
                     into a piece with a side under the minimum boxel size,
                     and a partly seen node that cannot be halved is kept
                     whole, unless the seen rule counts it as seen.  Bodies
                     inside the image hide what is behind them; that part is
                     the shadow code's;
  box_minus          a plain axis-aligned box difference;
  minus_known        boxes minus what the first scan's boxes claim;
  merge_boxes        boxes merged by the table's own merger, with no x or y
                     side over HIDDEN_MAX_SIDE_M;
  unseen_regions     the first image's own cut (PLAN 11.16): the unseen
                     pieces merged, minus the first scan's boxes, merged
                     again;
  unseen_boxels      those regions as hidden-region boxels with fixed names:
                     what test_full_pipeline.main adds to the first scan.

The thesis camera setup (--eye fixed, Hani 12 Dec 2026) has its switch here
too: FIXED_ONLY (configure_fixed_only, fixed_only) makes the table's fixed
overview camera the run's only camera, and use_fixed_view gives this
module's frame tests that camera's pose and field of view.  Everything above
describes --eye arm; in a --eye fixed run the arm camera renders nothing.
"""
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import pybullet as p

from acting import robot_utils
from world.boxel_data import BoxelData, BoxelType
from world.cell_merger import merge_free_space_cells
from world.free_space import clip_box, seen_when_no_room, split_mixed
from world.shadow_calculator import behind_planes

EYE_MODES = ('fixed', 'arm')
# The env attributes every fixed-camera path reads: boxel_env's
# _view_and_projection_matrices, detect_objects, _depth_buffer_to_meters and
# the oracle's rays; execution.py and world_eye through the env.  The shadow
# calculator keeps its own copy of the position (use_start_view sets both).
CAMERA_ATTRIBUTES = ('camera_position', 'camera_target', 'camera_up', 'fov',
                     'image_width', 'image_height', 'near_plane', 'far_plane')
# The force that holds the arm at the start configuration: the one
# robot_utils.move_robot_smooth and hold_at_config command.
ARM_HOLD_FORCE = 240
_NOT_TASK_BODIES = ('plane', 'table', 'robot')

# The longest x or y side the merge of hidden regions (unseen regions, shadow
# fragments) may make, and the length a wholly hidden piece is halved down to
# where the minimum boxel size allows: a setting of this setup, chosen by
# Hani (10 Dec 2026; doubled to 40 cm on 11 Dec) and disclosed in the report.
# The free space's merge has no limit.
HIDDEN_MAX_SIDE_M = 0.40
# How high the unseen regions reach over the table top (unseen_height):
# 'minimum', as high as the smallest boxel (min_boxel_side), or 'workspace',
# up to the top of the free space's workspace (Hani, 10 Dec 2026: "always 3d
# objects").
UNSEEN_TOP = 'minimum'
# The seen rule (Hani, 10 Dec 2026, "ok" about 23:05: "a piece the first
# picture shows almost completely counts as seen if the part out of sight is
# too small to hide the scene's smallest object.  Nothing is cut, so nothing
# goes under the minimum"): at the first picture, a voxel of the unseen space
# or of a shadow that the minimum boxel size keeps whole while the picture
# shows part of it is dropped as seen when no cube of the scene's least
# object side (hide_side), standing on the table wholly inside the voxel, is
# wholly out of sight: out of the frame, or behind a block the picture shows
# (Hani, 11 Dec 2026: "does a whole cube fit inside A's strip? No, because
# 2 cm is less than 3 cm.  So A counts as seen").  Its whole box is then
# neither a hidden region nor part of the first picture's free space ("just
# exclcude the entire bb from shaodw and free before the first
# reboxelize").  Otherwise it is kept whole as before.  Wholly unseen
# voxels, voxels above the table, later pictures and the looks are not
# touched.  False (the default): every such voxel is kept whole; True: the
# rule is on.  test_full_pipeline.main() sets it every run from --seen-rule
# (Hani, 11 Dec 2026: "my seen rule for boels").
SEEN_WHEN_NO_ROOM = False
# A piece of an unseen region with a side under this is dropped: it holds no
# target, and the box arithmetic leaves such slivers where faces meet.
UNSEEN_MIN_SIDE_M = 0.001
# Boxes that only touch share no volume: the frame's planes are moved this
# far before a node is found to have no volume in the image, so a face that
# lies on a plane counts as outside it.
_TOUCH_M = 1e-6
# The frame margin of the look's own certification (observe_views: every
# lattice point in the frame "with 8 px to spare").  Step 3's checks after an
# action take the same margin (in_frame).
FRAME_MARGIN_PX = 8
# The switch's mark on an env: set by follow_arm (test_full_pipeline.main,
# under --eye arm alone) and read through following().
FOLLOW_FLAG = 'arm_eye_follows'
# --eye fixed (Hani, 12 Dec 2026: "thesis fied camera setup"; "its look will
# still look frm the same fixed camera so new looks wount help if theres an an
# occluder"; "make sure that in the fixed camera setting you dont also give
# them the camerea at the robot hand"): the table's fixed overview camera is
# the run's only camera.  The first picture, every look, every check after an
# action and every registration are that camera's image; nothing renders from
# the hand.  False (the default, --eye arm): no line of a run differs.
# test_full_pipeline.modes_from_args sets it every run (configure_fixed_only).
FIXED_ONLY = False
# The fixed camera's vertical field of view (degrees), for the frame tests
# of the unseen space (frame_planes, project) while FIXED_ONLY is on.  The
# tests' near plane stays the arm camera's (0.02 m; the env renders from
# 0.01 m): nothing on the table stands that near the fixed camera.
_FIXED_FOV_DEG: Optional[float] = None
# TAMPURA's home joints: the bridge's start (find_dice passes them as
# DEFAULT_ARM_POS) and the base sensing/start_tilt.py bends.  Their
# DEFAULT_ARM_POS in tampura_environments/panda_utils/robot.py, as recorded in
# tracks/look/evidence/arm_camera_home_pose_20261112.txt.  Hani's Q2 answer
# (tracks/look/FOR_HANI.md) put them on our tabletop too, until his words of
# 30 Nov and 1 Dec gave our table its own start (TABLE_START_JOINTS).  A literal, since the
# tabletop run cannot import tampura_environments;
# tampura_bridge/tests/test_arm_eye_home.py checks it against theirs.
TAMPURA_HOME_JOINTS = (-0.0806406098426434, -1.6722951504174777, 0.07069076842695393,
                       -2.7449419709102822, 0.08184716251979611, 1.7516337599063168,
                       0.7849295270972781)
# The start configuration (and q_home) of --eye arm on our own table when
# neither the caller nor --eye-start-joints gives one.  Hani, 30 Nov 2026:
# TAMPURA's home was meant for our runs on their environment only (the
# bridge, whose caller passes DEFAULT_ARM_POS); on our table the first view
# is more horizontal, level, and looks across the table.  Hani, 1 Dec 2026,
# after running it: "30 is fine for now make it standard".  So the start is
# sensing/start_tilt.py's configuration for a tilt of TABLE_START_TILT_DEG:
# TAMPURA's home with the wrist bent, the camera 0.34 m above the table top
# looking straight along +x and 30 degrees below the horizon, the image's
# horizon level.  Its first image holds about 170 of the window's 256 fine
# cells and 35 of the 100 inside the arm's reach, TAMPURA's home 41 and 41;
# on 22 scenes (random pairs, two blocks, hidden from this camera) every
# scene builds and no hidden target shows a pixel (archive tracks/startpose,
# out/tilt1).  A literal, so a run never depends on the solver;
# tests/test_start_tilt.py checks it against start_tilt.tilt_joints(30).
TABLE_START_TILT_DEG = 30.0
TABLE_START_JOINTS = (-0.016036848386921796, -1.6722951504174777, 0.07069076842695393,
                      -2.7449419709102822, 0.08184716251979611, 2.126616291235042,
                      0.8021501584769666)


def _focal_px() -> float:
    """Focal length in pixels (square pixels) of the arm camera; of the fixed
    camera while FIXED_ONLY is on and its view is set (use_fixed_view)."""
    fov = robot_utils.WRIST_CAMERA_FOV_DEG
    if FIXED_ONLY and _FIXED_FOV_DEG is not None:
        fov = _FIXED_FOV_DEG
    return (robot_utils.WRIST_CAMERA_HEIGHT / 2.0) / math.tan(math.radians(fov) / 2.0)


def configure_fixed_only(eye) -> None:
    """--eye: 'fixed' switches FIXED_ONLY on, anything else off."""
    global FIXED_ONLY, _FIXED_FOV_DEG
    FIXED_ONLY = str(eye) == 'fixed'
    _FIXED_FOV_DEG = None


def fixed_only() -> bool:
    """True in a run whose only camera is the table's fixed one (--eye fixed)."""
    return bool(FIXED_ONLY)


def use_fixed_view(env) -> np.ndarray:
    """--eye fixed: the fixed camera's pose (4 x 4, project's convention) from
    the env's own view matrix, and its field of view for this module's frame
    tests.  The camera's image has the arm camera's size (the frame tests read
    robot_utils.WRIST_CAMERA_WIDTH and HEIGHT); another size is refused."""
    global _FIXED_FOV_DEG
    if (int(env.image_width), int(env.image_height)) != (
            robot_utils.WRIST_CAMERA_WIDTH, robot_utils.WRIST_CAMERA_HEIGHT):
        raise ValueError(f"--eye fixed needs a fixed camera image of "
                         f"{robot_utils.WRIST_CAMERA_WIDTH} x {robot_utils.WRIST_CAMERA_HEIGHT}, "
                         f"got {env.image_width} x {env.image_height}")
    _FIXED_FOV_DEG = float(env.fov)
    view, _proj = env._view_and_projection_matrices()
    return view_pose(view)


def check_mode(eye: str, look_mode: str) -> None:
    """The switch's rule.  --eye arm needs --look centred or --look boxel:
    sense is the fixed camera's action, so without a look nothing in the
    domain could put the arm camera anywhere."""
    if eye not in EYE_MODES:
        raise ValueError(f"--eye is one of {EYE_MODES}, not {eye!r}")
    if eye == 'arm' and look_mode not in ('boxel', 'centred'):
        raise ValueError(f"--eye arm needs --look centred or --look boxel (got "
                         f"--look {look_mode}): sense is the fixed camera's action")


def parse_joints(text) -> Optional[List[float]]:
    """A start configuration from the command line: one joint angle per arm
    joint, in radians, separated by commas.  Empty or None: None (the caller
    takes the caller's home joints, else TABLE_START_JOINTS)."""
    if text is None or not str(text).strip():
        return None
    try:
        joints = [float(v) for v in str(text).split(',')]
    except ValueError:
        raise ValueError(f"--eye-start-joints takes joint angles in radians "
                         f"separated by commas, not {text!r}") from None
    if len(joints) != len(robot_utils.REST_POSES):
        raise ValueError(f"--eye-start-joints takes {len(robot_utils.REST_POSES)} "
                         f"joint angles, got {len(joints)}")
    return joints


def place_arm(env, joints: Sequence[float]) -> bool:
    """Scene construction in a world of our own: the arm stands at ``joints``
    in the executing client and in the plan twin before the first image, and
    is held there, as _setup_scene opens the fingers.  A start configuration
    that touches a task body is refused.  An adopted world is its owner's:
    nothing is moved in it (the bridge's arm stands at its home already), and
    the camera is taken from where the arm is.  True when the arm was put."""
    if getattr(env, '_adopted', False):
        return False
    robot = env.objects['robot'].object_id
    arm = robot_utils.robot_model().arm_joints
    if len(joints) != len(arm):
        raise ValueError(f"the start configuration has {len(joints)} joints, "
                         f"the arm has {len(arm)}")
    for j, q in zip(arm, joints):
        p.resetJointState(robot, j, float(q), physicsClientId=env.client_id)
        p.setJointMotorControl2(robot, j, p.POSITION_CONTROL,
                                targetPosition=float(q), force=ARM_HOLD_FORCE,
                                physicsClientId=env.client_id)
        if env.plan_robot_id is not None:
            p.resetJointState(env.plan_robot_id, j, float(q), physicsClientId=env.plan_client_id)
    touched = sorted(
        name for name, info in env.objects.items()
        if name not in _NOT_TASK_BODIES
        and p.getClosestPoints(robot, info.object_id, 0.0,
                               physicsClientId=env.client_id))
    if touched:
        raise ValueError(f"the arm's start configuration touches {touched}: "
                         f"--eye arm and --eye fixed need a start configuration that is free")
    return True


def use_start_view(env, robot_id: Optional[int] = None) -> Dict[str, object]:
    """The env's observation camera becomes the arm camera at the arm's
    current joints in the executing client: its pose and its own image
    (CAMERA_ATTRIBUTES), and the shadow calculator's copy of the position.
    Every path that renders or casts from the env's camera does so from this
    view, with today's code, until the arm moves; follow_arm takes the view
    again before every env render.  Returns start_camera's dict."""
    if robot_id is None:
        robot_id = env.objects['robot'].object_id
    cam = start_camera(robot_id, env.client_id)
    for name in CAMERA_ATTRIBUTES:
        setattr(env, name, cam[name])
    env.shadow_calculator.camera_position = cam['camera_position']
    return cam


def follow_arm(env, robot_id: Optional[int] = None) -> None:
    """--eye arm, once the first image's camera is set (step 3): every env
    render from here on is the arm camera where the arm stands.  Each env
    render computes its matrices with env._view_and_projection_matrices()
    just before pybullet.getCameraImage (BoxelTestEnv's detect_objects,
    get_camera_observation and refresh_debug_camera_views, and every caller
    that renders with the env's matrices).  On this env alone that method
    first takes use_start_view's camera again at the arm's current joints,
    so the env's camera attributes and the shadow calculator's position
    follow the arm; the class's method then computes the matrices from the
    attributes as before.  Marks the env (following)."""
    if robot_id is None:
        robot_id = env.objects['robot'].object_id
    matrices = type(env)._view_and_projection_matrices

    def view_and_projection_matrices():
        use_start_view(env, robot_id)
        return matrices(env)

    env._view_and_projection_matrices = view_and_projection_matrices
    setattr(env, FOLLOW_FLAG, True)


def following(env) -> bool:
    """True on an env follow_arm marked (--eye arm), False on any other (None
    included).  Every path of step 3 outside main() reads the switch through
    this name."""
    return bool(getattr(env, FOLLOW_FLAG, False))


def start_camera(robot_id: int, physics_client: int = 0) -> Dict[str, object]:
    """The observation-camera attributes boxel_env reads (camera_position,
    camera_target, camera_up, fov, image_width, image_height, near_plane,
    far_plane) for the arm camera at the arm's current joints, and the 4 x 4
    pose they come from."""
    pose = robot_utils.wrist_camera_pose(robot_id, physics_client)
    pos = np.asarray(pose[:3, 3], dtype=float)
    return {
        'camera_pose': pose,
        'camera_position': pos,
        'camera_target': pos + np.asarray(pose[:3, 2], dtype=float),
        'camera_up': -np.asarray(pose[:3, 1], dtype=float),
        'fov': robot_utils.WRIST_CAMERA_FOV_DEG,
        'image_width': robot_utils.WRIST_CAMERA_WIDTH,
        'image_height': robot_utils.WRIST_CAMERA_HEIGHT,
        'near_plane': robot_utils.WRIST_CAMERA_NEAR,
        'far_plane': robot_utils.WRIST_CAMERA_FAR,
    }


def project(camera_pose: np.ndarray, points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Pixels (u right, v down) and depths along the optical axis of world
    ``points`` (n x 3) for a camera pose whose +z column is the optical axis,
    +x column image right and +y column image down."""
    pts = np.atleast_2d(np.asarray(points, dtype=float))
    rel = (pts - camera_pose[:3, 3]) @ camera_pose[:3, :3]
    z = rel[:, 2]
    f = _focal_px()
    safe = np.where(np.abs(z) < 1e-12, 1e-12, z)
    u = f * rel[:, 0] / safe + robot_utils.WRIST_CAMERA_WIDTH / 2.0
    v = f * rel[:, 1] / safe + robot_utils.WRIST_CAMERA_HEIGHT / 2.0
    return np.stack([u, v], axis=1), z


def box_in_frame(camera_pose: np.ndarray, lo: Sequence[float], hi: Sequence[float],
                 margin_px: float = FRAME_MARGIN_PX) -> bool:
    """True when all eight corners of the box [lo, hi] lie in front of the
    near plane and inside the image with ``margin_px`` to spare.  The image
    of a box is the hull of its corners, so this holds for the whole box."""
    lo = np.asarray(lo, dtype=float)
    hi = np.asarray(hi, dtype=float)
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                        for z in (lo[2], hi[2])])
    px, depth = project(camera_pose, corners)
    if np.any(depth <= robot_utils.WRIST_CAMERA_NEAR):
        return False
    w, h = robot_utils.WRIST_CAMERA_WIDTH, robot_utils.WRIST_CAMERA_HEIGHT
    return bool(np.all(px[:, 0] >= margin_px) and np.all(px[:, 0] <= w - margin_px)
                and np.all(px[:, 1] >= margin_px) and np.all(px[:, 1] <= h - margin_px))


def view_pose(view) -> np.ndarray:
    """The camera pose (4 x 4, project's convention) a render's view matrix
    was made from.  p.computeViewMatrix gives 16 numbers in column order; the
    rows of the matrix's rotation R are image right, image up and the optical
    axis backwards, and the camera sits at -R^T t.  The pose's +y column is
    image down: the up vector wrist_camera_matrices and start_camera pass is
    the pose's -y."""
    m = np.asarray(view, dtype=float).reshape(4, 4).T
    r = m[:3, :3]
    pose = np.eye(4)
    pose[:3, 0] = r[0]
    pose[:3, 1] = -r[1]
    pose[:3, 2] = -r[2]
    pose[:3, 3] = -r.T @ m[:3, 3]
    return pose


def in_frame(view, *boxes, margin_px: float = FRAME_MARGIN_PX) -> bool:
    """True when every box (lo, hi) lies wholly in the image of the render
    whose view matrix is ``view``: box_in_frame on view_pose's pose, with the
    arm camera's own image and the look's frame margin.  A check after an
    action gives an absence verdict (lost, a fragment observed empty) only
    when this holds for the believed box, and a presence verdict (re-pose,
    disturbed, toppled, a registration) only when it holds for the
    detection's box (execution.frame_judgement)."""
    pose = view_pose(view)
    return all(box_in_frame(pose, lo, hi, margin_px) for lo, hi in boxes)


def min_boxel_side(env) -> float:
    """The smallest boxel side of this env's free space (world_setup.build_world
    sets it): the grid's cell when the grid runs, else the octree's floor (the
    scene's automatic cell or --min-boxel-size).  The hidden regions' split
    stops there too (Hani, 10 Dec 2026: "not smaler than minimum")."""
    if getattr(env, 'use_uniform_grid', False):
        return float(env.uniform_grid_generator.cell_size)
    return float(env.free_space_generator.min_resolution)


def unseen_height(env) -> float:
    """How high the unseen regions reach over the table top (UNSEEN_TOP): as
    high as the smallest boxel, or up to the top of the free space's
    workspace."""
    if UNSEEN_TOP == 'workspace':
        return float(env.free_space_generator.ws_max[2]) - float(env.table_surface_height)
    return min_boxel_side(env)


def frame_planes(camera_pose: np.ndarray, margin_px: float = FRAME_MARGIN_PX
                 ) -> Tuple[np.ndarray, np.ndarray]:
    """The image's frame with ``margin_px`` to spare as five half-spaces
    a @ p + b >= 0 in world coordinates, with unit normals: the four planes
    through the camera and the frame's sides (box_in_frame's pixel tests)
    and the near plane (its depth test).  A point is in the frame when it is
    in all five; a box is when its eight corners are."""
    pose = np.asarray(camera_pose, dtype=float)
    f = _focal_px()
    tx = (robot_utils.WRIST_CAMERA_WIDTH / 2.0 - margin_px) / f
    ty = (robot_utils.WRIST_CAMERA_HEIGHT / 2.0 - margin_px) / f
    k = np.array([[1.0, 0.0, tx], [-1.0, 0.0, tx], [0.0, 1.0, ty], [0.0, -1.0, ty],
                  [0.0, 0.0, 1.0]])
    a = k @ pose[:3, :3].T
    a /= np.linalg.norm(a, axis=1, keepdims=True)
    b = -(a @ pose[:3, 3])
    b[4] -= robot_utils.WRIST_CAMERA_NEAR
    return a, b


def hide_side(scene_config) -> Optional[float]:
    """The side of the cube the seen rule (SEEN_WHEN_NO_ROOM) hides: the
    least side any object of the scene can be drawn with, as the scene
    declares it (SceneConfig.least_extent: 3 cm times SB_SCENE_SCALE for
    random pairs), a prior from the task, never a drawn body's size.  None
    when the rule is off or the scene declares no size (the default and the
    mixed scene, a SceneConfig of its own, or none, as the bridge passes):
    every voxel the minimum keeps whole is then kept whole, as before."""
    if not SEEN_WHEN_NO_ROOM:
        return None
    side = getattr(scene_config, 'least_extent', None)
    return None if side is None else float(side)


class SeenRule:
    """The seen rule (SEEN_WHEN_NO_ROOM) on the first picture: its camera,
    its frame with the margin (as unseen_pieces moves it in by the touch),
    the side of the cube, the table top the cube stands on and the window it
    stays in (the unseen space's, x_range and y_range).  test(blocks, kind)
    is the test split_mixed takes (seen_whole) for the voxels of one split
    among these blocks (world/free_space.seen_when_no_room); dropped counts,
    per kind ('unseen' or 'shadow'), the voxels it counted as seen."""

    def __init__(self, camera_pose: np.ndarray, side: float, table_z: float,
                 x_range: Sequence[float], y_range: Sequence[float],
                 margin_px: float = FRAME_MARGIN_PX):
        a, b = frame_planes(camera_pose, margin_px)
        self.frame = (a, b - _TOUCH_M)
        self.camera = np.asarray(camera_pose, dtype=float)[:3, 3].copy()
        self.side = float(side)
        self.table_z = float(table_z)
        self.window = ((float(x_range[0]), float(x_range[1])),
                       (float(y_range[0]), float(y_range[1])))
        self.dropped = {'unseen': 0, 'shadow': 0}
        # Hani, 11 Dec 2026 ("just exclcude the entire bb from shaodw and
        # free before the first reboxelize"): the whole box of every voxel the
        # rule drops, with its kind; world_setup.first_observation makes the
        # first free space with these boxes as obstacles, so such a voxel is
        # neither a hidden region nor free space there.
        self.excluded: List[Tuple[np.ndarray, np.ndarray, str]] = []

    def test(self, blocks, kind: str):
        """The test for a split among ``blocks`` (their boxes, lo and hi):
        True when a node counts as seen; each such node is counted.  Hani's
        loose test (11 Dec 2026, "does a whole cube fit inside A's strip"):
        the cube wholly inside the voxel (domain None), not reaching into it
        from the window; each dropped voxel's box is recorded in
        ``excluded``."""
        boxes = [(np.asarray(lo, dtype=float), np.asarray(hi, dtype=float))
                 for lo, hi in blocks]
        seen = seen_when_no_room(self.side, self.frame,
                                 [behind_planes(self.camera, lo, hi) for lo, hi in boxes],
                                 boxes, self.table_z, None)

        def counted(lo, hi):
            if not seen(lo, hi):
                return False
            self.dropped[kind] += 1
            self.excluded.append((np.array(lo, dtype=float), np.array(hi, dtype=float), kind))
            return True

        return counted


def seen_rule(camera_pose: np.ndarray, scene_config, table_z: float,
              x_range: Sequence[float], y_range: Sequence[float]) -> Optional[SeenRule]:
    """The first picture's seen rule in the window x_range by y_range, or
    None when the rule is off or the scene declares no object size
    (hide_side)."""
    side = hide_side(scene_config)
    return None if side is None else SeenRule(camera_pose, side, table_z, x_range, y_range)


def unseen_pieces(camera_pose: np.ndarray, lo: Sequence[float], hi: Sequence[float],
                  floor: float, margin_px: float = FRAME_MARGIN_PX, seen_whole=None
                  ) -> List[Tuple[np.ndarray, np.ndarray]]:
    """The part of the box [lo, hi] the first image does not show, as octree
    pieces (Hani, 10 Dec 2026: "split just lik boxles but not smaler than
    minimum"; world/free_space.split_mixed).  A node the image holds whole
    (box_in_frame, the first image's test as before) is seen and dropped; a
    node with no volume in the frame is unseen and kept whole, its x and y
    sides over HIDDEN_MAX_SIDE_M halved where ``floor`` allows; any other
    node is halved on every side whose halves stay at least ``floor`` long
    (the minimum boxel size, min_boxel_side), and one that cannot be halved
    is kept whole, uncut, though the image shows part of it, unless
    ``seen_whole`` (the seen rule, SeenRule.test; None: never) counts it as
    seen, and then it is dropped whole."""
    a, b = frame_planes(camera_pose, margin_px)
    inside = (a, b - _TOUCH_M)

    def seen(n_lo, n_hi):
        return box_in_frame(camera_pose, n_lo, n_hi, margin_px)

    def unseen(n_lo, n_hi):
        return clip_box(n_lo, n_hi, inside) is None

    return split_mixed(lo, hi, seen, unseen, floor, HIDDEN_MAX_SIDE_M, seen_whole)


def box_minus(lo: Sequence[float], hi: Sequence[float], other_lo: Sequence[float],
              other_hi: Sequence[float], min_side: float = UNSEEN_MIN_SIDE_M
              ) -> List[Tuple[np.ndarray, np.ndarray]]:
    """The box [lo, hi] minus the box [other_lo, other_hi], a plain
    axis-aligned difference (the idea of ShadowCalculator._subtract_aabb):
    up to six boxes, made in a fixed order, below and above the other box in
    x, then in y, then in z.  Boxes that share no volume (touching faces
    included) leave [lo, hi] whole.  A remainder with a side under
    ``min_side`` is dropped."""
    lo = np.array(lo, dtype=float)
    hi = np.array(hi, dtype=float)
    o_lo = np.asarray(other_lo, dtype=float)
    o_hi = np.asarray(other_hi, dtype=float)
    if not np.all(np.minimum(hi, o_hi) - np.maximum(lo, o_lo) > 0.0):
        return [(lo, hi)]
    out = []
    for axis in range(3):
        if lo[axis] < o_lo[axis]:
            part_hi = hi.copy()
            part_hi[axis] = o_lo[axis]
            out.append((lo.copy(), part_hi))
            lo[axis] = o_lo[axis]
        if hi[axis] > o_hi[axis]:
            part_lo = lo.copy()
            part_lo[axis] = o_hi[axis]
            out.append((part_lo, hi.copy()))
            hi[axis] = o_hi[axis]
    return [(a, b) for a, b in out if np.all(b - a >= min_side)]


def minus_known(boxes: Sequence[Tuple[np.ndarray, np.ndarray]],
                known: Sequence[BoxelData], min_side: float = UNSEEN_MIN_SIDE_M
                ) -> List[Tuple[np.ndarray, np.ndarray]]:
    """Each box minus every OBJECT box and SHADOW fragment in ``known``, in
    the order of ``known``, so no box shares a volume with what the first
    scan claims and every table point is in at most one hidden region (audit
    #68's rule).  The pieces of a box take its place in the list, in the
    order box_minus makes them."""
    claimed = [(np.asarray(b.min_corner, dtype=float), np.asarray(b.max_corner, dtype=float))
               for b in known if b.boxel_type in (BoxelType.OBJECT, BoxelType.SHADOW)]
    out = []
    for lo, hi in boxes:
        pieces = [(lo, hi)]
        for o_lo, o_hi in claimed:
            pieces = [part for a, b in pieces
                      for part in box_minus(a, b, o_lo, o_hi, min_side)]
        out.extend(pieces)
    return out


def merge_boxes(boxes: Sequence[Tuple[np.ndarray, np.ndarray]],
                max_side: Optional[float] = HIDDEN_MAX_SIDE_M
                ) -> List[Tuple[np.ndarray, np.ndarray]]:
    """The boxes merged (Hani, 2026-12-09: "just merge the same we always
    merge"): the merger of world/cell_merger.py (merge_free_space_cells), so
    two pieces become one only when they match on two axes and touch on the
    third, and never into a box with an x or y side over ``max_side`` (Hani,
    10 Dec 2026: the hidden regions' merge only, never the free space's).  A
    merged box is the exact union of its pieces, so it claims nothing
    minus_known took away."""
    cells = [BoxelData(boxel_type=BoxelType.FREE_SPACE, min_corner=lo, max_corner=hi)
             for lo, hi in boxes]
    return [(b.min_corner, b.max_corner)
            for b in merge_free_space_cells(cells, max_side=max_side)]


def unseen_regions(camera_pose: np.ndarray, x_range: Sequence[float],
                   y_range: Sequence[float], table_z: float, height: float, *,
                   floor: float,
                   known: Sequence[BoxelData] = (),
                   margin_px: float = FRAME_MARGIN_PX,
                   min_side: float = UNSEEN_MIN_SIDE_M,
                   rule: Optional[SeenRule] = None
                   ) -> List[Tuple[np.ndarray, np.ndarray]]:
    """The part of the window the first image does not show, as that image's
    own cut (PLAN 11.16): the window from the table top to ``height`` above
    it in unseen pieces (unseen_pieces: no halving makes a side shorter than
    ``floor``, the minimum boxel size), merged (merge_boxes), each minus what
    an object box or a shadow fragment of the first scan claims (minus_known:
    a remainder with a side under ``min_side`` is dropped, one shorter than
    ``floor`` stays, the minimum being the split's), and the pieces merged
    again (merge_boxes).  No merge makes an x or y side over
    HIDDEN_MAX_SIDE_M (Hani, 10 Dec 2026); a piece ``floor`` keeps whole may
    be longer.  The boxes lie between the table top and ``height`` above it
    (a piece over a known box lower than that starts at the known box's top),
    in a fixed order, so a seed replays.  With ``rule`` (seen_rule; None:
    off) a voxel the image shows but for a part that cannot hold the rule's
    cube wholly is dropped as seen (SeenRule.test); the blocks are the first
    scan's object boxes."""
    lo = (float(x_range[0]), float(y_range[0]), float(table_z))
    hi = (float(x_range[1]), float(y_range[1]), float(table_z) + float(height))
    seen_whole = None
    if rule is not None:
        seen_whole = rule.test([(k.min_corner, k.max_corner) for k in known
                                if k.boxel_type == BoxelType.OBJECT], 'unseen')
    pieces = unseen_pieces(camera_pose, lo, hi, floor, margin_px, seen_whole)
    return merge_boxes(minus_known(merge_boxes(pieces), known, min_side))


def unseen_boxels(camera_pose: np.ndarray, x_range: Sequence[float],
                  y_range: Sequence[float], table_z: float, height: float, *,
                  floor: float,
                  known: Sequence[BoxelData] = (),
                  margin_px: float = FRAME_MARGIN_PX,
                  min_side: float = UNSEEN_MIN_SIDE_M,
                  rule: Optional[SeenRule] = None) -> List[BoxelData]:
    """unseen_regions as hidden-region boxels named unseen_000, unseen_001, ...
    in the regions' fixed order.  Each carries the table as its surface
    (on_surface 'table'; a piece over a lower known box starts at that box's
    top) and has no parent body: nothing the camera saw casts it, the image
    just ends there."""
    regions = unseen_regions(camera_pose, x_range, y_range, table_z, height, floor=floor,
                             known=known, margin_px=margin_px, min_side=min_side,
                             rule=rule)
    return [BoxelData(id=f"unseen_{i:03d}", boxel_type=BoxelType.SHADOW,
                      min_corner=lo, max_corner=hi,
                      on_surface='table', surface_z=float(table_z))
            for i, (lo, hi) in enumerate(regions)]
