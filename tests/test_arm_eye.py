"""Path 9: the geometry of the arm-camera-only mode (arm_eye.py).

No episode, no planner: a camera pose, the image's frame test, and the part of
the table the first image does not show as hidden regions: the window split by
halving only where a node is partly seen, never into a piece with a side under
the minimum boxel size, a partly seen node that cannot be halved kept whole,
merged with no x or y side over 40 cm, minus the first scan's boxes (Hani, 10
Dec 2026, the limit doubled to 40 cm on 11 Dec; PLAN 11.16, the first image's
own cut).  The wired case, on a scene of ours, is in tests/test_eye_switch.py.
"""
import math
import sys
from pathlib import Path

import numpy as np
import pybullet as p
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sensing import arm_eye  # noqa: E402
from sensing import observe_views  # noqa: E402
from acting import robot_utils  # noqa: E402
from world.boxel_data import BoxelData, BoxelType  # noqa: E402
from world.cell_merger import merge_free_space_cells  # noqa: E402
from world.free_space import clip_box, split_mixed  # noqa: E402
from test_look_views import world  # noqa: E402,F401

W, H = robot_utils.WRIST_CAMERA_WIDTH, robot_utils.WRIST_CAMERA_HEIGHT

# The arm camera at TAMPURA's home joints on our tabletop, as measured on
# 2026-11-12 (tracks/look/evidence/arm_camera_home_pose_20261112.txt): 0.263 m
# over the table top (z 0.325), 38.5 degrees from straight down toward +x.
POSE_A = np.array([[-0.04948, -0.7819, 0.62144, -0.22139],
                   [-0.99864, 0.02845, -0.04372, 0.0488],
                   [0.0165, -0.62276, -0.78224, 0.58832],
                   [0.0, 0.0, 0.0, 1.0]])
TABLE_Z = 0.325
WORKSPACE = ((-0.1, 0.70), (-0.40, 0.40))    # boxel_env's safe placement window


def _down(x, y, z):
    """A camera at (x, y, z) looking straight down: image right is world +x,
    image down is world -y."""
    pose = np.eye(4)
    pose[:3, 0] = (1.0, 0.0, 0.0)
    pose[:3, 1] = (0.0, -1.0, 0.0)
    pose[:3, 2] = (0.0, 0.0, -1.0)
    pose[:3, 3] = (x, y, z)
    return pose


def _pixels_from_matrices(pose, pts):
    view, proj = robot_utils.wrist_camera_matrices(pose)
    v = np.array(view, dtype=float).reshape(4, 4).T
    q = np.array(proj, dtype=float).reshape(4, 4).T
    clip = (q @ v @ np.c_[pts, np.ones(len(pts))].T).T
    ndc = clip[:, :3] / clip[:, 3:4]
    return np.stack([(ndc[:, 0] + 1.0) / 2.0 * W, (1.0 - ndc[:, 1]) / 2.0 * H], axis=1)


@pytest.mark.parametrize('pose', [POSE_A, _down(0.1, -0.05, 0.9)])
def test_project_is_the_renderers_projection(world, pose):
    """arm_eye.project gives the pixel the wrist render's own matrices give."""
    rot = pose[:3, :3]
    assert np.allclose(rot.T @ rot, np.eye(3), atol=1e-3)     # the measured pose is rounded
    rng = np.random.RandomState(0)
    cam_pts = np.c_[rng.uniform(-0.2, 0.2, 40), rng.uniform(-0.15, 0.15, 40),
                    rng.uniform(0.2, 0.9, 40)]
    pts = cam_pts @ rot.T + pose[:3, 3]
    mine, depth = arm_eye.project(pose, pts)
    theirs = _pixels_from_matrices(pose, pts)
    assert np.all(depth > 0.0)
    assert np.allclose(mine, theirs, atol=0.6), np.abs(mine - theirs).max()


def test_start_camera_is_the_arm_cameras_pose(world):
    for j, q in zip(robot_utils.robot_model().arm_joints, robot_utils.REST_POSES):
        p.resetJointState(world.robot, j, q, physicsClientId=world.cid)
    cam = arm_eye.start_camera(world.robot, world.cid)
    pose = robot_utils.wrist_camera_pose(world.robot, world.cid)
    assert np.allclose(cam['camera_pose'], pose)
    assert np.allclose(cam['camera_position'], pose[:3, 3])
    assert np.allclose(np.asarray(cam['camera_target']) - cam['camera_position'], pose[:3, 2])
    assert np.allclose(cam['camera_up'], -pose[:3, 1])
    assert (cam['image_width'], cam['image_height']) == (W, H)
    assert cam['fov'] == robot_utils.WRIST_CAMERA_FOV_DEG
    assert (cam['near_plane'], cam['far_plane']) == (robot_utils.WRIST_CAMERA_NEAR,
                                                      robot_utils.WRIST_CAMERA_FAR)
    # The view and projection the env would build from these attributes are
    # the wrist render's own.
    view = p.computeViewMatrix(cameraEyePosition=list(cam['camera_position']),
                               cameraTargetPosition=list(cam['camera_target']),
                               cameraUpVector=list(cam['camera_up']))
    proj = p.computeProjectionMatrixFOV(fov=cam['fov'], aspect=W / H,
                                        nearVal=cam['near_plane'], farVal=cam['far_plane'])
    wview, wproj = robot_utils.wrist_camera_matrices(pose)
    assert np.allclose(view, wview, atol=1e-6) and np.allclose(proj, wproj, atol=1e-6)
    _cam, _buf, _depth, _seg, rview, rproj = observe_views.wrist_render(world.cid, world.robot)
    assert np.allclose(view, rview, atol=1e-6) and np.allclose(proj, rproj, atol=1e-6)


def test_straight_down_the_frame_is_the_rectangle_under_the_camera():
    """From height d over a box's top the image holds half-widths
    (W / 2 - margin) d / f by (H / 2 - margin) d / f."""
    cam_z, top = TABLE_Z + 0.50, TABLE_Z + 0.05
    pose = _down(0.2, 0.1, cam_z)
    f = (H / 2.0) / math.tan(math.radians(robot_utils.WRIST_CAMERA_FOV_DEG) / 2.0)
    d = cam_z - top
    hx = (W / 2.0 - arm_eye.FRAME_MARGIN_PX) * d / f
    hy = (H / 2.0 - arm_eye.FRAME_MARGIN_PX) * d / f
    inside = ([0.2 - hx + 1e-4, 0.1 - hy + 1e-4, TABLE_Z], [0.2 + hx - 1e-4, 0.1 + hy - 1e-4, top])
    assert arm_eye.box_in_frame(pose, *inside)
    for axis, half in ((0, hx), (1, hy)):
        lo, hi = np.array(inside[0]), np.array(inside[1])
        hi[axis] = (0.2, 0.1)[axis] + half + 2e-3          # 2 mm past the frame
        assert not arm_eye.box_in_frame(pose, lo, hi)
    # A box behind the camera is never in the frame.
    assert not arm_eye.box_in_frame(pose, [0.15, 0.05, cam_z + 0.1], [0.25, 0.15, cam_z + 0.2])


# ----- the part of the table the first image does not show ---------------------------

HEIGHT = 0.05            # the regions' height over the table in these cases
EPS = 1e-9
F = (H / 2.0) / math.tan(math.radians(robot_utils.WRIST_CAMERA_FOV_DEG) / 2.0)
# Straight down over the window's middle, 0.525 m over the box tops: there the
# frame holds x -0.012 to 0.612 and y -0.232 to 0.232 (at the table top, 5 cm
# lower, x -0.042 to 0.642 and y -0.254 to 0.254).
DOWN = _down(0.3, 0.0, TABLE_Z + HEIGHT + 0.525)
WINDOW = ((WORKSPACE[0][0], WORKSPACE[1][0], TABLE_Z),
          (WORKSPACE[0][1], WORKSPACE[1][1], TABLE_Z + HEIGHT))
# A minimum boxel size for the split: the 0.8 m window halves down to 0.05 m
# pieces in x and y (0.025 is under it); its height, HEIGHT, is not halved.
FLOOR = 0.03
# Known boxes: an object box taller than the regions, from the image into the
# far strip, and a shadow fragment lower than the regions, from the image into
# a side strip.
OBJ = ((0.50, -0.05, TABLE_Z), (0.65, 0.05, TABLE_Z + 0.10))
SHADOW = ((0.20, 0.15, TABLE_Z), (0.40, 0.30, TABLE_Z + 0.03))


def _known(kind, lo, hi):
    return BoxelData(boxel_type=kind, min_corner=np.array(lo, dtype=float),
                     max_corner=np.array(hi, dtype=float))


def _overlap(a, b):
    """True when the boxes a and b, each (lo, hi), share a volume; touching
    faces do not."""
    return bool(np.all(np.minimum(a[1], b[1]) - np.maximum(a[0], b[0]) > EPS))


def _in_any(pts, boxes):
    """For each point, whether it lies strictly inside one of the boxes."""
    if len(boxes) == 0:
        return np.zeros(len(pts), dtype=bool)
    lo = np.array([b[0] for b in boxes], dtype=float)
    hi = np.array([b[1] for b in boxes], dtype=float)
    q = pts[:, None, :]
    return np.any(np.all((q > lo[None]) & (q < hi[None]), axis=2), axis=1)


def _holders(pts, boxes):
    """For each point, how many of the boxes hold it, faces included."""
    lo = np.array([b[0] for b in boxes], dtype=float)
    hi = np.array([b[1] for b in boxes], dtype=float)
    q = pts[:, None, :]
    return np.sum(np.all((q >= lo[None]) & (q <= hi[None]), axis=2), axis=1)


def _points(n, seed):
    rng = np.random.RandomState(seed)
    return np.c_[rng.uniform(WORKSPACE[0][0], WORKSPACE[0][1], n),
                 rng.uniform(WORKSPACE[1][0], WORKSPACE[1][1], n),
                 rng.uniform(TABLE_Z, TABLE_Z + HEIGHT, n)]


def _seen(pose, pts):
    """Whether each point lies in the frame: in all of frame_planes' half-spaces."""
    a, b = arm_eye.frame_planes(pose)
    return np.all(pts @ a.T + b >= 0.0, axis=1)


@pytest.mark.parametrize('pose', [POSE_A, DOWN])
def test_the_frame_planes_are_the_test_of_box_in_frame(pose):
    """A point lies in the five half-spaces exactly when it projects inside
    the image with the margin to spare, in front of the near plane."""
    pts = _points(20000, 0)
    px, depth = arm_eye.project(pose, pts)
    m = arm_eye.FRAME_MARGIN_PX
    want = ((depth > robot_utils.WRIST_CAMERA_NEAR) & (px[:, 0] >= m) & (px[:, 0] <= W - m)
            & (px[:, 1] >= m) & (px[:, 1] <= H - m))
    assert np.array_equal(_seen(pose, pts), want)


def test_clip_box_is_the_box_around_the_part_inside():
    """The unit box cut by x + y >= 1.5 leaves the corner x, y >= 0.5; cut by
    x >= 2 it leaves nothing."""
    n = np.array([[1.0, 1.0, 0.0]]) / math.sqrt(2.0)
    lo, hi = clip_box((0, 0, 0), (1, 1, 1), (n, np.array([-1.5 / math.sqrt(2.0)])))
    assert np.allclose(lo, (0.5, 0.5, 0.0)) and np.allclose(hi, (1.0, 1.0, 1.0))
    assert clip_box((0, 0, 0), (1, 1, 1), (np.array([[1.0, 0.0, 0.0]]), np.array([-2.0]))) is None


@pytest.mark.parametrize('pose', [POSE_A, DOWN])
def test_the_unseen_pieces_hold_every_point_the_image_does_not_show(pose):
    """Every point of the window outside the frame lies in a piece, no two
    pieces share a volume, no piece has a side under the minimum (FLOOR; the
    height is the window's own), and a piece that holds a seen point is one
    the minimum allows no halving of (no side of 2 * FLOOR or more)."""
    pieces = arm_eye.unseen_pieces(pose, *WINDOW, FLOOR)
    assert pieces
    pts = _points(40000, 1)
    seen = _seen(pose, pts)
    assert np.all(_holders(pts[~seen], pieces) >= 1)
    for i, a in enumerate(pieces):
        assert np.all((a[1] - a[0])[:2] >= FLOOR - EPS)
        assert (a[1] - a[0])[2] == pytest.approx(HEIGHT)
        assert np.all((a[1] - a[0])[:2] <= arm_eye.HIDDEN_MAX_SIDE_M + EPS)
        assert not any(_overlap(a, b) for b in pieces[i + 1:])
        if np.any(_in_any(pts[seen], [a])):
            assert np.all((a[1] - a[0])[:2] < 2.0 * FLOOR - EPS), a


@pytest.mark.parametrize('pose', [POSE_A, DOWN])
def test_the_regions_are_the_pieces_merged_minus_the_known_boxes(pose):
    """The pieces merged, minus the first scan's boxes, merged again: no
    region shares a volume with a known box or another region, none has an x
    or y side over HIDDEN_MAX_SIDE_M, a point lies in a region only when it
    lies in a piece and in no known box (pieces under a millimetre aside),
    and the same list comes twice (a seed replays)."""
    known = [_known(BoxelType.OBJECT, *OBJ), _known(BoxelType.SHADOW, *SHADOW)]
    pieces = arm_eye.unseen_pieces(pose, *WINDOW, FLOOR)
    boxes = arm_eye.unseen_regions(pose, WORKSPACE[0], WORKSPACE[1], TABLE_Z, HEIGHT,
                                   floor=FLOOR, known=known)
    claimed = [(k.min_corner, k.max_corner) for k in known]
    for i, a in enumerate(boxes):
        assert np.all((a[1] - a[0])[:2] <= arm_eye.HIDDEN_MAX_SIDE_M + EPS)
        assert not any(_overlap(a, c) for c in claimed)
        assert not any(_overlap(a, b) for b in boxes[i + 1:])
    pts = _points(40000, 2)
    got = _in_any(pts, boxes)
    want = _in_any(pts, pieces) & ~_in_any(pts, claimed)
    assert not np.any(got & ~want)
    assert np.count_nonzero(want & ~got) <= 0.001 * len(pts)
    again = arm_eye.unseen_regions(pose, WORKSPACE[0], WORKSPACE[1], TABLE_Z, HEIGHT,
                                   floor=FLOOR, known=known)
    assert len(again) == len(boxes)
    assert all(np.array_equal(x[0], y[0]) and np.array_equal(x[1], y[1])
               for x, y in zip(boxes, again))


def test_a_window_the_image_does_not_show_is_halved_to_the_limit():
    """A camera that shows none of the window leaves it wholly unseen: its x
    and y sides are halved until none is over HIDDEN_MAX_SIDE_M (0.8 m: 0.4),
    its height is not, and the merger joins none of them, so 4 regions of 0.4
    by 0.4 m tile it."""
    pose = _down(3.0, 3.0, TABLE_Z + HEIGHT + 0.5)
    assert not np.any(_seen(pose, _points(2000, 3)))
    boxes = arm_eye.unseen_regions(pose, WORKSPACE[0], WORKSPACE[1], TABLE_Z, HEIGHT,
                                   floor=FLOOR)
    assert len(boxes) == 4
    for lo, hi in boxes:
        assert np.allclose(hi - lo, (0.4, 0.4, HEIGHT))
    assert sum(float(np.prod(hi - lo)) for lo, hi in boxes) == pytest.approx(0.8 * 0.8 * HEIGHT)
    for i, a in enumerate(boxes):
        assert not any(_overlap(a, b) for b in boxes[i + 1:])


def test_the_minimum_keeps_a_piece_over_the_limit_whole():
    """With a minimum of 0.45 m the 0.8 m window cannot be halved (0.4 is
    under the minimum): one region of 0.8 by 0.8 m, over HIDDEN_MAX_SIDE_M,
    not cut."""
    pose = _down(3.0, 3.0, TABLE_Z + HEIGHT + 0.5)
    boxes = arm_eye.unseen_regions(pose, WORKSPACE[0], WORKSPACE[1], TABLE_Z, HEIGHT,
                                   floor=0.45)
    assert len(boxes) == 1
    for lo, hi in boxes:
        assert np.allclose(hi - lo, (0.8, 0.8, HEIGHT))


def test_the_split_halves_each_side_on_its_own_and_never_under_the_minimum():
    """A mixed box of 0.4 by 0.1 by 0.1 m with a minimum of 0.1 m: x halves
    twice (0.2, 0.1), y and z not at all (0.05 is under the minimum); the
    pieces with none of the set are dropped, the rest kept whole."""
    def empty(lo, hi):
        return lo[0] >= 0.25

    def full(lo, hi):
        return hi[0] <= 0.25

    pieces = split_mixed((0.0, 0.0, 0.0), (0.4, 0.1, 0.1), empty, full, 0.1)
    got = sorted((round(float(lo[0]), 3), round(float(hi[0]), 3)) for lo, hi in pieces)
    assert got == [(0.0, 0.2), (0.2, 0.3)]
    for lo, hi in pieces:
        assert np.allclose((hi - lo)[1:], (0.1, 0.1))
    with pytest.raises(ValueError):
        split_mixed((0.0, 0.0, 0.0), (0.4, 0.1, 0.1), empty, full, 0.0)


def test_the_free_space_merge_keeps_no_limit():
    """The limit is the hidden regions' only: merge_free_space_cells without
    max_side joins two 0.25 m cells, with HIDDEN_MAX_SIDE_M it does not."""
    cells = [BoxelData(boxel_type=BoxelType.FREE_SPACE, min_corner=np.array([x, 0.0, 0.0]),
                       max_corner=np.array([x + 0.25, 0.1, 0.05])) for x in (0.0, 0.25)]
    assert len(merge_free_space_cells(cells)) == 1
    assert len(merge_free_space_cells(cells, max_side=arm_eye.HIDDEN_MAX_SIDE_M)) == 2


def test_the_unseen_boxels_are_the_regions_with_fixed_names_and_no_parent():
    known = [_known(BoxelType.OBJECT, *OBJ), _known(BoxelType.SHADOW, *SHADOW)]
    regions = arm_eye.unseen_regions(DOWN, WORKSPACE[0], WORKSPACE[1], TABLE_Z, HEIGHT,
                                     floor=FLOOR, known=known)
    boxels = arm_eye.unseen_boxels(DOWN, WORKSPACE[0], WORKSPACE[1], TABLE_Z, HEIGHT,
                                   floor=FLOOR, known=known)
    assert len(boxels) == len(regions) > 0
    assert [b.id for b in boxels] == [f"unseen_{i:03d}" for i in range(len(boxels))]
    for b, (lo, hi) in zip(boxels, regions):
        assert np.array_equal(b.min_corner, lo) and np.array_equal(b.max_corner, hi)
        assert b.boxel_type == BoxelType.SHADOW
        assert b.created_by_object is None and b.created_by_boxel_id is None
        assert b.on_surface == 'table' and b.surface_z == TABLE_Z


def test_a_camera_that_holds_the_whole_window_leaves_no_unseen_region():
    """From 1.2 m over the box tops the frame holds 0.71 by 0.53 m to either
    side of the window's middle; the window reaches 0.4 by 0.4."""
    d = 1.2
    pose = _down(0.3, 0.0, TABLE_Z + HEIGHT + d)
    assert (W / 2.0 - arm_eye.FRAME_MARGIN_PX) * d / F > 0.4
    assert (H / 2.0 - arm_eye.FRAME_MARGIN_PX) * d / F > 0.4
    assert arm_eye.box_in_frame(pose, *WINDOW)
    known = [_known(BoxelType.OBJECT, *OBJ)]
    assert arm_eye.unseen_regions(pose, WORKSPACE[0], WORKSPACE[1], TABLE_Z, HEIGHT,
                                  floor=FLOOR, known=known) == []
    assert arm_eye.unseen_boxels(pose, WORKSPACE[0], WORKSPACE[1], TABLE_Z, HEIGHT,
                                 floor=FLOOR) == []


def test_a_remainder_under_a_millimetre_is_dropped():
    """box_minus keeps a 1.1 mm remainder and drops a 0.9 mm one; a box that
    only touches the other's face stays whole."""
    lo, hi = (0.0, 0.0, 0.0), (0.1, 0.1, 0.1)
    assert arm_eye.box_minus(lo, hi, (0.0009, -1.0, -1.0), (1.0, 1.0, 1.0)) == []
    kept = arm_eye.box_minus(lo, hi, (0.0011, -1.0, -1.0), (1.0, 1.0, 1.0))
    assert len(kept) == 1
    assert np.allclose(kept[0][0], lo) and np.allclose(kept[0][1], (0.0011, 0.1, 0.1))
    whole = arm_eye.box_minus(lo, hi, (0.1, 0.0, 0.0), (0.2, 0.1, 0.1))
    assert len(whole) == 1
    assert np.array_equal(whole[0][0], lo) and np.array_equal(whole[0][1], hi)
