"""
look_views.py: where the camera goes for a look, and what a look reveals
(path 9 of the dev tracks, BF#68; PLAN.md 3.3 and 3.4 of tracks/look).

A look stands the wrist camera inside a viewpoint boxel, a FREE_SPACE boxel of
the registry, at a pose this module chooses (the grid of cells only: also a
camera spot above the grid's height limit, and the facts name the
configuration's stand-in boxel instead, SPOT_PREFIX).  The choice is P5 of the plan, in
two stages, with no randomness:

  stage 1 (analytic, no rendering): positions on a lattice inside the boxel,
    clipped to the camera band, plus the point over the goal projected into
    the boxel; per position the orientations at the declared tilts and wrist
    yaws, and the orientation aimed at the goal's centre (LOOK_AT_CENTRE).
    Candidates the arm cannot reach (the planner's own envelope, ``reachable``)
    are dropped here, so the stage 2 tries go to reachable ones.  Each
    candidate is scored by projecting the goal's own ray endpoints into the
    camera and testing the believed boxes in front of them.
  stage 2 (the executor's rule): the best LOOK_TRIES candidates in score
    order get IK, a collision check and one wrist render in the plan twin; the
    first whose render shows the goal passes.  That one render then names
    every region and object the view covers (the static facts below).

The facts, for each certified configuration q inside viewpoint boxel v:
  (Config q) (config_for_boxel q v)
  (reveals q r)             r's ray endpoints (a region) or lattice (an
                            object) are in the frame and not hidden by the
                            robot or a support, up to the sense tolerance
  (blocks_look_at x b q r)  a registered body x, standing at boxel b, hides
                            part of that view: now (b is its own boxel) or
                            were it placed at an on-surface free cell b

Nothing here reads the executing world: the twin's bodies stand where the
belief puts them (BoxelTestEnv.sync_to_plan_client with the registry).

The full grid's group look (--grid-scope cells with --grid-look group; Hani 11
Dec 2026: "for the full grid we need to change look such that it can target
multiple boxels at the same time", an arm of its own: "it runs alongside full
grid single voxel look"): every unknown cell is a goal of its own, and a view
aimed at one small cell from close holds few of its neighbours whole.  So
before the goals one by one, the unknown cells that share a face are grouped
(cell_groups: no group wider in x or y than LOOK_GROUP_MAX_SIDE_M, 20 cm), and
each group is a goal of its own (group_goal):
the camera aims at the group's centre, from the free cells nearest the height
that frames it as far as the band allows, and a view counts only when it
reveals every cell of the group (_certify's ``members``).  A cell some such
view reveals clear gets no one-cell view of its own, so a plan looks at it
through a view of its whole group (or another goal's view that shows it too);
every other cell keeps the one-cell aim.  The facts, the domain and the
executor are those of every run.
"""

import hashlib
import math
import time
from dataclasses import dataclass, field, replace
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from world import interior_regions
from world import uniform_grid       # --grid-scope cells (Hani 9 Dec): the grid of cells only
from world import voxbox             # --grid-merge on (Hani 12 Dec): the camera spots merged
from acting import robot_utils
from world.boxel_data import BoxelData, BoxelType
from sensing import arm_eye          # --eye fixed (Hani 12 Dec): the fixed camera's views
from sensing.observe_views import (LOOK_IMAGE_MARGIN_PX, _quat, _render, lattice,
                           look_at_pose, view_boxel, wrist_render)
from sensing.perception import (SENSE_MARGINAL_BLOCKED_FRACTION,
                        first_surface_interceptors, project_points_to_pixels,
                        segment_aabb_hit_mask, sense_ray_slices)
from planning.streams import RobotConfig

# Declared before measuring (PLAN.md 3.4).
LOOK_TILTS = (0.0, math.radians(20.0), math.radians(35.0))   # from straight down
LOOK_YAWS = (0.0, math.pi / 2.0)             # the wrist's roll, as M8's looks
# Declared before the third smoke (the second showed the tilt set cannot look at a
# 0.45 m tall region from a camera held under the 0.45 m band): per position also the
# orientation aimed at the centre of the goal, at both yaws; a position straight over
# the centre adds nothing (that is tilt 0).
LOOK_AT_CENTRE = True
LOOK_LATTICE_FRACTIONS = (0.25, 0.75)        # per axis of the clipped boxel
LOOK_INSET_M = 0.015                         # a pose stays this far inside its boxel
LOOK_BAND_CLEARANCE_M = 0.12                 # over the highest believed body near it
LOOK_BAND_NEAR_M = 0.10                      # what "near" means for that rule
LOOK_BAND_TOP_M = 0.45                       # over the table
LOOK_TRIES = 3                               # stage 2 attempts per (goal, boxel)
LOOK_BOXELS_PER_GOAL = 2                     # distinct viewpoints that reveal a goal
LOOK_BOXELS_RANKED = 4                       # boxels tried per goal to get there
LOOK_BOXEL_TOL_M = 0.01                      # the executor's inflation of the boxel
LOOK_TOL_REGION = SENSE_MARGINAL_BLOCKED_FRACTION
LOOK_TOL_OBJECT = 0.0
# Declared before measuring (PLAN.md 11.13, after the development run of
# 2026-11-13, seed 100).  An object's look goal is its believed box grown in x
# and y by its pose radius; a radius that is not finite, or beyond this cap
# (the gripper's half opening), counts as the cap.
LOOK_OBJECT_GROW_MAX_M = 0.04
# Two camera poses are one view when their positions lie this close and their
# optical axes this near (LookViews.refute).
LOOK_SAME_VIEW_M = 0.01
LOOK_SAME_VIEW_RAD = math.radians(2.0)
# Declared before measuring (PLAN.md 11.14, after the development run of
# 2026-11-13, seed 107).  A registered body standing in or at a region (its
# believed box overlaps or touches it) is seen at the endpoints inside its
# believed box grown by this, for the pose error; the endpoints behind it are
# hidden by it as by any other body.  look_action applies the same test.
LOOK_CONTENT_TOL_M = 0.005
# --grid-look (Hani 11 Dec 2026), set by configure_grid_look every run: 'cell'
# (the default) is the one-cell look of every run; 'group' (the full grid
# only, --grid-scope cells) aims a look at a group of unknown cells (module
# docstring).  Its views are named look_grp_<first cell>_<boxel>_<digest>, so
# a run's plan shows them.
GRID_LOOK = 'cell'
# Hani 11 Dec 2026, "make it 20": no group wider than this in x or y.
LOOK_GROUP_MAX_SIDE_M = 0.20
GROUP_PREFIX = 'grp_'
# Hani 13 Dec 2026, the height limit of the grid of cells only (world/boxel_env.py
# GRID_TOP_M; "cant we just remove this requirement?"): the grid ends low in or under
# the camera band, so the camera spots are also taken from the space above it, up to
# the grid's old top, split as the run splits free space (_camera_space).  Camera spots
# only: no fact, cell or region, no ray test, no place, not in the registry.  A view
# found there names its configuration's stand-in viewpoint boxel, as the fixed
# camera's views do (observe_views.view_boxel).
SPOT_PREFIX = 'spot_'
SPOT_SPACE_TOP_M = 0.5                       # the grid's old top over the table


def configure_grid_look(value) -> None:
    """--grid-look: 'cell' (the default) or 'group'."""
    global GRID_LOOK
    v = str(value if value is not None else 'cell').strip().lower()
    if v not in ('cell', 'group'):
        raise ValueError(f"--grid-look must be cell or group, got {value!r}")
    GRID_LOOK = v


_FOV_V_HALF_TAN = 240.0 / 525.0              # the wrist camera, robot_utils


def camera_pose(position, tilt: float, yaw: float, toward_xy) -> np.ndarray:
    """The 4 x 4 wrist-camera pose at ``position``: the optical axis tilted
    ``tilt`` from straight down toward ``toward_xy``, rolled ``yaw`` about it.
    tilt 0 and yaw 0 is observe_views.look_configs' pose."""
    pos = np.asarray(position, dtype=float)
    d = np.asarray(toward_xy, dtype=float)[:2] - pos[:2]
    az = math.atan2(d[1], d[0]) if float(np.hypot(d[0], d[1])) > 1e-3 else 0.0
    f = np.array([math.sin(tilt) * math.cos(az), math.sin(tilt) * math.sin(az),
                  -math.cos(tilt)])
    a = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    x = a - float(a @ f) * f
    x = x / np.linalg.norm(x)
    cam = np.eye(4)
    cam[:3, :3] = np.column_stack([x, np.cross(f, x), f])
    cam[:3, 3] = pos
    return cam


@dataclass
class LookGoal:
    """A region a look may hypothesise a target in, or an object whose pose a
    look may re-measure."""
    id: str
    kind: str                       # 'region' or 'object'
    lo: np.ndarray
    hi: np.ndarray
    slices: List[np.ndarray]        # ray endpoints, one array per slice
    tol: float                      # the blocked fraction a view may lose
    margin_px: int                  # the image margin an endpoint needs
    probe: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))

    @property
    def centre(self) -> np.ndarray:
        return (self.lo + self.hi) / 2.0


def config_name(goal_id: str, boxel_id: str, q) -> str:
    """look_<goal>_<boxel>_<digest of the joints>.  A RobotConfig is compared
    and hashed by its name (streams.RobotConfig), and the configuration the
    arm stands in keeps its name over plan calls.  A name numbered within one
    plan call can therefore come back in the next call on other joints, and
    the planner then takes the new configuration for the one the arm is in:
    no move, and the look runs from the old pose (development run of
    2026-11-13, seed 103, track/look c3d0375).  With the joints in the name,
    equal names are equal configurations."""
    joints = np.round(np.asarray(q, dtype=float), 6) + 0.0      # no negative zero
    return f"look_{goal_id}_{boxel_id}_{hashlib.sha1(joints.tobytes()).hexdigest()[:8]}"


def _corners_and_centre(lo, hi) -> np.ndarray:
    pts = [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
           for z in (lo[2], hi[2])]
    pts.append(((np.asarray(lo) + np.asarray(hi)) / 2.0).tolist())
    return np.array(pts, dtype=float)


def _region_tol() -> float:
    """A region's tolerance: the sense's share; with --grid-scope cells the
    label rule's (Hani 12-13 Dec 2026: any hidden point by default, more than
    5 % of a slice with --grid-hidden-rule 5pct), as the look judges it."""
    if uniform_grid.SCOPE == 'cells':
        return uniform_grid.HIDDEN_SHARE or 0.0
    return LOOK_TOL_REGION


def region_goal(boxel) -> LookGoal:
    lo = np.asarray(boxel.min_corner, dtype=float)
    hi = np.asarray(boxel.max_corner, dtype=float)
    slices, _ = sense_ray_slices(lo, hi)
    return LookGoal(boxel.id, 'region', lo, hi, [s.points for s in slices],
                    _region_tol(), 0, _corners_and_centre(lo, hi))


def group_goal(members: Sequence[LookGoal]) -> LookGoal:
    """The aim of a group of cells (the full grid): the box around them, with
    every cell's ray endpoints as its slices, so the worst cell decides as the
    worst slice decides for one cell; the box's corners and centre as its
    probe.  Named grp_<first cell>."""
    lo = np.min([g.lo for g in members], axis=0)
    hi = np.max([g.hi for g in members], axis=0)
    return LookGoal(GROUP_PREFIX + members[0].id, 'region', lo, hi,
                    [s for g in members for s in g.slices], members[0].tol, 0,
                    _corners_and_centre(lo, hi))


_FACES = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))


def cell_groups(goals: Sequence[LookGoal], max_side: float) -> List[List[LookGoal]]:
    """The groups of the unknown cells among ``goals`` (the region goals named
    cell_<ix>_<iy>_<iz>, uniform_grid.UniformGridGenerator.cell_name): the
    cells that share a face with each other.  A group wider than ``max_side``
    in x or y is cut into blocks of the most whole cells that fit in it,
    counted from the group's own lowest index, so a group within the limit is
    never cut; a block that falls apart is one group per piece.  A lattice
    whose cell is itself wider than ``max_side`` has no groups.  A group of
    one cell is left out: its look is the one-cell aim.  The groups come in
    the order of their first cells' names, the blocks of a cut group in block
    order; a group's cells in the order of their names."""
    idx: Dict[str, tuple] = {}
    for g in goals:
        if g.kind != 'region':
            continue
        i = uniform_grid.UniformGridGenerator.index_of_name(g.id)
        if i is not None and len(i) == 3:
            idx[g.id] = tuple(int(a) for a in i)
    by_index = {i: gid for gid, i in idx.items()}
    goal_by_id = {g.id: g for g in goals}

    def pieces(ids) -> List[List[str]]:
        left = set(ids)
        out = []
        for start in sorted(ids):
            if start not in left:
                continue
            left.discard(start)
            piece, stack = [start], [start]
            while stack:
                ix, iy, iz = idx[stack.pop()]
                for dx, dy, dz in _FACES:
                    n = by_index.get((ix + dx, iy + dy, iz + dz))
                    if n is not None and n in left:
                        left.discard(n)
                        piece.append(n)
                        stack.append(n)
            out.append(sorted(piece))
        return out

    groups: List[List[LookGoal]] = []
    for piece in pieces(idx):
        # The lattice step: an unknown cell is its lattice cell inset by
        # uniform_grid.CELL_INSET on every side.
        g0 = goal_by_id[piece[0]]
        step = (g0.hi - g0.lo)[:2] + 2.0 * uniform_grid.CELL_INSET
        k = [int(math.floor(max_side / float(step[a]) + 1e-6)) for a in (0, 1)]
        if min(k) < 1:
            continue
        i0 = [min(idx[c][a] for c in piece) for a in (0, 1)]
        blocks: Dict[tuple, List[str]] = {}
        for c in piece:
            blocks.setdefault(((idx[c][0] - i0[0]) // k[0], (idx[c][1] - i0[1]) // k[1]),
                              []).append(c)
        for key in sorted(blocks):
            for part in pieces(blocks[key]):
                if len(part) > 1:
                    groups.append([goal_by_id[c] for c in part])
    return groups


def object_goal(boxel) -> LookGoal:
    """The believed box grown in x and y by the pose radius: a view of the
    goal holds the body wherever the belief allows it.  A body registered on
    a sliver (a look past the edge of a block) has a box that the same view
    sees whole by construction; the body it belongs to may reach behind the
    block (PLAN.md 11.13)."""
    lo = np.array(boxel.min_corner, dtype=float)
    hi = np.array(boxel.max_corner, dtype=float)
    r = float(getattr(boxel, 'pose_radius', 0.0))
    grow = (LOOK_OBJECT_GROW_MAX_M if not math.isfinite(r)
            else min(max(r, 0.0), LOOK_OBJECT_GROW_MAX_M))
    lo[:2] -= grow
    hi[:2] += grow
    return LookGoal(boxel.id, 'object', lo, hi, [lattice(lo, hi)],
                    LOOK_TOL_OBJECT, LOOK_IMAGE_MARGIN_PX,
                    _corners_and_centre(lo, hi))


def without_other_bodies(goal: LookGoal, boxes) -> LookGoal:
    """An object's look goal without the points that lie inside another
    registered body's believed box: the body cannot stand where another
    body stands, so its grown box needs no view there.  Without this a
    neighbour closer than the pose radius stands inside the grown box and
    counts as hiding it from every view (seed 784, 30 Nov 2026: blue 9 mm
    from red, red's radius 21.6 mm, red's pose look blocked by blue from
    both views).  ``boxes``: [(boxel id, lo, hi)] of the registered bodies.
    A goal left with no point keeps its points."""
    if goal.kind != 'object':
        return goal
    others = [(lo, hi) for bid, lo, hi in boxes if bid != goal.id]

    def keep(pts):
        pts = np.asarray(pts, dtype=float).reshape(-1, 3)
        inside = np.zeros(len(pts), dtype=bool)
        for lo, hi in others:
            inside |= points_in_box(pts, lo, hi)      # grown by LOOK_CONTENT_TOL_M
        return pts if inside.all() else pts[~inside]

    return LookGoal(goal.id, goal.kind, goal.lo, goal.hi,
                    [keep(s) for s in goal.slices], goal.tol, goal.margin_px,
                    keep(goal.probe))


def _overlaps(lo_a, hi_a, lo_b, hi_b) -> bool:
    return bool(np.all(np.asarray(lo_a) <= np.asarray(hi_b))
                and np.all(np.asarray(hi_a) >= np.asarray(lo_b)))


def points_in_box(pts, lo, hi, tol: float = LOOK_CONTENT_TOL_M) -> np.ndarray:
    """Which of the points lie inside the box [lo, hi] grown by ``tol`` on
    every side.  The one test of PLAN.md 11.14, for the plan twin and the
    executor (look_action) alike."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    return (np.all(pts >= np.asarray(lo, dtype=float) - tol, axis=1)
            & np.all(pts <= np.asarray(hi, dtype=float) + tol, axis=1))


@dataclass
class Reveal:
    """What one view shows of one goal: whether it reveals it (the hard
    losses are within the tolerance) and which registered bodies hide part of
    it, so a plan may clear them first."""
    hard_frac: float
    total_frac: float
    revealed: bool
    blockers: List[str]


@dataclass
class Cert:
    """A certified look configuration."""
    config: RobotConfig
    boxel: str
    goal: Optional[str]
    reveals: Dict[str, Reveal]
    camera: np.ndarray


class LookViews:
    """The static look facts of one plan call, computed in the plan twin."""

    def __init__(self, views, reachable: Optional[Callable] = None):
        self.views = views                       # observe_views.ObserveViews
        self.env = views.env
        self.client = views.client
        self.robot = views.robot
        self.reachable = reachable               # callable(ee xyz) -> bool
        self.last_stats: Dict[str, object] = {}
        self.last_certs: List[Cert] = []
        # {goal id: camera poses whose executed image did not give its pose}
        self.refuted: Dict[str, List[np.ndarray]] = {}
        # --eye fixed: the planner's home configuration (planner_setup sets
        # it), one of the configurations the arm may stand in for a look.
        self.home_config = None

    # ----- views the executor's image refuted -----------------------------

    def refute(self, goal_id: str, q) -> None:
        """The executor's image from joint positions ``q`` did not give
        ``goal_id``'s pose: that view no longer counts as revealing it, until
        forget().  The counterpart of the centred look removing its own
        configuration (PLAN.md 11.13)."""
        self.refuted.setdefault(str(goal_id), []).append(self._camera_pose_at(q))

    def forget(self, goal_id: str) -> None:
        """The body was re-registered or re-posed: its views count again."""
        self.refuted.pop(str(goal_id), None)

    def _is_refuted(self, goal_id: str, cam) -> bool:
        for old in self.refuted.get(str(goal_id), ()):
            if (float(np.linalg.norm(cam[:3, 3] - old[:3, 3])) <= LOOK_SAME_VIEW_M
                    and float(cam[:3, 2] @ old[:3, 2]) >= math.cos(LOOK_SAME_VIEW_RAD)):
                return True
        return False

    def _withdraw(self, reveals: Dict[str, Reveal], cam) -> None:
        """A refuted view does not reveal the goal it failed on."""
        for gid, rv in list(reveals.items()):
            if rv.revealed and self._is_refuted(gid, cam):
                reveals[gid] = Reveal(rv.hard_frac, rv.total_frac, False, [])
                self.last_stats['refuted'] = int(self.last_stats.get('refuted', 0)) + 1

    # ----- the render's rule ----------------------------------------------

    def _evaluate(self, goal: LookGoal, depth_m, seg, view, proj,
                  movable: Dict[int, str],
                  content: Dict[int, Optional[tuple]]) -> Reveal:
        """The executor's own render rule for one goal: an endpoint is lost
        when it is outside the frame (or the margin) or a surface other than
        a registered body stands in front of it; a registered body in front
        is a blocker (a plan may relocate it).  The goal's own content is
        seen (``content``, _content): an object's own body wherever it stands
        in front, a body standing in or at a region at the endpoints inside
        its believed box (points_in_box); the endpoints behind it are hidden
        by it as by any other body (PLAN.md 11.14).  The worst slice decides,
        as sense_shadow_from_render does."""
        h, w = np.asarray(depth_m).shape
        worst_hard = worst_total = 0.0
        counts: Dict[int, int] = {}
        needed: set = set()
        per_slice = []
        for pts in goal.slices:
            n = len(pts)
            rows, cols, _d, in_view = project_points_to_pixels(pts, view, proj, w, h)
            m = goal.margin_px
            inside = in_view.copy()
            if m:
                inside &= ((rows >= m) & (cols >= m)
                           & (rows <= h - 1 - m) & (cols <= w - 1 - m))
            icp, hids, _ = first_surface_interceptors(pts, depth_m, seg, view, proj)
            # The goal's own content at an endpoint, seen: an object's own
            # body wherever it stands in front, a body in or at a region where
            # the endpoint lies inside its believed box (points_in_box).
            seen = np.zeros(n, dtype=bool)
            for hid, box in content.items():
                at = hids == hid
                seen |= at if box is None else at & points_in_box(pts, *box)
            hard = ~inside
            mov = np.zeros(n, dtype=bool)
            slice_counts: Dict[int, int] = {}
            for i in np.nonzero(inside & icp)[0]:
                hid = int(hids[i])
                if seen[i]:
                    continue
                if hid in movable:
                    mov[i] = True
                    slice_counts[hid] = slice_counts.get(hid, 0) + 1
                else:
                    hard[i] = True
            n_hard = int(np.count_nonzero(hard))
            n_mov = int(np.count_nonzero(mov))
            worst_hard = max(worst_hard, n_hard / n)
            worst_total = max(worst_total, (n_hard + n_mov) / n)
            per_slice.append((n, n_hard, n_mov, slice_counts))
        revealed = worst_hard <= goal.tol
        if revealed and worst_total > goal.tol:
            # The census rule (compute_shadow_blockers): list a body only as
            # far as removing it is needed to bring the slice under tolerance.
            for n, n_hard, n_mov, slice_counts in per_slice:
                remaining = n_hard + n_mov
                if remaining / n <= goal.tol:
                    continue
                for hid, cnt in sorted(slice_counts.items(), key=lambda kv: -kv[1]):
                    needed.add(hid)
                    remaining -= cnt
                    if remaining / n <= goal.tol:
                        break
        return Reveal(worst_hard, worst_total, revealed,
                      sorted(movable[b] for b in needed))

    def _probe(self, goal: LookGoal, cam_pos, view, proj, boxes,
               full: bool) -> Tuple[float, float]:
        """Stage 1's analytic rule: (hard fraction, total fraction) from the
        projection and the believed boxes alone.  ``boxes`` are the
        registered bodies.  The render's rule (_content, _evaluate): an
        object's own body does not hide it; a body standing in or at a
        region hides the endpoints behind it and not the ones inside its
        box; any other body hides every endpoint behind it."""
        h, w = robot_utils.WRIST_CAMERA_HEIGHT, robot_utils.WRIST_CAMERA_WIDTH
        slices = goal.slices if full else [goal.probe]
        worst_hard = worst_total = 0.0
        for pts in slices:
            rows, cols, _d, in_view = project_points_to_pixels(pts, view, proj, w, h)
            m = goal.margin_px
            inside = in_view.copy()
            if m:
                inside &= ((rows >= m) & (cols >= m)
                           & (rows <= h - 1 - m) & (cols <= w - 1 - m))
            hit = np.zeros(len(pts), dtype=bool)
            for bid, lo, hi in boxes:
                if goal.kind == 'object' and bid == goal.id:
                    continue
                body_hit = segment_aabb_hit_mask(cam_pos, pts, lo, hi)
                if (goal.kind == 'region' and uniform_grid.SCOPE != 'cells'
                        and _overlaps(lo, hi, goal.lo, goal.hi)):
                    body_hit &= ~points_in_box(pts, lo, hi)
                hit |= body_hit
            n = len(pts)
            worst_hard = max(worst_hard, float(np.count_nonzero(~inside)) / n)
            worst_total = max(worst_total,
                              float(np.count_nonzero(~inside | hit)) / n)
        return worst_hard, worst_total

    # ----- the plan twin --------------------------------------------------

    def _movable(self, registry) -> Tuple[Dict[int, str], List[tuple]]:
        """{twin id: boxel id} and [(boxel id, lo, hi)] of the registered
        bodies: what stands in front of a view and may be relocated."""
        ids, boxes = {}, []
        for bd in registry.get_boxels_by_type(BoxelType.OBJECT):
            name = bd.object_name or bd.id
            tid = self.views._twin_id(name)
            if tid is None:
                continue
            ids[tid] = bd.id
            boxes.append((bd.id, np.asarray(bd.min_corner, dtype=float),
                          np.asarray(bd.max_corner, dtype=float)))
        return ids, boxes

    def _floor_at(self, xy, boxes, table_z: float) -> float:
        z = table_z
        for _bid, lo, hi in boxes:
            if (lo[0] - LOOK_BAND_NEAR_M <= xy[0] <= hi[0] + LOOK_BAND_NEAR_M
                    and lo[1] - LOOK_BAND_NEAR_M <= xy[1] <= hi[1] + LOOK_BAND_NEAR_M):
                z = max(z, float(hi[2]))
        return z

    def _ideal_height(self, goal: LookGoal) -> float:
        """Standoff over the goal's top that frames its larger side."""
        ext = goal.hi - goal.lo
        half = 0.5 * float(max(ext[0], ext[1]))
        return float(np.clip(1.15 * half / _FOV_V_HALF_TAN + 0.03, 0.18, 0.40))

    def _positions(self, goal: LookGoal, v, boxes, table_z: float) -> List[np.ndarray]:
        lo = np.asarray(v.min_corner, dtype=float)
        hi = np.asarray(v.max_corner, dtype=float)
        ilo = lo[:2] + np.where(hi[:2] - lo[:2] > 2 * LOOK_INSET_M, LOOK_INSET_M, 0.0)
        ihi = hi[:2] - np.where(hi[:2] - lo[:2] > 2 * LOOK_INSET_M, LOOK_INSET_M, 0.0)
        z_top = table_z + LOOK_BAND_TOP_M
        out: List[np.ndarray] = []

        def levels(xy, ideal: bool):
            z_lo = max(float(lo[2]), self._floor_at(xy, boxes, table_z) + LOOK_BAND_CLEARANCE_M)
            z_hi = min(float(hi[2]), z_top)
            if z_hi < z_lo:
                return []
            if ideal:
                return [float(np.clip(float(goal.hi[2]) + self._ideal_height(goal), z_lo, z_hi))]
            if z_hi - z_lo < 0.02:
                return [(z_lo + z_hi) / 2.0]
            return [z_lo + f * (z_hi - z_lo) for f in LOOK_LATTICE_FRACTIONS]

        for fx in LOOK_LATTICE_FRACTIONS:
            for fy in LOOK_LATTICE_FRACTIONS:
                xy = ilo + np.array([fx, fy]) * (ihi - ilo)
                if np.all(ihi - ilo < 1e-9):
                    xy = (ilo + ihi) / 2.0
                for z in levels(xy, False):
                    out.append(np.array([xy[0], xy[1], z]))
        xy = np.clip(goal.centre[:2], ilo, ihi)
        for z in levels(xy, True):
            out.append(np.array([xy[0], xy[1], z]))
        # Boxels thinner than a lattice step collapse onto the same points.
        uniq, seen = [], set()
        for pnt in out:
            key = tuple(np.round(pnt, 4))
            if key not in seen:
                seen.add(key)
                uniq.append(pnt)
        return uniq

    def _candidates(self, goal: LookGoal, v, boxes, table_z: float):
        """Stage 1: the candidate poses of one (goal, boxel) pair, as camera
        poses.  Tilt 0 is one pose per yaw whatever the azimuth; the pose aimed
        at the goal's centre follows each position's tilted ones."""
        cands = []
        centre = np.asarray(goal.centre, dtype=float)
        for pos in self._positions(goal, v, boxes, table_z):
            for tilt in LOOK_TILTS:
                for yaw in LOOK_YAWS:
                    cands.append(camera_pose(pos, tilt, yaw, goal.centre[:2]))
            if LOOK_AT_CENTRE and float(np.hypot(*(pos[:2] - centre[:2]))) > 1e-3:
                for yaw in LOOK_YAWS:
                    cands.append(look_at_pose(pos, centre, yaw))
        return cands

    def _reachable_cam(self, cam, ee_inv) -> bool:
        """The planner's reach envelope for the hand that carries ``cam``."""
        if self.reachable is None:
            return True
        return bool(self.reachable((cam @ ee_inv)[:3, 3]))

    def _score(self, cam, goal: LookGoal, others: Sequence[LookGoal], boxes,
               here: np.ndarray):
        view, proj = robot_utils.wrist_camera_matrices(cam)
        hard, total = self._probe(goal, cam[:3, 3], view, proj, boxes, True)
        n_reg = n_obj = 0
        for g in others:
            ph, pt = self._probe(g, cam[:3, 3], view, proj, boxes, False)
            if ph <= g.tol and pt <= g.tol:
                if g.kind == 'region':
                    n_reg += 1
                else:
                    n_obj += 1
        dist = float(np.linalg.norm(cam[:3, 3] - here))
        key = (hard <= goal.tol, total <= goal.tol, -round(total, 2),
               n_reg, n_obj, -round(dist, 2))
        return key, hard <= goal.tol

    def _camera_in(self, cam_xyz, v, tol: float) -> bool:
        lo = np.asarray(v.min_corner, dtype=float) - tol
        hi = np.asarray(v.max_corner, dtype=float) + tol
        return bool(np.all(cam_xyz >= lo) and np.all(cam_xyz <= hi))

    def _render_at(self, q) -> Tuple[np.ndarray, tuple]:
        self.views._set_arm(q)
        t0 = time.perf_counter()
        cam, _buf, depth_m, seg, view, proj = wrist_render(self.client, self.robot)
        self.last_stats['twin_render_s'] += time.perf_counter() - t0
        self.last_stats['twin_renders'] += 1
        return cam, (depth_m, seg, view, proj)

    @staticmethod
    def _content(goal: LookGoal, movable: Dict[int, str],
                 registry) -> Dict[int, Optional[tuple]]:
        """{twin id: believed box or None} of the registered bodies that are
        the goal's own content.  An object's goal: the body itself, None (it
        never hides itself).  A region: every body standing in or at it (its
        box overlaps or touches the region), with its box: a view sees it
        where it stands and it hides what lies behind it (_evaluate).  A cell
        cut from a shadow touches its caster, so a view from the caster's
        side is a view through the caster (PLAN.md 11.14)."""
        out: Dict[int, Optional[tuple]] = {}
        if goal.kind != 'object' and uniform_grid.SCOPE == 'cells':
            # Hani 12-13 Dec 2026 (--grid-scope cells): no body is a region's
            # content; a body in a cell hides the points behind its surface
            # (a movable blocker), as in the look and at the first image.
            return out
        # BF#65 (track/evalfinal, 2026-11-19): the cover standing over an interior region hides it
        # and is never its content, so the view counts it as a movable blocker (blocks_look_at)
        cover = (interior_regions.standing_cover_of(registry, registry.get_boxel(goal.id))
                 if goal.kind != 'object' else None)
        for tid, bid in movable.items():
            if goal.kind == 'object':
                if bid == goal.id:
                    out[tid] = None
                continue
            if cover is not None and bid == cover.id:
                continue
            bd = registry.get_boxel(bid)
            if _overlaps(bd.min_corner, bd.max_corner, goal.lo, goal.hi):
                out[tid] = (np.asarray(bd.min_corner, dtype=float),
                            np.asarray(bd.max_corner, dtype=float))
        return out

    def _statuses(self, goals, render, movable, registry) -> Dict[str, Reveal]:
        depth_m, seg, view, proj = render
        out = {}
        for g in goals:
            content = self._content(g, movable, registry)
            out[g.id] = self._evaluate(g, depth_m, seg, view, proj, movable, content)
        return out

    def _certify(self, cam, goal: LookGoal, v, goals, movable, registry,
                 require_clear: bool = False,
                 members: Optional[Sequence[LookGoal]] = None) -> Optional[Cert]:
        """Stage 2 for one candidate pose: IK, collision, one render.
        ``require_clear``: the goal already has a clear view, so a further
        viewpoint is only worth having if it is clear too.  The
        configuration is named after its joints (config_name).
        ``members``: the cells of a group (the full grid; ``goal`` is then
        its group_goal): the render must reveal every one of them, and with
        ``require_clear`` every one clear."""
        ee = cam @ np.linalg.inv(self.views._ee_to_camera())
        if self.reachable is not None and not self.reachable(ee[:3, 3]):
            self.last_stats['unreachable'] += 1
            return None
        q = robot_utils.solve_ik(self.robot, ee[:3, 3], _quat(ee[:3, :3]),
                                 physics_client=self.client)
        self.last_stats['look_ik'] += 1
        if q is None:
            self.last_stats['ik_fail'] += 1
            return None
        if not robot_utils.is_config_collision_free(
                self.robot, q, physics_client=self.client, log_collisions=False):
            self.last_stats['collide'] += 1
            return None
        cam_real, render = self._render_at(q)
        if not self._camera_in(cam_real[:3, 3], v, LOOK_BOXEL_TOL_M / 2.0):
            self.last_stats['left_boxel'] += 1
            return None
        reveals = self._statuses(goals, render, movable, registry)
        self._withdraw(reveals, cam_real)
        if any(not reveals[g.id].revealed or (
                require_clear and reveals[g.id].total_frac > g.tol)
               for g in (members or (goal,))):
            self.last_stats['render_rejected'] += 1
            return None
        return Cert(RobotConfig(joint_positions=np.asarray(q),
                                name=config_name(goal.id, v.id, q)),
                    v.id, goal.id, reveals, cam_real)

    def _camera_space(self, table_z: float) -> List[BoxelData]:
        """The camera spots above the height limit (SPOT_PREFIX): the space
        from the grid's top up to SPOT_SPACE_TOP_M over the table, in cells
        of the grid's size over its x and y window (the full grid), merged by
        voxbox's own rule into boxes when --grid-merge is on (voxbox.grow:
        every spot is free, so the space is one box)."""
        g = self.env.uniform_grid_generator
        bottom = float(g.ws_max[2]) - table_z
        if bottom >= SPOT_SPACE_TOP_M:
            return []
        space = uniform_grid.UniformGridGenerator(
            table_z, cell_size=g.cell_size,
            table_x_range=(float(g.ws_min[0]), float(g.ws_max[0])),
            table_y_range=(float(g.ws_min[1]), float(g.ws_max[1])),
            bottom=bottom, top=SPOT_SPACE_TOP_M)
        cells = space.indices()
        boxes = (voxbox.grow({i: ('free',) for i in cells}, cells) if voxbox.ON
                 else [(i, i, ('free',)) for i in cells])
        out = []
        for first, last, _t in boxes:
            name = SPOT_PREFIX + '_'.join(str(i) for i in first)
            if last != first:
                name += '_to_' + '_'.join(str(i) for i in last)
            out.append(BoxelData(id=name, boxel_type=BoxelType.FREE_SPACE,
                                 min_corner=space.cell_box(first)[0],
                                 max_corner=space.cell_box(last)[1]))
        return out

    def _free_boxels(self, registry, table_z: float):
        out = []
        boxes = list(registry.get_boxels_by_type(BoxelType.FREE_SPACE))
        if uniform_grid.cells_only(self.env):
            boxes += self._camera_space(table_z)       # the height limit (Hani 13 Dec 2026)
        for b in boxes:
            if float(b.max_corner[2]) < table_z + LOOK_BAND_CLEARANCE_M:
                continue
            if float(b.min_corner[2]) > table_z + LOOK_BAND_TOP_M:
                continue
            out.append(b)
        return out

    def _rank(self, goal: LookGoal, free, used: set, height: Optional[float] = None):
        # ``height`` (the full grid's group look, _group_views): among the
        # boxels at the same horizontal distance, the one whose height range
        # lies nearest that camera height first.  The full grid's free space
        # is single cells, so without it the boxels tried are the lowest
        # cells of the column over the centre, too low to frame a group.
        def key(b):
            lo, hi = np.asarray(b.min_corner), np.asarray(b.max_corner)
            d = np.maximum(np.maximum(lo[:2] - goal.centre[:2], goal.centre[:2] - hi[:2]), 0.0)
            vol = float(np.prod(hi - lo))
            if height is not None:
                gap = max(float(lo[2]) - height, height - float(hi[2]), 0.0)
                return (round(float(np.hypot(d[0], d[1])), 3), round(gap, 3),
                        -round(vol, 6), b.id)
            return (round(float(np.hypot(d[0], d[1])), 3), -round(vol, 6), b.id)
        return sorted((b for b in free if b.id not in used), key=key)

    # ----- the facts ------------------------------------------------------

    def facts(self, registry, regions, objects, current_config,
              extent_classes: Optional[Dict[tuple, List[str]]] = None,
              place_cells: Optional[Sequence] = None) -> Tuple[List[tuple], Dict]:
        """The static look facts for this plan call (module docstring).
        ``regions``: SHADOW BoxelData a target may be hypothesised in.
        ``objects``: OBJECT BoxelData whose pose a look may re-measure.
        ``extent_classes``: {mm extents: [object ids]} of the bodies a plan may
        relocate; ``place_cells``: the on-surface free BoxelData they may be
        placed at (the placement facts)."""
        self.last_stats = {'twin_render_s': 0.0, 'twin_renders': 0, 'look_ik': 0,
                           'ik_fail': 0, 'collide': 0, 'unreachable': 0,
                           'left_boxel': 0, 'render_rejected': 0, 'refuted': 0,
                           'stage1': 0,
                           'goals': 0, 'certified': 0, 'no_view': [],
                           'placement_facts': 0, 'build_s': 0.0,
                           'groups': 0, 'group_views': 0, 'group_cells': 0}
        t_start = time.perf_counter()
        table_z = float(self.env.table_surface_height)
        goals: List[LookGoal] = ([region_goal(b) for b in sorted(regions, key=lambda b: b.id)]
                                 + [object_goal(b) for b in sorted(objects, key=lambda b: b.id)])
        self.last_stats['goals'] = len(goals)
        movable, boxes = self._movable(registry)
        goals = [without_other_bodies(g, boxes) for g in goals]
        saved = self.views._arm()
        certs: List[Cert] = []
        if arm_eye.fixed_only():
            # --eye fixed: every view is the fixed camera's (_fixed_certs).
            # The facts are the same ones, from the same rule; each view's
            # viewpoint boxel is its configuration's view pseudo-boxel.
            try:
                certs = self._fixed_certs(goals, movable, registry, current_config)
            finally:
                self.views._set_arm(saved)
            self.last_stats['no_view'] = [
                g.id for g in goals if not any(c.reveals[g.id].revealed for c in certs)]
            self.last_certs = certs
            self.last_stats['certified'] = len(certs)
            facts = [('Boxel', c.boxel) for c in certs] + self._facts_of(
                certs, goals, current_config, registry, extent_classes or {},
                place_cells or [])
            self.last_stats['build_s'] = time.perf_counter() - t_start
            return facts, self.last_stats
        try:
            here_cam = self._camera_at(current_config.joint_positions)
            ee_inv = np.linalg.inv(self.views._ee_to_camera())
            free = self._free_boxels(registry, table_z)
            # The configuration the arm is in: a look from where it stands
            # needs no move.
            cur = self._certify_current(current_config, free, goals, movable, registry)
            if cur is not None:
                certs.append(cur)
            # The full grid: the groups of cells first; a cell a group view
            # reveals clear needs no one-cell view (module docstring).
            covered = (self._group_views(certs, goals, free, boxes, movable, registry,
                                         here_cam, ee_inv, table_z)
                       if GRID_LOOK == 'group' and uniform_grid.cells_only(self.env) else set())
            for goal in goals:
                if goal.id in covered:
                    continue
                def clear_boxels(goal=goal):
                    return {c.boxel for c in certs
                            if c.reveals[goal.id].revealed
                            and c.reveals[goal.id].total_frac <= goal.tol}
                used = {c.boxel for c in certs if c.reveals[goal.id].revealed}
                others = [g for g in goals if g.id != goal.id]
                tried = 0
                for v in self._rank(goal, free, used):
                    if len(clear_boxels()) >= LOOK_BOXELS_PER_GOAL or tried >= LOOK_BOXELS_RANKED:
                        break
                    tried += 1
                    require_clear = bool(clear_boxels())
                    cands = self._candidates(goal, v, boxes, table_z)
                    self.last_stats['stage1'] += len(cands)
                    scored = []
                    for i, cam in enumerate(cands):
                        if not self._reachable_cam(cam, ee_inv):
                            self.last_stats['unreachable'] += 1     # never reaches stage 2
                            continue
                        key, ok = self._score(cam, goal, others, boxes, here_cam)
                        if ok and (key[1] or not require_clear):
                            scored.append((key, i))
                    scored.sort(key=lambda t: t[0], reverse=True)   # stable: ties keep order
                    got = None
                    for _key, i in scored[:LOOK_TRIES]:
                        got = self._certify(cands[i], goal, v, goals, movable, registry,
                                            require_clear)
                        if got is not None:
                            break
                    if got is not None:
                        certs.append(got)
                if not any(c.reveals[goal.id].revealed for c in certs):
                    self.last_stats['no_view'].append(goal.id)
        finally:
            self.views._set_arm(saved)
        # The grid of cells only (the height limit, Hani 13 Dec 2026): a view's
        # viewpoint boxel is its configuration's stand-in (observe_views.view_boxel),
        # as with --eye fixed; the spot it was found in is in no fact.
        stand_in = uniform_grid.cells_only(self.env)
        if stand_in:
            certs = [replace(c, boxel=view_boxel(c.config)) for c in certs]
        self.last_certs = certs
        self.last_stats['certified'] = len(certs)
        facts = (([('Boxel', c.boxel) for c in certs] if stand_in else [])
                 + self._facts_of(certs, goals, current_config, registry,
                                  extent_classes or {}, place_cells or []))
        self.last_stats['build_s'] = time.perf_counter() - t_start
        return facts, self.last_stats

    def _fixed_certs(self, goals, movable, registry, current_config) -> List[Cert]:
        """--eye fixed (arm_eye.FIXED_ONLY; Hani, 12 Dec 2026: "its look will
        still look frm the same fixed camera so new looks wount help if theres
        an an occluder"): the one camera is the table's fixed one, so a view
        is that camera's image with the arm standing at a configuration.  The
        configurations are the sense's own (ObserveViews.sense_views) without
        "where the arm stands": home, and, for a goal home does not reveal,
        the retract configurations that are free of collision.  Where the arm
        stands is left out because a look is refused unless the arm reads
        within AT_CONFIG_TOL_RAD of its configuration (look_action.
        check_preconditions), and the arm need not stand at the configuration
        the plan names (measured 12 Dec 2026: 0.123 rad off after a place
        whose release check failed, and the same refused look was planned 18
        times); a move to home or to a retract configuration puts it there.
        One twin render
        from the fixed camera per configuration, judged by the look's own
        rule (_statuses): a goal is revealed when the frame holds it and
        neither the robot nor a support hides it, and the registered bodies
        in front are its blockers, so a plan must stand them somewhere else
        first.  The camera is in no boxel of the registry: a view's viewpoint
        boxel is its configuration's view pseudo-boxel (observe_views.
        view_boxel).  A refuted view (refute) is keyed by the hand camera's
        pose at its configuration, computed from the joints, never rendered:
        the fixed camera's own pose is the same for every configuration."""
        env = self.env
        view, proj = env._view_and_projection_matrices()
        cam = arm_eye.view_pose(view)
        first = [self.home_config if self.home_config is not None else current_config]
        names = {str(q.name) for q in first}
        retract = [RobotConfig(joint_positions=q, name=f"sense_retract_{k}")
                   for k, q in enumerate(self.views._retract_configs())
                   if q is not None and f"sense_retract_{k}" not in names]
        certs: List[Cert] = []
        shown: set = set()
        for ci, q in enumerate(first + retract):
            if ci >= len(first):
                if all(g.id in shown for g in goals):
                    break
                if not robot_utils.is_config_collision_free(
                        self.robot, q.joint_positions, physics_client=self.client,
                        log_collisions=False):
                    self.last_stats['collide'] += 1
                    continue
            self.views._set_arm(q.joint_positions)
            t0 = time.perf_counter()
            _buf, depth_m, seg = _render(self.client, view, proj, env.image_width,
                                         env.image_height, env.near_plane, env.far_plane)
            self.last_stats['twin_render_s'] += time.perf_counter() - t0
            self.last_stats['twin_renders'] += 1
            reveals = self._statuses(goals, (depth_m, seg, view, proj), movable, registry)
            self._withdraw(reveals, self._camera_pose_at(q.joint_positions))
            new = {gid for gid, rv in reveals.items() if rv.revealed} - shown
            if not new and (ci >= len(first) or not any(
                    rv.revealed for rv in reveals.values())):
                self.last_stats['render_rejected'] += 1
                continue
            shown |= new
            certs.append(Cert(q, view_boxel(q), None, reveals, cam))
        return certs

    def _group_views(self, certs: List[Cert], goals, free, boxes, movable, registry,
                     here_cam, ee_inv, table_z: float) -> set:
        """The full grid's group looks (module docstring), by the one-goal
        rule of facts() with the group in place of the goal: viewpoint boxels
        ranked by distance to the group's centre and then by how near their
        height lies to the camera height that frames the group (_rank's
        ``height``), at most LOOK_BOXELS_RANKED of them tried until
        LOOK_BOXELS_PER_GOAL give a view that reveals every cell clear, the
        best LOOK_TRIES candidates of each through stage 2, where the render
        must reveal every cell (_certify's ``members``).  The views go into
        ``certs``.  Returns the cells that a view revealing their whole group
        reveals clear."""
        covered: set = set()
        groups = cell_groups(goals, LOOK_GROUP_MAX_SIDE_M)
        self.last_stats['groups'] = len(groups)
        for members in groups:
            aim = group_goal(members)
            tol = {g.id: g.tol for g in members}

            def whole(c, clear=False, tol=tol):
                return all(c.reveals[i].revealed
                           and (not clear or c.reveals[i].total_frac <= t)
                           for i, t in tol.items())

            used = {c.boxel for c in certs if whole(c)}
            others = [g for g in goals if g.id not in tol]
            # The camera height that frames the group, where _positions can
            # put it: over the bodies near the centre by the band's clearance,
            # under the band's top.
            height = float(np.clip(float(aim.hi[2]) + self._ideal_height(aim),
                                   self._floor_at(aim.centre[:2], boxes, table_z)
                                   + LOOK_BAND_CLEARANCE_M,
                                   table_z + LOOK_BAND_TOP_M))
            tried = 0
            for v in self._rank(aim, free, used, height):
                clear = {c.boxel for c in certs if whole(c, True)}
                if len(clear) >= LOOK_BOXELS_PER_GOAL or tried >= LOOK_BOXELS_RANKED:
                    break
                tried += 1
                require_clear = bool(clear)
                cands = self._candidates(aim, v, boxes, table_z)
                self.last_stats['stage1'] += len(cands)
                scored = []
                for i, cam in enumerate(cands):
                    if not self._reachable_cam(cam, ee_inv):
                        self.last_stats['unreachable'] += 1     # never reaches stage 2
                        continue
                    # The group's own frame first: a pose that cannot hold
                    # every cell needs no score against the other goals.
                    view, proj = robot_utils.wrist_camera_matrices(cam)
                    if self._probe(aim, cam[:3, 3], view, proj, boxes, True)[0] > aim.tol:
                        continue
                    key, ok = self._score(cam, aim, others, boxes, here_cam)
                    if ok and (key[1] or not require_clear):
                        scored.append((key, i))
                scored.sort(key=lambda t: t[0], reverse=True)   # stable: ties keep order
                for _key, i in scored[:LOOK_TRIES]:
                    got = self._certify(cands[i], aim, v, goals, movable, registry,
                                        require_clear, members)
                    if got is not None:
                        certs.append(got)
                        self.last_stats['group_views'] += 1
                        break
            for c in certs:
                if whole(c):
                    covered.update(i for i, t in tol.items() if c.reveals[i].total_frac <= t)
        self.last_stats['group_cells'] = len(covered)
        return covered

    def _camera_pose_at(self, q) -> np.ndarray:
        saved = self.views._arm()
        try:
            self.views._set_arm(q)
            return robot_utils.wrist_camera_pose(self.robot, self.client)
        finally:
            self.views._set_arm(saved)

    def _camera_at(self, q) -> np.ndarray:
        return self._camera_pose_at(q)[:3, 3]

    def _certify_current(self, current_config, free, goals, movable, registry):
        cam_real, render = self._render_at(current_config.joint_positions)
        v = next((b for b in free if self._camera_in(cam_real[:3, 3], b, 0.0)), None)
        if v is None:
            return None
        reveals = self._statuses(goals, render, movable, registry)
        self._withdraw(reveals, cam_real)
        if not any(r.revealed for r in reveals.values()):
            return None
        return Cert(current_config, v.id, None, reveals, cam_real)

    def _facts_of(self, certs, goals, current_config, registry, extent_classes,
                  place_cells) -> List[tuple]:
        facts: List[tuple] = []
        goal_by_id = {g.id: g for g in goals}
        for c in certs:
            if c.config is not current_config:
                facts.append(('Config', c.config))
            facts.append(('config_for_boxel', c.config, c.boxel))
            for gid, rv in c.reveals.items():
                if not rv.revealed:
                    continue
                facts.append(('reveals', c.config, gid))
                for x in rv.blockers:
                    if uniform_grid.SCOPE == 'cells':
                        # The grid of cells only: x is no place of its own.
                        # This fact names the one cell the plan picks x from
                        # (uniform_grid.handle_cell, the cell of its
                        # obj_at_boxel fact); a pick takes x out of it.  The
                        # fact below is the one of every other run: a block
                        # the plan stacks (obj_at_boxel x x) hides again what
                        # it hid where it stood.
                        cell = uniform_grid.handle_cell(registry, x)
                        if cell is not None:
                            facts.append(('blocks_look_at', x, cell.id, c.config, gid))
                    facts.append(('blocks_look_at', x, x, c.config, gid))
                g = goal_by_id[gid]
                cam = c.camera[:3, 3]
                for key, members in sorted(extent_classes.items()):
                    ext = np.asarray(key, dtype=float) / 1000.0
                    for cell in place_cells:
                        cx, cy = float(cell.center[0]), float(cell.center[1])
                        floor_z = float(cell.min_corner[2])
                        vmin = np.array([cx - ext[0] / 2.0, cy - ext[1] / 2.0, floor_z])
                        vmax = np.array([cx + ext[0] / 2.0, cy + ext[1] / 2.0, floor_z + ext[2]])
                        if g.kind == 'object' and _overlaps(vmin, vmax, g.lo, g.hi):
                            continue
                        if self._placed_blocks(cam, g, vmin, vmax):
                            for x in members:
                                if x != gid:
                                    facts.append(('blocks_look_at', x, cell.id, c.config, gid))
                                    self.last_stats['placement_facts'] += 1
        return facts

    @staticmethod
    def _placed_blocks(cam, goal: LookGoal, vmin, vmax) -> bool:
        """Would a body filling [vmin, vmax] hide more of the goal than the
        view may lose?  Analytic, from the camera position.  A body placed in
        or at a region hides the endpoints behind it and not the ones inside
        its box (PLAN.md 11.14, _evaluate)."""
        at_region = goal.kind == 'region' and _overlaps(vmin, vmax, goal.lo, goal.hi)
        for pts in goal.slices:
            hits = segment_aabb_hit_mask(cam, pts, vmin, vmax)
            if at_region:
                hits = hits & ~points_in_box(pts, vmin, vmax)
            if float(np.count_nonzero(hits)) / len(pts) > goal.tol:
                return True
        return False
