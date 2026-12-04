"""
pick_blockers.py: the facts of Part A of tracks/shadows/PLAN_BLOCKED_PICK.md
(--pick-blockers on, the boxel look only): which body stands in the hand's
way down to which pick.

Before every plan, PDDLStreamPlanner._build_init calls add_facts.  The robot's
own hand is put in the plan twin on the way of every pick the plan could
make, and the physics engine is asked which other body it comes nearer to
than the pose uncertainty the belief holds for the two.  The domain
(pick_domain.py) derives "this pick is blocked" from those facts and from
where the bodies stand, and the pick requires that it is not, so a plan that
needs the pick moves the blocker first.  Nothing else reads the facts.

The test, for each registered object o a plan could pick (not held, not the
tray, not given up on by the grasp stream) and each grip direction
sample_grasp offers for it (one per yaw; of the two approach heights the
higher, whose way down holds the lower one's):

  * the way: from the approach pose (o's box centre plus the grasp's offset,
    the pose compute_kin aims at) straight down to the contact pose
    (streams.contact_target, the pose execute_pick lowers to).  The approach
    gets its joints from the kin stream's own IK over its seeds, the contact
    from solve_ik seeded there, as execute_pick calls it.  A direction
    without IK at either end has no pick and is left out;
  * the samples: joint-space interpolation between the two, as the executor
    moves, at the motion check's own resolution (robot_utils.
    is_path_collision_free: at least RRT_EDGE_CHECKS samples, no joint more
    than PATH_CHECK_MAX_STEP_RAD apart between two, at most
    PATH_CHECK_MAX_SAMPLES);
  * the fingers: both at execute_pick's pre-grasp aperture (aperture below,
    the executor's expression copied with its numbers;
    tests/test_pick_blockers.py pins the executor's lines);
  * the question: p.getClosestPoints between the robot and each other body,
    within the sum of the two pose radii, counted on the gripper links only
    (robot_model().gripper_links, panda_link7 and every link below it).  Left
    out: the plane and the table (streams.support_body_ids), the tray, o
    itself, what o stands on (on_relations), the held body (it moves with
    the hand) and the robot.

The margins come from the belief, none is a number of ours.  A body's pose
radius as the look grows a box by it (look_views.LOOK_OBJECT_GROW_MAX_M: a
radius that is not finite, or beyond that cap, the gripper's half opening,
counts as the cap); for o, at most its believed commit margin, since the
pick needs obj_pose_known; for a body a plan places, PLACE_POSE_TOL, the
radius a commanded placement leaves.  The sum of the two, because
execute_pick re-aims its descent at a fresh detection of o (so the way moves
with o's true pose, within o's radius of the tested one) while the blocker
stands within its own radius of its box.

What a fact means across grip directions: a pick counts as blocked only when
EVERY direction the sampler offers (and that has IK) is blocked; then each
body that blocks at least one direction gives one fact
(blocks_pick x x_boxel o o_boxel), x where it stands now.  A body that blocks
one direction while another direction is free gives none.

Where a placement would block: for each body x a plan could hold (the held
one, and every registered object with a way of its own) and each cell a
place could put it on (a free cell on a surface with (boxel_fits x c) in the
init), x's twin is moved onto the cell (its box's floor on the cell's floor,
its centre over the cell's centre, upright, as a place leaves it) and the
ways of every other object o are tested again against x alone.  A box
prefilter skips the cells where x's box, grown by the margins, misses the
box a way sweeps.  A fact (blocks_pick x c o o_boxel) is given iff, with x on
c and the other bodies where they stand, every direction of o is blocked and
x on c blocks at least one.  Two bodies moved by one plan are not tested
together.

A target without a box (still hidden) gets no fact.  No simulator object is
read: the plan twin stands where the belief says (sync_to_plan_client).
Every joint and body moved is put back in a finally.  The global random
generator is not drawn from, and the grasp stream's name counter is put
back.  The search with the switch on is still not the switch-off search:
the domain file is another, and a look that finds the target ends the plan.
"""

import math
import time
from dataclasses import dataclass, field

import numpy as np
import pybullet as p

from acting import robot_utils
from acting.robot_utils import robot_model
from sensing import pose_belief
from sensing.look_views import LOOK_OBJECT_GROW_MAX_M
from world.boxel_data import BoxelType

# execute_pick's pre-grasp aperture (acting/execution.py, execute_pick): the
# finger limit, else the pinch half-width plus this clearance, plus the pose
# radius under M8's aperture rule.  Copied, not imported: the executor
# computes it inline.  tests/test_pick_blockers.py pins the executor's lines.
EXECUTOR_APERTURE_CLEARANCE_M = 0.008


@dataclass
class Way:
    """One grip direction's way down to a pick, tested in the plan twin."""
    grasp: object                 # the sampler's grasp (its highest approach)
    configs: list                 # arm joints along the way, approach first
    opening: float                # both finger joints (execute_pick's aperture)
    hits: set = field(default_factory=set)   # bodies within their distance
    swept: tuple = None           # (lo, hi): the box the gripper links sweep


# ----- the plan twin's calls (the only pybullet writes and reads here) ------

def _set_joints(robot, joints, values, cid, velocities=None):
    """Plan twin only: the given joints of the robot to the given values."""
    for k, (j, v) in enumerate(zip(joints, values)):
        w = 0.0 if velocities is None else float(velocities[k])
        p.resetJointState(robot, j, float(v), targetVelocity=w, physicsClientId=cid)


def _put_body(body, pos, orn, cid):
    """Plan twin only: a body to a pose."""
    p.resetBasePositionAndOrientation(body, [float(v) for v in pos], [float(v) for v in orn], physicsClientId=cid)


def _body_pose(body, cid):
    """Plan twin only: a body's pose, to put it back."""
    return p.getBasePositionAndOrientation(body, physicsClientId=cid)


def _aabb(body, cid, link=-1):
    """Plan twin only: the box of one link of a body (-1: its base)."""
    lo, hi = p.getAABB(body, link, physicsClientId=cid)
    return np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)


# ----- small pieces -----------------------------------------------------------

def _shaped(body, cid, links):
    """The links among ``links`` that have a collision shape (a link without
    one has no box worth reading)."""
    return [link for link in links
            if p.getCollisionShapeData(body, link, physicsClientId=cid)]


def _box(body, cid, links):
    """The box around ``links`` of ``body``, or None without a link."""
    boxes = [_aabb(body, cid, link) for link in links]
    if not boxes:
        return None
    return (np.min([b[0] for b in boxes], axis=0),
            np.max([b[1] for b in boxes], axis=0))


def _body_box(body, cid):
    """The box around every link with a collision shape, or None."""
    links = [-1] + list(range(p.getNumJoints(body, physicsClientId=cid)))
    return _box(body, cid, _shaped(body, cid, links))


def _meet(lo1, hi1, lo2, hi2) -> bool:
    return bool(np.all(lo1 <= hi2) and np.all(lo2 <= hi1))


def _near(robot, body, cid, distance, links) -> bool:
    """A gripper link within ``distance`` of ``body``."""
    for c in p.getClosestPoints(bodyA=robot, bodyB=body, distance=float(distance),
                                physicsClientId=cid):
        if c[3] in links:
            return True
    return False


# How far beyond its distance a body's nearest approach to the hand is still
# measured, for the log's near misses (it decides nothing).
NEAR_LOG_M = 0.03


def _gap(robot, body, cid, reach, links):
    """The smallest distance between a gripper link and ``body``, or None
    when no gripper link is within ``reach`` of it."""
    gaps = [c[8] for c in p.getClosestPoints(bodyA=robot, bodyB=body, distance=float(reach),
                                             physicsClientId=cid) if c[3] in links]
    return min(gaps) if gaps else None


# ----- the margins ------------------------------------------------------------

def grown_radius(bd) -> float:
    """A body's pose radius as the look grows its box by it: a radius that
    is not finite, or beyond LOOK_OBJECT_GROW_MAX_M, counts as that cap."""
    r = float(getattr(bd, 'pose_radius', math.inf))
    if not math.isfinite(r):
        return LOOK_OBJECT_GROW_MAX_M
    return min(max(r, 0.0), LOOK_OBJECT_GROW_MAX_M)


def target_radius(bd, streams) -> float:
    """The picked object's radius at its pick: grown_radius, at most its
    believed commit margin (the pick needs obj_pose_known)."""
    r = grown_radius(bd)
    m = pose_belief.believed_margin(bd, robot_model().finger_limits[0][1],
                                    streams.GRASP_MAX_SPAN, streams.GRASP_SQUARE_TOL)
    return r if m is None else min(r, max(float(m), 0.0))


# ----- one pick's ways down ---------------------------------------------------

def directions(streams, obj_id) -> list:
    """sample_grasp's grasps for ``obj_id``, one per grip direction (its
    orientation), the highest approach of each, in the sampler's order.  The
    sampler's name counter is put back: these grasps never reach the search,
    so the search's grasp names stay what they were."""
    counter = streams._grasp_counter
    try:
        offered = [g for (g,) in streams.sample_grasp(obj_id)]
    finally:
        streams._grasp_counter = counter
    best = {}
    for grasp in offered:
        key = tuple(round(float(v), 6) for v in grasp.orientation)
        z = float(grasp.position[2])
        if key not in best or z > best[key][0]:
            best[key] = (z, grasp)
    return [grasp for _z, grasp in best.values()]


def descent(streams, bd, grasp):
    """The arm joints along the pick's way down for the box ``bd`` and
    ``grasp``, approach first, or None when either end has no IK."""
    robot, cid = streams.robot_id, streams.physics_client
    orn = np.asarray(grasp.orientation, dtype=float)
    top = np.asarray(bd.center, dtype=float) + np.asarray(grasp.position, dtype=float)
    if pose_belief.PICK_FIXES['aim_fitted']:
        # Fix C: compute_kin's target, the executor's aim (pick_aim_xy).
        top[:2] = pose_belief.pick_aim_xy(bd) + np.asarray(grasp.position, dtype=float)[:2]
    if not streams.ee_reachable(top):
        return None                 # compute_kin's pre-IK gate: no pick here
    contact = np.asarray(streams.contact_target(bd.id, bd, grasp), dtype=float)
    for seed in streams._ik_seeds():
        cfg = streams._pybullet_ik(top, orn, seed=seed)
        if cfg is None:
            continue
        down = robot_utils.solve_ik(robot, contact, orn, cid, seed=cfg.joint_positions)
        if down is None:
            continue
        q_top = np.asarray(cfg.joint_positions, dtype=float)
        q_down = np.asarray(down, dtype=float)
        span = float(np.max(np.abs(q_down - q_top)))
        n = max(int(streams.RRT_EDGE_CHECKS),
                min(int(math.ceil(span / robot_utils.PATH_CHECK_MAX_STEP_RAD)) + 1,
                    int(robot_utils.PATH_CHECK_MAX_SAMPLES)))
        return [(1.0 - t) * q_top + t * q_down for t in np.linspace(0.0, 1.0, n)]
    return None


def aperture(bd, grasp, r_o) -> float:
    """execute_pick's pre-grasp finger opening for the box ``bd`` and
    ``grasp``, with ``r_o`` (the object's radius at its pick) for M8's
    aperture rule."""
    ext = np.asarray(bd.max_corner, dtype=float) - np.asarray(bd.min_corner, dtype=float)
    pinch_half = 0.5 * float(ext[robot_utils.pinch_axis(grasp.orientation)])
    if pose_belief.uses_fitted_pose(bd):
        pinch_half = pose_belief.sized_pinch_half(
            robot_utils.pinch_direction(grasp.orientation), bd.yaw, bd.body_extents, ext,
            hull=pose_belief.body_hull(bd))
    full = robot_model().finger_limits[0][1]
    if pose_belief.SWITCHES['pick_aperture_from_pose']:
        return min(full, pinch_half + r_o + EXECUTOR_APERTURE_CLEARANCE_M)
    return min(full, pinch_half + EXECUTOR_APERTURE_CLEARANCE_M)


def _run_way(robot, cid, rm, links, way, candidates, gaps=None):
    """Runs ``way`` against ``candidates`` [(name, body, distance, (lo, hi))]:
    fills way.hits and way.swept.  A body is hit when a gripper link comes
    within its distance of it at a sample.  ``gaps`` (a dict, for the log)
    gets each body's nearest approach on the way, {name: metres}, for the
    bodies that come within their distance plus NEAR_LOG_M."""
    _set_joints(robot, rm.finger_joints, [way.opening] * len(rm.finger_joints), cid)
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for q in way.configs:
        _set_joints(robot, rm.arm_joints, q, cid)
        g_lo, g_hi = _box(robot, cid, links)
        lo, hi = np.minimum(lo, g_lo), np.maximum(hi, g_hi)
        for name, body, dist, (b_lo, b_hi) in candidates:
            reach = dist + NEAR_LOG_M
            if not _meet(g_lo - reach, g_hi + reach, b_lo, b_hi):
                continue
            gap = _gap(robot, body, cid, reach, links)
            if gap is None:
                continue
            if gaps is not None:
                gaps[name] = min(float(gap), gaps.get(name, math.inf))
            if gap <= dist:
                way.hits.add(name)
    way.swept = (lo, hi)


def _way_meets(robot, cid, rm, links, way, body, dist) -> bool:
    """Whether a gripper link comes within ``dist`` of ``body`` on ``way``."""
    _set_joints(robot, rm.finger_joints, [way.opening] * len(rm.finger_joints), cid)
    for q in way.configs:
        _set_joints(robot, rm.arm_joints, q, cid)
        if _near(robot, body, cid, dist, links):
            return True
    return False


# ----- the facts --------------------------------------------------------------

def add_facts(planner, init, held_obj=None, on_relations=None) -> dict:
    """Appends the blocks_pick facts to ``init`` (module docstring) and prints
    one line.  Reads planner.registry, planner.streams (its plan-twin robot
    and client) and planner.tray_name; ``init`` must already hold the
    boxel_fits, is_free_space and on_surface facts.  Returns the stats, with
    every object's ways under 'ways' ({o: (r_o, [Way])}) for tests."""
    t0 = time.perf_counter()
    streams, reg = planner.streams, planner.registry
    robot, cid = streams.robot_id, streams.physics_client
    rm = robot_model()
    on_relations = on_relations or {}
    tray = getattr(planner, 'tray_name', None)
    supports = frozenset(streams.support_body_ids or ())
    objects = [b for b in reg.boxels.values()
               if b.boxel_type == BoxelType.OBJECT and b.id != tray]
    body_of = {b.id: streams._resolve_body_id(b.id) for b in objects}
    stats = dict(objects=0, directions=0, no_ik=0, blocked=[], now=0,
                 placement=0, cells_tested=0, cells_skipped=0, ways={}, gaps={})
    facts = []
    joints = list(rm.arm_joints) + list(rm.finger_joints)
    saved = [p.getJointState(robot, j, physicsClientId=cid)[:2] for j in joints]
    try:
        links = _shaped(robot, cid, sorted(rm.gripper_links))
        if not links:
            raise ValueError("pick blockers: no gripper link of the plan twin's "
                             "robot has a collision shape")
        box_of = {o: _body_box(b, cid) for o, b in body_of.items()
                  if b is not None and b not in supports}
        box_of = {o: bx for o, bx in box_of.items() if bx is not None}
        radius_of = {b.id: grown_radius(b) for b in objects}

        # Every pickable object's ways down, all solved before any joint is
        # set here, so each IK starts from the twin as the sync left it.
        for bd in objects:
            o = bd.id
            if o == held_obj or o in streams.ungraspable_objects or o not in box_of:
                continue
            stats['objects'] += 1
            r_o = target_radius(bd, streams)
            ways = []
            for grasp in directions(streams, o):
                stats['directions'] += 1
                configs = descent(streams, bd, grasp)
                if configs is None:
                    stats['no_ik'] += 1
                    continue
                ways.append(Way(grasp, configs, aperture(bd, grasp, r_o)))
            stats['ways'][o] = (r_o, ways)

        # Now: each way against the bodies where they stand.
        for o, (r_o, ways) in stats['ways'].items():
            left_out = {o, held_obj, on_relations.get(o)}
            candidates = [(x, body_of[x], r_o + radius_of[x], box_of[x])
                          for x in box_of if x not in left_out]
            stats['gaps'][o] = [dict() for _ in ways]
            for way, gaps in zip(ways, stats['gaps'][o]):
                _run_way(robot, cid, rm, links, way, candidates, gaps)
            if ways and all(w.hits for w in ways):
                stats['blocked'].append(o)
                for x in sorted(set().union(*(w.hits for w in ways))):
                    facts.append(('blocks_pick', x, x, o, o))
                    stats['now'] += 1

        # Placements: a body a plan could hold, put on a cell a place could use.
        fits = {(str(f[1]), str(f[2])) for f in init if len(f) == 3 and f[0] == 'boxel_fits'}
        free = {str(f[1]) for f in init if len(f) == 2 and f[0] == 'is_free_space'}
        surface = {str(f[1]) for f in init if len(f) == 2 and f[0] == 'on_surface'}
        cells = [c for c in reg.boxels.values() if c.boxel_type == BoxelType.FREE_SPACE
                 and c.id in free and c.id in surface]
        movable = [x for x in box_of
                   if x == held_obj or stats['ways'].get(x, (0.0, []))[1]]
        for x in movable:
            lo_x, hi_x = box_of[x]
            for c in cells:
                if (x, c.id) not in fits:
                    continue
                at = np.array([float(c.center[0]), float(c.center[1]),
                               float(c.min_corner[2]) + float(hi_x[2] - lo_x[2]) / 2.0])
                delta = at - (lo_x + hi_x) / 2.0
                tests = _placement_tests(stats['ways'], x, lo_x + delta, hi_x + delta)
                if not tests:
                    stats['cells_skipped'] += 1
                    continue
                stats['cells_tested'] += 1
                pos, orn = _body_pose(body_of[x], cid)
                try:
                    _put_body(body_of[x], np.asarray(pos, dtype=float) + delta, orn, cid)
                    for o, needed, maybe in tests:
                        ways = stats['ways'][o][1]
                        dist = stats['ways'][o][0] + pose_belief.PLACE_POSE_TOL
                        if all(_way_meets(robot, cid, rm, links, ways[i], body_of[x], dist)
                               for i in needed) and (needed or any(
                                   _way_meets(robot, cid, rm, links, ways[i], body_of[x], dist)
                                   for i in maybe)):
                            facts.append(('blocks_pick', x, c.id, o, o))
                            stats['placement'] += 1
                finally:
                    _put_body(body_of[x], pos, orn, cid)
    finally:
        _set_joints(robot, joints, [s[0] for s in saved], cid, [s[1] for s in saved])
    init.extend(facts)
    stats['build_s'] = time.perf_counter() - t0
    print(f"  [pick] init: {stats['objects']} objects, {stats['directions']} grip "
          f"directions ({stats['no_ik']} without IK), {len(stats['blocked'])} picks "
          f"blocked {stats['blocked']}, {stats['now']} blocks_pick now, "
          f"{stats['placement']} placement ({stats['cells_tested']} cells tested, "
          f"{stats['cells_skipped']} skipped by their boxes); total "
          f"{stats['build_s']:.2f}s")
    _log_ways(stats, objects, radius_of, streams)
    return stats


def _log_ways(stats, objects, radius_of, streams):
    """One line per object with a body near one of its ways (within the
    body's distance plus NEAR_LOG_M): the radii the test used and, per way,
    each such body's nearest approach against the distance that blocks.
    For the measurement only; nothing reads it."""
    limit = robot_model().finger_limits[0][1]
    by_id = {b.id: b for b in objects}

    def mm(v):
        return 'none' if v is None else f"{float(v) * 1e3:.1f}" if math.isfinite(float(v)) else 'inf'

    for o, per_way in stats['gaps'].items():
        if not any(per_way):
            continue
        r_o = stats['ways'][o][0]
        margin = pose_belief.believed_margin(by_id[o], limit, streams.GRASP_MAX_SPAN,
                                             streams.GRASP_SQUARE_TOL)
        ways = []
        for i, gaps in enumerate(per_way):
            near = [f"{x} nearest {mm(g)} of {mm(r_o + radius_of[x])} mm (its radius "
                    f"{mm(radius_of[x])} of pose radius {mm(getattr(by_id[x], 'pose_radius', math.inf))})"
                    f"{' BLOCKS' if g <= r_o + radius_of[x] else ''}"
                    for x, g in sorted(gaps.items())]
            ways.append(f"way {i + 1}: " + (', '.join(near) if near else 'no body near'))
        print(f"  [pick] {o}: radius used {mm(r_o)} mm (pose radius "
              f"{mm(getattr(by_id[o], 'pose_radius', math.inf))}, commit margin {mm(margin)}); "
              + '; '.join(ways))


def _placement_tests(ways_of, x, lo, hi) -> list:
    """For x standing in the box (lo, hi): [(o, the ways x must block, the
    ways x may block)] for every object o whose fact the box prefilter does
    not rule out.  A way blocked by another body where it stands needs
    nothing from x; a way no other body blocks must be blocked by x, so a box
    that misses such a way rules o out."""
    tests = []
    for o, (r_o, ways) in ways_of.items():
        if o == x or not ways:
            continue
        grow = r_o + pose_belief.PLACE_POSE_TOL
        reach = [_meet(lo - grow, hi + grow, w.swept[0], w.swept[1]) for w in ways]
        needed = [i for i, w in enumerate(ways) if not (w.hits - {x})]
        if any(not reach[i] for i in needed) or not any(reach):
            continue
        tests.append((o, needed, [i for i in range(len(ways)) if reach[i]]))
    return tests


# ----- the no-plan outcome ----------------------------------------------------

def active_blockers(init, objects) -> dict:
    """{o: sorted bodies} for every o in ``objects`` whose own pick a
    blocks_pick fact of ``init`` blocks: the body stands where the fact says
    and o at the boxel the fact names (both by obj_at_boxel).  Empty when no
    such fact holds."""
    objects = {str(o) for o in objects}
    at = {(str(f[1]), str(f[2])) for f in init if len(f) == 3 and f[0] == 'obj_at_boxel'}
    out = {}
    for f in init:
        if len(f) == 5 and f[0] == 'blocks_pick':
            x, bx, o, b = (str(v) for v in f[1:])
            if o in objects and (x, bx) in at and (o, b) in at:
                out.setdefault(o, set()).add(x)
    return {o: sorted(xs) for o, xs in sorted(out.items())}


def no_plan_sentence(blocked) -> str:
    """The console's one sentence for a no-plan that ends as pick_blocked: no
    plan was found, and in the last start state a goal object's pick was
    blocked.  That the blocked pick is why no plan exists is not checked."""
    parts = '; '.join(f"the pick of {o} is blocked by {', '.join(xs)}"
                      for o, xs in blocked.items())
    return (f"ERROR: No plan found, and in the last start state {parts} "
            f"(--pick-blockers on).")
