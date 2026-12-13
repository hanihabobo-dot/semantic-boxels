#!/usr/bin/env python3
"""
Full Pipeline Test: PDDLStream Planning + PyBullet Execution with REPLANNING

This uses the REAL PDDLStream planner with proper partial observability:
1. Robot doesn't know where target is (hidden in a shadow)
2. Must push occluder aside to reveal shadow
3. Sense shadow to check for object
4. If not found: REPLAN with updated belief
5. Repeat until found, then pick

Run from WSL:
    source wsl_env/bin/activate
    export DISPLAY=:0
    export LIBGL_ALWAYS_SOFTWARE=1
    export PYTHONPATH=/path/to/pddlstream_lib
    python3 test_full_pipeline.py

Or with no GUI (for testing):
    python3 test_full_pipeline.py --no-gui

GUI on but no boxel wireframes/labels (PyBullet only):
    python3 test_full_pipeline.py --no-boxel-viz

PDDLStream path is added to sys.path via the hardcoded PDDLSTREAM_PATH constant below.

Architecture (post-#26 refactor, 2026-04-19; sense-handler split 2026-05-05):
    belief.py       BeliefState — partial-observability bookkeeping.
    execution.py    execute_pick / execute_place / execute_stack /
                    sense_shadow_from_render / compute_shadow_blockers /
                    release_held_object_in_place / handle_sense_action.
                    handle_sense_action is the dispatch-loop wrapper that
                    owns post-sense bookkeeping; see its docstring for the
                    break/release contract (audit S-01).
    reboxelize.py   reboxelize_free_space — octree+merge diff after mutations.
    THIS FILE       Phase 1-6 orchestration + CLI.  Reads top-down: setup,
                    boxel calc, registry, scenario selection, replan loop,
                    results.  Move/pick/place/stack handlers remain inline
                    because they share rebound locals (current_config,
                    held_body_id, shadow_occluder_map)
                    with the loop; sense was extracted because it owns no
                    rebound locals — only mutates containers.
"""
# release_held_object_in_place (named in the docstring above) was deleted in the readable migration, phase P1, 22 Nov 2026.

import sys
import os
import tempfile
import random
import time
from typing import Any, Dict, Optional

PDDLSTREAM_PATH = os.environ.get(
    'PDDLSTREAM_PATH',
    # scripts/setup.sh links the checkout to <repo>/pddlstream_lib; a sibling
    # ../pddlstream_lib (the older layout) is used when that is absent.
    next((p for p in (os.path.join(os.path.dirname(os.path.abspath(__file__)), d, 'pddlstream_lib') for d in ('', '..'))
          if os.path.isdir(p)), os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pddlstream_lib'))
)
if os.path.exists(PDDLSTREAM_PATH):
    sys.path.insert(0, PDDLSTREAM_PATH)

# Audit #96 — fail-fast if the subprocess interpreter lacks numpy.
# Without this guard a missing-numpy environment crashes with a plain
# ModuleNotFoundError, the eval runner sees returncode 1, and the cell
# ends up with exit_reason="no_summary" — indistinguishable from a
# planner failure.  Explicit sys.exit(2) lands as crash_exit2 in the
# cell's timing_summary.json, making env misconfiguration loud.
try:
    import numpy as np
except ImportError:
    sys.stderr.write(
        f"[test_full_pipeline] eval misconfigured: numpy missing from "
        f"interpreter {sys.executable}\n"
        f"Run under the wsl_env Python (source wsl_env/bin/activate, "
        f"or invoke via tools/_run_in_wsl.sh).\n"
    )
    sys.exit(2)
# The curated console (console_ui, 2026-10-30): installed only when this
# file runs as the script at --log-level smart, before pybullet's import
# banner, so the terminal shows the curated lines and nothing else.
from console import console_ui
console_ui.install_early(__name__)
import pybullet as p

from world.boxel_env import (BoxelTestEnv, SceneConfig,
                       default_scene, mixed_shapes_scene,
                       scalability_scene, stack_scene,
                       random_pairs_scene)
from console import telemetry          # #P1 F17 world telemetry
from world import world_eye          # textual world/belief/camera snapshots (2026-09-18)
from world.boxel_data import BoxelRegistry, BoxelType
from world.cell_merger import merge_free_space_cells
from sensing.perception import grid_would_hit
from planning.pddlstream_planner import PDDLStreamPlanner, search_options_from
from planning.streams import RobotConfig
from acting.robot_utils import (move_robot_smooth, hold_at_config,
                         detect_execution_collisions,
                         robot_model, arm_joint_positions)
from console.run_logger import (RunLogger, parse_pipeline_args, report_run_outcome,
                        dispatch_begin, dispatch_end, ledger_event,
                        ledger_plan, provenance)
from console.visualization import BoxelVisualizer

from sensing.belief import BeliefState
from world.reboxelize import reboxelize_free_space
from acting.execution import (audit_robot_held_state,
                       compute_shadow_blockers,
                       refresh_object_aabbs,
                       retire_lost_objects,
                       execute_pick, execute_place, execute_stack,
                       handle_sense_action, EmptyHandError,
                       world_integrity_check, register_new_detections,
                       held_cargo_config, detection_complete,
                       record_initial_detections, handle_observe_action,
                       pick_contact_floor)
# BF#59 carry_hold_check: the move's hold postcondition (execution.py).
from acting.execution import carry_hold_begin, carry_hold_end
from sensing import pose_belief
from world import world_counts       # TB-22: the run's drop and collision record
from planning import m8_domain
from sensing import observe_views
from planning import look_domain
from planning import lw1_domain       # Plan A: the LW1 forms of the boxel look (--lw1)
from planning import lw1_init         # Plan A: the init translation and closure (--lw1)
from acting import lw1_steps          # Plan A: look_none's rule and the deduction steps (--lw1)
from sensing import look_views
from sensing.look_action import handle_look_action
from sensing import arm_eye
from planning import streams
from planning.streams import HOME_PSEUDO_BOXEL
import logging
import math
from acting import robot_utils
from acting import slip_fixes
from world import interior_regions   # BF#65 option 1 (D6, M2): the region under a cover
from world import uniform_grid       # --grid-scope all (Hani 8 Dec): the grid over the whole workspace
from world import voxbox             # --grid-merge on (Hani 12 Dec): the planner gets the cells merged
from sensing import perception as _perception   # --grid-scope cells (Hani 13 Dec): VOXEL_INFO
from console import truth_tripwire   # --truth-tripwire: which code reads the simulator's true state

# BF#59 carry_trapezoid (proposals/carry_motion.md 2.2, with loss_dynamics'
# carry_accel_limit merged into it by both reviews; STATE.md candidate 5).
# Today every waypoint pair of a move restarts move_robot_smooth's ramp
# from the lagging readback, so the commanded velocity collapses to a
# tenth at every junction and rebuilds: the hand takes 60 to 97 m/s^2 for
# a step or two at every pair start of every recorded die carry
# (loss_dynamics 1.3; 81 to 93 m/s^2 in carry_motion's probe, 3 m/s^2
# under this schedule), and two of three recorded releases came 0 to 6
# steps after a junction.  The switch replaces that per-pair stream, for a
# move made while the hand holds a body, by ONE acceleration-bounded
# schedule over the whole waypoint list: collinear pairs merged into one
# segment, a trapezoid in the path parameter per segment, at rest at every
# direction change (the rest-at-a-bend rule tested on carry_motion's via
# path, 94 of 96 held), the F14 velocity limits as the cruise bound, the
# settle at the last waypoint and the home hold unchanged.  The path is
# the planned polyline, every waypoint in order (rule 1: the executor's
# streaming changes, the plan does not); every held body (rule 2).  Not
# here, by the carry_motion review: no single-hop extension (descents and
# lifts keep move_robot_smooth as is), no keep-speed-under-30-deg rule
# (loss_dynamics review item 3: a corner taken at speed is the junction
# kick again).  Never run alone: in carry_motion's placed-die probe the
# schedule alone harms the 3 deg pinch (36 against 44 of 48 held, p 0.008);
# its arm pairs it with grasp_wrist_home.  On straight carries it streams
# fewer steps (carry_motion's two episodes: 336 and 356 against about 454).
slip_fixes.register('carry_trapezoid',
                    'one acceleration-bounded schedule per move made while '
                    'holding: collinear pairs merged, a rest at every '
                    'direction change')

_carry_log = logging.getLogger('test_full_pipeline')

# Franka Emika Panda datasheet joint acceleration limits, rad/s^2, joints
# 1 to 7: the same datasheet F14's JOINT_VELOCITY_LIMITS come from, and
# the values carry_motion's probe and episodes ran (probe --amax ds,
# episode_fix.AMAX).
CARRY_TRAP_ACCEL_LIMITS = np.array([15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0])
# Two consecutive waypoint pairs whose joint-space directions agree to this
# cosine are one straight segment (carry_motion's trap_schedule): the 9
# equal pairs of _linear_trajectory, the direct carry home of every
# recorded die carry, become one segment with no rest.
CARRY_TRAP_COLLINEAR_COS = 0.9999
# Today's per-pair floor (the dispatcher's steps=30); used only to log the
# step count today's stream would have commanded for the same waypoints.
_TODAY_PAIR_STEPS = 30

from episode_state import EpisodeState, EpisodeOptions, EARLY_FALSE
from world.world_setup import partition_extent, build_world, first_observation, build_registry
from planning.planner_setup import build_planner, export_initial_problem, arm_observe_views
from planning.episode_goals import goal_satisfied, build_stack_goal


def carry_trapezoid_schedule(points, vmax=None, amax=None, dt=None):
    """carry_trapezoid's schedule (BF#59), ported from carry_motion's tested
    trap_schedule (probes/carry_motion/episode_fix.py, the code the two
    episodes ran; probe_carry_motion.py for the probe).

    ``points``: the joint-space polyline, the readback first, then the
    move's waypoints.  Collinear pairs (cosine > CARRY_TRAP_COLLINEAR_COS)
    merge into one segment and zero-length pairs drop.  Each segment is
    timed by a trapezoid in its path parameter s in [0, 1]: the largest
    ds/dt no joint's JOINT_VELOCITY_LIMITS exceeds, the largest d2s/dt2 no
    joint's CARRY_TRAP_ACCEL_LIMITS exceeds (a triangle when the segment is
    too short to cruise), starting and ending at rest, so the arm rests at
    every direction change.  Returns (commands, vertices): one commanded
    configuration per simulation step (the last of each segment is its
    end vertex exactly) and the merged vertices (segments = len - 1)."""
    vmax = robot_utils.JOINT_VELOCITY_LIMITS if vmax is None else np.asarray(vmax, dtype=float)
    amax = CARRY_TRAP_ACCEL_LIMITS if amax is None else np.asarray(amax, dtype=float)
    dt = robot_utils.SIM_TIMESTEP if dt is None else float(dt)
    pts = [np.asarray(points[0], dtype=float)[:7]]
    for w in points[1:]:
        w = np.asarray(w, dtype=float)[:7]
        if len(pts) >= 2:
            d0, d1 = pts[-1] - pts[-2], w - pts[-1]
            if (np.linalg.norm(d0) > 1e-9 and np.linalg.norm(d1) > 1e-9 and
                    np.dot(d0, d1) / (np.linalg.norm(d0) * np.linalg.norm(d1))
                    > CARRY_TRAP_COLLINEAR_COS):
                pts[-1] = w
                continue
        if np.linalg.norm(w - pts[-1]) > 1e-9:
            pts.append(w)
    commands = []
    for a, b in zip(pts[:-1], pts[1:]):
        d = b - a
        absd = np.abs(d)
        nz = absd > 1e-9
        sv = float(np.min(vmax[nz] / absd[nz]))      # max ds/dt
        sa = float(np.min(amax[nz] / absd[nz]))      # max d2s/dt2
        t_acc = sv / sa
        if sa * t_acc * t_acc >= 1.0:                # triangle: no cruise
            t_acc = math.sqrt(1.0 / sa)
            sv, t_flat = sa * t_acc, 0.0
        else:
            t_flat = (1.0 - sa * t_acc * t_acc) / sv
        T = 2 * t_acc + t_flat
        for k in range(1, max(1, int(math.ceil(T / dt))) + 1):
            t = min(T, k * dt)
            if t < t_acc:
                s = 0.5 * sa * t * t
            elif t < t_acc + t_flat:
                s = 0.5 * sa * t_acc ** 2 + sv * (t - t_acc)
            else:
                s = 1.0 - 0.5 * sa * (T - t) ** 2
            commands.append(a + d * s)
    return commands, pts


def _today_stream_steps(points):
    """The step count today's per-pair stream commands for the same
    polyline before its settle (move_robot_smooth's 30-step floor and F14
    stretch per pair, measured from the planned waypoint, not the lagging
    readback, so a lower bound).  Log only."""
    n = 0
    for a, b in zip(points[:-1], points[1:]):
        delta = np.abs(np.asarray(b, dtype=float)[:7] - np.asarray(a, dtype=float)[:7])
        need = int(np.ceil(np.max(delta / (robot_utils.JOINT_VELOCITY_LIMITS
                                           * robot_utils.SIM_TIMESTEP))))
        n += max(_TODAY_PAIR_STEPS, min(need, robot_utils.MAX_INTERP_STEPS))
    return n


def _stream_carry_trapezoid(robot_id, waypoints, gui, on_step=None):
    """carry_trapezoid's stream of one move (BF#59): the schedule from the
    joint readback through waypoints[1:], every commanded step through
    move_robot_smooth (one step each, so its motor write, stepSimulation,
    telemetry tick, on_step and GUI pacing are the primitive's own), then
    move_robot_smooth's settle at the last waypoint as today.

    The per-step calls pass velocity_bounded=False: the F14 stretch
    measures the hop from the READBACK, which lags the command by about
    v / 24 (carry_motion log 1: 0.046 rad at 0.93 rad/s), so at cruise it
    would spread every one-step command over about ten steps and bring the
    per-call restart back; the schedule's cruise speed is the same
    JOINT_VELOCITY_LIMITS bound, applied to the command itself (no
    command moves a joint more than its limit times one timestep)."""
    arm = robot_model().arm_joints
    q0 = np.array([p.getJointState(robot_id, j)[0] for j in arm], dtype=float)
    targets = [np.asarray(wp.joint_positions, dtype=float)[:7] for wp in waypoints[1:]]
    if not targets:
        return
    points = [q0] + targets
    commands, vertices = carry_trapezoid_schedule(points)
    n_seg = len(vertices) - 1
    last_wp_idx = len(waypoints) - 1
    if telemetry.is_active():
        # #P1 F17's per-pair notes, made from the planned waypoints before
        # the one stream (the stream has no per-pair restart to note at).
        for wi in range(1, len(points)):
            _dq = points[wi] - points[wi - 1]
            telemetry.note(
                f"waypoint {wi}/{last_wp_idx} -> "
                f"max|dq|={np.max(np.abs(_dq)):.4f} rad "
                f"(j{int(np.argmax(np.abs(_dq)))}), "
                f"||dq||={np.linalg.norm(_dq):.4f} rad, "
                f"settle={wi == last_wp_idx}, carry_trapezoid")
    # The peak commanded joint acceleration against the bound (the arm
    # starts the schedule from rest at the readback).
    seq = np.array([q0, q0] + list(commands)) if commands else np.array([q0])
    peak = 0.0
    if len(seq) >= 3:
        acc = np.abs(seq[2:] - 2 * seq[1:-1] + seq[:-2]) / robot_utils.SIM_TIMESTEP ** 2
        peak = float(np.max(acc / CARRY_TRAP_ACCEL_LIMITS))
    settle_steps = [0]

    def _count_settle():
        settle_steps[0] += 1
        if on_step is not None:
            on_step()

    for q in commands:
        move_robot_smooth(robot_id, q.tolist(), gui, steps=1, settle=False,
                          velocity_bounded=False, on_step=on_step)
    move_robot_smooth(robot_id, waypoints[-1].joint_positions, gui, steps=1,
                      settle=True, on_step=_count_settle)
    _carry_log.info(
        "carry_trapezoid: %d waypoints in (readback + %d), %d segment(s) after "
        "merging, %d rest(s) inserted, %d schedule steps + %d settle steps "
        "streamed (today's per-pair stream: at least %d steps before its "
        "settle), peak commanded joint acceleration %.2f of the datasheet bound",
        len(waypoints), len(targets), n_seg, max(0, n_seg - 1), len(commands),
        settle_steps[0], _today_stream_steps(points), peak)


def stream_move_waypoints(robot_id, waypoints, gui, holding, on_step=None):
    """The move action's streaming of a trajectory's waypoints.

    With carry_trapezoid on and a body held, one schedule for the whole
    move (_stream_carry_trapezoid; ``on_step`` is its per-step hook, the
    real-pick probe's tactile trace).  Otherwise today's per-pair stream,
    unchanged (the dispatcher passes no on_step and today's path takes
    none)."""
    if holding and slip_fixes.on('carry_trapezoid'):
        _stream_carry_trapezoid(robot_id, waypoints, gui, on_step=on_step)
        return
    # Stream intermediate waypoints; settle ONLY the final
    # one (#P1 endpoint hold).  The last waypoint is the
    # approach pose that seeds the subsequent contact IK
    # (audit #37/#38), so its accuracy matters; settling
    # every waypoint made the arm visibly stutter (user
    # report 2026-08-20).
    last_wp_idx = len(waypoints) - 1
    for wi, wp in enumerate(waypoints[1:], start=1):
        # #P1 F17: record the joint-space size of every
        # waypoint pair BEFORE executing it.  The executor
        # spends a fixed step count per pair, so this number
        # divided by the step count is the commanded per-step
        # jump — the quantity behind a thrown cargo.
        if telemetry.is_active():
            _q_now = np.array([p.getJointState(robot_id, j)[0]
                               for j in robot_model().arm_joints])
            _dq = np.asarray(wp.joint_positions) - _q_now
            telemetry.note(
                f"waypoint {wi}/{last_wp_idx} -> "
                f"max|dq|={np.max(np.abs(_dq)):.4f} rad "
                f"(j{int(np.argmax(np.abs(_dq)))}), "
                f"||dq||={np.linalg.norm(_dq):.4f} rad, "
                f"settle={wi == last_wp_idx}")
        move_robot_smooth(robot_id, wp.joint_positions,
                          gui, steps=30,
                          settle=(wi == last_wp_idx))


def _verify_cube_on(env, obj_name, support_name, eps_z=0.005):
    """
    Physics check that ``obj_name`` rests on ``support_name``
    (audit #40; tray-aware extension audit #49).  Used both
    per-action (gate the on_relations write after execute_stack) and
    at end-of-run (walk the goal AST).

    Two support shapes:
      - cube-on-cube: the cube's bottom face must match the support's
        top face within ε; XY centre inside the support's AABB.
      - cube-on-tray (``support_info.is_tray``): the cube settles
        INSIDE the tray cavity instead of touching the wall-top, so
        the bottom-z match is replaced by a z-range check (cube's
        bottom anywhere within the tray's full z extent ± ε).  The
        XY centre check is unchanged — the cube must still land
        within the tray's footprint.

    Tolerance ε = 5 mm is the audit's chosen default for 40-mm cubes.
    XY-centre check uses the support's plain AABB; tightening to a
    safe-inset (centre minus half cube footprint) is a FOR LATER
    refinement.

    Returns:
        (ok, reason) — reason is "" on success, a short
        diagnostic on failure.
    """
    if obj_name not in env.objects or support_name not in env.objects:
        return False, (f"missing body ('{obj_name}' or "
                       f"'{support_name}' not in env.objects)")
    o_min, o_max = p.getAABB(env.objects[obj_name].object_id)
    s_min, s_max = p.getAABB(env.objects[support_name].object_id)

    support_info = env.objects.get(support_name)
    is_tray_support = bool(getattr(support_info, 'is_tray', False))
    if is_tray_support:
        if not (s_min[2] - eps_z <= o_min[2] <= s_max[2] + eps_z):
            return False, (f"bottom_z={o_min[2]:.4f} not within tray z "
                           f"range [{s_min[2]:.4f}, {s_max[2]:.4f}] "
                           f"(ε={eps_z})")
    else:
        dz = abs(o_min[2] - s_max[2])
        if dz > eps_z:
            return False, (f"bottom_z={o_min[2]:.4f} not ≈ top_z="
                           f"{s_max[2]:.4f} (Δ={dz:.4f} > ε={eps_z})")

    o_cx = (o_min[0] + o_max[0]) / 2.0
    o_cy = (o_min[1] + o_max[1]) / 2.0
    if not (s_min[0] <= o_cx <= s_max[0]
            and s_min[1] <= o_cy <= s_max[1]):
        return False, (f"centre ({o_cx:.3f},{o_cy:.3f}) not within "
                       f"support XY AABB "
                       f"({s_min[0]:.3f}..{s_max[0]:.3f}, "
                       f"{s_min[1]:.3f}..{s_max[1]:.3f})")
    return True, ""


def _verify_on_table(env, obj_name, eps_z=0.005):
    """
    Physics check that ``obj_name`` rests on the table top
    (audit #41).  Counterpart to ``_verify_cube_on``: the cube's
    bottom z must match ``env.table_surface_height`` within ε.

    Returns:
        (ok, reason) — reason is "" on success, a short
        diagnostic on failure.
    """
    if obj_name not in env.objects:
        return False, f"missing body ('{obj_name}' not in env.objects)"
    o_min, _ = p.getAABB(env.objects[obj_name].object_id)
    table_z = env.table_surface_height
    dz = abs(o_min[2] - table_z)
    if dz > eps_z:
        return False, (f"bottom_z={o_min[2]:.4f} not ≈ table top_z="
                       f"{table_z:.4f} (Δ={dz:.4f} > ε={eps_z})")
    return True, ""


def _verify_holding(env, target_name, held_body_id):
    """
    Physics check that ``target_name`` is currently held in the
    gripper (audit S-18 — the holding-goal twin of
    ``_verify_cube_on``).

    The pre-fix holding-goal success was driven entirely by
    ``belief.is_target_found()``, which flips on a successful
    ``sense`` *or* a successful ``pick`` of the target name.  A
    sense-then-failed-pick run therefore reported SUCCESS while the
    gripper was empty (or holding the wrong body).  This helper
    closes that gap by querying PyBullet directly.

    #P1 friction grasp (2026-08-20): "holding" is no longer an active
    JOINT_FIXED constraint — it is a live friction pinch.  The check
    is now:

      1. The dispatcher's held body is the target body (symbolic and
         physical agreement on WHAT is held).
      2. BOTH finger pads are in contact with that body, with summed
         pad normal force above a small threshold — a genuine squeeze,
         not a graze.

    This is an eval-harness verifier: reading simulator ground truth
    here is legitimate scoring (PAPER_AUDIT #P1 scope decision); the
    robot itself never consumes these reads.

    NOTE on the dropped lift-above-table check (audit #36): an
    earlier revision also required ``target.AABB_min.z > table_z +
    5 mm``.  That contradicts the post-2026-04-22 execute_pick
    refactor, which intentionally terminates at the contact pose
    with the cube hovering at table height — the lift is supposed
    to come from the next planned ``move`` action's plan_motion.
    When ``pick`` is the LAST action of the plan (the typical
    terminal ``(holding ?o)`` goal) there is no follow-on move, so
    the cube legitimately sits at ``table_z`` and the old check
    false-failed every terminal-pick run.  See
    ``CODEBASE_AUDIT.txt#36`` for the design rationale; the
    optional cosmetic post-pick lift listed there (#36(d)) would
    paper over the visual weirdness but is not required for
    correctness.

    Returns:
        (ok, reason) — reason is "" on success, a short
        diagnostic on failure.
    """
    if held_body_id is None:
        return False, "no held object (gripper is empty)"
    if target_name is None or target_name not in env.objects:
        return False, (f"target '{target_name}' not in env.objects "
                       f"(cannot resolve PyBullet body)")
    target_body = env.objects[target_name].object_id
    if held_body_id != target_body:
        return False, (f"held body={held_body_id} ≠ "
                       f"target body={target_body} ('{target_name}')")
    robot_id = env.objects["robot"].object_id
    fingers = robot_model().finger_joints
    pad_contacts = [c for c in p.getContactPoints(bodyA=robot_id,
                                                  bodyB=target_body)
                    if c[3] in fingers]
    pad_links = {c[3] for c in pad_contacts}
    if pad_links != set(fingers):
        return False, (f"finger-pad contact incomplete: links "
                       f"{sorted(pad_links) or 'none'} (need both "
                       f"{list(fingers)})")
    pad_nf = sum(c[9] for c in pad_contacts)
    if pad_nf < 0.5:
        return False, (f"pads touch but squeeze force {pad_nf:.2f} N "
                       f"< 0.5 N — a graze, not a grasp")
    return True, ""


def _verify_goal_physics(goal, env, held_body_id=None):
    """
    Walk a goal AST and physics-check each leaf clause
    (audits #40 + S-18).

    Heads currently handled:
      - ``and``       — recurse into sub-clauses
      - ``on``        — AABB stack check via ``_verify_cube_on``
      - ``on_table``  — AABB table-rest check via ``_verify_on_table``
                        (audit #41)
      - ``holding``   — finger-pad squeeze check via
                        ``_verify_holding`` (requires
                        ``held_body_id``)

    Other heads (e.g. future predicates like ``at_config``)
    trigger a one-line warning so coverage gaps surface in the run
    log instead of silently passing.

    Returns:
        list[str] — human-readable failure descriptions, empty on
        full pass.  Logged into timing_summary.json so eval tooling
        (#9) can filter false-positive successes.
    """
    failures = []
    # Defensive: PDDLStream goal ASTs are always tuples; a bare
    # string atom or None would crash on goal[0].  Return clean
    # instead so the verifier never bricks a run.
    if not isinstance(goal, tuple):
        return failures
    head = goal[0]  # predicate name; remaining tuple elements are args
    if head == 'and':
        # Conjunction: ('and', clause1, clause2, ...).  Recurse into
        # each subgoal and flatten failure lists with extend (not
        # append) so the caller sees a single flat list, not a list
        # of lists.
        for sub in goal[1:]:
            failures.extend(
                _verify_goal_physics(sub, env, held_body_id))
    elif head == 'on':
        a, b = str(goal[1]), str(goal[2])
        ok, reason = _verify_cube_on(env, a, b)
        if not ok:
            failures.append(f"(on {a} {b}) — {reason}")
    elif head == 'on_table':
        x = str(goal[1])
        ok, reason = _verify_on_table(env, x)
        if not ok:
            failures.append(f"(on_table {x}) — {reason}")
    elif head == 'holding':
        x = str(goal[1])
        ok, reason = _verify_holding(env, x, held_body_id)
        if not ok:
            failures.append(f"(holding {x}) — {reason}")
    else:
        # Unknown predicate — verifier coverage gap.  Surface it in
        # the log so a new goal predicate without a verifier doesn't
        # quietly pass.
        print(f"  WARNING: _verify_goal_physics: unhandled goal "
              f"head '{head}' — clause not physics-verified")
    return failures


def build_tray_stack_goal(targets, tray_name, rng=None):
    """
    Goal builder for --goal find-and-tray-stack (audit #49).

    For ``targets = [c_0, ..., c_{H-1}]`` (after a shuffle) and tray
    ``T`` the goal is::

        ('and', ('on', c_0, T),
                ('on', c_1, c_0),
                ('on', c_2, c_1),
                ...
                ('on', c_{H-1}, c_{H-2}))

    ``c_0`` is the BASE that anchors the tower onto the tray.  This
    inverts ``build_stack_goal``'s top-down convention because the tray
    plays the role of the table-anchor that ``(on_table base)`` plays
    for cube-stack goals.  No ``(on_table tray)`` clause is emitted —
    the tray is fixed-base and not picked, so the planner-side init
    fact is sufficient and the verifier need not check it.

    A 1-target call collapses to ``('and', ('on', c_0, T))`` — a
    single-clause conjunction that ``_verify_goal_physics`` and
    ``goal_satisfied`` already handle.

    Args:
        targets: discovered/visible cube names to include in the
            tower.  All of them end up on the tray; ``--stack-height``
            is not consulted for this goal.
        tray_name: ObjectInfo name of the tray (commonly "tray").
        rng: ``random.Random`` for reproducible shuffling; defaults to
            the module ``random``.
    """
    if not targets:
        raise ValueError(
            "--goal find-and-tray-stack needs at least 1 target. "
            "Increase --n-targets or pick a scene that spawns cubes."
        )
    rng = rng or random
    chosen = list(targets)
    rng.shuffle(chosen)
    base_clause = ('on', chosen[0], tray_name)
    pairs = [('on', chosen[i + 1], chosen[i])
             for i in range(len(chosen) - 1)]
    return ('and',) + tuple([base_clause] + pairs)


def tray_stack_roles(scene_config, names=None):
    """(placed in the open, placed behind a block) of the find-and-tray-stack
    task: the scene config's targets by their roles (world_scenes.SceneConfig:
    the first n_hidden_targets targets are placed behind blocks, the rest in
    the open), each named spec.name or target_<i+1> as the scene builder
    names it, in the config's order, kept when ``names`` holds it (every one
    when ``names`` is None)."""
    targets = list(getattr(scene_config, 'targets', None) or [])
    role_names = [spec.name if spec.name is not None else f"target_{i + 1}"
                  for i, spec in enumerate(targets)]
    n_hidden = int(getattr(scene_config, 'n_hidden_targets', 0) or 0)
    keep = set(role_names) if names is None else set(names)
    return ([t for t in role_names[n_hidden:] if t in keep],
            [t for t in role_names[:n_hidden] if t in keep])


def tray_stack_pick(seen, cubes, rng):
    """The two cubes of the find-and-tray-stack tower, (base, top) (Hani,
    6 Dec 2026): the base is drawn from the cubes the first observation
    registered (``seen``), the top from every other cube of the scene
    (``cubes``), seen at the start or not.  The goal is always the same: the
    base on the tray, the top on the base."""
    base = rng.choice(list(seen))
    top = rng.choice([c for c in cubes if c != base])
    return base, top


def tray_stack_preflight(scene_config):
    """The check before a find-and-tray-stack run, after the scene was built:
    None when the scene places at least one cube behind a block and at least
    two cubes in all, else why not.  The cubes of the tower are drawn after
    the first observation (tray_stack_pick)."""
    open_role, hidden_role = tray_stack_roles(scene_config)
    if not hidden_role:
        return (f"find-and-tray-stack pre-flight: the scene places no cube "
                f"behind a block; it places {len(open_role)} in the open")
    if len(open_role) + len(hidden_role) < 2:
        return (f"find-and-tray-stack pre-flight: the scene places "
                f"{len(open_role) + len(hidden_role)} cube(s); the tower needs 2")
    return None


def announce_run(st):
    print("=" * 60)
    print("FULL PIPELINE: PDDLStream + Replanning")
    print("=" * 60)

    # Echo the run configuration so saved logs are self-documenting:
    # later baseline-vs-feature comparisons (e.g. eval runner audit #9)
    # need to know which flags produced these timings.
    if st.opts.run_config:
        print("\n--- Run configuration ---")
        for k, v in st.opts.run_config.items():
            print(f"  {k:18s} = {v}")


def modes_from_args(st):
    # Path 9: --look on loads the look domain (M8's plus the look delta) and
    # needs M8's pose machinery; off, nothing below differs from the tag.
    st.setup.look_mode = look_domain.mode_of(getattr(args, 'look', 'off'))   # off, boxel, centred
    st.setup.look_on = st.setup.look_mode != 'off'
    if st.setup.look_on and not pose_belief.SWITCHES['M8']:
        raise ValueError(f"--look {st.setup.look_mode} needs --m8 on")
    # Plan A (--lw1): the form of LW1's planning model the boxel look is
    # planned with (lw1_domain.LW1_FORMS).  off, the default, is arm R: no
    # line below then differs from what it was.
    st.setup.lw1_form = lw1_domain.lw1_form_of(getattr(args, 'lw1', 'off'))   # off, literals, fluents
    if st.setup.lw1_form != 'off' and st.setup.look_mode != 'boxel':
        raise ValueError(f"--lw1 {st.setup.lw1_form} needs --look boxel")
    # Plan A, a build that is not finished (build brief 7.2, 7.10): an
    # episode with a form on would run with parts missing, so it is refused.
    if st.setup.lw1_form in lw1_domain.LW1_REFUSED:
        raise ValueError(f"--lw1 {st.setup.lw1_form} is refused: "
                         f"{lw1_domain.LW1_REFUSED[st.setup.lw1_form]}")
    # Path 9, the arm camera only (arm_eye): --eye arm needs a look, and its
    # start configuration is q_home: --eye-start-joints, else the caller's
    # home joints (find_dice: DEFAULT_ARM_POS), else our table's level start
    # (arm_eye.TABLE_START_JOINTS, 30 degrees down; Hani 1 Dec).  q_home stays the
    # place the arm starts from and returns to: the planner's first
    # current_config is home_config, and with M8 q_home is a view config, so
    # a move there gives back the run's first view.  With --eye fixed none
    # of this runs and the tabletop's q_home stays REST_POSES.
    st.setup.eye = getattr(args, 'eye', 'fixed')
    arm_eye.check_mode(st.setup.eye, st.setup.look_mode)
    # --eye fixed (Hani 12 Dec 2026, the thesis camera setup): the table's
    # fixed camera is the only camera (arm_eye.FIXED_ONLY).  Its look is the
    # boxel look's action with that camera's image, so it needs --look boxel,
    # and LW1's model is not wired for it.
    # The mode is on only when the command names it: a caller's args without
    # an eye (st.setup.eye then reads 'fixed', the base's camera) stay as
    # they were.
    arm_eye.configure_fixed_only(getattr(args, 'eye', None))
    pose_belief.EYE_ONLY = arm_eye.fixed_only()
    if arm_eye.fixed_only():
        # The switches below are written for the arm camera: with the fixed
        # camera alone they do nothing, or wait for a hand-camera image that
        # never comes (--grasp-fit-first), so a run that names one is refused.
        _bad = [f"{_flag} {_got}" for _flag, _got, _want in (
            ('--look', st.setup.look_mode, 'boxel'), ('--lw1', st.setup.lw1_form, 'off'),
            ('--seen-rule', getattr(args, 'seen_rule', 'off'), 'off'),
            ('--grid-look', getattr(args, 'grid_look', 'cell'), 'cell'),
            ('--grasp-fit-first', getattr(args, 'grasp_fit_first', 'off'), 'off'),
            ('--hide-from', getattr(args, 'hide_from', 'fixed'), 'fixed'),
            ('--eye-start-joints', getattr(args, 'eye_start_joints', '') or '', ''),
            ('--eye-start-tilt', getattr(args, 'eye_start_tilt', None), None))
            if _got != _want]
        if _bad:
            raise ValueError("--eye fixed needs --look boxel and --lw1 off and takes none of "
                             f"the arm camera's switches (got {', '.join(_bad)})")
    if arm_eye.fixed_only() and st.setup.home_joints is None:
        # The start configuration is q_home here too: the tabletop's rest pose
        # (the planner's default home), where world_setup puts the arm.
        st.setup.home_joints = list(robot_utils.REST_POSES)
    if st.setup.eye == 'arm':
        _start = arm_eye.parse_joints(getattr(args, 'eye_start_joints', ''))
        if _start is not None and st.setup.home_joints is not None and \
                not np.allclose(_start, st.setup.home_joints):
            raise ValueError("--eye-start-joints differs from the caller's home "
                             "joints: the start configuration is q_home")
        if _start is not None:
            st.setup.home_joints = _start
        elif st.setup.home_joints is None:
            st.setup.home_joints = list(arm_eye.TABLE_START_JOINTS)
        st.setup.eye_start = list(st.setup.home_joints)
    # Part A of PLAN_BLOCKED_PICK.md: --pick-blockers on loads the boxel look's
    # domain with the pick-blocker delta (look_domain.PICKBLOCK_FILE).
    st.setup.pick_blockers = getattr(args, 'pick_blockers', 'off') == 'on'
    if st.setup.domain_file is None and st.setup.lw1_form != 'off':
        # Plan A: the form's own generated file, never arm R's.  The LW1 texts
        # carry no pick-blocker delta, so a form runs with --pick-blockers off
        # only: the parser refuses it with the switch on (pipeline_args.
        # _check_lw1), and check_domain_matches_switches below would too.
        st.setup.domain_file = lw1_domain.lw1_domain_file(
            st.setup.lw1_form, st.setup.look_mode, True)
    if st.setup.domain_file is None and st.setup.look_on:
        # Hani 9 Dec: --grid-scope cells loads the boxel look's domain with the
        # delta of the grid of cells only (look_domain.CELLS_FILE); read from
        # the arguments, uniform_grid.configure runs after this.
        st.setup.domain_file = look_domain.domain_file(
            st.setup.look_mode, True, st.setup.pick_blockers,
            getattr(args, 'grid_scope', 'free') == 'cells')
    elif st.setup.domain_file is None and pose_belief.SWITCHES['M8']:
        st.setup.domain_file = m8_domain.domain_file(True)
    # BF#52: the fold (pddlstream_planner.over_region_facts) is offered
    # unless --sense-over-region off (the A/B).  Not a pose_belief switch:
    # those gate the pose writers as a set.
    st.setup.sense_over_region = getattr(args, 'sense_over_region', 'on') == 'on'
    # BF#53: the optimistic search's settings, pddlstream solve() keyword
    # arguments (run_logger's --search-effort-weight and
    # --search-initial-complexity, defaults 1 and 3; 'off' and 0 leave
    # pddlstream's own).
    st.setup.search_effort_weight = str(getattr(args, 'search_effort_weight', '1'))
    st.setup.search_initial_complexity = int(getattr(args, 'search_initial_complexity', 3))
    st.setup.search_options = search_options_from(st.setup.search_effort_weight,
                                         st.setup.search_initial_complexity)


def check_domain_matches_switches(st):
    # The two known domains must match the switch (a caller may pass
    # another file deliberately; that one is not judged here).
    _dom = os.path.abspath(st.setup.domain_file) if st.setup.domain_file else m8_domain.LIVE_FILE
    if _dom in (m8_domain.LIVE_FILE, m8_domain.GENERATED_FILE) and \
            (_dom == m8_domain.GENERATED_FILE) != pose_belief.SWITCHES['M8']:
        raise ValueError(f"domain {os.path.basename(_dom)} does not match "
                         f"M8 {'on' if pose_belief.SWITCHES['M8'] else 'off'}")
    # Plan A: an LW1 file is the boxel look's file of one form of LW1's
    # planning model; the file and --lw1 must name the same form (arm R: off
    # on both sides).
    _dom_lw1 = {os.path.abspath(f): m
                for m, f in lw1_domain.LW1_FILES.items()}.get(_dom, 'off')
    if _dom_lw1 != st.setup.lw1_form:
        raise ValueError(f"domain {os.path.basename(_dom)} does not match "
                         f"--lw1 {st.setup.lw1_form}")
    _dom_look = {os.path.abspath(f): m
                 for m, f in look_domain.GENERATED_FILES.items()}.get(_dom, 'off')
    # Part A: the pick-blocker domain is a boxel look domain, and it is loaded
    # with --pick-blockers on and only then.  (An LW1 file is not that
    # domain, so an LW1 form with the switch on is refused here as well.)
    _dom_pick = _dom == os.path.abspath(look_domain.PICKBLOCK_FILE)
    _dom_look = 'boxel' if _dom_pick else _dom_look
    if _dom_pick != st.setup.pick_blockers:
        raise ValueError(f"domain {os.path.basename(_dom)} does not match "
                         f"--pick-blockers {'on' if st.setup.pick_blockers else 'off'}")
    # The grid of cells only: its domain is a boxel look domain, loaded with
    # --grid-scope cells and only then.
    _dom_cells = _dom == os.path.abspath(look_domain.CELLS_FILE)
    _dom_look = 'boxel' if _dom_cells else _dom_look
    if _dom_cells != (uniform_grid.SCOPE == 'cells'):
        raise ValueError(f"domain {os.path.basename(_dom)} does not match "
                         f"--grid-scope {uniform_grid.SCOPE}")
    if _dom_lw1 != 'off':
        _dom_look = 'boxel'              # an LW1 form is a form of the boxel look
    if _dom_look != st.setup.look_mode:
        raise ValueError(f"domain {os.path.basename(_dom)} does not match "
                         f"--look {st.setup.look_mode}")
    print(f"  model tweaks: {pose_belief.SWITCHES}; domain "
          f"{os.path.basename(st.setup.domain_file or m8_domain.LIVE_FILE)}")


def choose_target_and_goal(st, env):
    # =========================================================
    # PHASE 4: Hidden Object Scenario (ORACLE ONLY)
    # =========================================================
    # This phase establishes ground truth that the ROBOT does NOT have
    # access to.  Hidden detection uses camera-ray occlusion (the same
    # criterion as Phase 1 / oracle_detect_objects — the physically
    # meaningful definition: "robot can't see it from the camera").
    # The robot only discovers this through sensing.
    print("\n--- Phase 4: Hidden Object Scenario ---")

    # audit #49 — also exclude is_tray=True (the fixed-base tray is a
    # support surface, never a pickable target; it would otherwise leak
    # into stack_target_objects under --goal find-and-tray-stack and
    # produce nonsense (on tray <cube>) clauses in the goal AST).
    all_targets = [
        name for name, info in env.objects.items()
        if not info.is_occluder and not info.is_tray
        and name not in ("plane", "table", "robot")
    ]

    # audit #67 — Hidden detection uses camera-ray occlusion, matching
    # Phase 1.  The previous AABB-containment criterion (target's
    # position lies inside a shadow boxel's AABB) is a downstream
    # geometric proxy that disagrees with camera-ray occlusion near
    # shadow-cone edges; using it as the hidden criterion silently
    # aborts ~16% of seeds in the n_occluders=1..3 eval prefix when a
    # target is camera-occluded but lies just outside every shadow
    # AABB.  AABB containment is now a best-effort follow-up that
    # supplies one shadow id per hidden target for the oracle log
    # line; it is allowed to be empty for individual targets without
    # aborting the run.  An empty lookup is legitimate (2026-08-23, F5
    # guardrail removed): a camera-occluded target may sit outside every
    # shadow fragment — sensing cannot reach it, but clearing its
    # occluders and re-detecting it can, so the episode still runs.
    # #P4 B3(c): oracle_phases=False runs none of this; the robot then
    # knows of the target only what perception registered.
    st.setup.hidden_targets_set = set()
    target_to_shadow = {}
    if st.opts.oracle_phases:
        visible_now, _ = env.oracle_detect_objects()
        st.setup.hidden_targets_set = set(all_targets) - set(visible_now)
        # --eye arm on a scene hidden from the arm camera (--hide-from arm):
        # the ray check asks only whether a ray reaches a corner, not whether
        # the object is in the first image.  A target the first image
        # registered no boxel for (outside the image, or cut by its edge) is
        # as unknown to the robot as one behind a block: it has to be
        # searched for.
        if (arm_eye.following(env)
                and getattr(getattr(env, 'scene_config', None), 'hide_from', 'fixed') != 'fixed'):
            _registered = {b.object_name for b in st.setup.registry.boxels.values()}
            st.setup.hidden_targets_set |= set(all_targets) - _registered
    for tname in st.setup.hidden_targets_set:
        tpos = np.array(env.objects[tname].position)
        t_min, t_max = p.getAABB(env.objects[tname].object_id)
        containing_only = None
        for shadow_id in st.setup.shadows:
            sb = st.setup.registry.get_boxel(shadow_id)
            if not (sb and np.all(tpos >= sb.min_corner)
                    and np.all(tpos <= sb.max_corner)):
                continue
            # Prefer the fragment the shared sense ray grid would
            # actually hit, so the oracle line names a fragment whose
            # sense can really find the target (diagnostic preference
            # only — no guarantee is enforced anywhere since the F5
            # guardrail was removed 2026-08-23).
            if grid_would_hit(env.camera_position, sb.min_corner,
                              sb.max_corner, t_min, t_max):
                target_to_shadow[tname] = shadow_id
                break
            if containing_only is None:
                containing_only = shadow_id
        if tname not in target_to_shadow and containing_only is not None:
            target_to_shadow[tname] = containing_only
            print(f"  note: {tname}'s containing fragment "
                  f"{containing_only} is not sense-hittable — sensing it "
                  f"cannot reveal the target; discovery has to come from "
                  f"re-detection after its occluders move",
                  file=sys.stderr)

    st.setup.visible_target_locations = {}
    st.setup.on_relations: Dict[str, str] = {}      # stacked_obj -> support_obj
    st.setup.physical_failures: list = []           # audit #40 — per-action verifier log
    st.setup.stack_target_objects = []              # populated only for --goal stack

    # cc_segfix (10 Dec 2026): identical objects are dealt with as
    # identical, so no goal object may have a twin, a model the own
    # segmentation cannot tell from it (own_eye: OwnEye.twins).  The draws
    # below choose among the targets without one; a task that names one is
    # refused at setup.  Nothing of this where the environment opts out.
    from world import own_eye
    _twins = ({n: t for n, t in own_eye.eye_of(env).twins().items() if t}
              if own_eye.uses_own(env) else {})

    def _refuse_twins(subject, names):
        print(own_eye.twin_refusal(subject, {n: _twins[n] for n in names}),
              file=sys.stderr)
        env.close()
        return EARLY_FALSE

    if st.opts.goal_kind == 'holding':
        if st.setup.target_name is not None:
            # #P4 B3(c): the caller names the target symbol; whether its
            # location is known is perception's: a registered OBJECT
            # boxel from the first observation.
            for boxel in st.setup.registry.boxels.values():
                if boxel.object_name == st.setup.target_name:
                    st.setup.visible_target_locations[st.setup.target_name] = boxel.id
                    break
            if st.setup.target_name in st.setup.visible_target_locations:
                print(f"  Target: {st.setup.target_name} at boxel "
                      f"{st.setup.visible_target_locations[st.setup.target_name]} (given; in "
                      f"the first observation, direct pick)")
            else:
                print(f"  Target: {st.setup.target_name} (given; not in the first "
                      f"observation; the robot must search)")
        elif st.setup.hidden_targets_set:
            hidden_targets_ordered = [t for t in all_targets
                                      if t in st.setup.hidden_targets_set and t not in _twins]
            if not hidden_targets_ordered:
                return _refuse_twins("every hidden target the draw may name",
                                     sorted(st.setup.hidden_targets_set))
            st.setup.target_name = random.choice(hidden_targets_ordered)
            oracle_hidden_shadow = target_to_shadow.get(st.setup.target_name)
            print(f"  Target: {st.setup.target_name}")
            if oracle_hidden_shadow is not None:
                print(f"  ORACLE: Actually hidden in {oracle_hidden_shadow} "
                      f"(camera-ray occlusion; shadow AABB also contains "
                      f"its centre)")
            else:
                print(f"  ORACLE: Actually hidden by camera-ray occlusion "
                      f"but inside NO shadow fragment — sensing alone "
                      f"cannot reach it; discovery must come from "
                      f"re-detecting it once its occluders are cleared")
            print(f"  Robot must search to find it!")
        else:
            # No target is hidden — all are visible from the camera.
            # Pick a random visible target and resolve its boxel ID so the
            # planner can generate a direct move→pick plan without sensing.
            print(f"  No targets hidden — all visible from camera.")
            if all_targets and all(t in _twins for t in all_targets):
                return _refuse_twins("every target the draw may name", all_targets)
            st.setup.target_name = random.choice([t for t in all_targets if t not in _twins])
            for boxel in st.setup.registry.boxels.values():
                if boxel.object_name == st.setup.target_name:
                    st.setup.visible_target_locations[st.setup.target_name] = boxel.id
                    break
            if st.setup.target_name in st.setup.visible_target_locations:
                print(f"  Target: {st.setup.target_name} at boxel "
                      f"{st.setup.visible_target_locations[st.setup.target_name]} (direct pick)")
            else:
                print(f"  WARNING: Target {st.setup.target_name} has no boxel in registry")
                env.close()
                return EARLY_FALSE
        st.setup.goal = ('holding', st.setup.target_name)
    elif st.opts.goal_kind == 'stack':
        # stack_scene has no occluders → no shadows → no sensing needed.
        # Every cube is its own visible target so the planner can pick
        # any of them without a search loop.
        st.setup.stack_target_objects = list(all_targets)
        for tname in st.setup.stack_target_objects:
            for boxel in st.setup.registry.boxels.values():
                if boxel.object_name == tname:
                    st.setup.visible_target_locations[tname] = boxel.id
                    break
        st.setup.goal = build_stack_goal(st.setup.stack_target_objects, st.opts.stack_height)
        # ``target_name`` is still referenced in the holding-style log
        # paths (planner export, replan loop banner).  Pick the top of
        # the requested tower as a representative — it matches the
        # holding semantics ("the object the user cares about").
        if isinstance(st.setup.goal, tuple) and st.setup.goal[0] == 'and':
            st.setup.target_name = str(st.setup.goal[1][1])
        else:
            st.setup.target_name = str(st.setup.goal[1])
        print(f"  Stack goal: {st.setup.goal}")
        print(f"  Stackable cubes: {st.setup.stack_target_objects}")
    elif st.opts.goal_kind == 'find-and-tray-stack':
        # audit #55 — 2-cube tower on tray (smallest goal that exercises
        # sense → pick → stack end-to-end).  The goal is always the base
        # on the tray and the top on the base; the two cubes are drawn per
        # instance (tray_stack_pick: the base a cube the first image
        # shows, the top any other cube); same physical size.
        # What the first image shows of them is perception's: a cube with
        # an OBJECT boxel has a known place, one without is searched for.
        # The tray stands in the first image (BoxelTestEnv._TRAY_XY).
        # Replaces #49's multi-cube goal.
        tray_obj = next((name for name, info in env.objects.items()
                         if info.is_tray), None)
        if tray_obj is None:
            env.close()
            raise RuntimeError(
                "--goal find-and-tray-stack requires a tray in the scene. "
                "The CLI auto-enables it; if you constructed the SceneConfig "
                "manually, set enable_tray=True."
            )
        open_role, hidden_role = tray_stack_roles(
            getattr(env, 'scene_config', None), all_targets)
        if not hidden_role or len(open_role) + len(hidden_role) < 2:
            env.close()
            raise RuntimeError(
                f"find-and-tray-stack needs at least 1 cube placed behind a "
                f"block and 2 cubes in all.  Got {len(open_role)} in the "
                f"open / {len(hidden_role)} behind blocks."
            )
        # The base is a cube the first observation registered; the top is
        # any other cube, seen or not (tray_stack_pick).
        seen = [t for t in all_targets
                if st.setup.registry.get_boxel(t) is not None]
        if not seen:
            env.close()
            raise RuntimeError(
                "find-and-tray-stack: the first observation registered none "
                f"of the cubes {sorted(all_targets)}; the base must be one it shows."
            )
        chosen_base, chosen_top = tray_stack_pick(seen, list(all_targets), random)
        st.setup.stack_target_objects = [chosen_base, chosen_top]
        print(f"  2-cube tray tower: {chosen_base} (on tray) + "
              f"{chosen_top} (on {chosen_base})")
        # The base has a known place (obj_at_boxel); a top the first
        # observation did not register stays unknown until an image shows it.
        for boxel in st.setup.registry.boxels.values():
            if boxel.object_name == chosen_base:
                st.setup.visible_target_locations[chosen_base] = boxel.id
                break
        st.setup.goal = ('and', ('on', chosen_base, tray_obj),
                         ('on', chosen_top, chosen_base))
        st.setup.target_name = chosen_top  # belief / sense logging
        print(f"  Find-and-tray-stack goal: {st.setup.goal}")
        print(f"  Tray: {tray_obj}")
    else:
        raise ValueError(f"Unsupported --goal '{st.opts.goal_kind}'. "
                         "Add a builder before passing it through.")
    # A goal object with a twin: a holding target given by name, or an
    # object of a stack or tray-stack goal (chosen as those goals choose).
    _clauses = st.setup.goal[1:] if st.setup.goal[0] == 'and' else (st.setup.goal,)
    _named = sorted({a for c in _clauses for a in c[1:] if a in _twins})
    if _named:
        return _refuse_twins("a goal object", _named)


def map_blockers_and_bodies(st, env):
    # Build shadow → [blocker_ids] mapping via raycasting (audit #78).
    # A shadow can be blocked by MORE than just the object that created it
    # (e.g. a second occluder drifts into the line of sight after spawning).
    # Raycasting from the camera through each shadow volume catches all
    # actual blockers, not just the geometrically-derived creator.
    # Path 9, --eye arm: no census (ARM_ONLY_DESIGN, step 3, part 3).  A look
    # mode reads none of the map for its facts (pddlstream_planner
    # _build_init names what hides a view per configuration), and its render
    # would be one more image with no reader.
    st.setup.shadow_occluder_map = {}
    if st.setup.eye != 'arm' and not arm_eye.fixed_only():   # --eye fixed is a look run: no census either
        st.setup.shadow_occluder_map = compute_shadow_blockers(
            env.camera_position, st.setup.registry, st.setup.shadows, st.setup.occluders, env
        )
        # compute_shadow_blockers applies the tolerance-aligned census plus
        # the (adjacency-gated) parent-relationship fallback internally, so
        # an EMPTY blocker list is now a legitimate state: nothing blocks
        # more of the shadow's rays than the sense itself would tolerate,
        # the planner derives view_clear, and a direct (move, sense) plan
        # is schedulable — exactly what happens for marginal grazers and
        # far-displaced carve fragments post-F5.  Log it as information,
        # not as the broken-linkage warning it used to be.
        for shadow_id in st.setup.shadows:
            if not st.setup.shadow_occluder_map.get(shadow_id):
                print(f"  Shadow {shadow_id}: no blocker above sense "
                      f"tolerance — view-clear, directly sensable")

    # Bridge between the symbolic (PDDL) and physical (PyBullet) worlds.
    # The planner reasons about boxel IDs like "obj_000"; execution needs
    # PyBullet body IDs and names like "red_object".  This mapping lets the
    # action dispatcher translate plan parameters into simulator calls.
    st.setup.boxel_to_pybullet = {}
    for boxel in st.setup.registry.boxels.values():
        if boxel.object_name and boxel.object_name in env.objects:
            # Name and body id only (#P1 WP2c): poses come from the registry.
            st.setup.boxel_to_pybullet[boxel.id] = {
                'name': boxel.object_name,
                'pybullet_id': env.objects[boxel.object_name].object_id,
            }

    print(f"  Boxel->PyBullet mapping: {len(st.setup.boxel_to_pybullet)} objects")

    # =========================================================
    # PHASE 5: Planning with Replanning Loop
    # =========================================================
    # Core idea: plan optimistically (assume target is in the first shadow),
    # execute until a sense action reveals new information, then replan with
    # updated beliefs.  This is a sense-plan-act loop with lazy replanning.
    print("\n--- Phase 5: Planning with Replanning ---")

    # Collision-aware planning needs to know which PyBullet bodies are
    # movable objects (to exclude the grasped object from self-collision)
    # vs. immovable support surfaces (always present in collision checks).
    # Both human-readable names ("red_object") and boxel IDs ("obj_000")
    # map to the same body ID, so streams can look up either form.
    #
    # Audit #46: streams operate on env.plan_client_id (a separate DIRECT-
    # mode PyBullet world) so that the visible GUI arm is never teleported
    # during planning.  Body ids do NOT match between clients — we translate
    # GUI ids to plan ids via env.plan_body_id() at the planner boundary.
    # Execution-side code (execute_pick / detect_execution_collisions /
    # compute_shadow_blockers) keeps using GUI ids unchanged.
    st.setup.object_body_ids = {}        # plan-side, consumed by BoxelStreams
    for name, obj_info in env.objects.items():
        if name not in ("plane", "table", "robot"):
            st.setup.object_body_ids[name] = env.plan_body_id(obj_info.object_id)
    for boxel in st.setup.registry.boxels.values():
        if boxel.object_name and boxel.object_name in st.setup.object_body_ids:
            st.setup.object_body_ids[boxel.id] = st.setup.object_body_ids[boxel.object_name]

    # Two parallel support-id sets: planner needs plan-side ids (its
    # collision checks run on plan_client_id); execution needs the GUI ids
    # (detect_execution_collisions runs on client_id).
    st.setup.planner_support_body_ids = frozenset({
        env.plan_body_id(env.objects["plane"].object_id),
        env.plan_body_id(env.objects["table"].object_id),
    })
    st.setup.support_body_ids = frozenset({
        env.objects["plane"].object_id,
        env.objects["table"].object_id,
    })

    st.setup.body_id_to_name = {info.object_id: name
                       for name, info in env.objects.items()}


def arm_observers(st, env):
    # -----------------------------------------------------------------
    # #P1 F17 — arm the world telemetry recorder.
    #
    # A GUI run lets the user WATCH the physics; a headless run used to
    # record only decisions, so an ejected block or a toppled tower left
    # no trace beyond its downstream symptoms (the F14 transit throw was
    # caught by eye, not by the log).  The recorder samples every
    # simulation step and writes telemetry.log / telemetry.jsonl into the
    # run directory, with half-second heartbeats, physical events and
    # per-action summaries mirrored into the run log.  It is a pure
    # observer: log text is its only output, nothing here feeds the
    # registry, the belief or the planner.
    #
    # Default ON headless, OFF under the GUI (user direction 2026-08-22);
    # --telemetry / --no-telemetry override.  Every line goes through
    # logger.debug or straight to the telemetry files, so the console is
    # untouched either way.
    # -----------------------------------------------------------------
    world_counts.run_reset()    # TB-22: the robot's own notices, this run's
    _tele_on = (not st.opts.gui) if st.opts.telemetry_enabled is None else st.opts.telemetry_enabled
    if _tele_on and st.opts.run_logger is not None:
        _rm = robot_model()
        telemetry.enable(
            env.client_id, st.setup.robot_id, st.setup.body_id_to_name, st.opts.run_logger.run_dir,
            frame_period_s=st.opts.telemetry_period,
            heartbeat_period_s=st.opts.telemetry_heartbeat,
            ee_link=_rm.ee_link, arm_joints=_rm.arm_joints,
            finger_joints=_rm.finger_joints,
        )
        print(f"  [F17] world telemetry recording to "
              f"{st.opts.run_logger.run_dir}/telemetry.log "
              f"(frames {st.opts.telemetry_period:.3f}s, "
              f"heartbeat {st.opts.telemetry_heartbeat:.2f}s of sim time)")
        telemetry.phase("phase-5 planning (pre-execution)")
    elif world_counts.wanted(getattr(args, 'world_counts', 'auto'), st.opts.gui):
        # TB-22 (tracks rule 18): drops and collisions in every episode
        # record.  With the recorder off (every eval passes --no-telemetry,
        # and so does the bridge) a run arms the observer's counts mode
        # instead: the two counts and nothing else, no frame, no heartbeat,
        # no stream file.  It is the same write-only observer: the counts
        # go into the run's summary and nothing reads them before.
        # --world-counts off leaves it out (for measuring its own cost);
        # auto and on arm it under the GUI as well (2026-12-01).
        _rm = robot_model()
        telemetry.enable(
            env.client_id, st.setup.robot_id, st.setup.body_id_to_name,
            st.opts.run_logger.run_dir if st.opts.run_logger is not None else None,
            ee_link=_rm.ee_link, arm_joints=_rm.arm_joints,
            finger_joints=_rm.finger_joints, counts_only=True)
        telemetry.phase("phase-5 planning (pre-execution)")
    else:
        # Nothing watches this run.  An observer a caller left armed from
        # an earlier run in this process must not lend that run's counts
        # to this run's record.
        telemetry.disable()


def start_loop(st):
    st.setup.boxel_centers = {b.id: b.center for b in st.setup.registry.boxels.values()}

    st.counts.plan_count = 0
    # Audit #73 step 3(c) plot 4: count of executed sense actions
    # (one increment per entry into the 'sense' dispatch branch,
    # regardless of outcome).  Mirrors plan_count plumbing through
    # to report_run_outcome → timing_summary.json.
    st.counts.sense_count = 0
    # M8 C2: executed observes, and the observe bound's strikes per
    # object as (count, the box at the last strike, the boxel object).
    st.counts.observe_count = 0
    st.counts.observe_strikes: Dict[str, tuple] = {}
    st.counts.m8_per_plan: list = []
    st.counts.look_count = 0                   # path 9: executed looks, and the stats
    st.counts.look_per_plan: list = []         # of each plan call's look facts
    # Per-call planner.plan() durations.  Captured originally for
    # audit #30 baseline timing; now consumed by the eval runner
    # (audit #9) for scalability plots.
    st.counts.total_plan_time = 0.0
    st.counts.plan_times = []
    # Audit #73 step 2(d) plot 11: per-replan boxel count snapshots.
    # Captured after reboxelize_free_space so each entry reflects what
    # THIS planner.plan() call actually sees.
    st.counts.boxel_counts_per_replan: list = []
    # --- Reactive replanning loop ---
    # Design: the PDDL sense action is OPTIMISTIC — it assumes the
    # target will be found.  When execution reveals otherwise (empty or
    # still-blocked), we break out of the current plan and replan with
    # the updated belief.  This is cheaper than encoding every possible
    # sensing outcome in PDDL.
    #
    # Termination (audit #107): no per-episode replan cap. The loop ends when
    # the goal is met, a give-up fires (3 failed drops -> drop_failed; per-shadow
    # 3-strike still_blocked -> all_searched once every shadow is observed-empty
    # or given up; planner returns no plan -> planner_failed), or the eval runner
    # kills the cell at its per-cell wall-clock --timeout (exit_reason="timeout").
    # Time-bounded, not replan-count-bounded.
    st.hand.held_body_id = None              # PyBullet body ID of the held object
                                     # (set during pick, cleared after
                                     # place/stack — #P1: the friction
                                     # grasp replaced the constraint id)
    st.hand.held_object_boxel_id = None      # registry boxel ID of the held object
    st.hand.held_name = None                 # the held object's name: the name the plan picked
    st.ending.exit_reason = None               # tracks why the loop ended for Phase 6
    st.arm.current_config = st.setup.planner.home_config  # robot's last known joint config
    # Detect infinite-replan loops: if sensing the same shadow stays
    # "still_blocked" 3+ times, give up on it (audit #78c).
    st.strikes.blocked_counts = {}  # shadow_id → consecutive-block count
    # Audit #21: shadows we gave up on after 3 still_blocked outcomes
    # are NOT observed empty — the loop only LIES about them being
    # not_here so the planner stops re-attempting them.  Track the IDs
    # so the run report can distinguish observed-empty shadows from
    # blocked-unresolved ones (no false "Searched all" claim).  The
    # real fix (re-ground blocker atoms) landed with #P1 F2's
    # blocks_view_at re-keying; the 3-strike giveup stays as a bound
    # for shadows that remain physically unclearable.
    st.strikes.blocked_giveup_shadows: set = set()
    # #P1 F2: per-object failed-pick strike counter, mirroring
    # blocked_counts.  The single fixed top-down grasp makes a failed
    # pick against an unmoved object deterministic — without a bound
    # the loop regenerates the identical miss until an external kill
    # (field report pick_giveup.md).  After 3 strikes the object is
    # marked ungraspable in the planner's stream layer (sample_grasp
    # yields nothing) so the planner changes course or honestly finds
    # no plan; exit_reason "pick_giveup" classifies that ending.  A
    # successful pick of the object clears its counter.
    st.strikes.pick_fail_counts: Dict[str, int] = {}
    st.strikes.pick_giveup_objects: set = set()
    # Non-absorbing giveup (2026-08-21, investigation synthesis): a
    # permanent "ungraspable" mark froze every shadow the object blocks
    # for the rest of the episode (run 10-55-47: orange 3/3 made the
    # target's own hiding shadow uncleareable).  After 4 replans the
    # object re-enters the grasp stream for another 3 attempts — the
    # world may have changed (it was shoved, settled differently) and
    # the re-aimed descent may now succeed.  At most 2 paroles per
    # object, so a truly ungraspable object still ends in a bounded
    # giveup instead of a slow infinite loop.
    st.strikes.pick_giveup_marked_at: Dict[str, int] = {}
    st.strikes.pick_parole_counts: Dict[str, int] = {}
    # Review fix 2026-08-20 (integration): transit losses (EmptyHandError
    # at place/stack entry) need their OWN strike counter — the pick
    # succeeds each cycle (resetting pick_fail_counts), the hold slips
    # during the move, and without a counter the pick→transit-loss→
    # replan cycle is unbounded.  NOT reset by a successful pick (that
    # proves nothing about transport); cleared by a delivered
    # place/stack of the object.  3 strikes → same giveup path.
    st.strikes.transit_loss_counts: Dict[str, int] = {}
    # #P1 F9: contains_nontarget REDISCOVERY strike counter, closing the
    # asymmetry with the audit-#21 blocked-view / F2 pick / transit-loss
    # bounds.  A sense that rediscovers an ALREADY-REGISTERED object
    # inside a fragment rebuilds that object's boxel and re-creates its
    # shadows — each cycle burns mission actions, and nothing bounded
    # how often the same object could be rediscovered across replans.
    # After 3 rediscoveries of the same object its shadows are no longer
    # re-created (the OBJECT boxel still refreshes for census/collision);
    # like the audit-#21 giveup this is absorbing — the belief may end
    # incomplete, and the episode ends honestly if the target hid there.
    st.strikes.nontarget_rediscovery_counts: Dict[str, int] = {}
    # #P2 (a)/(d) (2026-09-19): world-integrity events (perception-only
    # verdicts after every move/pick/place/stack: disturbed, toppled,
    # off_support, lost, knocked_off_table) persisted in the summary;
    # F28: physical stack failures per (object, support) with a 3-strike
    # honest ending; episode_over ends the loop from inside a plan.
    st.counts.integrity_events: list = []
    st.strikes.stack_fail_counts: Dict[tuple, int] = {}
    st.strikes.disturbed_counts: Dict[str, int] = {}   # reset every plan
    st.strikes.dead_end_reboxels = 0                  # dead_end_reboxelize's tries
    st.ending.target_lost_seen = False                # a goal object's region observed empty
    st.ending.episode_over = False
    # #P4 B3(d), D7 (iv)-(vi): the held body's cargo data (the plan's
    # grasp offset in xy, set by a verified pick), the at-home state of
    # the last move (True only right after a move to q_home that passed
    # the at-home test), consecutive planned moves to q_home that failed
    # it, and the counter behind the fresh q_readback_k symbols.
    st.hand.held_grasp_xy = None
    st.arm.at_home_ok = False
    st.arm.home_misses = 0
    st.arm.readback_count = 0


def _at_home(st, joints) -> bool:
    """TAMPURA's at-home test on the 7-joint readback (D7 (v))."""
    return bool(np.allclose(np.asarray(joints, dtype=float),
                            np.asarray(st.setup.planner.home_config.joint_positions,
                                       dtype=float),
                            rtol=1e-4, atol=1e-4))


def _readback_config(st, env, joints, name):
    """A readback configuration; while holding (D7 (iv) on) it carries
        the held object as cargo: the planned name's box and its model in
        the plan twin."""
    if (st.opts.held_cargo_resolve and st.hand.held_body_id is not None
            and st.hand.held_grasp_xy is not None):
        _hbd = st.setup.registry.get_boxel(st.hand.held_name)
        if _hbd is not None:
            return held_cargo_config(
                joints, name, env, env.objects[st.hand.held_name].object_id,
                (np.asarray(_hbd.min_corner, dtype=float),
                 np.asarray(_hbd.max_corner, dtype=float)),
                st.hand.held_grasp_xy)
    return RobotConfig(joint_positions=np.asarray(joints), name=name)


def initial_home_readback(st):
    if st.opts.goal_at_home:
        # D7 (v) at the start: the initial configuration is q_home only
        # if the readback passes the at-home test.
        _q0 = arm_joint_positions(st.setup.robot_id)
        if not _at_home(st, _q0):
            st.arm.current_config = RobotConfig(joint_positions=_q0,
                                         name="q_readback_0")
            print(f"  [D7] initial arm readback is not at q_home "
                  f"(max |dq| {np.max(np.abs(_q0 - st.setup.planner.home_config.joint_positions)):.2e} rad)")


def _refresh_plan_ids(st, env) -> None:
    """--grid-scope cells (Hani 13 Dec 2026): sync_to_plan_client gives each
    registered block the box of its depth points as its plan twin, a new
    body, so the planner's ids follow it.  In place: the planner and its
    streams hold this dict.  Without --grid-scope cells the ids never change."""
    ids = st.setup.object_body_ids
    for name, info in env.objects.items():
        if name in ids and info.object_id in env._gui_to_plan:
            ids[name] = env.plan_body_id(info.object_id)
    for boxel in st.setup.registry.boxels.values():
        if boxel.object_name and boxel.object_name in ids:
            ids[boxel.id] = ids[boxel.object_name]


def _integrity_after(st, env, label: str) -> bool:
    """Run the world-integrity monitor after an executed action and
        react (#P2 (a)): a goal-critical object that left the belief
        (knocked off the table / lost) ends the episode honestly; any
        other belief change with an empty hand breaks the plan for a
        replan (the loop's reactive replanning on an unexpected
        observation); while holding, the plan continues and the next
        release observation and replan absorb it.  Returns True when
        the dispatcher should break out of the plan.
        """
    _held_name = (st.hand.held_name
                  if st.hand.held_body_id is not None else None)
    # The plan twin's held body: the believed object's model, whichever
    # body the pads hold (that id stays simulator side).
    _held_twin = env.objects[_held_name].object_id if _held_name is not None else None
    events, _dets, _render = world_integrity_check(
        env=env, registry=st.setup.registry, belief=st.setup.belief, viz=st.setup.viz,
        shadows=st.setup.shadows, occluders=st.setup.occluders,
        shadow_occluder_map=st.setup.shadow_occluder_map,
        boxel_centers=st.setup.boxel_centers, on_relations=st.setup.on_relations,
        held_name=_held_name, label=label)
    # Review 2026-09-19: this render is an observation of the whole
    # workspace like the sense render — a body it shows for the
    # first time (a target uncovered by a knocked-away occluder)
    # enters the belief here, not only at the next sense.  A body
    # partly behind the arm in this render is left for a clearer one
    # (round 2: a first registration from a sliver made a wrong box).
    _registered = register_new_detections(
        env=env, registry=st.setup.registry, belief=st.setup.belief, viz=st.setup.viz,
        detections=_dets, target_name=st.setup.target_name, shadows=st.setup.shadows,
        occluders=st.setup.occluders, shadow_occluder_map=st.setup.shadow_occluder_map,
        boxel_centers=st.setup.boxel_centers, boxel_to_pybullet=st.setup.boxel_to_pybullet,
        object_body_ids=st.setup.object_body_ids,
        skip_names=frozenset([_held_name] if _held_name else []),
        render=_render, held_body_id=_held_twin)
    for e in events:
        e["plan"] = st.counts.plan_count
    st.counts.integrity_events.extend(events)
    if not events and not _registered:
        return False
    # The motion planner's world follows the belief at once (the
    # runtime plan_motion re-solve runs before the next sync): a body
    # registered a moment ago was parked below the table until now.
    env.sync_to_plan_client(held_body_id=_held_twin, registry=st.setup.registry)
    _refresh_plan_ids(st, env)
    knocked = {e["object"] for e in events if e["kind"] == "knocked_off_table"}
    critical = knocked & set(st.setup.planner_target_objects)
    if critical:
        st.ending.exit_reason = "knocked_off_table"
        st.ending.episode_over = True
        print(f"  ERROR: goal-critical object(s) {sorted(critical)} fell "
              f"off the table after {label} — ending the episode "
              f"honestly (#P2).")
        return True
    # A LOST goal object (its believed region observed empty) is not
    # gone: it may resurface through re-detection, so the loop goes
    # on; if it never does, the ending is reported as target_lost,
    # not as an exhausted search.  Repeated disturbances of one body
    # stop forcing replans after the third within one plan (the
    # belief is updated regardless, the plan runs on, and the
    # suppression is printed); a registration counts as a change.
    if {e["object"] for e in events if e["kind"] == "lost"} & set(st.setup.planner_target_objects):
        st.ending.target_lost_seen = True
    _replan = bool(_registered)
    for e in events:
        if e["kind"] == "disturbed":
            st.strikes.disturbed_counts[e["object"]] = st.strikes.disturbed_counts.get(e["object"], 0) + 1
            if st.strikes.disturbed_counts[e["object"]] <= 3:
                _replan = True
            else:
                print(f"  [integrity] {e['object']} disturbed "
                      f"{st.strikes.disturbed_counts[e['object']]} times in this plan — "
                      f"belief updated, no further replan for it this plan")
        else:
            _replan = True
    if _replan and st.hand.held_body_id is None:
        print(f"  belief changed after {label} — replanning "
              f"(#P2 integrity)")
        return True
    return False


def _loop_done(st) -> bool:
    # Holding goals stop when the robot believes it holds the target: a
    # pick of the target's name whose grip the pads verified (the judge
    # then says whether the body held is the target); stack goals stop
    # when every (on a b) clause is satisfied (audit #30).
    # #P4 B3(d), D7 (vi): with a declared goal configuration the
    # goal test also needs the last move to q_home to have passed
    # the at-home test.
    if st.opts.goal_kind == 'holding':
        return (st.hand.held_body_id is not None
                and st.hand.held_name == st.setup.target_name
                and (st.arm.at_home_ok or not st.opts.goal_at_home))
    return goal_satisfied(st.setup.goal, st.setup.on_relations)


def plan_or_stop(st, env, execution):
    st.counts.plan_count += 1
    st.strikes.disturbed_counts.clear()   # the #P2 disturbance cap is per plan
    # M7 (Hani, 2026-11-20): a region suspended at the F9 give-up is
    # offered again once its time is up (with --m7 off nothing is
    # suspended).
    with provenance('suspension_over'):
        for _sid in st.setup.belief.release_suspended(time.perf_counter()):
            print(f"  [M7] {_sid} is back in the search: its "
                  f"{execution.M7_SUSPEND_S:.0f} s suspension at the F9 "
                  f"give-up is over")
    unknown_shadows = st.setup.belief.get_unknown_shadows()
    # #P1 F15: parked-unresolved fragments are withheld from the
    # planner exactly like eliminated ones (or the episode loops on
    # them forever), but the BELIEF keeps them distinct — they were
    # never observed empty, and the run outcome discloses them.
    known_empty = (st.setup.belief.get_known_empty_shadows()
                   + st.setup.belief.get_parked_shadows())
    if getattr(st.setup, 'lw1_form', 'off') != 'off':      # Plan A: the form and each region's source for both plan calls
        st.setup.planner.lw1_knowledge = lw1_init.Lw1Knowledge(st.setup.lw1_form, st.setup.belief, st.counts.plan_count)

    # Giveup parole (2026-08-21): see the pick_giveup_marked_at
    # comment above.  Runs before planner.plan() so the paroled
    # object's grasps are offered again this replan.
    for _obj, _at in list(st.strikes.pick_giveup_marked_at.items()):
        if (st.counts.plan_count - _at >= 4
                and _obj in st.strikes.pick_giveup_objects
                and st.strikes.pick_parole_counts.get(_obj, 0) < 2):
            st.strikes.pick_parole_counts[_obj] = \
                st.strikes.pick_parole_counts.get(_obj, 0) + 1
            st.strikes.pick_giveup_objects.discard(_obj)
            st.setup.planner.streams.ungraspable_objects.discard(_obj)
            st.strikes.pick_fail_counts.pop(_obj, None)
            st.strikes.transit_loss_counts.pop(_obj, None)
            st.strikes.pick_giveup_marked_at.pop(_obj, None)
            print(f"  giveup parole "
                  f"{st.strikes.pick_parole_counts[_obj]}/2: {_obj} re-enters "
                  f"the grasp stream after 4 replans (#P1 "
                  f"non-absorbing giveup)")

    # M8 C2: an object's observe strikes, removed look pairs and
    # parking reset once it is re-registered or a later detection
    # re-poses it (its box moved by more than 1 mm).
    if st.setup.planner.m8_views is not None:
        for _obj, (_n, _box, _bd0) in list(st.counts.observe_strikes.items()):
            _bd = st.setup.registry.get_boxel(_obj)
            if (_bd is None or _bd is not _bd0 or not np.allclose(
                    np.concatenate([_bd.min_corner, _bd.max_corner]), _box,
                    atol=1e-3)):
                st.counts.observe_strikes.pop(_obj)
                st.setup.planner.m8_views.parked.discard(_obj)
                st.setup.planner.m8_views.removed = {r for r in st.setup.planner.m8_views.removed
                                            if r[0] != _obj}
                if getattr(st.setup.planner, 'look_views', None) is not None:
                    st.setup.planner.look_views.forget(_obj)
                print(f"  [M8] observe strikes of {_obj} reset (re-registered "
                      f"or re-posed)")

    print(f"\n=== PLAN #{st.counts.plan_count} ===")
    if st.opts.goal_kind == 'find-and-tray-stack':
        print(f"Tray-stack progress: {st.setup.on_relations} "
              f"(unknown shadows: {len(unknown_shadows)})")
    elif st.opts.goal_kind == 'holding':
        print(f"Unknown shadows remaining: {len(unknown_shadows)}")
        # #P1 F20 (2026-09-18): "nothing left to sense" is not
        # "target not found" when the target's location IS known —
        # a sense observation may have registered it in plain view
        # (register_new_detections), in which case the planner can
        # ground a direct pick from its OBJECT boxel.  belief.
        # target_found_in stays None until the pick sets it, so the
        # loop keeps going on the registry, not on the belief flag.
        _target_bd = st.setup.registry.get_boxel(st.setup.target_name)
        if not unknown_shadows and _target_bd is not None:
            _tc = _target_bd.center
            print(f"  no unknown shadows remain, but {st.setup.target_name} is "
                  f"registered at [{_tc[0]:.3f},{_tc[1]:.3f},"
                  f"{_tc[2]:.3f}] (seen by an observation) — "
                  f"planning a direct pick (#P1 F20)")
        elif not unknown_shadows and st.setup.belief.get_suspended_shadows():
            # M7 (Hani, 2026-11-20): nothing is left to search but
            # regions suspended at the F9 give-up.  The episode fails
            # here, without a planner call, and says why.
            st.ending.exit_reason = "rediscovery_giveup"
            print(f"ERROR: No unknown shadows remain; "
                  f"{sorted(st.setup.belief.get_suspended_shadows())} suspended at "
                  f"the F9 give-up (M7), not searched; the target may "
                  f"be inside.")
            return True
        elif not unknown_shadows:
            # Audit #21: 'all_searched' is the loop-termination tag,
            # but with the still_blocked 3-strike give-up some of
            # the shadows below were never observed empty.  The
            # final FAILED message classifies on blocked_giveup_shadows.
            st.ending.exit_reason = "all_searched"
            if st.strikes.blocked_giveup_shadows:
                print(f"ERROR: No unknown shadows remain — but "
                      f"{len(st.strikes.blocked_giveup_shadows)} of "
                      f"{len(st.setup.shadows)} were given up after repeated "
                      f"still_blocked outcomes (audit #21), not "
                      f"observed empty.  Target may still be hiding "
                      f"in: {sorted(st.strikes.blocked_giveup_shadows)}")
            else:
                print("ERROR: Searched all shadows but target not found!")
            return True
    else:
        print(f"Stack progress: {st.setup.on_relations} (goal {st.setup.goal})")

    # --- Held-object handling (audit #58) -----------------------------
    # Pre-#58: any held object was unconditionally dropped here so the
    # planner's _build_init could rely on (handempty).  That cost ~4
    # wasted actions per re-grasp cycle whenever the action loop broke
    # while holding (e.g. sense returned empty after pick).
    # Post-#58: pass held_obj=name into planner.plan() so init emits
    # (holding ?o) and the next plan continues mid-grasp.  release_held_-
    # object_in_place stays as a SAFETY NET for the case where the
    # held cube blocks all plans (planner returns None below — see
    # the safety-net branch after planner.plan).
    st.round.held_obj_name: Optional[str] = None
    if st.hand.held_body_id is not None:
        st.round.held_obj_name = st.hand.held_name

    # Ensure the free-space partition is consistent before the planner
    # reads the registry (audit #25).  After a place action,
    # update_after_place sets registry.dirty because the consumed
    # free boxel is gone but no replacement exists yet.  If a sense
    # action already triggered reboxelization (clearing the flag),
    # this is a no-op — avoiding the double octree+merge cost.
    if st.setup.registry.dirty:
        reboxelize_free_space(st.setup.registry, env, st.setup.boxel_centers, st.setup.viz, st.opts.show_free)
    # Hani 9 Dec: --grid-scope cells (no-op in every other run).  The planner
    # reads the cells' labels, so they are brought in line with the registry
    # before every plan call; the free cells are cut only above, as always.
    uniform_grid.label_cells(env, st.setup.registry, st.setup.viz)
    # Hani 12 Dec, --grid-merge on (world/voxbox.py): right before every plan
    # call the planner and its streams get the cells merged into boxels, and
    # the executor reads the plan's places from them.  In every other run
    # this is the registry itself.
    st.round.regions = voxbox.regions(st.setup.registry,
                                      getattr(env, 'uniform_grid_generator', None),
                                      known_empty)
    st.setup.planner.registry = st.setup.planner.streams.registry = st.round.regions
    voxbox.draw(st.setup.viz, st.round.regions, st.setup.registry, st.opts.show_free)
    # Audit #73 step 2(d) plot 11: snapshot boxel counts post-
    # reboxelize so each entry reflects what THIS planner.plan() will
    # see (not the stale pre-reboxelize partition).
    try:
        st.counts.boxel_counts_per_replan.append({
            "plan_index": st.counts.plan_count,
            "n_object_boxels": len(st.setup.registry.get_object_boxels()),
            "n_shadow_boxels": len(st.setup.registry.get_shadow_boxels()),
            "n_free_space_boxels": len(st.setup.registry.get_free_space_boxels()),
        })
        if uniform_grid.cells_only(env):
            # --grid-scope cells: the planner's places are the cells and
            # nothing else, so the blocks' records are not counted; every
            # block's cells are named.
            _grid = env.uniform_grid_generator
            _reg = st.setup.registry
            _occ_cells = _reg.get_boxels_by_type(BoxelType.OCCUPIED)
            _unk = [b for b in _reg.get_shadow_boxels() if uniform_grid.keeps_whole(b)]
            _blocks = {b.id: [c.id for c in uniform_grid.cells_with(_reg, b.id)]
                       for b in _reg.get_object_boxels()}
            st.counts.boxel_counts_per_replan[-1].update({
                "n_object_boxels": 0,
                "n_occupied_cells": len(_occ_cells),
                "grid_cells": _grid.n_cells(),
                "grid_cell_size": round(float(_grid.cell_size), 4),
                "grid_unknown_with_block": sum(1 for b in _unk if b.occupied_by),
                "grid_blocks": _blocks,
            })
            print(f"  [grid cells] {_grid.n_cells()} cells of {_grid.cell_size:.4f} m: "
                  f"{len(_reg.get_free_space_boxels())} free, "
                  f"{len(_unk)} unknown ({sum(1 for b in _unk if b.occupied_by)} "
                  f"with a block in them), {len(_occ_cells)} occupied and seen; "
                  f"other records the planner is told: "
                  f"{len(_reg.get_shadow_boxels()) - len(_unk)}")
            for _name, _cells in _blocks.items():
                print(f"  [grid cells]   {_name}: {_cells}")
            if voxbox.ON:
                # The places the planner is told, per kind: boxels and the
                # cells they hold (the fluent table).
                _vc = voxbox.counts(st.round.regions)
                st.counts.boxel_counts_per_replan[-1]["voxbox"] = _vc
                print("  [voxbox] boxels (cells they hold): " + ", ".join(
                    f"{_k} {_n} ({_c})" for _k, (_n, _c) in _vc.items()))
        elif uniform_grid.whole(env):
            # --grid-scope all: the whole grid this plan call sees, and which
            # objects stand in which cells (a cell can be unknown too).
            _grid = env.uniform_grid_generator
            _occ = _grid.occupied(st.setup.registry.get_object_boxels())
            st.counts.boxel_counts_per_replan[-1].update({
                "grid_cells": _grid.n_cells(),
                "grid_cell_size": round(float(_grid.cell_size), 4),
                "grid_occupied_cells": len(_occ),
                "grid_occupied": _occ,
            })
            print(f"  [grid all] {_grid.n_cells()} cells of {_grid.cell_size:.3f} m: "
                  f"{len(st.setup.registry.get_free_space_boxels())} free, "
                  f"{len(st.setup.registry.get_shadow_boxels())} unknown, "
                  f"{len(_occ)} occupied")
    except Exception as e:
        print(f"  WARNING: could not snapshot per-replan boxel counts: {e}")

    # Audit #46: mirror the live GUI scene into the plan client and let
    # planner.plan() run unwrapped.  All IK/RRT/collision-check calls
    # inside the streams target env.plan_client_id (a DIRECT-mode world),
    # so the visible arm is no longer teleported and the OpenGL window
    # stays interactive throughout planning.  The old outer
    # `with RenderingLock(env.client_id):` block was the source of the
    # GUI freeze — it's no longer needed.
    # #P1 WP2c: the collision world is posed from the belief; the held
    # object's model rides at the hand.
    env.sync_to_plan_client(
        held_body_id=(env.objects[st.round.held_obj_name].object_id
                      if st.round.held_obj_name is not None else None),
        registry=st.setup.registry)
    _refresh_plan_ids(st, env)
    plan_t0 = time.perf_counter()
    st.round.plan = st.setup.planner.plan(
        target_objects=st.setup.planner_target_objects,
        goal=st.setup.goal,
        current_config=st.arm.current_config,
        known_empty_shadows=voxbox.names(st.round.regions, known_empty),
        moved_occluders=dict(st.setup.belief.occluders_moved),
        max_time=args.max_plan_time,  # audit #76 — CLI plumb (default
                          # 1800.0, the audit #54 follow-up bump from
                          # 120 s).  Lower values fail fast for
                          # diagnostic runs; the default keeps the
                          # 30-min budget that lets the sampler retry
                          # many skeletons / stream samples.
        verbose=(args.log_level == 'verbose'),  # audit #76 plumb
        visible_target_locations=st.setup.visible_target_locations,
        # on/clear facts only emitted into init when stackable
        # objects is supplied — holding-goal runs pay nothing.
        # find-and-tray-stack (audit #49) reuses the same plumbing
        # because its goal AST is built from (on ?o ?x) clauses.
        on_relations=(st.setup.on_relations
                      if st.opts.goal_kind in ('stack', 'find-and-tray-stack')
                      else None),
        stackable_objects=(st.setup.stack_target_objects
                           if st.opts.goal_kind in ('stack',
                                            'find-and-tray-stack')
                           else None),
        unit_costs=st.opts.unit_costs,
        planner=args.planner,    # F30: search weight is a CLI choice
        held_obj=st.round.held_obj_name,  # audit #58 — preserve grasp across replans
    )
    plan_dt = time.perf_counter() - plan_t0
    if st.setup.planner.last_m8_stats:
        st.counts.m8_per_plan.append(dict(st.setup.planner.last_m8_stats, plan=st.counts.plan_count))
    if st.setup.planner.last_look_stats:
        st.counts.look_per_plan.append(dict(st.setup.planner.last_look_stats, plan=st.counts.plan_count))
    # #P4 B0: every plan() call and its result go to the run ledger
    # (gates G3, G10, G11).
    ledger_event('plan', plan_id=st.counts.plan_count, call='mission', goal=st.setup.goal,
                 targets=list(st.setup.planner_target_objects),
                 actions=ledger_plan(st.round.plan),
                 plan_obj=(id(st.round.plan) if st.round.plan is not None else None),
                 plan_time_s=plan_dt)
    world_eye.snapshot(
        f"plan#{st.counts.plan_count} planned ({'no plan' if st.round.plan is None else str(len(st.round.plan)) + ' actions'})",
        registry=st.setup.registry, belief=st.setup.belief, plan_count=st.counts.plan_count,
        held=st.round.held_obj_name, on_relations=st.setup.on_relations,
        shadow_occluder_map=st.setup.shadow_occluder_map,
        init_facts=st.setup.planner.last_init, plan=st.round.plan,
        extra={"plan_time_s": round(plan_dt, 2)})

    # No-plan-while-holding (2026-08-21, user directive: NEVER
    # blind-drop the held object — the audit-#58 release-in-place is
    # RETIRED; its unreasoned drop spot landed inside shadow
    # corridors and re-blocked them, GUI demo run 11-49-53).
    # Instead, plan a minimal DISPOSAL: goal (handempty) makes the
    # planner find a proper (move, place ...) for the held object —
    # a strictly easier problem than the mission, and the placement
    # respects the placement-blocking facts and kinematic streams
    # like any other place.  The normal dispatch executes it; the
    # next loop iteration replans the mission from handempty.  If
    # even the disposal has no plan, end the episode honestly, still
    # holding — no drop, ever.  (release_held_object_in_place is
    # kept in execution.py per the dead-code policy but is no
    # longer called from the loop.)
    # (release_held_object_in_place was deleted in the readable migration, phase P1, 22 Nov 2026.)
    if st.round.plan is None and st.round.held_obj_name is not None:
        print(f"  no mission plan with {st.round.held_obj_name} held — planning "
              f"a disposal place instead (audit #58 drop retired "
              f"2026-08-21).")
        plan_t1 = time.perf_counter()
        st.round.plan = st.setup.planner.plan(
            target_objects=st.setup.planner_target_objects,
            goal=('handempty',),
            current_config=st.arm.current_config,
            known_empty_shadows=voxbox.names(st.round.regions, known_empty),
            moved_occluders=dict(st.setup.belief.occluders_moved),
            max_time=args.max_plan_time,  # audit #76 plumb
            verbose=(args.log_level == 'verbose'),  # audit #76 plumb
            visible_target_locations=st.setup.visible_target_locations,
            on_relations=(st.setup.on_relations
                          if st.opts.goal_kind in ('stack', 'find-and-tray-stack')
                          else None),
            stackable_objects=(st.setup.stack_target_objects
                               if st.opts.goal_kind in ('stack',
                                                'find-and-tray-stack')
                               else None),
            unit_costs=st.opts.unit_costs,
            planner=args.planner,
            held_obj=st.round.held_obj_name,
        )
        plan_dt += time.perf_counter() - plan_t1
        ledger_event('plan', plan_id=st.counts.plan_count, call='disposal',
                     goal=('handempty',),
                     targets=list(st.setup.planner_target_objects),
                     actions=ledger_plan(st.round.plan),
                     plan_obj=(id(st.round.plan) if st.round.plan is not None else None),
                     plan_time_s=time.perf_counter() - plan_t1)
        if st.round.plan is None:
            st.ending.exit_reason = "no_plan_while_holding"
            _bd = getattr(st.setup.planner, 'last_no_plan_binding_death', None)
            if _bd:
                print(f"  note: the disposal no-plan was a #P1 F7 "
                      f"binding death — {_bd['skeletons']} action "
                      f"skeleton(s) existed, stream binding failed "
                      f"(sample_time={_bd['sample_time']:.3f}s; "
                      f"[F7-diag] in the log has the skeleton).")
            print(f"ERROR: no disposal plan for {st.round.held_obj_name} either — "
                  f"ending the episode honestly while holding (no blind "
                  f"drop; user directive 2026-08-21).")
            # C-07: the round called the planner twice; count its time.
            st.counts.total_plan_time += plan_dt
            st.counts.plan_times.append(plan_dt)
            return True
    st.counts.total_plan_time += plan_dt
    st.counts.plan_times.append(plan_dt)
    print(f"  [timing] planner.plan() #{st.counts.plan_count}: {plan_dt:.3f}s "
          f"(cumulative {st.counts.total_plan_time:.3f}s)")

    if st.opts.gui:
        env.refresh_debug_camera_views()


DEAD_END_REBOXELIZE_MAX = 2


def dead_end_reboxelize(st, env):
    """The last resort in a detected dead end (Hani, 30 Nov 2026): with
    --pick-blockers on, no plan, and a goal object's pick blocked in the last
    start state by bodies none of which was given up, the free space is cut
    again with a shuffled merge, so its cells differ, and the loop plans
    again.  At most DEAD_END_REBOXELIZE_MAX times an episode; never under the
    uniform grid (no merge to shuffle).  The shuffle draws from numpy's
    global generator, seeded from --seed.  True when it reboxelized."""
    if st.round.plan is not None or not getattr(st.setup, 'pick_blockers', False):
        return False
    if getattr(env, 'use_uniform_grid', False):
        return False
    if st.strikes.dead_end_reboxels >= DEAD_END_REBOXELIZE_MAX:
        return False
    if (st.strikes.pick_giveup_objects & set(st.setup.planner_target_objects)
            or getattr(st.setup.planner, 'last_no_plan_binding_death', None)):
        return False
    from planning import pick_blockers
    blocked = pick_blockers.active_blockers(
        st.setup.planner.last_init or [], st.setup.planner_target_objects)
    if not blocked or ({b for bodies in blocked.values() for b in bodies}
                       & st.strikes.pick_giveup_objects):
        return False
    st.strikes.dead_end_reboxels += 1
    print(f"    Dead end (no plan; blocked picks {blocked}): free space cut again "
          f"with a shuffled merge, try {st.strikes.dead_end_reboxels}/"
          f"{DEAD_END_REBOXELIZE_MAX}.")
    rng = np.random.default_rng(np.random.randint(0, 2**31 - 1))
    reboxelize_free_space(st.setup.registry, env, st.setup.boxel_centers,
                          st.setup.viz, st.opts.show_free, rng=rng)
    return True


def no_plan_ends_episode(st):
    if st.round.plan is None:
        # #P1 F2: classify "pick_giveup" only when a GOAL-CRITICAL
        # object (the holding target / a stack-goal cube) was
        # withdrawn from the grasp stream — then the goal is
        # provably unreachable because of the giveup.  A withdrawn
        # OCCLUDER may or may not be why this particular plan()
        # failed (review fix 2026-08-20: blanket labelling
        # mis-attributed unrelated no-plans to grasping), so those
        # runs keep "planner_failed" with a disclosure line.
        goal_critical_giveups = (
            st.strikes.pick_giveup_objects & set(st.setup.planner_target_objects))
        binding_death = getattr(st.setup.planner,
                                'last_no_plan_binding_death', None)
        # Part A of PLAN_BLOCKED_PICK.md (--pick-blockers on): the goal objects
        # whose own pick a fact of the last init blocks, {object: [bodies]}; not
        # checked as the no-plan's cause.  A binding death's reason comes first.
        pick_blocked = {}
        if getattr(st.setup, 'pick_blockers', False):
            from planning import pick_blockers
            pick_blocked = pick_blockers.active_blockers(
                st.setup.planner.last_init or [], st.setup.planner_target_objects)
        if goal_critical_giveups:
            st.ending.exit_reason = "pick_giveup"
            print(f"ERROR: No plan found — goal-critical object(s) "
                  f"marked ungraspable after repeated pick failures: "
                  f"{sorted(goal_critical_giveups)} (#P1 F2 giveup).")
        elif binding_death:
            # #P1 F7: FastDownward found action skeletons but the
            # stream-binding layer never delivered values — the
            # silent re-pick binding death, now disclosed and
            # classified instead of folding into the generic
            # planner_failed bucket.  Root cause (skeleton-queue
            # scheduling; see the F7 audit entry) is #P2 scope.
            st.ending.exit_reason = "no_plan_binding_death"
            print(f"ERROR: No plan found — but PDDLStream DID find "
                  f"{binding_death['skeletons']} action skeleton(s) "
                  f"and stream binding failed to deliver values "
                  f"(sample_time="
                  f"{binding_death['sample_time']:.3f}s) — the "
                  f"#P1 F7 binding-death class.  The last skeleton "
                  f"is in the log ([F7-diag]).")
        elif pick_blocked and (
                {b for bodies in pick_blocked.values() for b in bodies}
                & st.strikes.pick_giveup_objects):
            # A goal object's pick is blocked by a body the robot gave up
            # grasping: the episode ended on failed picks (Hani, 30 Nov
            # 2026: such cases count as pick fails in the evals; seed 98).
            st.ending.exit_reason = "pick_giveup"
            print(pick_blockers.no_plan_sentence(pick_blocked))
            print(f"ERROR: The blocking body was given up after repeated "
                  f"pick failures: {sorted(st.strikes.pick_giveup_objects)} "
                  f"(#P1 F2 giveup).")
        elif pick_blocked:
            st.ending.exit_reason = "pick_blocked"
            print(pick_blockers.no_plan_sentence(pick_blocked))
        else:
            st.ending.exit_reason = "planner_failed"
            if st.strikes.pick_giveup_objects:
                print(f"ERROR: No plan found.  Note: "
                      f"{len(st.strikes.pick_giveup_objects)} non-goal object(s) "
                      f"were earlier withdrawn from the grasp stream "
                      f"after repeated pick failures "
                      f"({sorted(st.strikes.pick_giveup_objects)}) and may "
                      f"contribute (#P1 F2).")
            else:
                print("ERROR: No plan found!")
        return True


def execute_plan(st, env):
    print(f"Plan: {len(st.round.plan)} actions")
    for i, action in enumerate(st.round.plan):
        print(f"  {i+1}. {action[0]}")

    # Safety gate: during planning, streams may emit "heuristic"
    # configs (e.g. boxel-center approximations) when no robot_id is
    # available.  These are geometrically reasonable but not IK-valid,
    # so executing them would drive the real arm to arbitrary poses.
    for action in st.round.plan:
        for param in action[1:]:
            if isinstance(param, RobotConfig) and param.is_heuristic:
                raise RuntimeError(
                    f"Plan contains heuristic config '{param.name}' — "
                    f"cannot execute kinematically invalid configurations. "
                    f"Ensure BoxelStreams has a valid robot_id."
                )

    # --- Action dispatcher ---
    # Each PDDL action maps to a physical execution routine.  The
    # loop breaks early on two conditions:
    #   • sense reveals new info → replan with updated belief
    #   • IK failure → replan from current config
    for i, action in enumerate(st.round.plan):
        if dispatch_step(st, env, i, action):
            break

    # A step left by a break that named no reason is recorded as such
    # (gate G3 fails on it); after a labelled exit this is a no-op.
    dispatch_end('unlabelled')
    if st.ending.episode_over:
        return True


def dispatch_step(st, env, i, action):
    action_name = action[0]
    params = action[1:]
    # #P4 B0: the dispatcher context for this step (gate G3).
    # Every exit from the step below closes it with a status.
    dispatch_begin(st.counts.plan_count, i + 1, action_name, params,
                   plan_obj=id(st.round.plan))

    print(f"\n  Executing: {action_name}")
    world_eye.snapshot(
        f"plan#{st.counts.plan_count} before action {i + 1}/{len(st.round.plan)} "
        f"{action_name}("
        f"{', '.join(x for x in params if isinstance(x, str))})",
        registry=st.setup.registry, belief=st.setup.belief, plan_count=st.counts.plan_count,
        held=(st.hand.held_name
              if st.hand.held_body_id is not None else None),
        on_relations=st.setup.on_relations,
        shadow_occluder_map=st.setup.shadow_occluder_map)
    # #P4 B3(d), D7 (vi): any action but a sense or an observe
    # (M8 C2: one render, no motion) may move the arm, so the
    # at-home state holds only until the next one.
    if action_name not in ('sense', 'observe', 'look', 'look_none') + lw1_steps.DEDUCE:
        st.arm.at_home_ok = False
    # #P1 F17: segment the telemetry stream by dispatched action,
    # so every frame, event and summary is attributable to the
    # action that produced it.
    # Only the string params (object / boxel names) go in the
    # label — configs and trajectories carry numpy arrays whose
    # repr would swamp the line.
    telemetry.phase(
        f"plan#{st.counts.plan_count} action {i + 1}/{len(st.round.plan)}: "
        f"{action_name}("
        f"{', '.join(x for x in params if isinstance(x, str))})")

    if action_name == 'move':
        if do_move(st, env, i, params):
            return True

    elif action_name == 'sense':
        if do_sense(st, env, params):
            return True

    elif action_name == 'observe':
        if do_observe(st, env, params):
            return True

    elif action_name == 'look':
        if do_look(st, env, params):
            return True

    elif action_name == 'look_none':      # Plan A (--lw1): look's handler, look_none's rule
        if lw1_steps.do_look_none(st, env, i, params, do_look):
            return True

    elif action_name in lw1_steps.DEDUCE:   # Plan A (R37): planned, not executed
        lw1_steps.deduction_step(st.counts.plan_count, i + 1, action_name, params)

    elif action_name == 'pick':
        if do_pick(st, env, params):
            return True

    elif action_name in ('place', 'place_hiding'):
        if do_place(st, env, params):
            return True

    elif action_name == 'stack':
        if do_stack(st, env, params):
            return True

    dispatch_end('ok')
    if st.opts.gui:
        env.refresh_debug_camera_views()


def do_move(st, env, i, params):
    # MOVE: follow a collision-free trajectory from q1 to q2.
    # The trajectory was computed by the plan_motion stream
    # using RRT; we replay its waypoints with smooth
    # interpolation for visual fidelity and physics stability.
    q1, q2, dest_boxel_id, traj = params
    print(f"    Moving to {dest_boxel_id} ({len(traj.waypoints)} waypoints)...")
    # audit #60 fix (i) — if current_config (post-lift, post-action
    # arm pose) differs from traj.waypoints[0] (the planner's q1 =
    # compute_kin contact pose), the planner-baked trajectory would
    # drop the arm BACK to contact altitude before traversing.
    # Re-invoke plan_motion at execution time so the trajectory
    # starts from the actual lifted arm pose and uses the up-to-
    # date plan_client cube layout (synced by fix (ii) at the end
    # of execute_place / execute_stack).  Carries q1's collision-
    # check metadata (ignored_body_ids, held_body_ids,
    # grasp_ee_offset) so plan_motion's held-body tracking and
    # is_pick_place detection behave as the planner originally
    # invoked it.  On replan failure, break the dispatch loop and
    # let the outer replan recover from current_config — same
    # path as IK failures during pick/place.
    # #P4 B3(d), D7 (iv): with held_cargo_resolve, every move
    # made while holding is re-solved from the readback with
    # the held body as cargo, whatever the drift, toward the
    # planned goal configuration.
    _cargo = st.opts.held_cargo_resolve and st.hand.held_body_id is not None
    if st.arm.current_config is not None and len(traj.waypoints) > 0:
        diff = float(np.linalg.norm(
            np.asarray(st.arm.current_config.joint_positions)
            - np.asarray(traj.waypoints[0].joint_positions)))
        if diff > 1e-2 or _cargo:
            if _cargo:
                q1_runtime = _readback_config(st, env,
                    st.arm.current_config.joint_positions,
                    f"{st.arm.current_config.name}_runtime")
                if not q1_runtime.held_body_ids:
                    print(f"    WARNING: no estimated box for "
                          f"the held body; the re-solve runs "
                          f"without cargo (D7 (iv))")
            else:
                q1_runtime = RobotConfig(
                    joint_positions=np.asarray(st.arm.current_config.joint_positions),
                    name=f"{st.arm.current_config.name}_runtime",
                    ignored_body_ids=q1.ignored_body_ids,
                    held_body_ids=q1.held_body_ids,
                    grasp_ee_offset=q1.grasp_ee_offset,
                )
            try:
                (new_traj,) = next(st.setup.planner.streams.plan_motion(q1_runtime, q2))
                # print(f"    [#60-fix(i)] replanned motion from runtime pose "
                #       f"(prior diff={diff:.4f} rad, "
                #       f"{len(new_traj.waypoints)} waypoints)")
                traj = new_traj
                # #P4 B0 gate G3: the re-solve keeps the
                # planned goal configuration.
                ledger_event(
                    'move_resolve', goal_config=q2.name,
                    goal_equal=bool(np.array_equal(
                        np.asarray(new_traj.waypoints[-1].joint_positions),
                        np.asarray(q2.joint_positions))),
                    start_diff=diff,
                    cargo=sorted(q1_runtime.held_body_ids))
            except StopIteration:
                # print(f"    [#60-fix(i)] plan_motion could not replan from "
                #       f"runtime pose (diff={diff:.4f}) — breaking dispatch "
                #       f"loop to trigger outer replan")
                dispatch_end('motion_resolve_failed')
                return True

    # BF#59 carry_hold_check: the finger and wrist readback at
    # the start of a move made while holding (None when the
    # switch is off or the hand is empty).
    _carry0 = carry_hold_begin(st.setup.robot_id, st.hand.held_body_id)

    # Stream the waypoints (stream_move_waypoints: today's
    # per-pair stream with the settle at the last one, the
    # #P1 endpoint hold and the F17 notes; BF#59
    # carry_trapezoid's one schedule when it is on and a
    # body is held).
    stream_move_waypoints(st.setup.robot_id, traj.waypoints, st.opts.gui,
                          holding=st.hand.held_body_id is not None)
    # Read the arm's true joint state after motion completes.
    # Position control can undershoot the IK target; if we
    # used the planned q2 directly, errors would accumulate
    # across chained actions and confuse the next replan
    # (audit #86).
    if st.opts.goal_at_home and q2 == st.setup.planner.home_config:
        # #P4 B3(d), D7 (vii) and (v): a move to the goal
        # configuration ends with the final hold (when a cap
        # is declared), then TAMPURA's at-home test judges the
        # readback.  A miss names the readback q_readback_k,
        # never q_home, so the planner plans the correction.
        _hold_steps = 0
        if st.opts.home_hold_step_cap is not None:
            _, _hold_steps = hold_at_config(
                st.setup.robot_id, st.setup.planner.home_config.joint_positions,
                int(st.opts.home_hold_step_cap), gui=st.opts.gui)
        actual_joints = arm_joint_positions(st.setup.robot_id)
        st.arm.at_home_ok = _at_home(st, actual_joints)
        _max_err = float(np.max(np.abs(
            actual_joints - np.asarray(
                st.setup.planner.home_config.joint_positions, dtype=float))))
        if st.arm.at_home_ok:
            st.arm.home_misses = 0
            st.arm.current_config = _readback_config(st, env, actual_joints,
                                              q2.name)
        else:
            # M8 C1: q_home is also a sense view spot; a miss
            # counts toward home_not_reached for a planned
            # move to the goal's home boxel, or for the plan's
            # final move (the goal move, whichever boxel names
            # q_home), not for a move made to sense from there.
            if (dest_boxel_id == HOME_PSEUDO_BOXEL
                    or i == len(st.round.plan) - 1):
                st.arm.home_misses += 1
            st.arm.readback_count += 1
            st.arm.current_config = _readback_config(st, env,
                actual_joints, f"q_readback_{st.arm.readback_count}")
        ledger_event('at_home_test', passed=st.arm.at_home_ok,
                     max_abs_err=_max_err, hold_steps=_hold_steps,
                     consecutive_misses=st.arm.home_misses,
                     config=st.arm.current_config.name)
        print(f"    [D7] at-home test "
              f"{'passed' if st.arm.at_home_ok else 'FAILED'}: max "
              f"|dq| {_max_err:.2e} rad after a {_hold_steps}-step "
              f"hold (config {st.arm.current_config.name})")
    else:
        actual_joints = np.array(
            [p.getJointState(st.setup.robot_id, i)[0] for i in robot_model().arm_joints]
        )
        st.arm.current_config = _readback_config(st, env, actual_joints, q2.name)
    detect_execution_collisions(
        st.setup.robot_id, env.client_id,
        held_body_id=st.hand.held_body_id,
        support_body_ids=st.setup.support_body_ids,
        label=f"move to {dest_boxel_id}",
        body_names=st.setup.body_id_to_name)
    print(f"    -> Arrived at {dest_boxel_id}")
    if st.opts.goal_at_home and st.arm.home_misses >= 2:
        st.ending.exit_reason = "home_not_reached"
        st.ending.episode_over = True
        print(f"ERROR: two consecutive planned moves to q_home "
              f"left TAMPURA's at-home test false; ending the "
              f"episode (home_not_reached, D7 (vi)).")
        dispatch_end('home_not_reached')
        return True
    # BF#59 carry_hold_check (proposals/loss_dynamics.md 2.1):
    # the move's postcondition while holding, checked after the
    # home hold and the at-home test.  Without it nothing reads
    # the pads after the pick, a die lost on the swing home
    # leaves held_body_id set and the goal check is the first
    # to notice (physics_mismatch).  A loss takes the empty-hand
    # path of the place entry assert, unchanged: the transit
    # strike, the held state cleared, the pose unknown, the
    # lost-region refresh, then a replan.  In 3 of 3 recorded
    # losses the die ended outside W, so that replan mostly
    # ends as target_lost (reviews/loss_dynamics.md).
    _carry = carry_hold_end(
        st.setup.robot_id, st.hand.held_body_id, _carry0,
        st.hand.held_name, dest_boxel_id, st.opts.gui)
    if _carry is not None and not _carry.held:
        _lost_obj = st.hand.held_name
        st.strikes.transit_loss_counts[_lost_obj] = \
            st.strikes.transit_loss_counts.get(_lost_obj, 0) + 1
        print(f"    transit loss {st.strikes.transit_loss_counts[_lost_obj]}"
              f"/3 for {_lost_obj} (review-fix strike counter)")
        if (st.strikes.transit_loss_counts[_lost_obj] >= 3
                and _lost_obj not in st.strikes.pick_giveup_objects):
            print(f"    ERROR: {_lost_obj} lost in transit "
                  f"{st.strikes.transit_loss_counts[_lost_obj]} times, "
                  f"giving up on grasping it (#P1 F2 giveup, "
                  f"transit edition).")
            st.strikes.pick_giveup_objects.add(_lost_obj)
            st.setup.planner.streams.ungraspable_objects.add(_lost_obj)
            st.strikes.pick_giveup_marked_at[_lost_obj] = st.counts.plan_count
        st.hand.held_body_id = None
        st.hand.held_name = None
        st.hand.held_object_boxel_id = None
        # The readback just taken carried the lost body as
        # cargo; the same readback without it (the hand is
        # empty now) starts the next plan.
        st.arm.current_config = _readback_config(st, env,
            st.arm.current_config.joint_positions, st.arm.current_config.name)
        audit_robot_held_state(
            env, st.setup.robot_id, expected_held_body_id=None,
            tag=f"post-carry-loss:{_lost_obj}")
        env.update_object_positions()
        # M8 A: lost in transit, its pose is unknown.
        pose_belief.mark_pose_unknown(st.setup.registry.get_boxel(_lost_obj))
        _lost = refresh_object_aabbs(env, st.setup.registry, viz=st.setup.viz,
                                     check_lost=True)
        if _lost:
            retire_lost_objects(
                _lost, st.setup.registry, st.setup.viz, st.setup.shadows,
                st.setup.shadow_occluder_map, st.setup.boxel_centers,
                st.setup.occluders, st.setup.belief, env=env)
        dispatch_end('empty_hand')
        return True
    # #P2 (a): a transit is the action that most often
    # disturbs bystanders (F18, F10) and nothing re-read the
    # scene after it until now.
    if _integrity_after(st, env, f"plan#{st.counts.plan_count} move({dest_boxel_id})"):
        dispatch_end('integrity_replan')
        return True


def do_sense(st, env, params):
    # Audit #73 step 3(c) plot 4: count every attempted
    # sense action (any outcome — found_target, empty,
    # contains_nontarget, still_blocked, missing_shadow).
    st.counts.sense_count += 1
    # See pipeline_actions.handle_sense_action for the full
    # body.  When result.continue_ is False the dispatch
    # loop breaks → outer replan loop drops any held object
    # before the next planner.plan() (audit S-01 contract).
    sense_result = handle_sense_action(
        action_params=params,
        env=env,
        registry=st.setup.registry,
        belief=st.setup.belief,
        viz=st.setup.viz,
        target_name=st.setup.target_name,
        robot_id=st.setup.robot_id,
        support_body_ids=st.setup.support_body_ids,
        shadows=st.setup.shadows,
        occluders=st.setup.occluders,
        shadow_occluder_map=st.setup.shadow_occluder_map,
        blocked_counts=st.strikes.blocked_counts,
        blocked_giveup_shadows=st.strikes.blocked_giveup_shadows,
        nontarget_rediscovery_counts=st.strikes.nontarget_rediscovery_counts,
        boxel_centers=st.setup.boxel_centers,
        boxel_to_pybullet=st.setup.boxel_to_pybullet,
        object_body_ids=st.setup.object_body_ids,
        body_id_to_name=st.setup.body_id_to_name,
        show_free=st.opts.show_free,
    )
    ledger_event('sense_result', reason=sense_result.reason,
                 continue_=sense_result.continue_)
    if not sense_result.continue_:
        dispatch_end('sense_outcome')
        return True


def do_observe(st, env, params):
    # OBSERVE (M8 C2): one wrist render at the look
    # configuration re-poses the registered objects it shows
    # completely; every observe forces a replan.
    obj_str, look_q = str(params[0]), params[1]
    st.counts.observe_count += 1
    status, lost = handle_observe_action(
        env=env, registry=st.setup.registry, viz=st.setup.viz, obj=obj_str,
        robot_id=st.setup.robot_id,
        pose_known=lambda bd: pose_belief.pose_known(
            bd, robot_model().finger_limits[0][1],
            st.setup.planner.streams.GRASP_MAX_SPAN,
            st.setup.planner.streams.GRASP_SQUARE_TOL))
    if lost:
        # Not seen at all and its region renders empty: the
        # lost path, exactly as after a sense; no strike.
        retire_lost_objects([obj_str], st.setup.registry, st.setup.viz, st.setup.shadows,
                            st.setup.shadow_occluder_map, st.setup.boxel_centers,
                            st.setup.occluders, st.setup.belief, env=env)
        if obj_str in st.setup.planner_target_objects:
            st.ending.target_lost_seen = True
    elif (status == 'observe_incomplete'
          and st.setup.registry.get_boxel(obj_str) is not None):
        _bd = st.setup.registry.get_boxel(obj_str)
        _k = observe_views.look_index(look_q.name, obj_str)
        st.setup.planner.m8_views.removed.add((obj_str, _k))
        _n = st.counts.observe_strikes.get(obj_str, (0,))[0] + 1
        st.counts.observe_strikes[obj_str] = (
            _n, np.concatenate([_bd.min_corner, _bd.max_corner]), _bd)
        _left = (len(observe_views.LOOK_STANDOFFS)
                 * len(observe_views.LOOK_WRIST_YAWS)
                 - sum(1 for r in st.setup.planner.m8_views.removed
                       if r[0] == obj_str))
        if _n >= 3 or _left <= 0:
            st.setup.planner.m8_views.parked.add(obj_str)
        print(f"    [M8] observe strike {_n}/3 for {obj_str}; look "
              f"{look_q.name} removed"
              f"{'; PARKED (no look configurations)' if obj_str in st.setup.planner.m8_views.parked else ''}")
    else:
        st.counts.observe_strikes.pop(obj_str, None)
    ledger_event('observe_result', obj=obj_str, status=status,
                 lost=lost, config=look_q.name)
    dispatch_end(status)
    return True


def do_look(st, env, params):
    # LOOK (path 9, --look on): one wrist render from a viewpoint
    # boxel.  handle_look_action checks what the PDDL
    # precondition names and writes what its effects name
    # (look_action.LOOK_SPEC), and clears the regions the plan did
    # not name that the render shows completely (its 'sweep'
    # monitor rule); the strikes are this loop's rules.
    # The plan goes on when the unconditional effects hold in the
    # belief, else the loop replans.
    # With --eye fixed the one render is the table's fixed camera's.
    st.counts.look_count += 1
    obj_str = str(params[0])
    look_q = params[2] if st.setup.look_mode == 'centred' else params[3]
    if st.setup.look_mode == 'centred':
        _named = [str(params[1])]      # the plan names one hypothesis
    elif arm_eye.fixed_only():
        # --eye fixed: the fixed camera's frame holds every region, also the
        # ones a block still hides, so only the planned region is judged as
        # named (a strike when still blocked).  The sweep judges all others
        # on the same image and clears what it shows whole, without strikes.
        _named = [str(params[1])]
    else:
        _named = [str(f[2]) for f in st.setup.planner.last_init
                  if f[0] == 'reveals'
                  and getattr(f[1], 'name', f[1]) == look_q.name]
    # --grid-merge on (world/voxbox.py): the plan names regions; the look
    # judges their cells.  In every other run a region is its own cell.
    _named = [c for n in _named for c in voxbox.cells_of(st.round.regions, n)]
    look_result = handle_look_action(
        action_params=params, named=_named, env=env, plan_regions=st.round.regions,
        registry=st.setup.registry, belief=st.setup.belief, viz=st.setup.viz,
        robot_id=st.setup.robot_id, held_body_id=st.hand.held_body_id,
        support_body_ids=st.setup.support_body_ids, shadows=st.setup.shadows,
        occluders=st.setup.occluders,
        shadow_occluder_map=st.setup.shadow_occluder_map,
        blocked_counts=st.strikes.blocked_counts,
        blocked_giveup_shadows=st.strikes.blocked_giveup_shadows,
        boxel_centers=st.setup.boxel_centers,
        boxel_to_pybullet=st.setup.boxel_to_pybullet,
        object_body_ids=st.setup.object_body_ids,
        pose_known=lambda bd: pose_belief.pose_known(
            bd, robot_model().finger_limits[0][1],
            st.setup.planner.streams.GRASP_MAX_SPAN,
            st.setup.planner.streams.GRASP_SQUARE_TOL),
        count_target=st.setup.pick_blockers,     # PLAN_BLOCKED_PICK.md Part A: Q5 counts the target
        target_name=st.setup.target_name, mode=st.setup.look_mode)
    look_result = lw1_steps.judge(look_result, st.setup.registry)   # Plan A: unchanged unless look_none
    ledger_event('look_reveals', config=look_q.name, named=_named)
    ledger_event('look_result', reason=look_result.reason,
                 continue_=look_result.continue_, obj=obj_str,
                 region=str(params[1]), config=look_q.name,
                 outcomes=look_result.outcomes,
                 hidden=look_result.hidden,
                 reposed=look_result.reposed,
                 found_in=look_result.found_in,
                 registered=look_result.registered,
                 blocked=look_result.blocked,
                 shrunk=look_result.shrunk,
                 swept=look_result.swept,
                 parked=look_result.parked)
    if look_result.stale:
        dispatch_end('stale_precondition')
        return True
    if not look_result.continue_:
        _bd = st.setup.registry.get_boxel(obj_str)
        if (look_result.reason == 'look_pose_incomplete'
                and _bd is not None):
            # The observe bound's rule: three looks that do not
            # give the pose park the object until its box moves.
            _n = st.counts.observe_strikes.get(obj_str, (0,))[0] + 1
            st.counts.observe_strikes[obj_str] = (
                _n, np.concatenate([_bd.min_corner, _bd.max_corner]), _bd)
            # The centred look's configurations are the tag's
            # observe ones: a look that did not give the pose
            # removes its own, as observe's strike did (the boxel
            # look's configurations have other names: no index).
            _k = observe_views.look_index(look_q.name, obj_str)
            if _k is not None:
                st.setup.planner.m8_views.removed.add((obj_str, _k))
            elif (st.setup.look_mode == 'boxel'
                  and st.setup.planner.look_views is not None):
                # The boxel look's counterpart (PLAN.md 11.13):
                # the view whose image did not give the pose no
                # longer counts as revealing this body.
                st.setup.planner.look_views.refute(
                    obj_str, look_q.joint_positions)
                print(f"    [look] the view from {look_q.name} is "
                      f"withdrawn for {obj_str}")
            _left = (len(observe_views.LOOK_STANDOFFS)
                     * len(observe_views.LOOK_WRIST_YAWS)
                     - sum(1 for r in st.setup.planner.m8_views.removed
                           if r[0] == obj_str))
            _park = _n >= 3 or (_k is not None and _left <= 0)
            if _park:
                st.setup.planner.m8_views.parked.add(obj_str)
            print(f"    [look] pose strike {_n}/3 for {obj_str}"
                  f"{'; PARKED' if _park else ''}")
        elif (st.setup.look_mode == 'centred'
              and look_result.reason == 'look_blocked'):
            # The render still hid part of ?h (the twin said all of
            # it was in view): that configuration leaves the facts,
            # the next plan looks from another one, as observe's
            # strike did.  Three blocked looks park the fragment
            # (the handler's strike rule).
            _k = observe_views.look_index(look_q.name, str(params[1]))
            if _k is not None:
                st.setup.planner.m8_views.removed.add((str(params[1]), _k))
                print(f"    [look] centred view {look_q.name} left "
                      f"{params[1]} blocked: configuration removed")
        elif (st.setup.look_mode == 'boxel'
              and look_result.reason == 'look_blocked'
              and any(look_result.outcomes.get(c) == 'still_blocked'     # --grid-merge on: a cell of ?h
                      for c in voxbox.cells_of(st.round.regions, params[1]))
              and st.setup.planner.look_views is not None):
            # The boxel look's counterpart: the view whose image still hid
            # part of ?h no longer counts as revealing ?h, so the next plan
            # does not repeat the same look (seed 784, 30 Nov 2026: three
            # looks from one pose).  The handler cut ?h to its unseen part.
            st.setup.planner.look_views.refute(
                str(params[1]), look_q.joint_positions)
            print(f"    [look] the view from {look_q.name} is withdrawn "
                  f"for {params[1]}")
        dispatch_end('look_outcome')
        return True
    st.counts.observe_strikes.pop(obj_str, None)
    # Q5 (Hani's decision, tracks/look/Q4_Q6_CHECK.md): a look
    # whose image registered a body the belief did not hold (M-1)
    # ends the plan for a replan, as _integrity_after does for
    # the other actions (the hand is empty at a look: handempty is
    # its precondition).  In every look mode and with either eye,
    # the replan is the loop's rule, not the handler's.  A look
    # that registered nothing goes on with the plan.
    if look_result.registered:
        print(f"    [look] the image from {look_q.name} registered "
              f"{sorted(look_result.registered)}: the plan is made "
              f"again")
        dispatch_end('look_outcome')
        return True


def do_pick(st, env, params):
    # PICK: approach → open gripper → lower to contact →
    # close gripper (friction squeeze, #P1) → verify grip →
    # lift.  Aims at the object's REGISTRY ESTIMATE (#P1 F24,
    # 2026-09-18): the box perception registered and has
    # re-posed at every observation since; execute_pick
    # re-observes once more before the descent.  The
    # simulator pose is never read for control.
    obj, boxel_id, grasp, config = params
    obj_str = str(obj)
    print(f"    Picking {obj_str} from {boxel_id}...")

    # Defensive: refuse to pick when the gripper is already
    # holding something.  The pre-replan release step should
    # have cleared this, but a fresh planner skeleton can in
    # principle chain pick→pick without an intervening place;
    # double-grasping would silently pinch two bodies.
    if st.hand.held_body_id is not None:
        held_name = st.hand.held_name
        print(f"    ERROR: Cannot pick {obj_str} — gripper already "
              f"holds {held_name}. Replanning.")
        dispatch_end('stale_precondition')
        return True

    # Resolve symbolic name → PyBullet object.  The target
    # isn't in boxel_to_pybullet (it's hidden), so we
    # handle it as a special case.
    if obj_str in st.setup.boxel_to_pybullet:
        pick_obj_name = st.setup.boxel_to_pybullet[obj_str]['name']
    elif obj_str == st.setup.target_name:
        pick_obj_name = st.setup.target_name
    else:
        print(f"    ERROR: Cannot resolve PyBullet object for '{obj_str}'")
        dispatch_end('stale_precondition')
        return True
    # #P1 F24: the pick aims at the registry estimate.  A
    # pick is grounded on obj_at_boxel_KIF, which _build_init
    # emits from a registered OBJECT boxel (a sense that
    # found the target registers one at the render estimate,
    # audit #76), so a missing boxel means the planner acted
    # on a stale fact — say so and replan instead of reading
    # the simulator.
    _pick_bd = st.setup.registry.get_boxel(obj_str)
    if _pick_bd is None:
        print(f"    ERROR: no registry estimate for {obj_str} — "
              f"the pick was grounded on a fact the belief no "
              f"longer holds; replanning (#P1 F24)")
        dispatch_end('stale_precondition')
        return True
    # M8 B: the pick's (obj_pose_known ?o) must still hold in
    # the belief (a sense's effect assumes it; the detection
    # that registered the object may leave it outside the
    # margin): replan, which observes first.
    if pose_belief.SWITCHES['M8'] and not pose_belief.pose_known(
            _pick_bd, robot_model().finger_limits[0][1],
            st.setup.planner.streams.GRASP_MAX_SPAN,
            st.setup.planner.streams.GRASP_SQUARE_TOL):
        if pose_belief.awaiting_fit(_pick_bd):
            # Fix B holds the pick, not the radius.
            print(f"    [B] {obj_str} has no fitted pose and no complete "
                  f"wrist view since it last moved, so the pick's "
                  f"obj_pose_known does not hold; replanning")
        else:
            print(f"    [M8] {obj_str} pose_radius "
                  f"{_pick_bd.pose_radius * 1e3:.2f} mm is outside its "
                  f"commit margin — the pick's obj_pose_known no longer "
                  f"holds; replanning")
        dispatch_end('stale_precondition')
        return True
    pick_pos = np.asarray(_pick_bd.center, dtype=float).copy()
    pick_aabb = (np.asarray(_pick_bd.min_corner, dtype=float).copy(),
                 np.asarray(_pick_bd.max_corner, dtype=float).copy())

    result = execute_pick(
        st.setup.robot_id, env, pick_obj_name, pick_pos,
        grasp, config, st.opts.gui, obj_aabb=pick_aabb, pose=_pick_bd)
    if result[0] is None:
        print(f"    IK or grip failure during pick — replanning "
              f"(audit #82 / #P1 grip verification)")
        # #P1 F2: strike counter mirroring the audit-#21
        # sense giveup.  3 failed picks of the same object
        # mark it ungraspable at the stream layer, so the
        # next planner.plan() cannot ground a pick for it —
        # it either routes around the object or honestly
        # reports no plan (classified as pick_giveup below)
        # instead of regenerating the identical miss
        # forever.
        st.strikes.pick_fail_counts[obj_str] = \
            st.strikes.pick_fail_counts.get(obj_str, 0) + 1
        print(f"    pick failure {st.strikes.pick_fail_counts[obj_str]}/3 "
              f"for {obj_str} (#P1 F2 strike counter)")
        if (st.strikes.pick_fail_counts[obj_str] >= 3
                and obj_str not in st.strikes.pick_giveup_objects):
            print(f"    ERROR: {obj_str} failed "
                  f"{st.strikes.pick_fail_counts[obj_str]} pick attempts "
                  f"— giving up on grasping it (#P1 F2, "
                  f"mirrors audit #21).  Object is NOT "
                  f"picked; marking it ungraspable so the "
                  f"planner stops re-attempting.  Real "
                  f"remedy: the shape-aware grasp sampler "
                  f"(#P1 step (4)).")
            st.strikes.pick_giveup_objects.add(obj_str)
            st.setup.planner.streams.ungraspable_objects.add(obj_str)
            st.strikes.pick_giveup_marked_at[obj_str] = st.counts.plan_count
        # #P1: a failed grasp attempt can shove or topple
        # the object (the descent or close physically
        # touched it).  Refresh every OBJECT boxel from
        # live PyBullet before replanning — otherwise the
        # planner re-targets the stale pose and the same
        # miss repeats until timeout (audit #83's
        # stale-boxel loop, pick edition; observed on
        # random-pairs seed 3: ee_vs_obj_xy ~130 mm on
        # every retry against a toppled occluder).
        env.update_object_positions()
        # #P1 step (3c): hand is empty here — also check
        # for objects whose believed region renders empty.
        _lost = refresh_object_aabbs(env, st.setup.registry, viz=st.setup.viz,
                                     check_lost=True)
        if _lost:
            retire_lost_objects(
                _lost, st.setup.registry, st.setup.viz, st.setup.shadows,
                st.setup.shadow_occluder_map, st.setup.boxel_centers,
                st.setup.occluders, st.setup.belief, env=env)
        # M10 (PLAN_P4_POSE_GRASP_SAMPLERS.md E): every body
        # the pads touched, bystanders too, has an unknown
        # pose until a complete detection says otherwise
        # (set after the refresh, which cannot undo it).
        for _tn in sorted(result.touched):
            _tb = st.setup.registry.get_boxel(_tn)
            if _tb is not None:
                # pose_radius inf, and fixes B and C: it may have moved.
                pose_belief.mark_pose_unknown(_tb)
                print(f"    [M10] {_tn} touched by the pads in the "
                      f"failed pick — pose unknown")
        dispatch_end('pick_failure')
        return True
    st.hand.held_body_id, st.arm.current_config = result.held_body_id, result.config
    # The held object is the one the plan picked (the belief's name); the
    # body the pads hold stays a simulator-side handle: grip, carry and
    # release checks, the collision log, the judge.
    st.hand.held_name = pick_obj_name
    # #P4 B3(d), D7 (iv): the cargo offset in xy is the plan's
    # grasp; the post-pick readback carries the held body.
    st.hand.held_grasp_xy = np.array(grasp.position[:2], dtype=float)
    st.arm.current_config = _readback_config(st, env,
        st.arm.current_config.joint_positions, st.arm.current_config.name)
    # #P1 F2: a successful pick proves the object is
    # graspable from its current pose — reset its strike
    # counter so unrelated later failures start fresh.
    st.strikes.pick_fail_counts.pop(obj_str, None)
    # Track the registry boxel ID corresponding to the held
    # body so the emergency-drop path can relocate the right
    # OBJECT boxel if we have to release mid-plan.
    st.hand.held_object_boxel_id = obj_str if obj_str in st.setup.boxel_to_pybullet else None
    detect_execution_collisions(
        st.setup.robot_id, env.client_id,
        held_body_id=st.hand.held_body_id,
        support_body_ids=st.setup.support_body_ids,
        label=f"after pick {pick_obj_name}",
        body_names=st.setup.body_id_to_name)
    print(f"    *** {pick_obj_name} PICKED UP! ***")
    # #P2 (a): the descent and the lift can shove neighbours;
    # the held object is excluded (F26).
    if _integrity_after(st, env, f"plan#{st.counts.plan_count} pick({pick_obj_name})"):
        dispatch_end('integrity_replan')
        return True
    # Audit #48: clear the symbolic stack relation so the next
    # _build_init does not re-emit a stale (on obj_str ?x) fact
    # while also asserting (holding obj_str).  Mirrors the PDDL
    # pick conditional effect (forall ?x: when (on ?o ?x) then
    # not (on ?o ?x)).  No-op when obj_str was on the table.
    st.setup.on_relations.pop(obj_str, None)
    if pick_obj_name == st.setup.target_name:
        st.setup.belief.target_found_in = st.setup.visible_target_locations.get(
            st.setup.target_name, "picked")


def do_place(st, env, params):
    # F31: place_hiding is the same placement at cost 3 (it
    # would hide a known body from the camera); executed
    # exactly as place.
    # PLACE: approach above destination → lower to contact →
    # open gripper (motor-driven, #P1) → settle → retreat.
    # After placing, we refresh all object positions from the
    # simulator so subsequent actions and replans use up-to-date
    # geometry.
    obj, boxel_id, grasp, config = params
    obj_str = str(obj)
    boxel_id_str = str(boxel_id)
    print(f"    Placing {obj_str} at {boxel_id_str}...")

    # Resolve destination: prefer boxel center (for free-space
    # targets); fall back to the object's recorded position
    # (for placing onto another object's boxel).
    # --grid-merge on (world/voxbox.py): the plan's place is a region of the
    # cells merged; every other run reads the registry.
    _regs = getattr(st.round, 'regions', None)
    if _regs is None:
        _regs = st.setup.registry
    if boxel_id_str in st.setup.boxel_centers:
        place_pos = st.setup.boxel_centers[boxel_id_str]
    elif _regs.get_boxel(boxel_id_str) is not None:
        # #P1 WP2b: the registry estimate, not the spawn-time
        # simulator position boxel_to_pybullet carries.
        place_pos = np.asarray(
            _regs.get_boxel(boxel_id_str).center, dtype=float)
    else:
        print(f"    ERROR: Cannot resolve position for boxel '{boxel_id_str}'")
        dispatch_end('stale_precondition')
        return True
    # #P4 B0 gate G4: the commanded destination against the
    # planned boxel's registry centre.
    _planned_bd = _regs.get_boxel(boxel_id_str)
    ledger_event(
        'place_target', boxel=boxel_id_str,
        target_xy=np.asarray(place_pos, dtype=float)[:2],
        boxel_center_xy=(np.asarray(_planned_bd.center, dtype=float)[:2]
                         if _planned_bd is not None else None))

    try:
        # #P1 WP2b: the held object's estimated box (registry,
        # rigid size; it survives the pick) gives the release
        # height — no simulator read.
        _held_bd = st.setup.registry.get_boxel(obj_str)
        if _held_bd is None:
            print(f"    ERROR: no registry estimate for the held "
                  f"{obj_str} — cannot size the release; "
                  f"replanning (#P1 WP2b)")
            dispatch_end('stale_precondition')
            return True
        place_result = execute_place(
            st.setup.robot_id, env, obj_str, place_pos, grasp, config,
            st.hand.held_body_id, st.opts.gui,
            held_aabb=(np.asarray(_held_bd.min_corner, dtype=float).copy(),
                       np.asarray(_held_bd.max_corner, dtype=float).copy()))
    except EmptyHandError:
        # #P1 F1(c): the held object was not in the gripper at
        # place entry (transport slip / residual phantom hold).
        # The audit-#79 fingers_open classifier below would
        # misfile this as "IK failure, grip intact" and leave
        # held state set — clear it explicitly, refresh OBJECT
        # boxels from live PyBullet, and replan.
        print(f"    empty hand at place entry for {obj_str}; "
              f"clearing held state and replanning (#P1 F1).")
        st.strikes.transit_loss_counts[obj_str] = \
            st.strikes.transit_loss_counts.get(obj_str, 0) + 1
        print(f"    transit loss {st.strikes.transit_loss_counts[obj_str]}"
              f"/3 for {obj_str} (review-fix strike counter)")
        if (st.strikes.transit_loss_counts[obj_str] >= 3
                and obj_str not in st.strikes.pick_giveup_objects):
            print(f"    ERROR: {obj_str} lost in transit "
                  f"{st.strikes.transit_loss_counts[obj_str]} times — "
                  f"giving up on grasping it (#P1 F2 giveup, "
                  f"transit edition).")
            st.strikes.pick_giveup_objects.add(obj_str)
            st.setup.planner.streams.ungraspable_objects.add(obj_str)
            st.strikes.pick_giveup_marked_at[obj_str] = st.counts.plan_count
        st.hand.held_body_id = None
        st.hand.held_name = None
        st.hand.held_object_boxel_id = None
        audit_robot_held_state(
            env, st.setup.robot_id, expected_held_body_id=None,
            tag=f"post-empty-hand-place:{obj_str}")
        env.update_object_positions()
        # M8 A: lost in transit, its pose is unknown.
        pose_belief.mark_pose_unknown(st.setup.registry.get_boxel(obj_str))
        # #P1 step (3c): a transit-slipped object that fell
        # somewhere visible is re-posed by the refresh; one
        # that fell OFF the table (or out of view) leaves
        # its believed region rendering empty — retire it
        # instead of re-picking a stale fiction.
        _lost = refresh_object_aabbs(env, st.setup.registry, viz=st.setup.viz,
                                     check_lost=True)
        if _lost:
            retire_lost_objects(
                _lost, st.setup.registry, st.setup.viz, st.setup.shadows,
                st.setup.shadow_occluder_map, st.setup.boxel_centers,
                st.setup.occluders, st.setup.belief, env=env)
        dispatch_end('empty_hand')
        return True
    if place_result is None:
        # audit #79 (#P1 rework) — distinguish IK failure
        # (fingers still closed on the object, grip intact)
        # from drop-verify failure (the release path ran:
        # open_gripper drove the fingers to max open).
        # Leaving stale held state in the dispatcher would
        # make the next planner.plan() build init from
        # (holding ?o) for an object the gripper already
        # let go of.  The finger joints are the probe now:
        # ≥ 0.035 per finger means the release ran.
        fingers_open = all(
            p.getJointState(st.setup.robot_id, fj)[0] >= 0.035
            for fj in robot_model().finger_joints)
        if fingers_open:
            print(f"    drop-verify failed for {obj_str}; "
                  f"clearing held state and replanning "
                  f"(audit #79).")
            st.hand.held_body_id = None
            st.hand.held_name = None
            st.hand.held_object_boxel_id = None
            # Audit #82: before yielding control to the next
            # planner.plan() with (handempty) in init, log
            # whether physics agrees.  A ghost cube here means
            # the next pick starts while we're still friction-
            # pinned to a previous cube — the "two cubes" bug.
            audit_robot_held_state(
                env, st.setup.robot_id, expected_held_body_id=None,
                tag=f"post-clear-place:{obj_str}")
            # Audit #83: drop-verify failed, so the cube
            # may have fallen off the gripper somewhere
            # other than its OBJECT boxel.  Refresh every
            # OBJECT AABB from live PyBullet so the next
            # planner.plan() sees the actual location and
            # doesn't re-pick from the stale boxel in an
            # infinite cascade.
            # M8 A: the released object is loose at a pose
            # nothing observed yet; a complete detection in
            # the refresh sets it again.
            pose_belief.mark_pose_unknown(st.setup.registry.get_boxel(obj_str))
            refresh_object_aabbs(env, st.setup.registry, viz=st.setup.viz)
        else:
            print(f"    IK failure during place — replanning (audit #82)")
        dispatch_end('place_failure')
        return True
    st.arm.current_config = place_result
    st.hand.held_body_id = None
    st.hand.held_name = None
    st.hand.held_object_boxel_id = None
    # Review fix: a delivered place proves transport works —
    # clear the object's transit-loss strikes.
    st.strikes.transit_loss_counts.pop(obj_str, None)

    # Refresh positions after the physics settle step inside
    # execute_place — objects may have shifted slightly.
    env.update_object_positions()
    # (boxel_to_pybullet carried simulator positions here
    # until #P1 WP2c; the registry is the pose source now.)

    # --- Re-boxelize free space after placement ---
    # Re-run the full octree + merge pipeline (same as the
    # initial scan in Phase 2) using the current obstacles.
    # The previous approach of splitting the consumed boxel and
    # trying to merge fragments failed because the CellMerger
    # requires exact face alignment — split fragments have edges
    # shaped by the object AABB which never align with the
    # octree-grid edges of existing free boxels.  Re-running
    # the octree produces fine cells that merge naturally.
    consumed_free = _regs.get_boxel(boxel_id_str)
    if (consumed_free is not None
            and consumed_free.boxel_type == BoxelType.FREE_SPACE):
        placed_name = (st.setup.boxel_to_pybullet[obj_str]['name']
                       if obj_str in st.setup.boxel_to_pybullet
                       else obj_str)
        if placed_name in env.objects:
            # #P1 step (3): the post-place carve reads the
            # placed object's RENDER estimate (rigid-size:
            # per-axis max of known and estimated extents,
            # XY centred on the estimate, z top-anchored —
            # the refresh_object_aabbs formula), not
            # p.getAABB.  When the arm occludes the
            # just-placed object, its known-size box is
            # re-posed at the consumed cell (the plan's
            # intended placement); the next observation
            # corrects it.
            _pdets, _, _pbuf, _pseg = env.detect_objects()
            _det = _pdets.get(placed_name)
            _prender = (env._depth_buffer_to_meters(_pbuf), _pseg,
                        *env._view_and_projection_matrices())
            _frame_cut = False
            if (_det is not None and st.setup.eye == 'arm'
                    and not arm_eye.in_frame(
                        _prender[2], (_det.est_min, _det.est_max))):
                # Path 9, --eye arm: a detection the frame cuts
                # is a partial view; the placed body's box is
                # the commanded placement.
                print(f"    [eye] {placed_name} not wholly in the "
                      f"post-place image: its box is the commanded "
                      f"placement")
                _det = None
                _frame_cut = True
            _commanded = _det is None
            _prev_bd = st.setup.registry.get_boxel(obj_str)
            _prev_ext = (
                np.asarray(_prev_bd.max_corner, dtype=float)
                - np.asarray(_prev_bd.min_corner, dtype=float)
                if _prev_bd is not None else None)
            if _det is not None:
                _est_ext = _det.est_max - _det.est_min
                _canon = (np.maximum(_prev_ext, _est_ext)
                          if _prev_ext is not None else _est_ext)
                _cxy = (_det.est_min[:2] + _det.est_max[:2]) / 2.0
                aabb_max = np.array([_cxy[0] + _canon[0] / 2.0,
                                     _cxy[1] + _canon[1] / 2.0,
                                     _det.est_max[2]])
                aabb_min = aabb_max - _canon
            elif _prev_ext is not None:
                _cc = np.asarray(consumed_free.center,
                                 dtype=float)
                aabb_min = np.array([
                    _cc[0] - _prev_ext[0] / 2.0,
                    _cc[1] - _prev_ext[1] / 2.0,
                    env.table_surface_height])
                aabb_max = aabb_min + _prev_ext
                if not _frame_cut:      # a frame cut is not an occlusion
                    print(f"    [perception] {placed_name} occluded "
                          f"in the post-place render — carving its "
                          f"known-size box at the destination cell")
            else:
                aabb_min = aabb_max = None
                print(f"    WARNING: {placed_name} has neither "
                      f"a detection nor a prior boxel — "
                      f"post-place carve skipped")

        if placed_name in env.objects and aabb_min is not None:
            st.setup.registry.update_after_place(
                free_boxel_id=boxel_id_str,
                object_boxel_id=obj_str,
                placed_min=aabb_min,
                placed_max=aabb_max,
                table_surface_height=env.table_surface_height,
            )
            # M8 A: an observed placement takes the formula (if
            # complete); the occluded fallback is the commanded
            # cell, PLACE_POSE_TOL.
            _placed_bd = st.setup.registry.get_boxel(obj_str)
            _aim_renewed = _pcomplete = False
            if _commanded:
                pose_belief.mark_pose_commanded(_placed_bd)
            elif _placed_bd is not None:
                pose_belief.note_moved(_placed_bd)      # fix B: it moved
                _pcomplete = detection_complete(env, aabb_min, aabb_max,
                                                _det, _prender)
                _aim_renewed = pose_belief.record_detection(
                    _placed_bd, _det, 'eye', _pcomplete,
                    rigid_ext=_prev_ext)
            # Fix C: unless this place's own view measured the fitted
            # centre, the aim is the box centre its complete view measured,
            # else where the hand let the body go (the cell's centre).
            pose_belief.aim_after_box_write(
                _placed_bd, None, _aim_renewed, drop=bool(_pcomplete),
                camera=None if _commanded else 'eye',
                set_to=(None if _pcomplete
                        else np.asarray(consumed_free.center, dtype=float)[:2]),
                why=('placed, seen completely without a fit' if _pcomplete
                     else 'the hand let it go (the place cell)'))

            if st.setup.viz is not None:
                st.setup.viz.remove_boxel_viz(boxel_id_str)
                moved_bd = st.setup.registry.get_boxel(obj_str)
                if moved_bd is not None:
                    st.setup.viz.remove_boxel_viz(obj_str)
                    st.setup.viz.draw_boxel_data(moved_bd)

    # Rebuild shadow_occluder_map from current physics state so
    # blocks_view_at facts reflect the relocated occluder's new
    # position on the next replan (audit #73, #24 fixed).
    # Path 9, --eye arm: no census (see Phase 3).
    if st.setup.eye != 'arm' and not arm_eye.fixed_only():
        st.setup.shadow_occluder_map = compute_shadow_blockers(
            env.camera_position, st.setup.registry, st.setup.shadows, st.setup.occluders, env
        )
        st.setup.planner.shadow_occluder_map = st.setup.shadow_occluder_map

    # Record the relocation in belief state so the planner
    # knows this occluder is no longer blocking its original
    # shadow — it will emit the correct obj_at_boxel facts.
    #
    # NOTE (audit #44 — accepted simplification): Free-space
    # boxels are now split after placement (above), but shadow
    # AABBs still describe the pre-relocation geometry.  This
    # is functionally safe because:
    # (a) sense_shadow_from_render detects the target by its
    #     seg-mask id — any grid endpoint whose pixel shows the
    #     target works regardless of whether the AABB is
    #     perfectly aligned.
    # (b) The occluder has been physically removed from the shadow
    #     region (picked up and placed elsewhere), so rays through
    #     the old AABB pass through empty space.
    # (c) shadow_occluder_map is refreshed after every place action
    #     (audit #73; #24 fixed) so blocks_view_at facts are current.
    # Full shadow recomputation would require re-running the camera
    # observation pipeline, which is a separate concern (audit #4).
    if obj_str in st.setup.boxel_to_pybullet:
        placed_obj_name = st.setup.boxel_to_pybullet[obj_str]['name']
        st.setup.belief.mark_occluder_moved(obj_str, boxel_id_str)
        print(f"    *** {placed_obj_name} PLACED at {boxel_id_str}! ***")
    else:
        print(f"    *** {obj_str} PLACED at {boxel_id_str}! ***")
    # World eye: what the camera (and the user) sees right
    # after a placement — the moment a placed body can hide
    # another (F31).
    world_eye.snapshot(
        f"plan#{st.counts.plan_count} after place({obj_str}, {boxel_id_str})",
        registry=st.setup.registry, belief=st.setup.belief, plan_count=st.counts.plan_count,
        save_image=True, on_relations=st.setup.on_relations,
        shadow_occluder_map=st.setup.shadow_occluder_map)
    # #P2 (a): bystanders after the place (the placed object's
    # own belief was just refreshed by the carve above).
    if _integrity_after(st, env, f"plan#{st.counts.plan_count} place({obj_str})"):
        dispatch_end('integrity_replan')
        return True


def do_stack(st, env, params):
    # STACK: drop the held object on top of ?on_obj.  Mirrors
    # `place` but the destination is computed from the
    # support's CURRENT AABB inside execute_stack — no
    # boxel-center lookup, no free-space consumption.  We
    # refresh the OBJECT boxel for the stacked cube to its
    # post-settle AABB so the next planner.plan() sees the
    # new stack height (audit #30).
    obj, on_obj, grasp, config = params
    obj_str = str(obj)
    on_obj_str = str(on_obj)
    print(f"    Stacking {obj_str} on {on_obj_str}...")

    try:
        # #P1 WP2b: the held object's and the support's
        # estimated boxes (registry) give the destination and
        # the release height — no simulator read.
        _held_bd = st.setup.registry.get_boxel(obj_str)
        _sup_bd = st.setup.registry.get_boxel(on_obj_str)
        if _held_bd is None or _sup_bd is None:
            print(f"    ERROR: no registry estimate for "
                  f"{'the held ' + obj_str if _held_bd is None else 'the support ' + on_obj_str}"
                  f" — cannot aim the stack; replanning (#P1 WP2b)")
            dispatch_end('stale_precondition')
            return True
        stack_result = execute_stack(
            st.setup.robot_id, env, obj_str, on_obj_str, grasp, config,
            st.hand.held_body_id, st.opts.gui,
            held_aabb=(np.asarray(_held_bd.min_corner, dtype=float).copy(),
                       np.asarray(_held_bd.max_corner, dtype=float).copy()),
            support_aabb=(np.asarray(_sup_bd.min_corner, dtype=float).copy(),
                          np.asarray(_sup_bd.max_corner, dtype=float).copy()))
    except EmptyHandError:
        # #P1 F1(c): mirror of the place branch — empty hand at
        # stack entry gets its own path so the fingers_open
        # classifier can't misfile it as an IK failure.
        print(f"    empty hand at stack entry for {obj_str}; "
              f"clearing held state and replanning (#P1 F1).")
        st.strikes.transit_loss_counts[obj_str] = \
            st.strikes.transit_loss_counts.get(obj_str, 0) + 1
        print(f"    transit loss {st.strikes.transit_loss_counts[obj_str]}"
              f"/3 for {obj_str} (review-fix strike counter)")
        if (st.strikes.transit_loss_counts[obj_str] >= 3
                and obj_str not in st.strikes.pick_giveup_objects):
            print(f"    ERROR: {obj_str} lost in transit "
                  f"{st.strikes.transit_loss_counts[obj_str]} times — "
                  f"giving up on grasping it (#P1 F2 giveup, "
                  f"transit edition).")
            st.strikes.pick_giveup_objects.add(obj_str)
            st.setup.planner.streams.ungraspable_objects.add(obj_str)
            st.strikes.pick_giveup_marked_at[obj_str] = st.counts.plan_count
        st.hand.held_body_id = None
        st.hand.held_name = None
        st.hand.held_object_boxel_id = None
        audit_robot_held_state(
            env, st.setup.robot_id, expected_held_body_id=None,
            tag=f"post-empty-hand-stack:{obj_str}")
        env.update_object_positions()
        # M8 A: lost in transit, its pose is unknown.
        pose_belief.mark_pose_unknown(st.setup.registry.get_boxel(obj_str))
        # #P1 step (3c): see the place-edition comment.
        _lost = refresh_object_aabbs(env, st.setup.registry, viz=st.setup.viz,
                                     check_lost=True)
        if _lost:
            retire_lost_objects(
                _lost, st.setup.registry, st.setup.viz, st.setup.shadows,
                st.setup.shadow_occluder_map, st.setup.boxel_centers,
                st.setup.occluders, st.setup.belief, env=env)
        dispatch_end('empty_hand')
        return True
    if stack_result is None:
        # audit #79 (#P1 rework) — mirror of the place
        # dispatch branch.  execute_stack delegates release
        # to _release_and_verify_drop (audit #75); if the
        # verify retries fail the fingers are open and the
        # cube is loose somewhere, so the dispatcher must
        # clear held state or the next planner.plan()
        # builds init from a fictional (holding ?o).  The
        # finger joints are the probe: ≥ 0.035 per finger
        # means the release ran; closed fingers mean the
        # failure was IK, grip intact.
        fingers_open = all(
            p.getJointState(st.setup.robot_id, fj)[0] >= 0.035
            for fj in robot_model().finger_joints)
        if fingers_open:
            print(f"    drop-verify failed for {obj_str} on "
                  f"{on_obj_str}; clearing held state and "
                  f"replanning (audit #79).")
            # #P2 F28: bounded physical stack failures.
            _sk = (obj_str, on_obj_str)
            st.strikes.stack_fail_counts[_sk] = st.strikes.stack_fail_counts.get(_sk, 0) + 1
            print(f"    stack failure {st.strikes.stack_fail_counts[_sk]}/3 for "
                  f"{obj_str} on {on_obj_str} (#P2 F28 strike counter)")
            if st.strikes.stack_fail_counts[_sk] >= 3:
                st.ending.exit_reason = "stack_giveup"
                st.ending.episode_over = True
                print(f"    ERROR: {obj_str} on {on_obj_str} failed "
                      f"{st.strikes.stack_fail_counts[_sk]} physical stack "
                      f"attempts — ending the episode honestly "
                      f"(#P2 F28).")
            st.hand.held_body_id = None
            st.hand.held_name = None
            st.hand.held_object_boxel_id = None
            # Audit #82: mirror of the place branch above —
            # log physical held state at the symbolic-clear
            # boundary so the "two cubes" divergence surfaces
            # before the next plan_motion crashes into the
            # ghost.
            audit_robot_held_state(
                env, st.setup.robot_id, expected_held_body_id=None,
                tag=f"post-clear-stack:{obj_str}")
            # Audit #83: mirror of the place branch.  The
            # stacked cube landed somewhere (likely the
            # plane on a mis-aimed stack — see #84) but
            # its OBJECT boxel still points at the pick-
            # time location, so the next plan re-picks
            # from the wrong boxel and the failure
            # cascades.  Refresh from live PyBullet.
            # M8 A: the released object's pose is unknown
            # until a complete detection (as for place).
            pose_belief.mark_pose_unknown(st.setup.registry.get_boxel(obj_str))
            refresh_object_aabbs(env, st.setup.registry, viz=st.setup.viz)
        else:
            print(f"    IK failure during stack — replanning (audit #30)")
        dispatch_end('stack_failure')
        return True
    st.arm.current_config = stack_result
    st.hand.held_body_id = None
    st.hand.held_name = None
    st.hand.held_object_boxel_id = None
    # Review fix: a delivered stack proves transport works —
    # clear the object's transit-loss strikes.
    st.strikes.transit_loss_counts.pop(obj_str, None)

    env.update_object_positions()
    # (boxel_to_pybullet carried simulator positions here
    # until #P1 WP2c; the registry is the pose source now.)

    # Refresh the stacked object's OBJECT boxel from its new
    # pose so _build_init's next pass sees it above the
    # support and (clear ?obj_str) is emitted for the new
    # stack top (the support is no longer clear, which the
    # planner picks up via on_relations below).
    # #P1 step (3): the pose comes from the post-stack
    # RENDER estimate (rigid-size formula); when the arm
    # occludes the cube, its known-size box is re-posed on
    # TOP of the support's boxel (the verified stack pose)
    # — keeping the last estimate would leave it at the
    # pre-pick table spot and mislead the next replan.
    if obj_str in env.objects:
        _det = env.detect_objects()[0].get(obj_str)
        _frame_cut = False
        if (_det is not None and st.setup.eye == 'arm'
                and not arm_eye.in_frame(
                    env._view_and_projection_matrices()[0],
                    (_det.est_min, _det.est_max))):
            # Path 9, --eye arm: a detection the frame cuts is a
            # partial view; the box goes on the support's top.
            print(f"    [eye] {obj_str} not wholly in the post-stack "
                  f"image: its box goes on {on_obj_str}'s top")
            _det = None
            _frame_cut = True
        bd = st.setup.registry.get_boxel(obj_str)
        if bd is not None:
            _cur_ext = (np.asarray(bd.max_corner, dtype=float)
                        - np.asarray(bd.min_corner, dtype=float))
            if _det is not None:
                _canon = np.maximum(_cur_ext,
                                    _det.est_max - _det.est_min)
                _cxy = (_det.est_min[:2]
                        + _det.est_max[:2]) / 2.0
                a_max = np.array([_cxy[0] + _canon[0] / 2.0,
                                  _cxy[1] + _canon[1] / 2.0,
                                  _det.est_max[2]])
                a_min = a_max - _canon
            else:
                _sup_bd = st.setup.registry.get_boxel(on_obj_str)
                _sc = (np.asarray(_sup_bd.center, dtype=float)
                       if _sup_bd is not None
                       else np.asarray(bd.center, dtype=float))
                _sz = (float(_sup_bd.max_corner[2])
                       if _sup_bd is not None
                       else env.table_surface_height)
                a_min = np.array([_sc[0] - _cur_ext[0] / 2.0,
                                  _sc[1] - _cur_ext[1] / 2.0,
                                  _sz])
                a_max = a_min + _cur_ext
                if not _frame_cut:      # a frame cut is not an occlusion
                    print(f"    [perception] {obj_str} occluded in "
                          f"the post-stack render — re-posing its "
                          f"known-size box on {on_obj_str}'s top")
            # M8 A: the occluded re-pose is inferred (pose
            # unknown); a seen stack is a commanded placement.
            if _det is None:
                pose_belief.mark_pose_unknown(bd)
            else:
                pose_belief.mark_pose_commanded(bd)
            bd.min_corner = a_min
            bd.max_corner = a_max
            # Fix C: a stack's aim is the support's box centre, not a
            # measured point; the next fitted view sets the centre again.
            pose_belief.aim_after_box_write(bd, None, False, drop=True,
                                            why='stacked')
            bd.on_surface = None
            st.setup.boxel_centers[obj_str] = bd.center
            if st.setup.viz is not None:
                st.setup.viz.remove_boxel_viz(obj_str)
                st.setup.viz.draw_boxel_data(bd)

    # Audit #40: gate the on_relations write on a physics
    # check.  execute_stack's 60-step settle can leave a
    # cube wobbling or already on the floor; writing the
    # relation in that case would lie to goal_satisfied(),
    # the next _build_init, AND the end-of-run summary.
    # Review 2026-09-19: the audit-#40 ground-truth verifier is
    # SCORING ONLY now.  The robot's own verdict is execute_
    # stack's release observation (it returned None otherwise),
    # so the on-relation is written from the belief; a physics
    # disagreement is logged and persisted here, and the #P2
    # monitor's off_support check plus the end-of-run physics
    # check (physics_mismatch) keep the outcome honest.  The F28
    # strikes count only the robot's own failures.
    stack_ok, stack_reason = _verify_cube_on(
        env, obj_str, on_obj_str)
    if not stack_ok:
        print(f"    PHYSICAL_FAILURE (scoring): stack {obj_str} on "
              f"{on_obj_str} — {stack_reason} — the robot's "
              f"observation accepted this stack; recorded, not "
              f"acted on")
        st.setup.physical_failures.append({
            "action": "stack",
            "obj": obj_str,
            "on": on_obj_str,
            "reason": stack_reason,
            "plan": st.counts.plan_count,
            "scoring_only": True,
        })
    # Replace any prior support of obj_str (re-stacking) —
    # the conditional pick effect in the domain already
    # cleared the old support symbolically.
    st.setup.on_relations[obj_str] = on_obj_str
    # Stacking does NOT consume free space (we placed onto
    # an OBJECT, not a FREE_SPACE), so reboxelize_free_space
    # is unnecessary here.  Any registry.dirty flag set by
    # the AABB update will be picked up at the top of the
    # next plan iteration via the existing dirty-flag check.
    print(f"    *** {obj_str} STACKED on {on_obj_str}! ***")
    world_eye.snapshot(
        f"plan#{st.counts.plan_count} after stack({obj_str}, {on_obj_str})",
        registry=st.setup.registry, belief=st.setup.belief, plan_count=st.counts.plan_count,
        save_image=True, on_relations=st.setup.on_relations,
        shadow_occluder_map=st.setup.shadow_occluder_map)
    # #P2 (a): bystanders and the tower after the stack.
    if _integrity_after(st, env, f"plan#{st.counts.plan_count} stack({obj_str})"):
        dispatch_end('integrity_replan')
        return True


def judge_success(st, env):
    # =========================================================
    # PHASE 6: Results & Cleanup
    # =========================================================
    # Classify outcome (the exit_reason set during the loop tells us
    # exactly why we stopped) and hand off to report_run_outcome for
    # printing + timing_summary.json write.
    st.ending.physics_failures: list = []
    if st.opts.goal_kind == 'holding':
        # Audit S-18: belief.is_target_found() flips on a successful
        # sense OR a successful pick — neither implies the gripper
        # is currently welded to the target body.  A sense-then-
        # failed-pick run (or a slip after a successful pick) leaves
        # the belief flag True but the gripper empty / holding the
        # wrong body.  Gate the success on a physics check so the
        # holding-goal path matches the stack-goal path's audit-#40
        # rigour.
        symbolic_ok = st.setup.belief.is_target_found()
        # #P4 B3(d), D7 (vi): with a declared goal configuration the goal
        # also needs the arm at q_home by TAMPURA's test.
        if st.opts.goal_at_home and not st.arm.at_home_ok:
            symbolic_ok = False
        if symbolic_ok:
            ok, reason = _verify_holding(env, st.setup.target_name, st.hand.held_body_id)
            if not ok:
                st.ending.physics_failures.append(f"(holding {st.setup.target_name}) — {reason}")
                print(f"  PHYSICAL_FAILURE (goal): "
                      f"(holding {st.setup.target_name}) — {reason}")
                # Reclassify the exit reason so the FAILED summary
                # in report_run_outcome doesn't fall through to the
                # timeout default — the loop exited cleanly on belief,
                # the failure is a physics mismatch with that belief.
                if st.ending.exit_reason is None:
                    st.ending.exit_reason = "physics_mismatch"
        st.ending.success = symbolic_ok and not st.ending.physics_failures
    else:
        symbolic_ok = goal_satisfied(st.setup.goal, st.setup.on_relations)
        if symbolic_ok:
            # Audit #40: verify each (on a b) goal clause against
            # PyBullet AABBs before declaring success.  Catches
            # post-stack collapses that slipped past the per-action
            # gate (e.g. a tower falling later under a subsequent
            # action's vibration).
            st.ending.physics_failures = _verify_goal_physics(
                st.setup.goal, env, held_body_id=st.hand.held_body_id)
            for pf in st.ending.physics_failures:
                print(f"  PHYSICAL_FAILURE (goal): {pf}")
            # #P2 (c) CB#122 (2026-09-19): the stack branch used to leave
            # exit_reason None here, so a symbolic success the physics
            # rejected was filed as "timeout" — the reason holding
            # produced physics_mismatch and stack never did.
            if st.ending.physics_failures and st.ending.exit_reason is None:
                st.ending.exit_reason = "physics_mismatch"
        st.ending.success = symbolic_ok and not st.ending.physics_failures


def report_episode(st, execution):
    world_eye.snapshot(
        f"final ({'SUCCESS' if st.ending.success else 'FAILED'}: {st.ending.exit_reason})",
        registry=st.setup.registry, belief=st.setup.belief, plan_count=st.counts.plan_count,
        held=(st.hand.held_name
              if st.hand.held_body_id is not None else None),
        with_view=True, save_image=True, on_relations=st.setup.on_relations,
        shadow_occluder_map=st.setup.shadow_occluder_map,
        init_facts=st.setup.planner.last_init,
        extra={"physical_failures": st.setup.physical_failures,
               "physics_failures": st.ending.physics_failures})

    # Review round 2 (2026-09-19): a goal object that was seen, then
    # observed gone from its believed region and never seen again ends
    # as target_lost, not as an exhausted search.  M7's rediscovery_giveup
    # is an exhausted search too (only suspended regions left), so it
    # takes the same relabel; the FAILED line still names the suspensions.
    if (not st.ending.success and st.ending.exit_reason in ("all_searched", "rediscovery_giveup")
            and st.ending.target_lost_seen):
        st.ending.exit_reason = "target_lost"
    report_run_outcome(
        success=st.ending.success,
        exit_reason=st.ending.exit_reason,
        goal_kind=st.opts.goal_kind,
        pick_giveup_objects=st.strikes.pick_giveup_objects,
        integrity_events=st.counts.integrity_events,
        stack_fail_counts=st.strikes.stack_fail_counts,
        goal=st.setup.goal,
        target_name=st.setup.target_name,
        on_relations=st.setup.on_relations,
        belief=st.setup.belief,
        plan_count=len(st.counts.plan_times),  # C-07: the rounds that called plan()
        sense_count=st.counts.sense_count,
        m8_stats=({"n_observe_actions": st.counts.observe_count,
                   "parked": sorted(st.setup.planner.m8_views.parked),
                   "view_kin_skips": st.setup.planner.streams.view_kin_skips,
                   "per_plan": st.counts.m8_per_plan,
                   **({"n_look_actions": st.counts.look_count,
                       "look_per_plan": st.counts.look_per_plan} if st.setup.look_on else {})}
                  if st.setup.planner.m8_views is not None else None),
        shadows=st.setup.shadows,
        blocked_giveup_shadows=st.strikes.blocked_giveup_shadows,
        # M7: the F9 give-up's suspension length (None with --m7 off)
        m7_suspend_s=(execution.M7_SUSPEND_S if execution.M7 else None),
        plan_times=st.counts.plan_times,
        total_plan_time=st.counts.total_plan_time,
        physical_failures=st.setup.physical_failures,
        physics_failures=st.ending.physics_failures,
        run_config=st.opts.run_config,
        run_logger=st.opts.run_logger,
        registry=st.setup.registry,
        last_init=st.setup.planner.last_init,
        boxel_counts_per_replan=st.counts.boxel_counts_per_replan,
        # TB-22 (tracks rule 18): the observer's counts (None when nothing
        # watched), the losses the robot noticed, the executor's reports.
        observer_counts=telemetry.run_counts(),
        drops_noticed=world_counts.noticed_drops(),
        collisions_reported=world_counts.collisions_reported(),
    )


def close_episode(st, env):
    # Keep the GUI visible briefly so the user can inspect the final
    # state, then tear down the simulation cleanly.
    if st.opts.gui and st.opts.gui_hold_s > 0:
        print(f"\nWindow closing in {st.opts.gui_hold_s:g} seconds...")
        end_time = time.time() + st.opts.gui_hold_s
        while time.time() < end_time:
            env.step_simulation()
            time.sleep(1.0 / 240.0)

    # #P1: nothing to tear down for a held object any more — the grip
    # is a live friction pinch, and env.close() ends the simulation.
    truth_tripwire.disarm()
    env.close()


def main(gui=True, run_logger=None, scene_config=None,
         draw_boxel_overlays=True, show_free=False,
         goal_kind='holding', stack_height=2,
         unit_costs=False,
         baseline: str = 'semantic',
         uniform_cell_size: float = 0.05,
         min_boxel_size: Optional[float] = None,  # audit #77
         run_config: Optional[Dict[str, Any]] = None,
         telemetry_enabled: Optional[bool] = None,   # #P1 F17
         telemetry_period: float = 0.05,
         telemetry_heartbeat: float = 0.5,
         env: Optional[BoxelTestEnv] = None,
         target_name: Optional[str] = None,
         oracle_phases: bool = True,
         domain_file: Optional[str] = None,
         after_settle=None,
         stop_before_planning: bool = False,
         gui_hold_s: float = 4.0,
         home_joints=None,
         goal_at_home: bool = False,
         held_cargo_resolve: bool = False,
         home_hold_step_cap: Optional[int] = None,
         overlay_bodies: bool = True):
    """Run one episode: set-up, boxelization, the plan-act-sense loop.

    #P4 B3 parameters (PAPER_AUDIT P4.4), every default today's
    behaviour:
      env               an env built by the caller (B3(b)'s adopt path);
                        None builds BoxelTestEnv(gui, scene_config).
      target_name       the target symbol; None keeps Phase 4's choice
                        (its random.choice included, so our scenes' RNG
                        stream is unchanged).
      oracle_phases     False skips the hidden-target oracle check after
                        the settle and Phase 4's oracle; the target's
                        boxel then comes from perception alone.
      domain_file       the PDDL domain (None: pddl/domain_pddlstream.pddl).
      after_settle      a read-only callable, after_settle(env), run once
                        between the Phase-1 settle and the first render.
      stop_before_planning  return right after the first plan-twin sync.
      gui_hold_s        the GUI window hold after the episode.
    D7 (i) to (vii), all off by default:
      home_joints       the joints of the home configuration q_home
                        (None: REST_POSES; with --eye arm, None: the start
                        configuration, arm_eye.TABLE_START_JOINTS unless
                        --eye-start-joints gives one).
      goal_at_home      the goal becomes (and (holding T) (at_config
                        q_home)): q_home gets its init facts, every move
                        to q_home is judged by TAMPURA's at-home test
                        (np.allclose, rtol = atol = 1e-4) on the readback,
                        the loop ends on that goal test, and two
                        consecutive planned moves to q_home that fail it
                        end the episode (home_not_reached).
      held_cargo_resolve  every move made while holding is re-solved
                        from the readback with the held body as cargo.
      home_hold_step_cap  a move to q_home ends with a final hold of at
                        most this many steps (None: no hold).
    BF#68 (run tampura -Draw boxels):
      overlay_bodies    True draws the boxel overlay with its translucent
                        phantom bodies (today's behaviour); False draws
                        debug lines and labels alone, so the overlay adds no
                        body to the world (draw_boxel_overlays with the GUI
                        on decides whether anything is drawn at all).
    There is no goal argument: main() builds the goal.
    """
    st = EpisodeState(
        EpisodeOptions(
            gui=gui, run_logger=run_logger, scene_config=scene_config,
            draw_boxel_overlays=draw_boxel_overlays, show_free=show_free,
            goal_kind=goal_kind, stack_height=stack_height,
            unit_costs=unit_costs, baseline=baseline,
            uniform_cell_size=uniform_cell_size, min_boxel_size=min_boxel_size,
            run_config=run_config, telemetry_enabled=telemetry_enabled,
            telemetry_period=telemetry_period,
            telemetry_heartbeat=telemetry_heartbeat,
            oracle_phases=oracle_phases, after_settle=after_settle,
            gui_hold_s=gui_hold_s, goal_at_home=goal_at_home,
            held_cargo_resolve=held_cargo_resolve,
            home_hold_step_cap=home_hold_step_cap),
        target_name=target_name, domain_file=domain_file,
        home_joints=home_joints)
    announce_run(st)

    # M8-M10 (PLAN_P4_POSE_GRASP_SAMPLERS.md, P4.5): the model tweaks'
    # switches from the CLI, set once per run.  M8 ON loads the generated
    # domain (the live file plus M8's delta); OFF loads the live file.
    for _key, _flag in (('M8', 'm8'), ('M9', 'm9'), ('M10', 'm10'),
                        ('pick_aperture_from_pose', 'pick_aperture_from_pose')):
        pose_belief.SWITCHES[_key] = getattr(args, _flag, 'on') == 'on'
    # The pick fixes A to D (pose_belief.PICK_FIXES), set every run so a
    # previous main() in the same process does not carry over; fix A's
    # outline points come from perception.  One console line, only when a
    # fix is on, so a run with all four off prints what it printed.  Fix A
    # is on for both its values, on (the whole outline) and top (A2).
    for _key, _flag, _values in (
            ('width_outline', 'grasp_width_outline', ('on', 'top')),
            ('fit_first', 'grasp_fit_first', ('on',)),
            ('aim_fitted', 'grasp_aim_fitted', ('on',)),
            ('size_uncapped', 'fitted_size_uncapped', ('on',))):
        pose_belief.PICK_FIXES[_key] = getattr(args, _flag, 'off') in _values
    from sensing import perception as _perception
    from acting import execution
    # cc_segfix: the own segmentation's depth noise.
    from sensing import own_segmentation as _own_seg
    _own_seg.DEPTH_NOISE = getattr(args, 'depth_noise', 'off')
    _own_seg.seed_noise(args.seed if args.seed is not None else 0)
    if _own_seg.DEPTH_NOISE != 'off':
        print(f"  depth noise {_own_seg.DEPTH_NOISE}")
    _perception.OUTLINE_XY = pose_belief.PICK_FIXES['width_outline']
    # A2: the outline only of the cloud's top slice, the band the pads can
    # touch: execute_pick lowers the grasp point _GRASP_MARGIN_FROM_TOP below
    # the body's top and the fingertips end _FINGER_TIP_REACH below the
    # grasp point (16.25 mm in all).  None: the whole cloud (on); with fix A
    # off no outline is taken at all.
    _perception.OUTLINE_TOP_DEPTH = (
        execution._GRASP_MARGIN_FROM_TOP + execution._FINGER_TIP_REACH
        if getattr(args, 'grasp_width_outline', 'off') == 'top' else None)
    if any(pose_belief.PICK_FIXES.values()):
        print("  pick fixes on: " + ', '.join(
            k + (f" (top {_perception.OUTLINE_TOP_DEPTH * 1e3:.0f} mm)"
                 if k == 'width_outline' and _perception.OUTLINE_TOP_DEPTH is not None
                 else '')
            for k, v in pose_belief.PICK_FIXES.items() if v))
    # GF10 (BF#38): the pick close's squeeze, set every run so a previous
    # main() in the same process does not carry over.
    from acting import robot_utils
    robot_utils.GRIP_SQUEEZE = float(getattr(args, 'grip_squeeze_mm', '0.5')) / 1000.0
    # BF#50: the eye images are saved only when this run asks for them.
    world_eye.SAVE_IMAGES = getattr(args, 'save_screenshots', 'off') == 'on'
    modes_from_args(st)
    # BF#59: the die-slip campaign's switches (run_logger's --slip-fixes),
    # set every run; every fix registered itself at its module's import,
    # so an unknown name is refused here, before anything runs.
    from acting import slip_fixes
    slip_fixes.configure(getattr(args, 'slip_fixes', ''))
    # The pick's arrival check (execution.PICK_ARRIVAL_CHECK), set every run.
    execution.PICK_ARRIVAL_CHECK = getattr(args, 'pick_arrival_check', 'on') == 'on'
    # BF#65 option 1 (D6, model tweak M2): the hiding region under a cover
    # whose class declares a cavity (interior_regions.py), off unless the
    # run says --interior-regions on.  Set every run; it also clears the
    # previous run's "seen under a cover" log notes.
    interior_regions.configure(getattr(args, 'interior_regions', 'off'))
    # Hani 8 Dec: --grid-scope all, the grid over the whole workspace
    # (world/uniform_grid.py); set every run, refused without the grid.
    uniform_grid.configure(getattr(args, 'grid_scope', 'free'))
    if uniform_grid.SCOPE == 'all' and baseline != 'uniform':
        raise SystemExit("--grid-scope all needs --baseline uniform")
    # Hani 9 Dec: --grid-scope cells, the grid of cells only.
    if uniform_grid.SCOPE == 'cells' and baseline != 'uniform':
        raise SystemExit("--grid-scope cells needs --baseline uniform")
    if uniform_grid.SCOPE == 'cells' and (st.setup.look_mode != 'boxel'
                                          or st.setup.lw1_form != 'off'):
        raise SystemExit("--grid-scope cells needs --look boxel and --lw1 off")
    # Hani 10 Dec: --grid-cell-cm, the cell size of the grid of cells only as
    # a parameter (world/uniform_grid.py at CELL_M); set every run.
    uniform_grid.configure_cell(getattr(args, 'grid_cell_cm', None))
    if uniform_grid.CELL_M is not None and uniform_grid.SCOPE != 'cells':
        raise SystemExit("--grid-cell-cm needs --grid-scope cells")
    # Hani 11 Dec: --grid-hidden-rule, when a cell of the grid of cells only
    # is unknown (world/uniform_grid.py at HIDDEN_SHARE); set every run.
    uniform_grid.configure_hidden_rule(getattr(args, 'grid_hidden_rule', 'any'))
    if uniform_grid.HIDDEN_SHARE is not None and uniform_grid.SCOPE != 'cells':
        raise SystemExit(f"--grid-hidden-rule {args.grid_hidden_rule} needs --grid-scope cells")
    # Hani 13 Dec: --grid-height, the height limit of the grid of cells only
    # (world/uniform_grid.py at GRID_HEIGHT); set every run.
    uniform_grid.configure_height(getattr(args, 'grid_height', 'tallest'))
    if uniform_grid.GRID_HEIGHT != 'tallest' and uniform_grid.SCOPE != 'cells':
        raise SystemExit(f"--grid-height {args.grid_height} needs --grid-scope cells")
    # Hani 11 Dec: --grid-look group, the full grid's group look, an arm
    # beside the one-cell look (sensing/look_views.py); set every run.
    look_views.configure_grid_look(getattr(args, 'grid_look', 'cell'))
    if look_views.GRID_LOOK == 'group' and uniform_grid.SCOPE != 'cells':
        raise SystemExit("--grid-look group needs --grid-scope cells")
    # Hani 12 Dec: --grid-merge on, voxbox: the cells merged into boxels for
    # the planner (world/voxbox.py); set every run.
    voxbox.configure(getattr(args, 'grid_merge', 'off'))
    # Hani 12-13 Dec: with --grid-scope cells the labels come from voxel
    # information only (sensing/perception.py at VOXEL_INFO); set every run.
    _perception.VOXEL_INFO = uniform_grid.SCOPE == 'cells'
    if voxbox.ON and uniform_grid.SCOPE != 'cells':
        raise SystemExit("--grid-merge on needs --baseline uniform --grid-scope cells")
    if voxbox.ON and look_views.GRID_LOOK == 'group':
        raise SystemExit("--grid-merge on does not take --grid-look group")
    # M7 (TB-46): a rediscovery keeps the still-hidden fragments; set every run.
    execution.M7 = getattr(args, 'm7', 'on') == 'on'
    # BF#78: the pick's contact floor (--pick-floor-mm), set every run so a
    # previous main() in the same process does not carry over; not given,
    # the default execution._FINGER_TIP_DEPTH.  A scene's own floor (D8)
    # still wins (execution.pick_contact_floor), and build_planner hands the
    # same floor to the kin stream's contact check.
    _pick_floor_mm = getattr(args, 'pick_floor_mm', None)
    execution.PICK_FLOOR = (execution._FINGER_TIP_DEPTH if _pick_floor_mm is None
                            else float(_pick_floor_mm) / 1000.0)
    # The seen rule (--seen-rule, arm_eye.SEEN_WHEN_NO_ROOM), set every run so
    # a previous main() in the same process does not carry over.  Ours only
    # (Hani, 11 Dec 2026: "my seen rule for boels"; the grid gets a rule of
    # its own), so with the grid it is refused.
    if getattr(args, 'seen_rule', 'off') == 'on' and getattr(args, 'baseline', 'semantic') == 'uniform':
        raise SystemExit("--seen-rule on is ours only: the grid (--baseline uniform) keeps its cells")
    arm_eye.SEEN_WHEN_NO_ROOM = getattr(args, 'seen_rule', 'off') == 'on'
    check_domain_matches_switches(st)
    # The curated console's header (a no-op without console_ui installed).
    _switch_text = ', '.join(f"{k} {'on' if v else 'off'}"
                             for k, v in pose_belief.SWITCHES.items())
    console_ui.header(
        scene=(f"{run_config.get('scene')} seed {run_config.get('seed')}, "
               f"{run_config.get('n_occluders')} occluders, "
               f"{run_config.get('n_targets')} targets, "
               f"{run_config.get('n_hidden')} hidden" if run_config else None),
        goal=(goal_kind + (f" {st.setup.target_name}" if st.setup.target_name else "")
              + (" at home" if goal_at_home else "")),
        switches=(f"{_switch_text}, grip squeeze "
                  f"{robot_utils.GRIP_SQUEEZE * 1000:g} mm, planner "
                  f"{getattr(args, 'planner', '?')}"
                  + (f", slip fixes {slip_fixes.spec()}" if slip_fixes.spec() else "")
                  + (", interior regions on" if interior_regions.ENABLED else "")))

    # =========================================================
    # PHASE 1: Setup Environment
    # =========================================================
    print("\n--- Phase 1: Environment Setup ---")
    if not oracle_phases and (goal_kind != 'holding' or st.setup.target_name is None):
        raise ValueError("oracle_phases=False needs goal_kind 'holding' "
                         "and a target_name")
    if env is None:
        env = BoxelTestEnv(gui=gui, scene_config=scene_config)
    # --truth-tripwire: from here on every read of simulator truth is judged
    # by the code that makes it (off: nothing is wrapped).
    from world import own_eye as _own_eye
    truth_tripwire.arm(env, getattr(args, 'truth_tripwire', 'off'),
                       own_segmentation=_own_eye.uses_own(env))

    build_world(st, env)

    first_observation(st, env)

    build_registry(st, env, overlay_bodies)

    if choose_target_and_goal(st, env) is EARLY_FALSE:
        truth_tripwire.disarm()
        return False

    map_blockers_and_bodies(st, env)

    arm_observers(st, env)

    build_planner(st, env, slip_fixes, args)

    # Review round 2 (2026-09-19): the export runs the same _build_init
    # as the first plan, and under --sense-gate strict that raycasts the
    # plan client — pose it from the belief first, exactly as the loop
    # does before every plan(), so the artefact is the planner's init.
    env.sync_to_plan_client(registry=st.setup.registry)
    _refresh_plan_ids(st, env)
    if stop_before_planning:
        # #P4 B3(c): B2's deliverable stops here, before any plan() call
        # (and before the problem export, which runs _build_init).
        print("\n  stop_before_planning: returning after the first "
              "plan-twin sync")
        close_episode(st, env)
        return None
    export_initial_problem(st)
    arm_observe_views(st, env)

    start_loop(st)

    initial_home_readback(st)

    # #P1 F29 (2026-09-18): a holding goal ends when the target IS HELD,
    # not when the belief says "found".  A sense that finds the target
    # sets belief.target_found_in before the pick runs (mark_sensed), so
    # a pick that then failed — post-lift grip loss, F8 — used to end the
    # loop at once and the run died physics_mismatch instead of
    # re-planning the pick the audit-#76 registration exists for (A/B
    # seeds 112 and 117, both arms).  _loop_done reads the dispatcher's
    # own held state: the planned name of a pick whose grip the pads
    # verified (set only there, cleared on every release/loss path); the
    # belief keeps target_found_in as the record of WHERE the target was
    # found.

    while not _loop_done(st):
        if plan_or_stop(st, env, execution):
            break

        if dead_end_reboxelize(st, env):
            continue

        if no_plan_ends_episode(st):
            break

        if execute_plan(st, env):
            break

    judge_success(st, env)

    report_episode(st, execution)

    close_episode(st, env)
    return st.ending.success


if __name__ == "__main__":
    # CLI interface supporting four scene presets:
    #   default     — hand-crafted scene with cubes (deterministic)
    #   mixed       — diverse shapes, seeded for reproducibility
    #   scalability — random placement with configurable counts,
    #                 used for batch evaluation across many seeds
    #   stack       — N identical cubes, no occluders (audit #30)
    # Argparse + post-parse validation lives in run_logger.py.
    args = parse_pipeline_args()
    # --eye-start-tilt (Hani, 1 Dec 2026): the start view's tilt in degrees,
    # turned into the joints --eye-start-joints would give (sensing/start_tilt.py).
    if getattr(args, 'eye_start_tilt', None) is not None:
        from sensing import start_tilt
        start_tilt.apply(args)

    # Audit #9: seed every process-global RNG from --seed so two runs
    # with the same seed are bit-identical end-to-end (target choice,
    # PDDL init shuffle, IK joint sampling, RRT goal bias, path-smoothing
    # pivots, placement-offset shuffle).  Scene placement uses local
    # np.random.RandomState(seed) and is unaffected; this hook only
    # tames the *global* random / np.random calls.  FastDownward's
    # internal tie-breaking RNG (random_seed=-1 in the vendored
    # PDDLStream) is NOT overridden — same noise affects every approach
    # at the same seed, so approach-vs-baseline averaging stays valid.
    random.seed(args.seed)
    np.random.seed(args.seed)

    # The page beside our own window (gui_page.py; Hani, 2026-11-22), only
    # when the run asks for it and opens a window.  Started here, before
    # the scene is built, so that a browser finds it while the run starts
    # up; BoxelTestEnv asks gui_page.active() when it opens the window and
    # then leaves PyBullet's own panels off.  Display only: the page reads
    # the console and gets copies of the camera's renders, nothing more.
    if getattr(args, 'gui_page', 'off') == 'on' and not args.no_gui:
        from console import gui_page
        _page = gui_page.start(console=console_ui)
        if _page is not None:
            _line = f"the page of this run: {_page.url}"
            console_ui.startup(_line) if console_ui.installed() else print(_line)
        else:
            _line = (f"--gui-page on: no page, no free port for it "
                     f"({gui_page.last_error}); PyBullet's window stays as it is")
            console_ui.warn(_line) if console_ui.installed() else print(_line)

    # Lazy scene construction — each builder captures CLI args and
    # returns a SceneConfig when called, so only the selected scene
    # pays the cost of object placement computation.
    scene_builders = {
        'default': lambda: default_scene(),
        'mixed': lambda: mixed_shapes_scene(seed=args.seed),
        'scalability': lambda: scalability_scene(
            n_occluders=args.n_occluders,
            n_targets=args.n_targets,
            n_hidden=args.n_hidden,
            seed=args.seed,
        ),
        'stack': lambda: stack_scene(
            n_objects=max(args.n_objects, args.stack_height),
            seed=args.seed,
        ),
        'random-pairs': lambda: random_pairs_scene(
            n_occluders=args.n_occluders,
            extra_distractors=args.n_extra_distractors,
            seed=args.seed,
        ),
    }
    scene_cfg = scene_builders[args.scene]()
    # The eye point the scene hides its hidden targets from (world/hide_from.py):
    # fixed leaves the config as its builder made it.
    if getattr(args, 'hide_from', 'fixed') != 'fixed':
        scene_cfg.hide_from = args.hide_from
        scene_cfg.hide_from_joints = arm_eye.parse_joints(
            getattr(args, 'eye_start_joints', ''))

    # audit #49 — find-and-tray-stack is the only goal that needs the
    # tray entity; enable it on whatever scene was selected (default,
    # scalability, etc.) so the user does not have to construct a custom
    # SceneConfig just to opt the tray in.
    if args.goal == 'find-and-tray-stack':
        scene_cfg.enable_tray = True

    # Snapshot of effective CLI flags echoed into the per-run log and the
    # JSON timing summary so cross-run comparisons can group by config
    # (consumed by eval runner audit #9).  Booleans match the kwargs we
    # hand to main() rather than the inverted no_* arg names for readability.
    # For ``random-pairs`` the per-axis counts (occluders/targets/hidden)
    # are derived from the randomized pair draw inside the scene builder,
    # so we report the ACTUALLY-SPAWNED counts here rather than the unused
    # CLI defaults — otherwise the banner contradicts the scene that was
    # built (was a debugging trap when placement failed).
    effective_n_occluders = len(scene_cfg.occluders)
    effective_n_targets = len(scene_cfg.targets)
    effective_n_hidden = scene_cfg.n_hidden_targets
    run_config = {
        "scene":        args.scene,
        "n_occluders":  effective_n_occluders,
        # --n-occluders as asked: a count, or the range the count above was
        # drawn from (world_scenes.occluder_count); written always.
        "n_occluders_range": getattr(args, 'n_occluders_range', str(args.n_occluders)),
        "n_targets":    effective_n_targets,
        "n_hidden":     effective_n_hidden,
        "n_extra_distractors": args.n_extra_distractors,
        "n_objects":    args.n_objects,
        "seed":         args.seed,
        "goal":         args.goal,
        "stack_height": args.stack_height,
        "unit_costs":   args.unit_costs,
        "planner":      args.planner,
        "sense_gate":   args.sense_gate,
        "corridor_test": args.corridor_test,
        "m8": args.m8, "m9": args.m9, "m10": args.m10,
        "look": look_domain.mode_of(getattr(args, 'look', 'off')),      # path 9; written always
        "pick_blockers": getattr(args, 'pick_blockers', 'off'),         # PLAN_BLOCKED_PICK.md Part A; written always
        "pick_aperture_from_pose": args.pick_aperture_from_pose,
        # The pick fixes A to D (pose_belief.PICK_FIXES); written always.
        "grasp_width_outline": getattr(args, 'grasp_width_outline', 'off'),
        "grasp_fit_first": getattr(args, 'grasp_fit_first', 'off'),
        "grasp_aim_fitted": getattr(args, 'grasp_aim_fitted', 'off'),
        "fitted_size_uncapped": getattr(args, 'fitted_size_uncapped', 'off'),
        "grip_squeeze_mm": getattr(args, 'grip_squeeze_mm', '0.5'),
        "save_screenshots": getattr(args, 'save_screenshots', 'off'),   # BF#50
        "sense_over_region": getattr(args, 'sense_over_region', 'on'),  # BF#52
        "m7": getattr(args, 'm7', 'on'),                                # M7, TB-46
        "pick_arrival_check": getattr(args, 'pick_arrival_check', 'on'),   # execution.PICK_ARRIVAL_CHECK
        "search_effort_weight": getattr(args, 'search_effort_weight', '1'),          # BF#53
        "search_initial_complexity": getattr(args, 'search_initial_complexity', 3),  # BF#53
        "slip_fixes": slip_fixes.resolve(getattr(args, 'slip_fixes', '')),            # BF#59, BF#62
        "search_sample_ratio": getattr(args, 'search_sample_ratio', None),
        "path_check_step": getattr(args, 'path_check_step', None),
        "path_check_diag": bool(getattr(args, 'path_check_diag', False)),
        "baseline":     args.baseline,
        "uniform_cell_size": args.uniform_cell_size,
        "min_boxel_size": args.min_boxel_size,  # audit #77 step 2
        "gui":          not args.no_gui,
        "boxel_viz":    not args.no_boxel_viz,
        "show_free":    args.show_free,
        "log_level":    args.log_level,
    }
    # Every switch is in every record, at its default too (a record never
    # leaves a reader to guess a default).  A record from before this rule has
    # no look, eye or gui_page key where they were off, fixed and off, and no
    # interior_regions or eye_start_joints key where they were off and empty:
    # a reader takes a missing key as that value.
    run_config["eye"] = getattr(args, 'eye', 'fixed')                    # path 9
    run_config["hide_from"] = getattr(scene_cfg, 'hide_from', 'fixed')   # world/hide_from.py
    # "on" says the page ran: asked for and a window to stand beside.
    run_config["gui_page"] = ("on" if getattr(args, 'gui_page', 'off') == 'on'
                              and not args.no_gui else "off")
    # The region under a cover, and the arm's start configuration as typed
    # (empty: the default start, sensing/arm_eye.py).
    run_config["interior_regions"] = getattr(args, 'interior_regions', 'off')
    run_config["grid_scope"] = getattr(args, 'grid_scope', 'free')        # Hani 8 Dec
    if getattr(args, 'grid_cell_cm', None) is not None:                   # Hani 10 Dec; absent when unset
        run_config["grid_cell_cm"] = float(args.grid_cell_cm)
    if getattr(args, 'grid_hidden_rule', 'any') != 'any':                  # Hani 11 Dec; absent when any
        run_config["grid_hidden_rule"] = args.grid_hidden_rule
    if getattr(args, 'grid_height', 'tallest') != 'tallest':               # Hani 13 Dec; absent when tallest
        run_config["grid_height"] = args.grid_height
    if getattr(args, 'grid_look', 'cell') != 'cell':                      # Hani 11 Dec; absent for cell
        run_config["grid_look"] = args.grid_look
    if getattr(args, 'grid_merge', 'off') == 'on':                         # Hani 12 Dec, voxbox; absent when off
        run_config["grid_merge"] = "on"
    from world import world_placement as _wp                               # Hani 8 Dec: crowded scenes
    run_config["object_spacing_m"] = _wp.OBJECT_SPACING_M
    run_config["scene_scale"] = _wp.SCENE_SCALE                            # Hani 8 Dec: smaller blocks
    run_config["block_layout"] = _wp.BLOCK_LAYOUT                          # Hani 11 Dec: SB_BLOCK_LAYOUT
    run_config["eye_start_joints"] = getattr(args, 'eye_start_joints', '')
    # --eye-start-tilt, only when given (the joints above are its joints).
    if getattr(args, 'eye_start_tilt', None) is not None:
        run_config["eye_start_tilt"] = args.eye_start_tilt
    # BF#78: the run's pick contact floor in mm, the value main() sets: the one
    # given, or not given the default (execution._FINGER_TIP_DEPTH).
    from acting import execution as _execution
    _pick_floor_mm = getattr(args, 'pick_floor_mm', None)
    run_config["pick_floor_mm"] = (round(_execution._FINGER_TIP_DEPTH * 1000.0, 3)
                                   if _pick_floor_mm is None else float(_pick_floor_mm))
    run_config["seen_rule"] = getattr(args, 'seen_rule', 'off')   # 'off' is written too
    run_config["lw1"] = lw1_domain.lw1_form_of(getattr(args, 'lw1', 'off'))   # Plan A; 'off' is written too
    run_config["task_search"] = getattr(args, 'task_search', 'off')   # Plan B; 'off' is written too
    run_config["depth_noise"] = getattr(args, 'depth_noise', 'off')
    run_config["truth_tripwire"] = getattr(args, 'truth_tripwire', 'off')   # console/truth_tripwire.py

    # RunLogger captures all artefacts (PDDL files, boxel data, logs)
    # regardless of console verbosity for post-mortem analysis.
    # Placement pre-flight (audit #68 follow-up; SEED RETRY REMOVED
    # 2026-08-23 per user directive — no re-rolling of any kind, pinned
    # or auto seed).  We probe scene construction headlessly (DIRECT
    # mode) BEFORE the GUI is opened; a seed whose scene is unbuildable
    # or structurally unwinnable FAILS LOUD here, once, so the GUI never
    # flashes and the seed on the command line is always the seed that
    # ran.  Scene construction is deterministic in scene_cfg.seed, so
    # the pre-flight verifies the EXACT scene the real run will build a
    # moment later.  Consequence for eval sweeps: cells on such seeds
    # fail outright — seed lists must be pre-vetted or these count as
    # scene failures (see the PAPER_AUDIT.txt seed-retry-removal note).
    try:
        probe_env = BoxelTestEnv(gui=False, scene_config=scene_cfg)
        # find-and-tray-stack needs a scene with a cube placed behind a
        # block and two cubes in all (tray_stack_preflight); without them
        # the task has nothing to work with.  This is goal FORMATION, not a winnability judgement; it is
        # refused here instead of letting main() abort later with no
        # timing_summary (exit_reason "no_summary").
        if args.goal == 'find-and-tray-stack':
            msg = tray_stack_preflight(scene_cfg)
            if msg is not None:
                probe_env.close()
                raise RuntimeError(msg)
        # F5 SENSABLE-GUARANTEE GUARDRAIL REMOVED 2026-08-23 (user
        # directive: "everything is winnable").  It used to reject any
        # scene whose oracle-hidden target sat outside every
        # sense-hittable shadow fragment, on the premise that fragment
        # containment is the ONLY route to discovery.  That premise is
        # false: a target sensing cannot reach is still discoverable by
        # LOOKING once its occluders are gone — the render sees it
        # directly.  Seed 999 is the counter-example (user GUI,
        # 2026-08-23): blue sits squarely behind red from the camera,
        # and the run the guardrail used to forbid cleared every
        # occluder cleanly (run 13-25-19).  What that run exposed is a
        # REAL DEFECT the guardrail was hiding — the pipeline never
        # re-detects newly visible objects, so blue stayed unknown even
        # in plain view (F20 in PAPER_AUDIT.txt).  Rejecting those
        # scenes suppressed the bug report; running them produces it.
        # No winnability gate remains: the pre-flight vets scene
        # CONSTRUCTIBILITY only (plus the tray-stack role split above,
        # which is goal formation).
        probe_env.close()
    except RuntimeError as e:
        # SEED RETRY REMOVED (2026-08-23, user directive): there is no
        # re-roll of any kind.  A rejection ("Could not place", the
        # "audit #70" reach assert, or the tray-stack role split)
        # classifies the seed loudly and aborts before any GUI opens —
        # the seed on the command line is always the seed that ran, or
        # the run did not happen.
        print(f"[pre-flight] seed {scene_cfg.seed} rejected: {e}",
              file=sys.stderr)
        raise

    # Single real-pipeline run with the validated scene_cfg.
    logger = RunLogger(verbosity=args.log_level)
    crash = None
    try:
        success = main(
            gui=not args.no_gui,
            run_logger=logger,
            scene_config=scene_cfg,
            draw_boxel_overlays=not args.no_boxel_viz,
            show_free=args.show_free,
            goal_kind=args.goal,
            stack_height=args.stack_height,
            unit_costs=args.unit_costs,
            baseline=args.baseline,
            uniform_cell_size=args.uniform_cell_size,
            min_boxel_size=args.min_boxel_size,  # audit #77 step 2
            run_config=run_config,
            telemetry_enabled=args.telemetry,       # #P1 F17
            telemetry_period=args.telemetry_period,
            telemetry_heartbeat=args.telemetry_heartbeat,
            # --setup-only: no planning, the window held to look at the boxels.
            stop_before_planning=args.setup_only,
            gui_hold_s=1800.0 if args.setup_only else 4.0,
        )
    except Exception:
        # C-01: an exception out of main() is a crash, not a failed
        # episode, so it ends with an exit code of its own (below).
        # Ctrl-C and SystemExit are not caught: they end as before.
        crash = sys.exc_info()
    finally:
        # #P1 F17: flush the final action summary before the log file
        # closes; a no-op when telemetry was never armed.
        telemetry.disable()
        world_eye.disable()
        logger.close()
    if crash is not None:
        # Shown as before, by the same hook and after the clean-up above:
        # the console's "Crashed:" line and the traceback on stderr.
        # Then exit 70, a code nothing else here uses (0 success, 1 a
        # failed episode or a pre-flight rejection, 2 no numpy or a bad
        # command line, 130 Ctrl-C); eval_runner files it as crash_exit70.
        sys.excepthook(*crash)
        console_ui.finish(70)
    # sys.exit, except that with the console installed the process ends
    # right after the flush: pybullet's GUI teardown segfaults at
    # interpreter exit (bash's 'Segmentation fault' line under the console).
    console_ui.finish(0 if success else 1)
