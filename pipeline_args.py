"""The pipeline's command line: its flags and the rules applied after parsing.

``run_logger`` imports ``parse_pipeline_args`` from this module and keeps
the name importable from there.  The flags keep the order they are added
in: argparse prints ``--help`` in that order and resolves a shortened flag
against all of them.

The flags by group, in the order they are added (their defaults and
meanings are in the help text):

    display and console     --no-gui  --no-boxel-viz  --show-free  --log-level
    scene                   --scene  --n-occluders  --n-targets  --n-hidden
                            --n-extra-distractors  --n-objects  --seed
    goal                    --goal  --stack-height  --allow-unwinnable
    planner model and       --unit-costs  --corridor-test  --path-check-diag
      motion checks         --path-check-step  --search-sample-ratio
                            --sense-gate
    M8 to M10               --m8  --m9  --m10  --pick-aperture-from-pose
                            --grasp-width-outline  --grasp-fit-first
                            --grasp-aim-fitted  --fitted-size-uncapped
                            --sense-over-region
                            --pick-arrival-check
    look, LW1's model, eye, --look  --lw1  --eye  --eye-start-joints
      interior regions, M7  --pick-blockers  --interior-regions  --m7
    optimistic search       --search-effort-weight  --search-initial-complexity
    die-slip fixes,         --slip-fixes  --grip-squeeze-mm  --save-screenshots
      squeeze, screenshots
    pick floor              --pick-floor-mm
    seen rule               --seen-rule
    the page beside our     --gui-page
      own window
    FastDownward's search   --planner
    Plan B's search         --task-search
    free space and the      --baseline  --grid-scope  --grid-cell-cm
      camera's segmentation --grid-hidden-rule  --grid-merge  --grid-xy
                            --depth-noise  --truth-tripwire
                            --uniform-cell-size  --min-boxel-size  --grid-look
    telemetry and counts    --telemetry  --no-telemetry  --world-counts
                            --telemetry-period  --telemetry-heartbeat
    time limit              --max-plan-time

The rules applied to the parsed arguments, one function each, in call order:

  _promote_default_scene_for_counts  holding with a count flag: scalability
  _check_n_hidden                    what the hidden count needs, and its cap
  _apply_random_pairs_rules          random-pairs errors, auto seed, distractor
  _default_scene_for_stack_goal      stack goal on the default scene: stack
  _check_pick_blockers               --pick-blockers on needs --look boxel
  _check_grasp_fixes                 pick fixes A and C unset: top (A2) and on with
                                     --m9 on, else off; A and C need --m9 on, B
                                     --m8 and --m9
  _check_lw1                         --lw1 literals|fluents needs --pick-blockers off
"""

import argparse
import random
import sys


# ---------------------------------------------------------------------------
# Pipeline CLI argument parsing (extracted from test_full_pipeline.py
# 2026-05-05).  Lives here rather than in test_full_pipeline.py so the
# entry-point block stays short; the scene-builder dispatch and main()
# call remain in the orchestrator.
# ---------------------------------------------------------------------------
# Moved from run_logger.py (readable migration P8): "here" now means this file.


def _floor_mm(text):
    """--pick-floor-mm: a number of millimetres, 0 or more (not nan or inf)."""
    value = float(text)
    if not 0.0 <= value < float('inf'):
        raise argparse.ArgumentTypeError(
            f"{text!r} is not a floor: give a number of millimetres, 0 or more")
    return value


def parse_pipeline_args(argv=None):
    """Parse the pipeline CLI args and return the validated Namespace.

    Performs post-parse validation (scene auto-promotion under
    --n-hidden / --goal stack, --n-hidden vs --n-occluders/--n-targets
    sanity checks).  ``parser.error`` exits the process on bad input.
    """
    parser = argparse.ArgumentParser(description='Full PDDLStream Pipeline with Replanning')
    # Flags of the display and the console.
    parser.add_argument('--no-gui', action='store_true', help='Run without GUI')
    parser.add_argument(
        '--no-boxel-viz',
        action='store_true',
        help='Keep PyBullet GUI but skip drawing boxel AABBs/labels (debug clutter)',
    )
    parser.add_argument(
        '--show-free',
        action='store_true',
        help='Include free-space boxels in the visualisation overlay',
    )
    parser.add_argument(
        '--setup-only',
        action='store_true',
        help='Build the scene and the boxels, draw them, and stop before any '
             'planning; with the GUI the window stays open for 30 minutes',
    )
    parser.add_argument('--log-level',
                        choices=['smart', 'normal', 'quiet', 'verbose'],
                        default='smart',
                        help='Console verbosity. "smart" (default) shows the '
                             'curated console (header, planner calls, actions '
                             'with outcomes, sense results, warnings, summary) '
                             'and sends the raw stdout and stderr of the whole '
                             'process to <run_dir>/console_debug.log. "normal", '
                             '"quiet", and "verbose" leave stdout untouched. '
                             'The log file always captures everything.')
    # Flags of the scene.
    parser.add_argument('--scene', choices=['default', 'mixed',
                                            'scalability', 'stack',
                                            'random-pairs'],
                        default='default',
                        help='Scene preset: default (original cubes), mixed (diverse '
                             'shapes), scalability (random for evaluation), '
                             'stack (N identical cubes, no occluders), '
                             'random-pairs (audit #68 — fixed --n-occluders, '
                             'hidden count drawn uniformly from [1, --n-occluders] '
                             'per seed).')
    parser.add_argument('--n-occluders', type=str, default=None,
                        help='Number of occluders: a count N, or for '
                             'random-pairs a range LO-HI drawn per instance, '
                             'both ends included (world_scenes.occluder_count). '
                             'Default: random-pairs 1-4 (Hani 2026-12-06), '
                             'scalability 3. Every target gets a colour no '
                             'other object has, so at most 11 targets fit '
                             'beside occluders, 12 without (--n-targets; for '
                             'random-pairs the drawn hidden count plus '
                             '--n-extra-distractors); more stop the run with '
                             'a ValueError.')
    parser.add_argument('--n-targets', type=int, default=4,
                        help='Number of targets (scalability scene only)')
    parser.add_argument('--n-hidden', type=int, default=0,
                        help='Number of targets that must be hidden from '
                             'the camera at spawn time (scalability + '
                             'holding only, audit #29). 0 = no guarantee '
                             '(emergent from RNG). Capped at --n-targets. '
                             'Requires --n-occluders >= 1.')
    parser.add_argument('--n-extra-distractors', type=int, default=0,
                        help='Visible (non-hidden) distractor targets added '
                             'on top of the K hidden targets in --scene '
                             'random-pairs (audit #68). Default 0.')
    parser.add_argument('--n-objects', type=int, default=3,
                        help='Number of cubes for the stack scene '
                             '(must be >= --stack-height)')
    parser.add_argument('--seed', type=int, default=0,
                        help='Random seed (scalability/mixed/stack scenes). '
                             'Note: --n-hidden > 0 may nudge the seed on '
                             'retry if placement fails; the effective seed '
                             'is logged in run_config.')
    # Flags of the goal.
    parser.add_argument(
        '--goal',
        choices=['holding', 'stack', 'find-and-tray-stack'],
        default='holding',
        help="Goal kind. 'holding' picks the (hidden or visible) target; "
             "'stack' builds a randomised tower of cubes (audit #30); "
             "'find-and-tray-stack' senses every target then stacks them "
             "on a tray (audit #49 — auto-enables the tray entity; "
             "--stack-height ignored, every spawned target is included).",
    )
    parser.add_argument(
        '--stack-height',
        type=int,
        default=2,
        help='Stack tower height in cubes (>= 2). Only used with '
             '--goal stack. Defaults to 2 (one stacking action).',
    )
    parser.add_argument(
        '--allow-unwinnable',
        action='store_true',
        help='No effect; kept so that command lines that pass it still '
             'parse.  The pre-flight refuses only a scene it cannot build '
             'and a find-and-tray-stack scene that places no cube behind '
             'a block or fewer than two cubes; neither can run.',
    )
    # Flags of the planner model and the motion checks.
    parser.add_argument(
        '--unit-costs',
        action='store_true',
        help='Pass unit_costs=True to PDDLStream solve(): override the '
             'domain numeric (increase (total-cost) ...) effects so every '
             'action is cost 1. Default off keeps the domain costs '
             '(place_hiding=2, stack=3, others=1; see THESIS_NOTES section '
             '17); unit costs therefore also disable the F31 hiding-'
             'placement penalty and the place-before-stack preference. Useful '
             'for evaluation sweeps that compare planner behaviour with '
             'and without the stack-cost bias.',
    )
    parser.add_argument(
        '--corridor-test', choices=['cell+object', 'object'],
        default='cell+object',
        help='F32 (2026-09-19): how placement-blocking corridor facts are '
             'tested. cell+object (default, F11): the free cell\'s own AABB '
             'at the census margin plus per-object virtual boxes at the '
             'looser margin. object: virtual boxes only, the volume the '
             'census will actually see after the place (a coarse merged '
             'cell no longer blocks a corridor its centre placement would '
             'not). A/B decides.')
    parser.add_argument(
        '--path-check-diag', action='store_true',
        help='F18 (2026-09-20): report, for every trajectory the motion '
             'stream yields, how many INTERIOR segments of it pass only '
             'with the gripper relaxed — the residual left by growing '
             'the RRT with the relaxed rule applied per edge. Off by '
             'default because it costs a strict check per segment of '
             'every sampled trajectory, most of which are never '
             'executed.')
    parser.add_argument(
        '--path-check-step', type=float, default=None,
        help='F18 (2026-09-20): the resolution of every motion-plan '
             'collision check, in radians of the largest-moving joint '
             'between consecutive samples along an edge. DEFAULT 0 = a '
             'fixed 8 samples per edge, whatever its length. Pass 0.0286 '
             '(0.2/7, what an RRT edge already gets) for the finer check: '
             'it is the sounder test, since 8 samples cannot certify a '
             '63 cm end-effector sweep, but the A/B measured more and '
             'larger bystander disturbances with it on, at equal success '
             'and planning time, so it is not the default.')
    parser.add_argument(
        '--search-sample-ratio', type=float, default=None,
        help='F7 remedy 3 (2026-09-19): the sampling-to-search budget '
             'ratio pddlstream\'s adaptive loop uses per iteration. The '
             'pipeline default is 0.25 (planner.SEARCH_SAMPLE_RATIO); the '
             'library default is 1.0, which busy-waits the full budget on '
             'bindings that are standing by, so one unbindable skeleton '
             'doubles the wall clock every iteration. Pass 1.0 to A/B the '
             'library behaviour on the same code.')
    parser.add_argument(
        '--sense-gate', choices=['off', 'strict'], default='off',
        help='F6 (2026-09-19): what (boxel_fits ?o ?shadow) means for the '
             'sense action. off (default): every view-clear fragment is '
             'sensable (a0e536b behaviour). strict: only fragments in which '
             'a target-class box can rest fully occluded (dense hideability '
             'test, streams.test_target_can_hide_in_shadow). A/B decides '
             'the default for CB#113.')
    # Flags of M8 to M10.
    # M8-M10 (PLAN_P4_POSE_GRASP_SAMPLERS.md, P4.5 model tweaks): each
    # behind its own switch, default ON by the Q-F decision (BF#34); off
    # gives the pipeline without them (the BEFORE arm).
    parser.add_argument(
        '--m8', choices=['off', 'on'], default='on',
        help='M8: pose-gated pick, view-clear sense configurations and the '
             'wrist-camera observe action (loads the generated domain '
             'pddl/domain_pddlstream_m8.pddl).')
    parser.add_argument(
        '--m9', choices=['off', 'on'], default='on',
        help='M9: object-fitted grasps (yaw and extents of the top-face '
             'rectangle) instead of the AABB grasp candidates.')
    parser.add_argument(
        '--m10', choices=['off', 'on'], default='on',
        help='M10: a failed pick that touched the target makes its pose '
             'unknown (no in-action retry).')
    parser.add_argument(
        '--pick-aperture-from-pose', choices=['off', 'on'], default='on',
        help="M8's aperture rule: open the pads to the pinch half-width "
             "plus pose_radius plus 8 mm (capped at the finger limit).")
    # The pick fixes of the box audit (tracks/shadows/pick_size_audit; Hani,
    # 2026-12-03, "okay go"), one switch each (pose_belief.PICK_FIXES).  A
    # is top (A2) by default with --m9 on and off with --m9 off, Hani's
    # choice after their paired runs (2026-12-04, "A2 top band, switch it
    # on"): _check_grasp_fixes sets it.  C is on by default with --m9 on and
    # off with --m9 off, his choice of the same day (decision card, "On",
    # after seed 158 of the blocked-pick runs: a cup placed out of view was
    # picked again at its old fitted centre, 123 mm off), set by the same
    # function.  B and D are OFF by default; A's value on (the whole outline)
    # is asked for by name.
    parser.add_argument(
        '--grasp-width-outline', choices=['off', 'on', 'top'], default=None,
        help='Pick fix A: size the pinch on the body outline (the hull of '
             'every body pixel of the latest complete fitted view, along '
             'the pads) instead of the wider of the fitted rectangle and '
             'the registry box (Q-H (a)).  top (A2): the outline only of '
             'the pixels in the band the pads can touch, the top 16.25 mm.  '
             'Default: top with --m9 on, else off.')
    parser.add_argument(
        '--grasp-fit-first', choices=['off', 'on'], default='off',
        help='Pick fix B: a body with no fitted pose is not picked from its '
             'box until one complete wrist view since it last moved; then '
             'the box sizes the pick (logged).  Needs --m8 on and --m9 on.')
    parser.add_argument(
        '--grasp-aim-fitted', choices=['off', 'on'], default=None,
        help='Pick fix C: the reach check, the blocked-pick descent and the '
             'pick aim at one point, the fitted centre, kept fresh at every '
             'box write (the box centre for a body without one).  Default: '
             'on with --m9 on, else off.')
    parser.add_argument(
        '--fitted-size-uncapped', choices=['off', 'on'], default='off',
        help='Pick fix D: store the fused top-face rectangle as measured, '
             'not cut at the 76 mm grip limit.')
    # BF#52 (2026-10-30): with M8 on, the fixed eye senses a region from the
    # target's pick configuration over it when the arm there keeps out of
    # the view (static facts, pddlstream_planner.over_region_facts), and the
    # pick follows without a move; off: every sense returns the arm to a C1
    # spot as before (the A/B against Hani's 18:09 baseline).  Back on the
    # branch after BF#57 for Hani's own test.
    parser.add_argument(
        '--sense-over-region', choices=['off', 'on'], default='on',
        help="BF#52: sense from the target's pick configuration over the "
             "region when the arm there does not block the eye's view, then "
             'pick from there (on), or return to a static view spot before '
             'every sense as before (off).')
    # The pick's arrival check (acting/execution.py, PICK_ARRIVAL_CHECK);
    # main() sets the module value from it every run.
    parser.add_argument(
        '--pick-arrival-check', choices=['off', 'on'], default='on',
        help="on (the default): a pick whose hand, by the arm's own joint "
             "readings, ends farther from its grip pose after the descent "
             "than half the object's estimated width plus "
             "execution.PICK_ARRIVAL_MARGIN_M fails before the fingers close, "
             "as a failed grip check fails it (the hand opens; a second try "
             "where one is allowed, else the replan of a failed pick).  off: "
             "the pick without the check.")
    # Flags of the look, the eye, interior regions and M7.
    # Path 9 (BF#68, tracks/look): the robot searches with one look action
    # (look_domain.py, look_action.py).  boxel: the look from a free-space
    # boxel (look_views.py), the default; centred: the reference look that
    # uses no boxel model (the camera straight over the object the look is
    # about).  `on` means boxel.  A run without the look cannot be started.
    parser.add_argument(
        '--look', choices=['on', 'boxel', 'centred'], default='boxel',
        help="Path 9: the look action: boxel (a free-space boxel, the "
             "generated domain pddl/domain_pddlstream_look.pddl; the default; "
             "`on` is the same) or centred (the object-centred look, "
             "pddl/domain_pddlstream_look_centred.pddl).")
    # Plan A of the arm "Boxels + LW1's planning model" (tracks/lw1boxels,
    # Hani R10, R28): the boxel look planned with LW1's planning model
    # (Bonet and Geffner, AAAI 2014), written by hand as PDDL; no LW1 code
    # runs.  off, the default, is arm R: its domain file, its init and its
    # executor are what they were.  literals: real knowledge literals K_at and
    # Kn_at, the arm's default form (Hani R46, R48).  fluents: the same model
    # with arm R's two fluents (Hani R47).  A form with --pick-blockers on
    # (the default with the boxel look) is refused by _check_lw1: the two LW1
    # texts carry no pick-blocker delta.
    parser.add_argument(
        '--lw1', choices=['off', 'literals', 'fluents'], default='off',
        help="Plan A: plan the boxel look with LW1's planning model, written "
             "by hand as PDDL (look_none, and LW1's two rules as plan steps "
             "that are not executed): literals (real knowledge literals, "
             "pddl/domain_pddlstream_look_lw1_literals.pddl) or fluents (arm "
             "R's two fluents, pddl/domain_pddlstream_look_lw1_fluents.pddl); "
             "needs --look boxel and --pick-blockers off.  off (the default) "
             "is arm R, unchanged.")
    # Path 9, the arm camera only (tracks/look/ARM_ONLY_DESIGN.md): every
    # image comes from the arm camera, the first one at the start
    # configuration, which is q_home.  It is the only camera; the option
    # stays so that a command that names it still parses.
    # Since 12 Dec 2026 the option also takes fixed, the thesis camera setup:
    # the table's fixed camera as the run's only camera (the help below).
    parser.add_argument(
        '--eye', choices=['arm', 'fixed'], default='arm',
        help="Path 9: the camera.  arm (default): the arm camera (the first "
             "image at the start configuration).  fixed (Hani 12 Dec 2026, the "
             "thesis camera setup): the table's fixed overview camera is the "
             "only camera; every look is its image, so a hidden region is "
             "seen only once the block in front of it stands somewhere else; "
             "the hand camera renders nothing.  Needs --look boxel.")
    parser.add_argument(
        '--eye-start-joints', default='',
        help="Path 9, --eye arm: the start configuration, one angle per arm "
             "joint in radians, comma separated; it becomes q_home.  Empty: "
             "the caller's home joints (find_dice: TAMPURA's DEFAULT_ARM_POS), "
             "else our table's start, 30 degrees below the horizon "
             "(arm_eye.TABLE_START_JOINTS).")
    parser.add_argument(
        '--eye-start-tilt', type=float, default=None,
        help="--eye arm on our table: the start view's tilt, degrees below "
             "the horizon (-10 to 90).  Without it the start is 30 "
             "(arm_eye.TABLE_START_JOINTS, Hani 1 Dec 2026).  The start "
             "configuration is TAMPURA's home with the wrist bent to this "
             "tilt, the camera aimed straight along +x and the horizon level "
             "(sensing/start_tilt.py); it takes the place of --eye-start-joints.")
    # The eye point a scene hides its hidden targets from (world/hide_from.py).
    parser.add_argument(
        '--hide-from', choices=['fixed', 'arm'], default='fixed',
        help="The eye point the scene hides its hidden targets from "
             "(scalability and random-pairs): fixed (default), the fixed "
             "overview camera, every scene as it was; arm, the arm camera at "
             "the start configuration of --eye arm, so that a run with the "
             "arm camera starts with the target out of sight.")
    # Part A of tracks/shadows/PLAN_BLOCKED_PICK.md: before every plan the
    # planner tests the hand's way down to each pick in the plan twin, and a
    # body in that way blocks the pick until a plan moves it
    # (planning/pick_blockers.py, planning/pick_domain.py).  Off by default
    # (Hani, 6 Dec 2026); on only with --look boxel: _check_pick_blockers
    # sets and checks it.
    parser.add_argument(
        '--pick-blockers', choices=['off', 'on'], default=None,
        help="Part A of the blocked-pick plan: on tests, before every plan, "
             "whether the hand's way down to a pick meets another body, and "
             "such a body blocks that pick until a plan moves it (the domain "
             "pddl/domain_pddlstream_look_pickblock.pddl; needs --look boxel); "
             "off: as before.  Default: off.")
    # BF#65 option 1 (2026-11-12; the audit's D6, model tweak M2): a hiding
    # region under an object whose class declares a cavity that holds the
    # target class (interior_regions.py), unknown until the object is moved
    # away and the space looked at.  On by default, the paper's setup; a
    # scene whose classes declare no cavity gets no such region either way.
    parser.add_argument(
        '--interior-regions', choices=['off', 'on'], default='on',
        help="BF#65 option 1 (D6, M2): the space under an object whose "
             "class declares a cavity is a hiding region, searched by "
             "moving the object away (on, the default), or no such region "
             "(off).")
    # M7 (PAPER_AUDIT M7, BF#15, TB-46): on, the default by BF#15.
    parser.add_argument(
        '--m7', choices=['off', 'on'], default='on',
        help="M7: a sense that finds a registered body again keeps its "
             "still-hidden fragments and carves the new ones against every "
             "fragment (on, the default), or drops them unrendered (off).")
    # Flags of the optimistic search.
    # BF#53 (2026-10-30), the optimistic search's settings.  pddlstream
    # weighs a stream result's effort into the search's costs only with
    # effort_weight set; without it every attempt of the adaptive loop may
    # pick a fresh unrefined alternative (seed 10's first call: 13
    # attempts, 11 s of search; with the weight 2.4 s).  The starting
    # complexity: every pick needs a grasp, a kin solution and a motion,
    # three stream levels, so the loop's levels 0 to 2 find no plan.
    # Defaults 1 and 3 since BF#53; 'off' and 0 are pddlstream's own.
    parser.add_argument(
        '--search-effort-weight', default='1',
        help="pddlstream solve(effort_weight=...): a number weighs stream "
             "effort against action cost in the optimistic search, so the "
             "search prefers results already refined (BF#53, default 1); "
             "'off' is pddlstream's default, no weighting.")
    parser.add_argument(
        '--search-initial-complexity', type=int, default=3,
        help="pddlstream solve(initial_complexity=...): the stream "
             "complexity level the adaptive loop starts at (BF#53, default "
             "3); 0 is pddlstream's default.")
    # Flags of the die-slip fixes, the squeeze and the screenshots.
    # BF#59 (the die-slip campaign): the candidate fixes' switches
    # (slip_fixes.py holds the names the fixes register; an unknown name is
    # refused before anything runs).  BF#62 (Hani, 2026-11-02): the four
    # switches of the chosen set are on unless the run says otherwise.
    parser.add_argument(
        '--slip-fixes', default='',
        help="BF#59: comma-separated names of the die-slip campaign's fixes "
             "to switch on (slip_fixes.py).  Empty: the four defaults "
             "(solver_iters, force_hold, pose_radius_keep, grasp_wrist_home; "
             "BF#62).  'none': every fix off, the base arm.  'default,x': "
             "the four and x.")
    # GF10 (PAPER_AUDIT.txt BF#38): the pick close's squeeze; 0.5 mm is the
    # default since BF#44 (Hani's GUI verdict, 2026-10-30), 3 mm was before.
    parser.add_argument(
        '--grip-squeeze-mm', type=float, default=0.5,
        help="How far inside the measured width the pick's close holds the "
             "pads, in mm: 0.5 (the default since BF#44, GF10's remedy by "
             "Q14's rule), 3 (the pipeline before it); "
             "other values are for watching only, not measured.")
    # BF#50 (user rule, 2026-10-30): sim screenshots are for debugging only,
    # so world_eye's eye_<k>_camera.png and eye_<k>_gui.png are off unless a
    # run asks for them; eye.log and eye.jsonl are written either way.
    parser.add_argument(
        '--save-screenshots', choices=['off', 'on'], default='off',
        help="Save world_eye's eye_<k>_camera.png (the robot's camera) and, "
             "under the GUI, eye_<k>_gui.png at every snapshot, in the run "
             "directory.  Debugging only; off by default (BF#50).")
    # Flag of the pick floor.
    # BF#78 (Hani, 10 Dec 2026: "lower the pick floor"): the pick's contact
    # floor, the lowest height above the table of the grasp point
    # (acting/execution.py PICK_FLOOR, set every run by main()).  Not given:
    # the default, the fingertips' reach plus 2 mm (_FINGER_TIP_DEPTH); 35 is
    # the floor before BF#78, for the paired check.  A scene that declares its
    # own floor keeps it (find_dice, D8).
    parser.add_argument(
        '--pick-floor-mm', type=_floor_mm, default=None,
        help="The pick's contact floor in mm: the grasp point goes down to "
             "5 mm below the body's top, never below this height above the "
             "table.  Not given: 13.25, the fingertips' reach below the "
             "grasp point (11.25 mm) plus 2 mm (BF#78); 35 is the floor "
             "before BF#78.  A scene that declares its own floor keeps it "
             "(find_dice: 13.2).  Other values are for watching only, not "
             "measured.")
    # Flag of the seen rule (Hani, 11 Dec 2026: "my seen rule for boels"):
    # sensing/arm_eye.py SEEN_WHEN_NO_ROOM, set every run by main().  on: at
    # the first picture a partly seen voxel the minimum keeps whole counts as
    # seen, and is taken out whole, when its part out of sight cannot hold a
    # whole cube of the scene's smallest object; off (the default): every
    # such voxel is kept whole, as before.  Ours only: main() refuses it
    # with --baseline uniform.  The run record names it.
    parser.add_argument(
        '--seen-rule', choices=['off', 'on'], default='off',
        help="The seen rule at the first picture (--eye arm, scenes that "
             "declare their smallest object): on, a partly seen voxel the "
             "minimum boxel size keeps whole counts as seen, and is taken "
             "out of the hidden regions and the first free space, when no "
             "whole cube of the scene's smallest object fits in its part "
             "out of sight; off (the default), it stays hidden whole.  "
             "Ours only: refused with --baseline uniform.")
    # The page beside our own window (gui_page.py; Hani, 2026-11-22).
    # Display only and off unless a run asks: the launcher (run boxels)
    # asks for it in a window run.
    parser.add_argument(
        '--gui-page', choices=['off', 'on'], default='off',
        help="Under the GUI: open our own window without PyBullet's own "
             "panels (its menu, tabs, Params column, white strip, status "
             "bar, grid and three camera panes) and serve a page for a "
             "browser beside it, with the console's drawing and lines and "
             "the three pictures of the robot's camera (gui_page.py; the "
             "address is printed, `run boxels` opens it).  Display only; "
             "off by default; nothing happens with --no-gui.")
    # Flag of FastDownward's search.
    parser.add_argument(
        '--planner',
        choices=['ff-astar1', 'ff-astar2', 'ff-astar', 'ff-wastar1',
                 'ff-wastar2', 'dijkstra'],
        default='ff-astar2',
        help='FastDownward search PDDLStream runs for every action-plan '
             'search (2026-09-18, audit F30). Default ff-astar2 is '
             'PDDLStream\'s own: eager weighted A* with the FF heuristic '
             'doubled (f = g + 2h), which can return a 10-action plan when '
             'a 7-action one exists (a place-then-pick detour of the same '
             'object; the plan is executed as returned, nothing edits it). '
             'ff-astar1 is the same search with w=1 (f = g + h): no '
             'detours, but seed 13 planned 12 -> 103 s and seed 999 hit a '
             '900 s cap, so it is opt-in. ff-astar is plain A*(ff) without '
             'preferred operators; dijkstra is blind, cost-optimal, slow.',
    )
    # Plan B (tracks/lw1boxels/planB): what runs the optimistic search
    # (planning/ff_seam.py); the bridge passes it only when it is not off.
    parser.add_argument(
        '--task-search', choices=['off', 'ff', 'ff-30s', 'fd-unit', 'ff+fd'],
        default='off',
        help="Plan B: off (the default) is Fast Downward as before, nothing "
             "bound; ff is FF v2.3 called as LW1 calls it, without a time "
             "limit; ff-30s the same with 30 s of CPU per search; fd-unit "
             "(Fast Downward, cost 1 in the search) and ff+fd (both engines "
             "on every search call, FF's plan returned) are diagnostics.")
    # Flags of free space.
    parser.add_argument(
        '--baseline',
        choices=['semantic', 'uniform'],
        default='semantic',
        help='Free-space discretization strategy (audit #10). "semantic" '
             '(default) is the octree + cell-merger pipeline. "uniform" '
             'replaces it with a strict static uniform 3D grid (see '
             'uniform_grid.py); only the per-cell label mutates over '
             'time, the lattice positions stay fixed across replans.',
    )
    # Hani 8 Dec 2026, after the meeting: the grid over the WHOLE workspace.
    parser.add_argument(
        '--grid-scope', choices=['free', 'all', 'cells'], default='free',
        help="With --baseline uniform: free (the default, the thesis grid) "
             "cuts only free space into cells; all puts the same lattice "
             "over the whole workspace: every hidden region (shadows, the "
             "part the first image misses) becomes the whole cells it "
             "shares volume with, one unknown region per cell, and the "
             "cells objects stand in are never free (world/uniform_grid.py). "
             "The domain is unchanged.  Refused without --baseline uniform.  "
             "cells (Hani 9 Dec) is the grid of cells only: all without the "
             "objects' own boxels.  The planner knows the cells of the "
             "lattice and nothing else, each free, occupied or unknown, each "
             "naming the blocks that stand in it; a block is in every cell "
             "it stands in.  No cell outside the workspace.  Needs --look "
             "boxel and --pick-blockers off; loads its own generated domain "
             "(planning/cells_domain.py).")
    # Hani 10 Dec 2026: the cell size of the grid of cells only as a parameter.
    parser.add_argument(
        '--grid-cell-cm', type=float, default=None,
        help="With --grid-scope cells: the cell size in cm, exactly (2, 5, 8, "
             "11, ...), never bumped up to the biggest object.  A block may "
             "then be bigger than a cell: it stands in every cell its box "
             "meets, is put down on a free cell with every cell under it "
             "seen and not taken, and may be stacked on (world/uniform_grid.py "
             "at CELL_M, planning/cells_domain.py).  Unset (the default): the "
             "automatic size, the biggest object plus 1 cm.  Refused without "
             "--grid-scope cells.")
    # Hani 11 Dec 2026: when a cell of the grid of cells only is unknown.
    parser.add_argument(
        '--grid-hidden-rule', choices=['any', '5pct', '51pct'], default='any',
        help="With --grid-scope cells: when a cell is unknown.  any (the "
             "default): when it shares volume with a hidden region.  5pct: "
             "only when more than 5 %% of its volume is hidden (the look's "
             "own share, sensing/perception.py); a cell hidden by no "
             "more counts as seen, so a target standing wholly in its hidden "
             "part is not searched (world/uniform_grid.py at HIDDEN_SHARE).  "
             "51pct (Hani 13 Dec): the same with more than 51 %%.  "
             "Refused without --grid-scope cells.")
    # Hani 13 Dec 2026: the x and y region of the grid of cells only.
    parser.add_argument(
        '--grid-xy', choices=['w', 'tampura'], default='w',
        help="With --grid-scope cells: the x and y region the grid is cut "
             "from, before the cut at the arm's flat reach.  w (the default): "
             "the table window (on the Find Die bridge its window W).  tampura "
             "(the Find Die bridge only): TAMPURA's visibility region, x from "
             "0.37 m to their table's far edge minus 5 cm, y the table's whole "
             "width (find_dice/env.py 89-100); a place stays inside the window.  "
             "tampura is refused without --grid-scope cells.")
    # Hani 11 Dec 2026: the full grid's group look, an arm of its own ("it
    # runs alongside full grid single voxel look").
    parser.add_argument(
        '--grid-look', choices=['cell', 'group'], default='cell',
        help="With --grid-scope cells: cell (the default) aims each look at "
             "one unknown cell; group aims it at a group of unknown cells "
             "that share faces, at most 20 cm in x and y, and keeps a view "
             "only when it shows every cell of the group; a cell no group "
             "view shows clear keeps the one-cell aim (sensing/look_views.py). "
             "The domain is unchanged.  Refused without --grid-scope cells.")
    # Hani 12 Dec 2026: voxbox, the cells merged (world/voxbox.py).
    parser.add_argument(
        '--grid-merge', choices=['on', 'off'], default='off',
        help="With --grid-scope cells: on is voxbox: right before every plan "
             "call the cells are merged into boxels; cells merge when they "
             "have the same type (occupancy and by whom) and the merged "
             "region is a box (world/voxbox.py).  The planner and the "
             "executor read the plan's places from the boxels; everything "
             "else runs as in the grid of cells.  off (the default): the grid "
             "of cells as it is.  Refused without --baseline uniform "
             "--grid-scope cells, and with --grid-look group.")
    # cc_segfix (Hani 10 Dec 2026): the method segments its own images.
    parser.add_argument(
        '--depth-noise', choices=['off', 'kinect'], default='off',
        help="kinect: axial noise on the executing camera's depth, sigma = "
             "1.2 mm + 1.9 mm (z - 0.4 m)^2 / m^2 (Kinect v1, Nguyen et al. "
             "2012), seeded by the scene seed.  off: noise-free (default).")
    # The truth tripwire (console/truth_tripwire.py).
    parser.add_argument(
        '--truth-tripwire', choices=['off', 'count', 'strict'], default='off',
        help="Which code reads the simulator's true state of the executing "
             "world (console/truth_tripwire.py).  count: every such read is "
             "counted by label into the run record (truth_reads).  strict: "
             "a read from code that is not declared simulator side ends the "
             "run with an error that names the file and the line, and no "
             "declared image keeps an id mask (refused for an environment "
             "that opts out of the own segmentation).  off: nothing is "
             "wrapped (default).")
    parser.add_argument(
        '--uniform-cell-size',
        type=float,
        default=0.05,
        help='Edge length of each uniform-grid cell, in metres. Only '
             'meaningful with --baseline uniform. Default 0.05 m (5 cm) '
             'matches roughly one cube footprint per cell. Range '
             '[0.02, 0.20] is sane; smaller cells inflate the cell '
             'count quadratically, larger cells overconstrain '
             '(boxel_fits) for cube placement.',
    )
    parser.add_argument(
        '--min-boxel-size',
        type=float,
        default=None,
        help='Minimum FREE-SPACE octree leaf size for the SEMANTIC '
             'baseline, in metres (audit #77). Unset (default) keeps '
             'the audit-#67 floor — semantic is clamped to the '
             'audit-#66 auto_cell (largest object AABB + 1 cm), so '
             'existing #9/#10 comparisons are unchanged. An explicit '
             'value is used RAW and may go below auto_cell, for the '
             'audit-#77 anytime sweep — lets semantic exploit adaptive '
             'partitioning at higher resolution within a fixed time '
             'budget. OBJECT / SHADOW boxels are unaffected — they '
             'remain per-object regardless of this knob.',
    )
    # Flags of telemetry and the world counts.
    parser.add_argument(
        '--telemetry',
        dest='telemetry',
        action='store_true',
        default=None,
        help='Force the #P1 F17 world telemetry recorder ON. Default: ON '
             'for headless runs, OFF under the GUI (a GUI run already '
             'shows the physics, and sampling should not tax it). The '
             'recorder writes telemetry.log / telemetry.jsonl into the run '
             'directory (every body pose, velocity, tilt, contacts, '
             'relative-to-EE offset and every arm joint at frame '
             'resolution) plus half-second heartbeats, physical events '
             '(fling, grip loss, topple, off-support, joint jump) and '
             'per-action summaries into the run log. Nothing telemetry '
             'writes ever reaches the console.',
    )
    parser.add_argument(
        '--no-telemetry',
        dest='telemetry',
        action='store_false',
        help='Force the world telemetry recorder OFF, including headless. '
             'The drop and collision counts stay (--world-counts).',
    )
    parser.add_argument(
        '--world-counts',
        dest='world_counts',
        choices=['auto', 'on', 'off'],
        default='auto',
        help='TB-22 (tracks rule 18): count drops and collisions for the '
             "run's record (drops, collisions, clean_success in "
             'timing_summary.json). auto (default) and on: on in every '
             'run, headless and under the GUI, also under --no-telemetry, '
             'as the recorder\'s counts mode (no frames, no heartbeats, no '
             'stream files). off: no counts unless the '
             'recorder itself runs; the record then says "not detected". '
             'Nothing in the pipeline reads the counts.',
    )
    parser.add_argument(
        '--telemetry-period',
        type=float,
        default=0.05,
        help='Telemetry FRAME cadence in simulated seconds (default 0.05 = '
             'every 12 steps at 240 Hz). Events force extra frames on top, '
             'so anomalies are always captured densely.',
    )
    parser.add_argument(
        '--telemetry-heartbeat',
        type=float,
        default=0.5,
        help='Cadence in simulated seconds of the compact where-is-'
             'everything dump written into the MAIN run log (default 0.5).',
    )
    # Flag of the time limit.
    parser.add_argument(
        '--max-plan-time',
        type=float,
        default=1800.0,
        help='Per-call PDDLStream max_time in seconds (audit #76 — '
             'plumbed end-to-end to planner.plan() at both the primary '
             'and safety-net call sites). Default 1800.0 keeps pre-#76 '
             'behaviour; lower values fail fast for diagnostic runs.',
    )
    args = parser.parse_args(argv)

    _promote_default_scene_for_counts(args)
    _resolve_occluder_range(args, parser)
    _check_n_hidden(args, parser)
    _apply_random_pairs_rules(args, parser, argv)
    _draw_occluder_count(args)
    _default_scene_for_stack_goal(args)
    _check_pick_blockers(args, parser)
    _check_grasp_fixes(args, parser)
    _check_lw1(args, parser)

    return args


def _resolve_occluder_range(args, parser):
    # --n-occluders is a count or a range (world_scenes.occluder_count).
    # args.n_occluders_range keeps the text as asked (the default written
    # out); args.n_occluders is the range's low end until
    # _draw_occluder_count sets the instance's count, so the >= 1 checks
    # below test every count the range can draw.  Only random-pairs draws
    # from a range; scalability refuses one (it takes a count, default 3 as
    # before); the scenes that build no random blocks (default, mixed,
    # stack) never read the count, so a launcher's range passes there.
    from world.world_scenes import OCCLUDER_RANGE_DEFAULT, parse_occluder_range
    text = args.n_occluders
    if text is None:
        text = OCCLUDER_RANGE_DEFAULT if args.scene == 'random-pairs' else '3'
    try:
        lo, hi = parse_occluder_range(text)
    except ValueError as exc:
        parser.error(str(exc))
    if lo != hi and args.scene == 'scalability':
        parser.error(f"--n-occluders {text}: a range is for --scene random-pairs "
                     f"only, not --scene scalability; give a count.")
    args.n_occluders_range = str(text).strip()
    args.n_occluders = lo


def _draw_occluder_count(args):
    # The instance's block count, after _apply_random_pairs_rules has fixed
    # the seed: drawn from the range on its own stream, or the count itself.
    from world.world_scenes import occluder_count
    if args.scene == 'random-pairs':
        args.n_occluders = occluder_count(args.n_occluders_range, args.seed)


def _promote_default_scene_for_counts(args):
    # Audit #29: --n-hidden only makes sense on the scalability scene
    # with --goal holding.  Auto-promote --scene default to scalability
    # when the user passes any of the count knobs under --goal holding
    # (mirrors the --goal stack auto-override below).  Reject clearly
    # wrong combinations early so the user sees a CLI error instead of
    # silently running a scene that cannot satisfy the request.
    _holding_counts_explicit = (
        args.n_hidden > 0
        or '--n-occluders' in sys.argv
        or '--n-targets' in sys.argv
    )
    if (args.goal == 'holding'
            and args.scene == 'default'
            and _holding_counts_explicit):
        args.scene = 'scalability'


def _check_n_hidden(args, parser):
    # The --n-hidden checks announced in _promote_default_scene_for_counts.
    if args.n_hidden > 0:
        if args.scene not in ('scalability',):
            parser.error(
                f"--n-hidden > 0 requires --scene scalability "
                f"(got --scene {args.scene}). Hidden-target guarantee "
                f"only applies to the scalability scene."
            )
        if args.goal not in ('holding', 'find-and-tray-stack'):
            parser.error(
                f"--n-hidden > 0 is only meaningful with --goal holding "
                f"or --goal find-and-tray-stack (got --goal {args.goal}). "
                f"--goal stack uses an occluder-free scene by default."
            )
        if args.n_occluders < 1:
            parser.error(
                "--n-hidden > 0 requires --n-occluders >= 1."
            )
        if args.n_hidden > args.n_targets:
            print(f"[warn] --n-hidden={args.n_hidden} > "
                  f"--n-targets={args.n_targets}; capping to "
                  f"{args.n_targets}.", file=sys.stderr)
            args.n_hidden = args.n_targets


def _apply_random_pairs_rules(args, parser, argv):
    # Audit #68: random-pairs derives n_hidden from --n-occluders
    # (hidden count is drawn uniformly from [1, --n-occluders] per
    # seed).  --n-hidden / --n-targets remain mutually exclusive — they
    # would contradict the random hidden count, and n_targets is fixed
    # by the design (= n_hidden + --n-extra-distractors).  Also draw a
    # fresh seed by default so consecutive runs differ structurally;
    # explicit --seed N keeps reproducibility.
    if args.scene == 'random-pairs':
        if args.goal not in ('holding', 'find-and-tray-stack'):
            parser.error(
                f"--scene random-pairs requires --goal holding or "
                f"--goal find-and-tray-stack (got --goal {args.goal})."
            )
        _argv_for_check = argv if argv is not None else sys.argv
        for flag in ('--n-hidden', '--n-targets'):
            if flag in _argv_for_check:
                parser.error(
                    f"{flag} is mutually exclusive with --scene "
                    f"random-pairs (hidden count is randomized in "
                    f"[1, --n-occluders] per seed; tune --n-occluders "
                    f"or --n-extra-distractors instead)."
                )
        if args.n_occluders < 1:
            parser.error(
                f"--scene random-pairs requires --n-occluders >= 1 "
                f"(got {args.n_occluders_range})."
            )
        if '--seed' not in _argv_for_check:
            args.seed = random.randint(0, 2**31 - 1)
            args.seed_auto = True  # consumed by the placement-retry layer
            print(f"[random-pairs] no --seed given; using fresh "
                  f"seed={args.seed}", file=sys.stderr)
        else:
            args.seed_auto = False

        # The find-and-tray-stack scene places one cube in the open beside
        # the hidden ones (its scene as it always was); random-pairs hides
        # every non-distractor target, so the default
        # --n-extra-distractors=0 is bumped to 1.  The goal draws its two
        # cubes from all of them (test_full_pipeline.tray_stack_pick).
        if args.goal == 'find-and-tray-stack' and args.n_extra_distractors < 1:
            print(f"[random-pairs+find-and-tray-stack] auto-bumping "
                  f"--n-extra-distractors from {args.n_extra_distractors} "
                  f"to 1: the tray task's scene places one cube in the "
                  f"open beside the hidden ones.", file=sys.stderr)
            args.n_extra_distractors = 1


def _default_scene_for_stack_goal(args):
    # When --goal stack is requested without an explicit --scene, fall
    # back to stack_scene so the spawned objects are reach-constrained
    # cubes by default.  Explicit --scene overrides this for A/B tests.
    if args.goal == 'stack' and args.scene == 'default':
        args.scene = 'stack'


def _check_pick_blockers(args, parser):
    # Part A of PLAN_BLOCKED_PICK.md: the pick-blocker domain is the boxel
    # look's domain plus its delta (look_domain.PICKBLOCK_FILE), so the
    # switch needs that look.  Unset, it is off (Hani, 6 Dec 2026: "blocked
    # pick off on main"; tracks/fdblock/run2/RESULT.md).
    if args.pick_blockers is None:
        args.pick_blockers = 'off'
    if args.pick_blockers == 'on' and args.look not in ('on', 'boxel'):
        parser.error(f"--pick-blockers on needs --look boxel (got --look "
                     f"{args.look}): the pick-blocker domain is built on the "
                     f"boxel look's domain.")


def _check_lw1(args, parser):
    # Plan A on main 1cdbad8 (the port of 6 Dec 2026).  The two texts of LW1's
    # planning model (planning/lw1_domain.py) are pinned to what the planner
    # was run with: the boxel look's text without the pick-blocker delta.
    # Since 30 Nov 2026 the boxel look runs with that delta by default
    # (_check_pick_blockers), and no LW1 text with it exists: whether the LW1
    # forms get the delta (new texts) or run with the switch off is an open
    # choice (the port's report, archive/tampura_bridge_plan_2026-12-06_numbers/
    # PORT_LW1.md), not settled here.  So a form with the switch on is
    # refused, before any scene is loaded; --lw1 off (arm R) never comes here.
    # Runs after _check_pick_blockers, which resolves an unset switch.
    lw1 = getattr(args, 'lw1', 'off')
    if lw1 != 'off' and getattr(args, 'pick_blockers', 'off') == 'on':
        parser.error(f"--lw1 {lw1} with --pick-blockers on is refused: LW1's "
                     f"planning model is written on the boxel look's domain "
                     f"without the pick-blocker delta, and no LW1 text with "
                     f"that delta exists (an open choice).  Give --pick-blockers "
                     f"off with --lw1 {lw1}.")


def _check_grasp_fixes(args, parser):
    # The pick fixes A, B and C act on fitted bodies (M9), and B holds back
    # M8's pose commit: an arm labelled "on" that cannot act would be
    # mislabelled, so those combinations are refused.  D needs nothing.
    # A's second value, top (A2), needs what on needs.  Unset, A is top with
    # --m9 on and off with --m9 off (Hani, 2026-12-04), so a run without M9
    # is not refused for a value it did not ask for.  C unset is on with
    # --m9 on and off with --m9 off by the same rule (Hani, 2026-12-04).
    if args.grasp_width_outline is None:
        args.grasp_width_outline = 'top' if args.m9 == 'on' else 'off'
    if args.grasp_aim_fitted is None:
        args.grasp_aim_fitted = 'on' if args.m9 == 'on' else 'off'
    need = [('grasp_width_outline', '--grasp-width-outline', ('m9',)),
            ('grasp_fit_first', '--grasp-fit-first', ('m8', 'm9')),
            ('grasp_aim_fitted', '--grasp-aim-fitted', ('m9',))]
    for attr, flag, switches in need:
        value = getattr(args, attr, 'off')
        if value == 'off':
            continue
        off = [s for s in switches if getattr(args, s, 'on') != 'on']
        if off:
            parser.error(f"{flag} {value} needs " + ' and '.join(f'--{s} on' for s in switches)
                         + f" (got {', '.join(f'--{s} off' for s in off)}).")
