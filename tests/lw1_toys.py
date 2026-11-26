"""Plan A, the arm "Boxels + LW1's planning model": the toy planner cases.

A helper module of tests/test_lw1_toys_literals.py and
tests/test_lw1_toys_fluents.py (pytest does not collect it).  Pure planner
runs on toy problems with dummy streams: no simulator, no robot.

THE CASES ARE THOSE OF STEP 0 of the build (the trunk's
tracks/lw1boxels/build/step0/probe_step0.py, function `cases`, run 3: 34 small
cases for form 1 and 30 for form 2, with their mutants and expectations).
They are ported here one to one: the same init facts, the same goals, the same
kin stream, the same expectation, the same order and forbid rules, the same
check (`verdict`).  A failing case is reported with its output; neither the
domain text nor the expectation is changed to make it pass (the brief's stop
rule for step 2).  The size cases of step 0 (40 and 200 Boxels) are timing
probes and are not ported.

What differs from step 0, on purpose:

  * The domain text of a case is the GENERATED FILE of the form
    (lw1_domain.LW1_FILES), the file the arm loads.  A mutant is made from
    that file with its comments stripped (tests/test_lw1_domain.py shows the
    stripped text is step 0's), by the same exact replacements as in step 0.
  * The solve call.  Step 0 ran PDDLStream's defaults and a second setting
    with three of the pipeline's arguments.  Here every case runs with the
    arguments PDDLStreamPlanner.plan passes to solve() in an episode with the
    default flags (pipeline_solve_kwargs): algorithm adaptive, the planner,
    unit_costs, search_sample_ratio, effort_weight and initial_complexity.

Added to step 0's cases (the brief, step 2): a pose look of a registered body
that is possible only after a pick and a place of the body that blocks it, so
that look_blocked reads the "known at" facts a plan itself writes; and the
same toys on arm R's own text ("switch off leaves R untouched").
"""
import os
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from planning import look_domain  # noqa: E402
from planning import lw1_domain  # noqa: E402

PDDLSTREAM = Path(os.environ.get('PDDLSTREAM_PATH', str(ROOT.parent / 'pddlstream_lib')))
needs_solver = pytest.mark.skipif(not (PDDLSTREAM / 'downward' / 'builds').is_dir(),
                                  reason="FastDownward is not built")

STREAM_TEXT = (ROOT / 'pddl' / 'stream.pddl').read_text(encoding='utf-8')
R_TEXT = look_domain.read(look_domain.GENERATED_FILE)
FORMS = ('literals', 'fluents')
DEDUCE = ('deduce_at_by_elimination', 'deduce_not_elsewhere')
POSE = ('obj_pose_known', 'target')
MAX_TIME = 45                    # step 0's limit per small case, in seconds


def strip_comments(text):
    """The domain text without comments and blank lines (the planner reads
    the same thing); the anchors of the mutants are code lines."""
    out = []
    for line in text.splitlines():
        code = line.split(';', 1)[0].rstrip()
        if code:
            out.append(code)
    return '\n'.join(out) + '\n'


def swap(text, old, new, count=1):
    """Replace `old` by `new`; `old` must occur exactly `count` times."""
    n = text.count(old)
    if n != count:
        raise ValueError(f"anchor occurs {n} times, expected {count}: {old[:60]!r}")
    return text.replace(old, new)


# ---------------------------------------------------------------------------
# the domain texts: the generated file, and step 0's mutants of it
# ---------------------------------------------------------------------------
F1_RULE_LINE = ("      (forall (?b) (imply (and (look_for ?o ?h) (Place ?b) (not (= ?b ?h))) "
                "(Kn_at ?o ?b)))\n")
F1_EXCLUSIVE = """  (:action deduce_not_elsewhere
    :parameters (?o ?h)
    :precondition (and
      (K_at ?o ?h)
    )
    :effect (and
      (forall (?b)
        (when (and (Place ?b) (not (= ?b ?h)))
          (Kn_at ?o ?b)))
      (increase (total-cost) 1)
    )
  )
"""
F2_EXCLUSIVE = """  (:action deduce_not_elsewhere
    :parameters (?o ?h)
    :precondition (and
      (obj_at_boxel ?o ?h)
      (obj_at_boxel_KIF ?o ?h)
    )
    :effect (and
      (forall (?r)
        (when (and (look_for ?o ?r) (not (= ?r ?h)))
          (obj_at_boxel_KIF ?o ?r)))
      (forall (?s)
        (when (and (look_for ?o ?s) (not (= ?s ?h)))
          (not (obj_at_boxel ?o ?s))))
      (increase (total-cost) 1)
    )
  )
"""


def domain_text(form, variant='ok'):
    """The domain text of a case: 'ok' is the form's generated file, 'R' arm
    R's own generated file, anything else one of step 0's mutants."""
    if variant == 'ok':
        return look_domain.read(lw1_domain.LW1_FILES[form])
    if variant == 'R':                               # arm R's text, nothing of LW1 in it
        return R_TEXT
    return mutant(form, variant)


def mutant(form, which):
    """Step 0's mutants: each takes one part out, to show that a case can
    fail.  Made from the generated file without its comments."""
    f1 = form == 'literals'
    t = strip_comments(look_domain.read(lw1_domain.LW1_FILES[form]))
    if which == 'no_holding_line':
        return swap(t, "      (look_for ?o ?h)\n      (not (holding ?o))\n",
                    "      (look_for ?o ?h)\n")
    if which == 'candidates_only':
        if f1:
            return swap(t, F1_RULE_LINE,
                        "      (forall (?r) (imply (and (look_for ?o ?r) (not (= ?r ?h))) "
                        "(Kn_at ?o ?r)))\n")
        return swap(t, "      (forall (?b) (imply (and (look_for ?o ?h) (not (= ?b ?h))) "
                       "(not (obj_at_boxel ?o ?b))))\n", "")
    if which == 'look_unguarded':
        if f1:
            return swap(t, "      (look_clear ?q ?h)\n      (not (Kn_at ?o ?h))\n    )\n",
                        "      (look_clear ?q ?h)\n    )\n")
        return swap(t, "      (or (obj_at_boxel ?o ?h) (not (obj_at_boxel_KIF ?o ?h)))\n"
                       "    )\n    :effect (and\n      (obj_at_boxel ?o ?h)\n"
                       "      (obj_pose_known ?o)\n",
                    "    )\n    :effect (and\n      (obj_at_boxel ?o ?h)\n"
                    "      (obj_pose_known ?o)\n")
    if which == 'no_exclusive_action':            # the action deduce_not_elsewhere taken out
        return swap(t, F1_EXCLUSIVE if f1 else F2_EXCLUSIVE, "")
    if which == 'look_none_single':               # look_none writes for its own region only
        if f1:
            return swap(t,
                        "      (forall (?r)\n"
                        "        (when (and (look_for ?o ?r) (look_clear ?q ?r) (not (K_at ?o ?r)))\n"
                        "          (Kn_at ?o ?r)))\n",
                        "      (Kn_at ?o ?h)\n")
        return swap(t,
                    "      (forall (?r)\n"
                    "        (when (and (look_for ?o ?r) (look_clear ?q ?r))\n"
                    "          (obj_at_boxel_KIF ?o ?r)))\n",
                    "      (obj_at_boxel_KIF ?o ?h)\n")
    if f1 and which == 'look_writes_h':           # look's "not there" also for its own region
        return swap(t, "        (when (and (look_clear ?q ?r) (not (= ?r ?h)) (not (K_at ?o ?r)))\n",
                    "        (when (and (look_clear ?q ?r) (not (K_at ?o ?r)))\n")
    if f1 and which == 'boxel_guard':             # run 1's guard: every Boxel, home too
        return swap(t, F1_RULE_LINE,
                    "      (forall (?b) (imply (and (look_for ?o ?h) (Boxel ?b) (not (= ?b ?h))) "
                    "(Kn_at ?o ?b)))\n")
    raise ValueError(which)


# ---------------------------------------------------------------------------
# facts and goals in either form (step 0's helpers)
# ---------------------------------------------------------------------------
def boxels(form, *names):
    """Boxel facts; in form 1 every Boxel but the home pseudo-boxel is a Place."""
    out = [('Boxel', n) for n in names]
    if form == 'literals':
        out += [('Place', n) for n in names if n != 'home']
    return out


def at(form, o, b):
    return ([('K_at', o, b)] if form == 'literals'
            else [('obj_at_boxel', o, b), ('obj_at_boxel_KIF', o, b)])


def nat(form, o, b):
    return [('Kn_at', o, b)] if form == 'literals' else [('obj_at_boxel_KIF', o, b)]


def g_at(form, o, b):
    return at(form, o, b)


def g_nat(form, o, b):
    return ([('Kn_at', o, b)] if form == 'literals'
            else [('obj_at_boxel_KIF', o, b), ('not', ('obj_at_boxel', o, b))])


def g_not_nat(form, o, b):
    """Form 1 only: the "known not there" note is gone (place, stack)."""
    return [('not', ('Kn_at', o, b))] if form == 'literals' else []


def goal(*parts):
    flat = [lit for p in parts for lit in (p if isinstance(p, list) else [p])]
    return flat[0] if len(flat) == 1 else ('and',) + tuple(flat)


def base(form, hidden=True):
    """The arm is at q0; qv looks from the free boxel `cell` at `region`.
    `other` is a second object standing at its own boxel.  For a hidden
    target the places that are no candidate are known not to hold it: the
    free cell and the other object's boxel.  The home pseudo-boxel carries
    no note (as in R's init)."""
    init = boxels(form, 'home', 'cell', 'region', 'other') + [
        ('Obj', 'target'), ('Obj', 'other'),
        ('Config', 'q0'), ('Config', 'qv'), ('at_config', 'q0'), ('handempty',),
        ('config_for_boxel', 'q0', 'home'), ('config_for_boxel', 'qv', 'cell'),
        ('is_free_space', 'cell'), ('on_surface', 'cell'),
        ('clear', 'target'), ('clear', 'other'),
        ('look_for', 'target', 'region'),
        ('reveals', 'qv', 'region'),
    ]
    if hidden:
        init += nat(form, 'target', 'cell') + nat(form, 'target', 'other')
    return init


def case(variant, init, goal_, kin, expect, **opts):
    return (variant, init, goal_, kin, expect, opts)


# The cases of step 0's run 1 ("@old" there); the others are run 2's ("@new").
OLD = ['look_finds', 'single_candidate_deduced', 'pose_look', 'known_empty_blocks_look',
       'known_empty_look_in_R_style', 'look_none_then_deduce', 'deduce_blocked_by_unknown',
       'deduce_and_pose_look_any_order', 'look_then_exclusive', 'one_view_never_known_both',
       'mission_look_pick', 'deduce_then_pick_pose_given', 'wrong_plan_blocked',
       'wrong_plan_if_no_holding_line', 'wrong_plan_if_candidates_only', 'blocker_hides',
       'blocker_moved']


def cases(form):
    """name -> (domain variant, init, goal, kin stream, expectation, options).
    Step 0's function `cases` without its size cases."""
    f1 = form == 'literals'
    two = base(form) + boxels(form, 'region2') + [('look_for', 'target', 'region2')]
    three = two + boxels(form, 'region3') + [('look_for', 'target', 'region3')]
    pickable = two + [('boxel_fits', 'target', 'cell')]
    c = {}
    # ----- the cases of run 1 -------------------------------------------
    c['look_finds'] = case('ok', base(form), goal(g_at(form, 'target', 'region'), POSE), False,
                           ['move', 'look'])
    # one candidate left and every other place known not to hold the target:
    # LW1's rule concludes the place without a look (no pose comes with it)
    c['single_candidate_deduced'] = case('ok', base(form), goal(g_at(form, 'target', 'region')), False,
                                         ['deduce_at_by_elimination'])
    c['pose_look'] = case('ok', [f for f in base(form, hidden=False)
                                 if f not in (('look_for', 'target', 'region'), ('reveals', 'qv', 'region'))]
                          + boxels(form, 'target')
                          + [('look_for', 'target', 'target'), ('reveals', 'qv', 'target')]
                          + at(form, 'target', 'target'), goal(POSE), False, ['move', 'look'])
    c['known_empty_blocks_look'] = case('ok', base(form) + nat(form, 'target', 'region'),
                                        goal(g_at(form, 'target', 'region')), False, None)
    c['known_empty_look_in_R_style'] = case('look_unguarded', base(form) + nat(form, 'target', 'region'),
                                            goal(g_at(form, 'target', 'region')), False, ['move', 'look'])
    c['look_none_then_deduce'] = case('ok', two, goal(g_at(form, 'target', 'region2')), False,
                                      ['move', 'look_none', 'deduce_at_by_elimination'])
    c['deduce_blocked_by_unknown'] = case('ok', three, goal(g_at(form, 'target', 'region2')), False, None)
    # run 1 called this deduce_then_later_look; the order of the look and the
    # deduction is free here (review point 3)
    c['deduce_and_pose_look_any_order'] = case(
        'ok', two + boxels(form, 'cell2')
        + [('is_free_space', 'cell2'), ('Config', 'q2'), ('config_for_boxel', 'q2', 'cell2'),
           ('look_for', 'other', 'other'), ('reveals', 'q2', 'other')]
        + at(form, 'other', 'other') + nat(form, 'target', 'cell2'),
        goal(g_at(form, 'target', 'region2'), ('obj_pose_known', 'other')),
        False, 'set:move,look_none,deduce_at_by_elimination,look')
    c['look_then_exclusive'] = case('ok', two, goal(g_nat(form, 'target', 'region2')), False,
                                    ['move', 'look', 'deduce_not_elsewhere'])
    both = goal(g_at(form, 'target', 'region'), [('Kn_at', 'target', 'region')])
    if f1:
        # run 1 called this never_known_both: with ONE view no plan reaches
        # "known there and known not there" (review point 4)
        c['one_view_never_known_both'] = case('ok', pickable, both, True, None)
    c['mission_look_pick'] = case('ok', base(form), goal(('holding', 'target')), True,
                                  ['move', 'look', 'move', 'pick'])
    # LW1's own kind of plan: the pose is given (as in the check against the
    # LW1 program, design 10.1), the only graspable place is the one the view
    # does not cover, so the pick rests on the deduction, and the stream
    # results (grasp, configuration, path) come after the deduction step
    c['deduce_then_pick_pose_given'] = case(
        'ok', two + [POSE], goal(('holding', 'target')), 'only:region2',
        ['move', 'look_none', 'deduce_at_by_elimination', 'move', 'pick'],
        order=[('deduce_at_by_elimination target region2', 'pick target region2')])
    wrong_goal = goal(g_at(form, 'target', 'region2'), POSE)
    c['wrong_plan_blocked'] = case('ok', pickable, wrong_goal, True, None)
    c['wrong_plan_if_no_holding_line'] = case('no_holding_line', pickable, wrong_goal, True, 'any')
    c['wrong_plan_if_candidates_only'] = case('candidates_only', pickable, wrong_goal, True, 'any')
    blocked = base(form) + at(form, 'other', 'other') + [('blocks_look_at', 'other', 'other', 'qv', 'region')]
    c['blocker_hides'] = case('ok', blocked, goal(g_at(form, 'target', 'region'), POSE), False, None)
    c['blocker_moved'] = case('ok', base(form) + boxels(form, 'region2') + at(form, 'other', 'region2')
                              + [('blocks_look_at', 'other', 'other', 'qv', 'region')],
                              goal(g_at(form, 'target', 'region'), POSE), False, ['move', 'look'])

    # ----- new in run 2 ---------------------------------------------------
    # review point 3: a look that can only come AFTER a deduction.  The one
    # look that gives the pose of `other` is a look at the target in `cell`
    # from q2; it is not applicable until the target has been placed there,
    # the place needs a pick, the only graspable place is region2, and
    # "known at region2" only comes from the deduction.  look_for(target,
    # cell) is put here by hand: R's builder writes no such fact for a free
    # cell, so this shows the planner, not a plan the arm will meet.
    forced = (two + [POSE, ('boxel_fits', 'target', 'cell'), ('look_for', 'target', 'cell')]
              + boxels(form, 'cell2')
              + [('is_free_space', 'cell2'), ('Config', 'q2'), ('config_for_boxel', 'q2', 'cell2'),
                 ('reveals', 'q2', 'cell'), ('reveals', 'q2', 'other')]
              + at(form, 'other', 'other') + nat(form, 'target', 'cell2'))
    c['deduce_pick_place_then_look'] = case(
        'ok', forced, goal(('obj_pose_known', 'other')), 'only:region2,cell',
        ['move', 'look_none', 'deduce_at_by_elimination', 'move', 'pick', 'move', 'place', 'move', 'look'],
        order=[('look_none target region', 'deduce_at_by_elimination target region2'),
               ('deduce_at_by_elimination target region2', 'pick target region2'),
               ('place target cell', 'look target cell')])
    if f1:
        # review point 4: the mutant that shows the one-view case can fail,
        # and the state reached with two views (design 5.3c: both can hold)
        c['known_both_if_look_writes_h'] = case('look_writes_h', pickable, both, True, ['move', 'look'])
        c['known_both_with_two_views'] = case(
            'ok', two + boxels(form, 'cell2')
            + [('is_free_space', 'cell2'), ('Config', 'q2'), ('config_for_boxel', 'q2', 'cell2'),
               ('reveals', 'q2', 'region2')] + nat(form, 'target', 'cell2'),
            both, False, ['move', 'look', 'move', 'look', 'deduce_not_elsewhere'])
        # review point 12: the guard.  With run 1's guard (every Boxel) the
        # home pseudo-boxel, which carries no note, stops the rule.
        c['home_blocks_if_boxel_guard'] = case('boxel_guard', two, goal(g_at(form, 'target', 'region2')),
                                               False, None)
    # review point 5: a view that covers two regions
    two_seen = two + [('reveals', 'qv', 'region2')]
    here_not_there = goal(g_at(form, 'target', 'region'), g_nat(form, 'target', 'region2'))
    c['look_writes_other_in_view'] = case('ok', two_seen, here_not_there, False, ['move', 'look'],
                                          forbid=['deduce_not_elsewhere'])
    c['look_writes_other_in_view_no_rule'] = case('no_exclusive_action', two_seen, here_not_there, False,
                                                  ['move', 'look'])
    c['other_not_in_view_no_rule'] = case('no_exclusive_action', two, here_not_there, False, None)
    three_two_seen = three + [('reveals', 'qv', 'region2')]
    c['three_candidates_two_in_view'] = case(
        'ok', three_two_seen, goal(g_at(form, 'target', 'region3')), False,
        ['move', 'look_none', 'deduce_at_by_elimination'])
    c['three_candidates_if_look_none_single'] = case(
        'look_none_single', three_two_seen, goal(g_at(form, 'target', 'region3')), False,
        ['move', 'look_none', 'look_none', 'deduce_at_by_elimination'])
    # review point 10: an init closed under LW1's two rules, by hand.  One
    # candidate left, so the closure has written "known at region"; the body
    # `other` is known at its boxel and known not at every other place.
    closed1 = (base(form) + at(form, 'target', 'region') + at(form, 'other', 'other')
               + nat(form, 'other', 'cell') + nat(form, 'other', 'region'))
    c['closed_goal_already_known'] = case('ok', closed1, goal(g_at(form, 'target', 'region')), False, [],
                                          forbid=list(DEDUCE))
    c['closed_pose_look'] = case('ok', closed1, goal(g_at(form, 'target', 'region'), POSE), False,
                                 ['move', 'look'], forbid=list(DEDUCE))
    c['closed_mission_look_pick'] = case('ok', closed1, goal(('holding', 'target')), True,
                                         ['move', 'look', 'move', 'pick'], forbid=list(DEDUCE))
    # review point 10: an object in the hand when the plan starts.  It was
    # picked from `region`; region2 carries no note (an init that is not
    # closed for it).  R's builder writes no look_for for a held object, so
    # this is the worst case for the rule, not R's init.
    held = ([f for f in two if f != ('handempty',)]
            + [('holding', 'target'), POSE, ('boxel_fits', 'target', 'cell')]
            + nat(form, 'target', 'region'))
    c['held_at_start_rule_blocked'] = case('ok', held, goal(g_at(form, 'target', 'region2')), True, None)
    c['held_at_start_if_no_holding_line'] = case('no_holding_line', held,
                                                 goal(g_at(form, 'target', 'region2')), True, 'any')
    placed = goal(g_at(form, 'target', 'cell'), g_not_nat(form, 'target', 'cell'), ('handempty',))
    c['held_at_start_place'] = case('ok', held, placed, True, ['move', 'place'])
    # the changed effect lines of place_hiding and stack
    c['held_at_start_place_hiding'] = case('ok', held + [('placement_hides', 'target', 'cell')], placed,
                                           True, ['move', 'place_hiding'])
    c['held_at_start_stack'] = case(
        'ok', held + boxels(form, 'target') + nat(form, 'target', 'target'),
        goal(('on', 'target', 'other'), g_at(form, 'target', 'target'), g_not_nat(form, 'target', 'target')),
        'stack', ['move', 'stack'])
    return c


def extra_cases(form):
    """The cases the brief adds to step 0's (step 2, and for form 2 point 7.11)."""
    c = {}
    # A pose look of a registered body after a pick and a place of the body
    # that blocks it.  `body` stands at its own boxel with an unknown pose;
    # the one view of it, from qv, is hidden by `other` while `other` stands
    # at its own boxel.  The plan must pick `other` and place it in `cell2`;
    # the look is clear only if look_blocked reads the "known at" facts the
    # plan itself wrote: the pick takes "other at other" away, the place
    # writes "other at cell2".  No hidden target is in this problem.
    blocker = (boxels(form, 'home', 'cell', 'cell2', 'other', 'body') + [
        ('Obj', 'other'), ('Obj', 'body'),
        ('Config', 'q0'), ('Config', 'qv'), ('at_config', 'q0'), ('handempty',),
        ('config_for_boxel', 'q0', 'home'), ('config_for_boxel', 'qv', 'cell'),
        ('is_free_space', 'cell'), ('on_surface', 'cell'),
        ('is_free_space', 'cell2'), ('on_surface', 'cell2'),
        ('clear', 'other'), ('clear', 'body'), ('on_table', 'other'), ('on_table', 'body'),
        ('obj_pose_known', 'other'), ('boxel_fits', 'other', 'cell2'),
        ('look_for', 'body', 'body'), ('reveals', 'qv', 'body'),
        ('blocks_look_at', 'other', 'other', 'qv', 'body')]
        + at(form, 'other', 'other') + at(form, 'body', 'body'))
    c['blocker_pick_place_then_pose_look'] = case(
        'ok', blocker, goal(('obj_pose_known', 'body')), 'only:other,cell2',
        ['move', 'pick', 'move', 'place', 'move', 'look'],
        order=[('pick other other', 'place other cell2'),
               ('place other cell2', 'look body body')])
    # The same where `other`, placed in cell2, would hide the view again: the
    # one place a plan can put it re-blocks the look, so there is no plan.
    c['blocker_placed_would_block_again'] = case(
        'ok', blocker + [('blocks_look_at', 'other', 'cell2', 'qv', 'body')],
        goal(('obj_pose_known', 'body')), 'only:other,cell2', None)
    if form == 'fluents':
        # Brief 7.11: the delete of form 2's exclusive rule (its second
        # universal).  "target at region2" holds at the start, the target is
        # known at region; the goal asks for region2 to be known not to hold
        # it.  Only the delete can reach that goal.
        at_two = (base(form) + boxels(form, 'region2') + [('look_for', 'target', 'region2')]
                      + at(form, 'target', 'region') + [('obj_at_boxel', 'target', 'region2')])
        c['r2_delete_fires'] = case('ok', at_two, goal(g_nat(form, 'target', 'region2')), False,
                                    ['deduce_not_elsewhere'])
        # The same, with the goal also asking for the object's own region:
        # (not (= ?s ?h)) keeps the delete off it.
        c['r2_keeps_own_region'] = case('ok', at_two,
                                        goal(g_at(form, 'target', 'region'), g_nat(form, 'target', 'region2')),
                                        False, ['deduce_not_elsewhere'])
    return c


def switch_off_cases():
    """ "Switch off leaves R untouched": arm R's own generated text, on the
    two-fluent facts.  R finds its plan as before and has no LW1 step: a goal
    that needs LW1's rule has no plan in it."""
    form = 'fluents'
    two = base(form) + boxels(form, 'region2') + [('look_for', 'target', 'region2')]
    c = {}
    c['R_mission_look_pick'] = case('R', base(form), goal(('holding', 'target')), True,
                                    ['move', 'look', 'move', 'pick'],
                                    forbid=list(DEDUCE) + ['look_none'])
    c['R_look_finds'] = case('R', base(form), goal(g_at(form, 'target', 'region'), POSE), False,
                             ['move', 'look'], forbid=list(DEDUCE) + ['look_none'])
    c['R_has_no_elimination'] = case('R', two, goal(g_at(form, 'target', 'region2')), False, None)
    return c


# ---------------------------------------------------------------------------
# the solve call and the check
# ---------------------------------------------------------------------------
def pipeline_solve_kwargs():
    """The keyword arguments PDDLStreamPlanner.plan passes to pddlstream's
    solve() in an episode with the default flags, read from the pipeline's own
    code: the CLI defaults (pipeline_args), the planner's sample ratio and its
    search options (pddlstream_planner)."""
    from pipeline_args import parse_pipeline_args
    from planning.pddlstream_planner import SEARCH_SAMPLE_RATIO, search_options_from
    a = parse_pipeline_args(['--no-gui', '--goal', 'holding'])
    ratio = a.search_sample_ratio if a.search_sample_ratio is not None else SEARCH_SAMPLE_RATIO
    return dict(algorithm='adaptive', unit_costs=bool(a.unit_costs), planner=a.planner,
                search_sample_ratio=ratio,
                **search_options_from(a.search_effort_weight, a.search_initial_complexity))


def solve_case(text, init, goal_, kin, tmp_path, monkeypatch, max_time=MAX_TIME):
    """One PDDLStream solve with dummy streams, in a temporary working
    directory (the harness of tests/test_look_domain.py), with the pipeline's
    solve arguments.  Returns (steps or None, cost, wall seconds)."""
    monkeypatch.chdir(tmp_path)                    # pddlstream writes ./temp
    monkeypatch.syspath_prepend(str(PDDLSTREAM))
    kwargs = pipeline_solve_kwargs()
    from pddlstream.algorithms.meta import solve
    from pddlstream.language.constants import PDDLProblem
    from pddlstream.language.generator import from_gen_fn
    # kin: False or 'stack' = no grasp configuration at any place, True = one
    # for every place, 'only:a,b' = one for those places alone; 'stack' also
    # switches the stacking configuration on
    if isinstance(kin, str) and kin.startswith('only:'):
        allowed = kin[5:].split(',')
        kin_fn = lambda o, b, g: iter([(f'qk_{o}_{b}',)] if b in allowed else [])   # noqa: E731
    elif kin is True:
        kin_fn = lambda o, b, g: iter([(f'qk_{o}_{b}',)])                           # noqa: E731
    else:
        kin_fn = lambda o, b, g: iter([])                                           # noqa: E731
    stack_fn = ((lambda o, on, g: iter([(f'qs_{o}_{on}',)])) if kin == 'stack'
                else (lambda o, on, g: iter([])))
    stream_map = {
        'sample-grasp': from_gen_fn(lambda o: iter([('g_' + o,)])),
        'plan-motion': from_gen_fn(lambda q1, q2: iter([(f't_{q1}_{q2}',)])),
        'compute-kin': from_gen_fn(kin_fn),
        'compute-stack-kin': from_gen_fn(stack_fn),
    }
    problem = PDDLProblem(text, {}, STREAM_TEXT, stream_map, list(init), goal_)
    t0 = time.time()
    plan, cost, _cert = solve(problem, max_time=max_time, verbose=False, **kwargs)
    dt = time.time() - t0
    steps = None if plan is None else [[a.name] + [str(x) for x in a.args] for a in plan]
    return steps, cost, dt


def verdict(expect, steps, timed_out=False, order=(), forbid=()):
    """Step 0's check.  An expectation names the ROBOT's steps (everything
    but the two deduction steps, in order) and the deduction steps the plan
    must hold.  A plan may hold further deduction steps: they are valid and
    are not executed.  `order` pairs (a, b): the first step that starts with a
    comes before the first that starts with b.  `forbid`: step names the plan
    must not hold.  A solve that ran out of time is never as expected."""
    if timed_out:
        return False
    names = None if steps is None else [s[0] for s in steps]
    if expect is None:
        return names is None
    if names is None:
        return False
    if any(n in names for n in forbid):
        return False
    joined = [' '.join(s) + ' ' for s in steps]
    for a, b in order:
        ia = next((i for i, s in enumerate(joined) if s.startswith(a + ' ')), None)
        ib = next((i for i, s in enumerate(joined) if s.startswith(b + ' ')), None)
        if ia is None or ib is None or not ia < ib:
            return False
    if expect == 'any':
        return True
    if isinstance(expect, str) and expect.startswith('set:'):
        expect = expect[4:].split(',')
        any_order = True
    else:
        any_order = False
    want_robot = [n for n in expect if n not in DEDUCE]
    want_deduce = [n for n in expect if n in DEDUCE]
    robot = [n for n in names if n not in DEDUCE]
    ok = (sorted(set(robot)) == sorted(set(want_robot))) if any_order else (robot == want_robot)
    ok = ok and all(n in names for n in want_deduce)
    if 'deduce_at_by_elimination' in want_deduce and 'look_none' in names:
        last = len(names) - 1 - names[::-1].index('deduce_at_by_elimination')
        ok = ok and names.index('look_none') < last
    if 'deduce_not_elsewhere' in want_deduce and 'look' in names:
        last = len(names) - 1 - names[::-1].index('deduce_not_elsewhere')
        ok = ok and names.index('look') < last
    return ok


def extra_deductions(expect, steps):
    """Deduction steps in the plan beyond the ones the expectation names."""
    if steps is None or expect is None or expect == 'any':
        return None
    if isinstance(expect, str):
        expect = expect[4:].split(',')
    names = [s[0] for s in steps]
    return sum(names.count(n) for n in DEDUCE) - sum(1 for n in expect if n in DEDUCE)


def run_case(form, name, spec, tmp_path, monkeypatch, capsys):
    """Solve one case, print its row (shown with -s and in the build's log)
    and assert the verdict."""
    variant, init, goal_, kin, expect, opts = spec
    text = domain_text(form, variant)
    steps, cost, dt = solve_case(text, init, goal_, kin, tmp_path, monkeypatch)
    timed_out = bool(steps is None and dt >= MAX_TIME - 1)
    ok = verdict(expect, steps, timed_out, opts.get('order', ()), opts.get('forbid', ()))
    shown = ('TIMED OUT' if timed_out else 'NO PLAN' if steps is None
             else ' '.join(s[0] for s in steps) or '(empty plan)')
    with capsys.disabled():
        print(f"\n  [lw1 toy] {'ok  ' if ok else 'DIFF'} {form:8} {name:38} {variant:20} "
              f"{dt:5.2f} s  extra_deductions={extra_deductions(expect, steps)}  {shown}")
    assert ok, (f"case {name} ({form}, domain {variant}): expected {expect!r}, "
                f"order {opts.get('order', [])}, forbid {opts.get('forbid', [])}; "
                f"the planner returned {steps!r} (cost {cost}, {dt:.2f} s, "
                f"timed out {timed_out})")
