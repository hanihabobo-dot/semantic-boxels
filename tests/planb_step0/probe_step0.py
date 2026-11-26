"""Step 0 of the Plan A build (path A thread, 2026-11-22): does PDDLStream
with Fast Downward take LW1's rules as the design writes them?

Run 3, after the review REVIEW_step0.md.  Run 1 (script, texts, 66 rows,
report) is kept in run1/; run 2a (the same cases as here with the rule's
first wording, 141 rows) in run2a/.  Against run 2a one thing changed: the
universals of deduce_at_by_elimination repeat the action's own precondition
(look_for ?o ?h), in both forms; the rule is the same, Fast Downward grounds
it for the candidate pairs only (see the variant 'unbound' below).
What changed against run 1:
  - form 1's two rules range over (Place ?b), the Boxels an object can be at,
    and no longer over (Boxel ?b) with a "known not there" note for the home
    pseudo-boxel (review point 12: pin the guard; the pipeline asserts that
    the home pseudo-boxel is named in no other fact);
  - the cases the review asked for (points 3, 4, 5, 10);
  - a solve that runs out of time is never "no plan, as expected" (point 7);
  - a case can name steps that must come in an order, and steps that must
    not be in the plan.

Pure planner runs on toy problems, no simulator, no robot.  The harness is
the one of tests/test_look_domain.py (dummy streams, PDDLStream's adaptive
solve).  Two domain texts are built from arm R's generated look domain by
exact string edits, each edit checked to hit once:

  form 1  real knowledge literals K_at / Kn_at   (DESIGN_planA.md 5.3c)
  form 2  R's two fluents                        (DESIGN_planA.md 5.1, 5.2, 5.3b)

and mutants of each, to show the cases can fail.

    python probe_step0.py <form> <solver> <out.jsonl> [case | @old | @new ...]
        form    f1 | f2
        solver  default | pipeline   (pipeline: planner ff-astar2 with costs,
                                      sample ratio 0.25; NOT the pipeline's call)

Reads only.  Writes the two domain texts and the result rows beside this
file, and solves in its own folder under /root, removed at the end.
"""
import hashlib
import json
import os
import resource
import shutil
import sys
import time

PDDLSTREAM = '/mnt/c/Users/someone/git/pddlstream_lib'
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, PDDLSTREAM)

# Arm R's generated look domain and the stream file, as commit 86d2f13 of the
# migrated code holds them (git show 86d2f13:pddl/...).  Run 1 read them from
# the checkout ..\sb-readable; that working tree is being moved into folders
# while run 2 runs, so run 2 reads its own copies of the committed files.
R_TEXT = open(os.path.join(HERE, 'R_domain_86d2f13.pddl'),
              encoding='utf-8').read().replace('\r\n', '\n')
STREAM_TEXT = open(os.path.join(HERE, 'stream_86d2f13.pddl'),
                   encoding='utf-8').read().replace('\r\n', '\n')


def swap(text, old, new, count=1):
    """Replace `old` by `new`; `old` must occur exactly `count` times."""
    n = text.count(old)
    if n != count:
        raise ValueError(f"anchor occurs {n} times, expected {count}: {old[:60]!r}")
    return text.replace(old, new)


MOVE_HEADER = ("  ;; =========================================================================\n"
               "  ;; MOVE: Move robot from one configuration to another\n")
LOOK_PRE_END = "      (look_clear ?q ?h)\n    )\n    :effect (and\n"

# ---------------------------------------------------------------------------
# form 2: R's two fluents (design 5.1, 5.2 precondition line, 5.3b)
# ---------------------------------------------------------------------------
F2_LOOK_NONE = """  ;; LW1 (Plan A, form 2): the same look with the other assumed outcome.
  (:action look_none
    :parameters (?o ?h ?v ?q)
    :precondition (and
      (look_for ?o ?h)
      (Config ?q)
      (Boxel ?v)
      (handempty)
      (at_config ?q)
      (config_for_boxel ?q ?v)
      (look_clear ?q ?h)
      (not (obj_at_boxel ?o ?h))
    )
    :effect (and
      (forall (?r)
        (when (and (look_for ?o ?r) (look_clear ?q ?r))
          (obj_at_boxel_KIF ?o ?r)))
      (increase (total-cost) 1)
    )
  )

"""
F2_EXHAUSTIVE = """  ;; LW1: drule-var-exhaustive.
  (:action deduce_at_by_elimination
    :parameters (?o ?h)
    :precondition (and
      (look_for ?o ?h)
      (not (holding ?o))
      (or (obj_at_boxel ?o ?h) (not (obj_at_boxel_KIF ?o ?h)))
      (forall (?r) (imply (and (look_for ?o ?h) (look_for ?o ?r) (not (= ?r ?h)))
                          (and (obj_at_boxel_KIF ?o ?r) (not (obj_at_boxel ?o ?r)))))
      (forall (?b) (imply (and (look_for ?o ?h) (not (= ?b ?h))) (not (obj_at_boxel ?o ?b))))
    )
    :effect (and
      (obj_at_boxel ?o ?h)
      (obj_at_boxel_KIF ?o ?h)
      (increase (total-cost) 1)
    )
  )

"""
F2_EXCLUSIVE = """  ;; LW1: drule-var-exclusive.
  (:action deduce_not_elsewhere
    :parameters (?o ?h)
    :precondition (and
      (obj_at_boxel ?o ?h)
      (obj_at_boxel_KIF ?o ?h)
    )
    :effect (and
      (forall (?r)
        (when (and (look_for ?o ?r) (not (= ?r ?h)))
          (and (obj_at_boxel_KIF ?o ?r) (not (obj_at_boxel ?o ?r)))))
      (increase (total-cost) 1)
    )
  )

"""


def form2(text=R_TEXT):
    t = swap(text, LOOK_PRE_END,
             "      (look_clear ?q ?h)\n"
             "      (or (obj_at_boxel ?o ?h) (not (obj_at_boxel_KIF ?o ?h)))\n"
             "    )\n    :effect (and\n")
    return swap(t, MOVE_HEADER, F2_LOOK_NONE + F2_EXHAUSTIVE + F2_EXCLUSIVE + MOVE_HEADER)


# ---------------------------------------------------------------------------
# form 1: real knowledge literals (design 5.3c)
# ---------------------------------------------------------------------------
F1_LOOK_NONE = """  ;; LW1 (Plan A, form 1): the same look with the other assumed outcome.
  (:action look_none
    :parameters (?o ?h ?v ?q)
    :precondition (and
      (look_for ?o ?h)
      (Config ?q)
      (Boxel ?v)
      (handempty)
      (at_config ?q)
      (config_for_boxel ?q ?v)
      (look_clear ?q ?h)
      (not (K_at ?o ?h))
    )
    :effect (and
      (forall (?r)
        (when (and (look_for ?o ?r) (look_clear ?q ?r) (not (K_at ?o ?r)))
          (Kn_at ?o ?r)))
      (increase (total-cost) 1)
    )
  )

"""
F1_EXHAUSTIVE = """  ;; LW1: drule-var-exhaustive.
  (:action deduce_at_by_elimination
    :parameters (?o ?h)
    :precondition (and
      (look_for ?o ?h)
      (not (holding ?o))
      (not (Kn_at ?o ?h))
      (forall (?b) (imply (and (look_for ?o ?h) (Place ?b) (not (= ?b ?h))) (Kn_at ?o ?b)))
    )
    :effect (and
      (K_at ?o ?h)
      (increase (total-cost) 1)
    )
  )

"""
F1_EXCLUSIVE = """  ;; LW1: drule-var-exclusive.  Nothing is deleted.
  (:action deduce_not_elsewhere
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


def form1(text=R_TEXT):
    t = swap(text, "    (Boxel ?x)\n",
             "    (Boxel ?x)\n"
             "    (Place ?x)               ; a Boxel an object can be at (not the home pseudo-boxel)\n")
    t = swap(t,
             "    (obj_at_boxel ?o ?b)     ; Object ?o is at boxel ?b\n"
             "    (obj_at_boxel_KIF ?o ?b) ; We know whether ?o is at ?b (true or false)\n",
             "    (K_at ?o ?b)             ; known: ?o is at ?b (LW1: K p)\n"
             "    (Kn_at ?o ?b)            ; known: ?o is not at ?b (LW1: K not p)\n")
    t = swap(t, "      (and (obj_at_boxel ?x ?b)\n           (blocks_look_at ?x ?b ?q ?r))))",
             "      (and (K_at ?x ?b)\n           (blocks_look_at ?x ?b ?q ?r))))")
    # look: one new precondition, the effect rewritten
    t = swap(t, LOOK_PRE_END,
             "      (look_clear ?q ?h)\n      (not (Kn_at ?o ?h))\n    )\n    :effect (and\n")
    t = swap(t,
             "      (obj_at_boxel ?o ?h)\n"
             "      (obj_pose_known ?o)\n"
             "      (forall (?r)\n"
             "        (when (look_clear ?q ?r)\n"
             "          (obj_at_boxel_KIF ?o ?r)))\n",
             "      (K_at ?o ?h)\n"
             "      (obj_pose_known ?o)\n"
             "      (forall (?r)\n"
             "        (when (and (look_clear ?q ?r) (not (= ?r ?h)) (not (K_at ?o ?r)))\n"
             "          (Kn_at ?o ?r)))\n")
    # pick: known there; afterwards known not there
    t = swap(t,
             "      (obj_at_boxel_KIF ?o ?b)        ; Must know\n"
             "      (obj_at_boxel ?o ?b)            ; Must be there\n",
             "      (K_at ?o ?b)                    ; known there\n")
    t = swap(t, "      (not (obj_at_boxel ?o ?b))\n",
             "      (not (K_at ?o ?b))\n      (Kn_at ?o ?b)\n")
    # place and place_hiding
    t = swap(t, "      (obj_at_boxel ?o ?b)\n      (obj_at_boxel_KIF ?o ?b)\n",
             "      (K_at ?o ?b)\n      (not (Kn_at ?o ?b))\n", count=2)
    # stack
    t = swap(t,
             "      (obj_at_boxel ?o ?o)        ; OBJECT boxel ID equals object name\n"
             "      (obj_at_boxel_KIF ?o ?o)\n",
             "      (K_at ?o ?o)                ; OBJECT boxel ID equals object name\n"
             "      (not (Kn_at ?o ?o))\n")
    t = swap(t, MOVE_HEADER, F1_LOOK_NONE + F1_EXHAUSTIVE + F1_EXCLUSIVE + MOVE_HEADER)
    code = '\n'.join(line.split(';', 1)[0] for line in t.splitlines())
    if 'obj_at_boxel' in code:
        raise ValueError("form 1 still names obj_at_boxel outside comments")
    return t


F1_RULE_LINE = "      (forall (?b) (imply (and (look_for ?o ?h) (Place ?b) (not (= ?b ?h))) (Kn_at ?o ?b)))\n"


# mutants: each takes one part out, to show that a case can fail
def mutant(form, which):
    t = form1() if form == 'f1' else form2()
    if which == 'no_holding_line':
        return swap(t, "      (look_for ?o ?h)\n      (not (holding ?o))\n",
                    "      (look_for ?o ?h)\n")
    if which == 'candidates_only':
        if form == 'f1':
            return swap(t, F1_RULE_LINE,
                        "      (forall (?r) (imply (and (look_for ?o ?r) (not (= ?r ?h))) (Kn_at ?o ?r)))\n")
        return swap(t, "      (forall (?b) (imply (and (look_for ?o ?h) (not (= ?b ?h))) (not (obj_at_boxel ?o ?b))))\n", "")
    if which == 'look_unguarded':
        if form == 'f1':
            return swap(t, "      (look_clear ?q ?h)\n      (not (Kn_at ?o ?h))\n    )\n",
                        "      (look_clear ?q ?h)\n    )\n")
        return swap(t, "      (or (obj_at_boxel ?o ?h) (not (obj_at_boxel_KIF ?o ?h)))\n    )\n    :effect (and\n      (obj_at_boxel ?o ?h)\n      (obj_pose_known ?o)\n",
                    "    )\n    :effect (and\n      (obj_at_boxel ?o ?h)\n      (obj_pose_known ?o)\n")
    if which == 'no_exclusive_action':            # the action deduce_not_elsewhere taken out
        return swap(t, F1_EXCLUSIVE if form == 'f1' else F2_EXCLUSIVE, "")
    if which == 'look_none_single':               # look_none writes for its own region only
        if form == 'f1':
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
    if form == 'f1' and which == 'look_writes_h':  # look's "not there" also for its own region
        return swap(t, "        (when (and (look_clear ?q ?r) (not (= ?r ?h)) (not (K_at ?o ?r)))\n",
                    "        (when (and (look_clear ?q ?r) (not (K_at ?o ?r)))\n")
    if form == 'f1' and which == 'boxel_guard':    # run 1's guard: every Boxel, home too
        return swap(t, F1_RULE_LINE,
                    "      (forall (?b) (imply (and (look_for ?o ?h) (Boxel ?b) (not (= ?b ?h))) (Kn_at ?o ?b)))\n")
    # Not a mutant: the rule as run 1 and run 2a wrote it, without the
    # action's own precondition (look_for ?o ?h) repeated inside the
    # universal.  Fast Downward turns a universal precondition into an axiom
    # over the formula's free variables alone; without a positive static atom
    # on ?o and ?h it grounds that axiom for every pair of objects (run 2a:
    # form 1 took 42 s where the pinned wording takes 15 s).  Kept so the
    # comparison can be run again.
    if which == 'unbound':
        if form == 'f1':
            return swap(t, F1_RULE_LINE,
                        "      (forall (?b) (imply (and (Place ?b) (not (= ?b ?h))) (Kn_at ?o ?b)))\n")
        t = swap(t, "      (forall (?r) (imply (and (look_for ?o ?h) (look_for ?o ?r) (not (= ?r ?h)))\n",
                 "      (forall (?r) (imply (and (look_for ?o ?r) (not (= ?r ?h)))\n")
        return swap(t, "      (forall (?b) (imply (and (look_for ?o ?h) (not (= ?b ?h))) (not (obj_at_boxel ?o ?b))))\n",
                    "      (forall (?b) (imply (not (= ?b ?h)) (not (obj_at_boxel ?o ?b))))\n")
    if form == 'f2' and which == 'R':              # arm R's own domain text, nothing of LW1 in it
        return R_TEXT
    raise ValueError(which)


# ---------------------------------------------------------------------------
# facts and goals in either form
# ---------------------------------------------------------------------------
def boxels(form, *names):
    """Boxel facts; in form 1 every Boxel but the home pseudo-boxel is a Place."""
    out = [('Boxel', n) for n in names]
    if form == 'f1':
        out += [('Place', n) for n in names if n != 'home']
    return out


def at(form, o, b):
    return [('K_at', o, b)] if form == 'f1' else [('obj_at_boxel', o, b), ('obj_at_boxel_KIF', o, b)]


def nat(form, o, b):
    return [('Kn_at', o, b)] if form == 'f1' else [('obj_at_boxel_KIF', o, b)]


def g_at(form, o, b):
    return at(form, o, b)


def g_nat(form, o, b):
    return ([('Kn_at', o, b)] if form == 'f1'
            else [('obj_at_boxel_KIF', o, b), ('not', ('obj_at_boxel', o, b))])


def g_not_nat(form, o, b):
    """Form 1 only: the "known not there" note is gone (place, stack)."""
    return [('not', ('Kn_at', o, b))] if form == 'f1' else []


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


POSE = ('obj_pose_known', 'target')
DEDUCE = ('deduce_at_by_elimination', 'deduce_not_elsewhere')


def case(variant, init, goal_, kin, expect, **opts):
    return (variant, init, goal_, kin, expect, opts)


def big(form, n, closed, query):
    """A problem of n Boxels (home among them): 10 candidate regions c0..c9,
    10 bodies b0..b9 at their own boxels, the rest free cells.  Nine views,
    one per candidate c0..c8; no view covers c9.  `closed`: LW1's exclusive
    rule written out for the bodies (known not at every other place)."""
    cand = [f'c{i}' for i in range(10)]
    bodies = [f'b{i}' for i in range(10)]
    free = [f'f{i}' for i in range(n - 21)]
    init = boxels(form, 'home', *cand, *bodies, *free)
    init += [('Obj', 'target'), ('clear', 'target'), ('Config', 'q0'), ('at_config', 'q0'),
             ('handempty',), ('config_for_boxel', 'q0', 'home')]
    for f in free:
        init += [('is_free_space', f), ('on_surface', f), ('boxel_fits', 'target', f)]
        init += nat(form, 'target', f)
    for i, b in enumerate(bodies):
        init += [('Obj', b), ('clear', b), ('on_table', b)] + at(form, b, b) + nat(form, 'target', b)
        init += [x for c in cand for x in nat(form, b, c)]     # R's note: a registered body is in no hidden region
        init += [('boxel_fits', b, f) for f in free]
        init.append(('look_for', b, b) if i < 3 else ('obj_pose_known', b))
        if closed:
            init += [x for p in bodies + free if p != b for x in nat(form, b, p)]
    for i in range(9):
        v = f'v{i}'
        init += [('Config', v), ('config_for_boxel', v, f'f{i}'), ('reveals', v, cand[i])]
        if i < 3:
            init.append(('reveals', v, bodies[i]))            # the three pose looks
    if query == 'mission':
        init += [('look_for', 'target', c) for c in cand]
        return case('ok', init, ('holding', 'target'), True, ['move', 'look', 'move', 'pick'],
                    max_time=40)
    # eliminate: seven candidates known empty, c7 and c8 in view, c9 in no
    # view and the only graspable place, the pose given
    init += [x for c in cand[:7] for x in nat(form, 'target', c)]
    init += [('look_for', 'target', c) for c in cand[7:]] + [POSE]
    return case('ok', init, ('holding', 'target'), 'only:c9',
                ['move', 'look_none', 'move', 'look_none', 'deduce_at_by_elimination', 'move', 'pick'],
                order=[('deduce_at_by_elimination target c9', 'pick target c9')], max_time=40)


OLD = ['look_finds', 'single_candidate_deduced', 'pose_look', 'known_empty_blocks_look',
       'known_empty_look_in_R_style', 'look_none_then_deduce', 'deduce_blocked_by_unknown',
       'deduce_and_pose_look_any_order', 'look_then_exclusive', 'one_view_never_known_both',
       'mission_look_pick', 'deduce_then_pick_pose_given', 'wrong_plan_blocked',
       'wrong_plan_if_no_holding_line', 'wrong_plan_if_candidates_only', 'blocker_hides',
       'blocker_moved']


def cases(form):
    """name -> (domain variant, init, goal, kin stream, expectation, options)."""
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
    if form == 'f1':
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
    if form == 'f1':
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
    # review point 10: size.  40 Boxels is the largest first plan call of the
    # 200 logged runs of arm R (36); 200 is a stress size.
    for n in (40, 200):
        for query in ('mission', 'eliminate'):
            c[f'size{n}_{query}'] = big(form, n, False, query)
            c[f'size{n}_{query}_closed'] = big(form, n, True, query)
    return c


def cpu_seconds():
    """Processor time of this process and of the planner processes it has run."""
    a = resource.getrusage(resource.RUSAGE_SELF)
    b = resource.getrusage(resource.RUSAGE_CHILDREN)
    return a.ru_utime + a.ru_stime + b.ru_utime + b.ru_stime


def solve_one(text, init, goal_, kin, solver, workdir, max_time):
    os.makedirs(workdir, exist_ok=True)
    os.chdir(workdir)                              # pddlstream writes ./temp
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
    kwargs = {} if solver == 'default' else {
        'planner': 'ff-astar2', 'unit_costs': False, 'search_sample_ratio': 0.25}
    t0 = time.time()
    c0 = cpu_seconds()
    plan, cost, _cert = solve(problem, algorithm='adaptive', max_time=max_time,
                              verbose=False, **kwargs)
    dt = time.time() - t0
    dc = cpu_seconds() - c0
    steps = None if plan is None else [[a.name] + [str(x) for x in a.args] for a in plan]
    return steps, cost, dt, dc


def verdict(expect, steps, timed_out=False, order=(), forbid=()):
    """An expectation names the ROBOT's steps (everything but the two
    deduction steps, in order) and the deduction steps the plan must hold.
    A plan may hold further deduction steps: they are valid and are not
    executed; the row counts them as `extra_deductions`.  `order` pairs
    (a, b): the first step that starts with a comes before the first that
    starts with b.  `forbid`: step names the plan must not hold.  A solve
    that ran out of time is never as expected."""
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
    if steps is None or expect is None or expect == 'any':
        return None
    if isinstance(expect, str):
        expect = expect[4:].split(',')
    names = [s[0] for s in steps]
    return sum(names.count(n) for n in DEDUCE) - sum(1 for n in expect if n in DEDUCE)


def main():
    form, solver, out = sys.argv[1], sys.argv[2], sys.argv[3]
    wanted = sys.argv[4:]
    with open(os.path.abspath(__file__), 'rb') as fh:
        print('probe sha256', hashlib.sha256(fh.read()).hexdigest(), flush=True)
    texts = {'ok': form1() if form == 'f1' else form2()}
    with open(os.path.join(HERE, f'domain_{form}.pddl'), 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(texts['ok'])
    root = f'/root/lw1boxels_step0/{form}_{solver}_{os.getpid()}'
    all_cases = cases(form)
    small = [n for n in all_cases if not n.startswith('size')]
    names = []
    for w in wanted or ['@old', '@new']:
        if w == '@old':
            names += [n for n in OLD if n in all_cases]
        elif w == '@new':
            names += [n for n in small if n not in OLD]
        else:
            names.append(w)
    try:
        for name in names:
            name, _, other_text = name.partition('@')      # case@variant: the case on another domain text
            variant, init, goal_, kin, expect, opts = all_cases[name]
            variant = other_text or variant
            max_time = opts.get('max_time', 45)
            if variant not in texts:
                texts[variant] = mutant(form, variant)
            row = {'run': 3, 'form': form, 'solver': solver, 'case': name, 'domain': variant,
                   'expect': expect, 'kin_stream': kin, 'init_facts': len(init),
                   'order': opts.get('order', []), 'forbid': opts.get('forbid', []),
                   'max_time': max_time}
            print(f'RUN  {form} {solver} {name}', flush=True)
            try:
                steps, cost, dt, dc = solve_one(texts[variant], init, goal_, kin, solver,
                                            os.path.join(root, name), max_time)
                timed_out = bool(steps is None and dt >= max_time - 1)
                row.update(plan=steps, cost=None if steps is None else cost, seconds=round(dt, 2),
                           cpu_seconds=round(dc, 2),
                           timed_out=timed_out,
                           as_expected=verdict(expect, steps, timed_out, opts.get('order', ()),
                                               opts.get('forbid', ())),
                           extra_deductions=extra_deductions(expect, steps))
            except Exception as exc:                      # the planner refused the text
                import traceback
                row.update(error=f'{type(exc).__name__}: {exc}', trace=traceback.format_exc()[-1500:],
                           as_expected=False)
            with open(out, 'a', encoding='utf-8', newline='\n') as fh:
                fh.write(json.dumps(row) + '\n')
            shown = row.get('error') or ('TIMED OUT' if row.get('timed_out') else
                                         'NO PLAN' if row.get('plan') is None
                                         else ' '.join(s[0] for s in row['plan']) or '(empty plan)')
            print(f"{'ok  ' if row['as_expected'] else 'DIFF'} {form} {solver:8} {name:36} "
                  f"{row.get('seconds', '-'):>6} s {row.get('cpu_seconds', '-'):>6} cpu  {shown}", flush=True)
    finally:
        os.chdir('/root')
        shutil.rmtree(root, ignore_errors=True)
        try:
            os.rmdir('/root/lw1boxels_step0')
        except OSError:
            pass


if __name__ == '__main__':
    main()
