"""
lw1_steps.py: the executor's part of the arm "Boxels + LW1's planning model"
(Plan A, tracks/lw1boxels; the switch --lw1).  Step 4 of the build.

Two kinds of plan step exist only in the LW1 forms:

1. THE DEDUCTION STEPS deduce_at_by_elimination and deduce_not_elsewhere
   (design 7.5, Hani R37).  They are plan steps that are not executed: the
   dispatcher opens them as every step (dispatch_begin), this module prints
   one line and writes one ledger row 'lw1_deduction', counts them, and the
   dispatcher closes them 'ok'.  No motion, no look, no belief change.  They
   are not actions of the episode (tools/episode_metrics.py leaves them out
   of the action counts and counts them as "deduction steps in plans").
2. THE LOOK look_none(?o ?h ?v ?q), "?o is seen in none of its candidate
   regions in clear view".  It is look's physical action: the same handler
   (sensing/look_action.handle_look_action, unchanged), one render, every
   named region judged and written as for look.  Only the decision whether
   the plan goes on is its own (design 7.2), made here:
     the assumed set A: the regions r with (look_for ?o r) in the plan's init
       and (look_clear ?q r) in the PLAN's state at that step: (reveals ?q r)
       in the init, and no (blocks_look_at x b ?q r) whose body x the plan
       believes standing at b at that step (the init's "known at" facts,
       changed by the plan's own steps before this one).  "Believes" is our
       reading of "in clear view" (Hani R55, as the domain text's
       look_blocked has it): only a body KNOWN at a place blocks; a body
       nobody knows of does not, in the plan's state or here;
     the plan goes on when (i) the target was found in no region (read from
       found_in, not from registered), (ii) every region of A left the
       registry (the render cleared it, or it had left before), and (iii)
       nothing was registered (R's rule; the dispatcher's own branch);
     otherwise the plan ends with the new reason look_none_found (the target
       was seen) or look_none_blocked (a region of A stayed blocked or
       unlocalizable).  A stale precondition stays the handler's;
     when A does not hold the plan's own region ?h, the executor's reading
       of the plan's state differs from the planner's (the planner needed
       (look_clear ?q ?h) for the step).  The step then never ends
       look_none_ok: it ends as a stale precondition, through the handler's
       own field and the dispatcher's own lines (status 'stale_precondition',
       reason look_stale_precondition; no new reason), with one log line, and
       the plan ends there.  The render was made before this is judged, so
       what it saw is written as for every look.
   R's strike rules key on R's reason strings and cannot fire on these.

   Two things the handler does that look_none takes as they are:
   - found_in is the handler's, and the handler judges every named region
     for the MISSION target, whatever ?o is (look_action._judged_body).
     look_none_found therefore means "the mission target was seen".  That is
     ?o on find_dice (one hidden object).  On a task with more than one
     hidden object a look_none for another ?o would be judged by the mission
     target's sighting, not by ?o's.
   - the handler's strike rule treats the planned region ?h apart
     (look_action._struck: an interior region whose cover still stands over
     it takes a strike only when it is ?h).  For look_none ?h is one region
     of A, whichever the planner bound, so which region of A can take that
     strike follows the binding.

MODEL and IMPLEMENTATION (Hani R50): the two deduction steps and look_none
are LW1's model; this module is how our executor treats them.
"""

from console.run_logger import ledger_event
from planning.lw1_domain import LW1_DEDUCTION_ACTIONS, LW1_LOOK_ACTIONS

DEDUCE = LW1_DEDUCTION_ACTIONS
LOOK_NONE = LW1_LOOK_ACTIONS[0]
LOOK_NONE_FOUND = 'look_none_found'
LOOK_NONE_BLOCKED = 'look_none_blocked'
LOOK_NONE_OK = 'look_none_ok'

# The deduction steps dispatched in this process, by name (the tests of step
# 4 read it; brief 7.5: a step without a branch would close 'ok' unseen).
COUNTS = {name: 0 for name in DEDUCE}

# The look_none step being dispatched: (assumed regions) while do_look runs
# for it, else None, and the plan's own region ?h of that step.  Set and
# cleared by do_look_none only.
_CURRENT = None
_PLANNED = None
STALE = 'look_stale_precondition'      # the handler's own reason (look_action._stale)


def _name(x):
    return str(getattr(x, 'name', x))


def deduction_step(plan_id, step, name, params):
    """One deduction step: logged, counted, not executed (design 7.5)."""
    args = [_name(x) for x in params]
    COUNTS[name] += 1
    print(f"    [lw1] deduction step (planned, not executed): {name}({', '.join(args)})")
    ledger_event('lw1_deduction', plan_id=plan_id, step=step, action=name, args=args)


def believed_at(init, plan, i):
    """The (object, boxel) pairs the plan believes "known at" just before its
    step i: the init's K_at (form 1) or obj_at_boxel (form 2) facts, changed
    by steps 0 to i-1 as their effects say (pick takes the pair away; place,
    place_hiding, stack, look and deduce_at_by_elimination write one)."""
    at = {(_name(f[1]), _name(f[2])) for f in init
          if f[0] in ('K_at', 'obj_at_boxel') and len(f) == 3}
    for step in plan[:i]:
        name, args = step[0], [_name(x) for x in step[1:]]
        if name == 'pick':
            at.discard((args[0], args[1]))
        elif name in ('place', 'place_hiding', 'look', 'deduce_at_by_elimination'):
            at.add((args[0], args[1]))
        elif name == 'stack':
            at.add((args[0], args[0]))
    return at


def assumed_regions(init, plan, i, obj, q_name):
    """Design 7.2's set A of the look_none at plan step i."""
    at = believed_at(init, plan, i)
    cands = {_name(f[2]) for f in init if f[0] == 'look_for' and _name(f[1]) == obj}
    shown = {_name(f[2]) for f in init if f[0] == 'reveals' and _name(f[1]) == q_name}
    blocked = {_name(f[4]) for f in init
               if f[0] == 'blocks_look_at' and _name(f[3]) == q_name
               and (_name(f[1]), _name(f[2])) in at}
    return sorted((cands & shown) - blocked)


def do_look_none(st, env, i, params, do_look):
    """Dispatch a look_none: look's handler through the dispatcher's own
    do_look, with look_none's decision (judge, below).  Returns what do_look
    returns (True: the plan ends here)."""
    global _CURRENT, _PLANNED
    q_name = _name(params[3])
    _CURRENT = assumed_regions(st.setup.planner.last_init, st.round.plan, i,
                               str(params[0]), q_name)
    _PLANNED = str(params[1])
    try:
        return do_look(st, env, params)
    finally:
        _CURRENT = _PLANNED = None


def judge(look_result, registry):
    """look_none's decision on the handler's result; the result unchanged
    when no look_none is being dispatched (every look of arm R and every
    look of the LW1 forms)."""
    if _CURRENT is None or look_result.stale:
        return look_result
    assumed = _CURRENT
    left = [r for r in assumed if registry.get_boxel(r) is not None]
    if _PLANNED not in assumed:
        # The executor's reading of the plan's state is not the planner's:
        # never look_none_ok.  A stale precondition by the handler's own
        # field, so the dispatcher's own lines end the step and the plan.
        look_result.continue_, look_result.reason = False, STALE
        look_result.stale = (f"look_none: the executor's assumed set {assumed} does not "
                             f"hold the plan's region {_PLANNED}")
        print(f"    [lw1] look_none: stale precondition: the executor's assumed set "
              f"{assumed} does not hold the plan's region {_PLANNED}; the plan ends here "
              f"(what the render saw is written as for every look)")
    elif look_result.found_in is not None:
        look_result.continue_, look_result.reason = False, LOOK_NONE_FOUND
    elif left:
        look_result.continue_, look_result.reason = False, LOOK_NONE_BLOCKED
    else:
        look_result.continue_, look_result.reason = True, LOOK_NONE_OK
    if not look_result.stale:
        print(f"    [lw1] look_none: assumed {assumed}, still in the registry {left}, "
              f"found in {look_result.found_in}: {look_result.reason}")
    ledger_event('lw1_look_none', assumed=assumed, planned=_PLANNED, left=left,
                 found_in=look_result.found_in, reason=look_result.reason)
    return look_result
