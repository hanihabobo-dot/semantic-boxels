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
       changed by the plan's own steps before this one);
     the plan goes on when (i) the target was found in no region (read from
       found_in, not from registered), (ii) every region of A left the
       registry (the render cleared it, or it had left before), and (iii)
       nothing was registered (R's rule; the dispatcher's own branch);
     otherwise the plan ends with the new reason look_none_found (the target
       was seen) or look_none_blocked (a region of A stayed blocked or
       unlocalizable).  A stale precondition stays the handler's.
   R's strike rules key on R's reason strings and cannot fire on these.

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
# for it, else None.  Set and cleared by do_look_none only.
_CURRENT = None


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
    global _CURRENT
    q_name = _name(params[3])
    _CURRENT = assumed_regions(st.setup.planner.last_init, st.round.plan, i,
                               str(params[0]), q_name)
    try:
        return do_look(st, env, params)
    finally:
        _CURRENT = None


def judge(look_result, registry):
    """look_none's decision on the handler's result; the result unchanged
    when no look_none is being dispatched (every look of arm R and every
    look of the LW1 forms)."""
    if _CURRENT is None or look_result.stale:
        return look_result
    assumed = _CURRENT
    left = [r for r in assumed if registry.get_boxel(r) is not None]
    if look_result.found_in is not None:
        look_result.continue_, look_result.reason = False, LOOK_NONE_FOUND
    elif left:
        look_result.continue_, look_result.reason = False, LOOK_NONE_BLOCKED
    else:
        look_result.continue_, look_result.reason = True, LOOK_NONE_OK
    print(f"    [lw1] look_none: assumed {assumed}, still in the registry {left}, "
          f"found in {look_result.found_in}: {look_result.reason}")
    ledger_event('lw1_look_none', assumed=assumed, left=left,
                 found_in=look_result.found_in, reason=look_result.reason)
    return look_result
