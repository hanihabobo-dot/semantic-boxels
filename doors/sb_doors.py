"""Our arm on Doors (paper jobs 2026-11-19, job D): determinise and replan with
SB's own belief class and SB's planner call (``solve`` below).

    run_sb_doors(env, max_steps=None, plan_max_time=60.0) -> {'outcome', 'reason', 'sb': record}

What it knows and how it plans:
- The cells, their adjacency, the start, the goal and which columns are open
  everywhere (the problem file's static facts) come from the env.  Nothing of
  the hidden state is read.
- Each door column's open cell is an unknown location, kept in one
  ``belief.BeliefState`` per column (the class SB uses for the target object:
  each cell of the column is a region that is unknown, not_here or found, and
  the opening is in exactly one of them, which is that class's own meaning).
  The column's region of candidate cells shrinks with every 'no' bit.
- Planning is optimistic, as SB treats unknown space: a door cell is passable
  unless the belief has ruled it out (not_here, or another cell of the column
  found).  One planner call (pddlstream's solve with FF, with the keywords
  ``PDDLStreamPlanner.plan`` uses) gives a path to the goal over the passable cells.
- Execution: a move, then the arrival's percept (one bit about the column to
  the right, LW1's obs-open), which updates that column's belief.  The plan is
  dropped and a new one made when the belief rules out a cell the rest of the
  plan enters, or when a move is refused (the cell was closed: not_here).
  Nothing edits a plan; the loop only stops executing it.
Hand-written parts (declared, review 2026-11-19): ``passable`` closes the other
cells of a column once one is found (BeliefState records ``target_found_in`` but
holds no one-of logic itself; this is the single-target reading of it), and
``learn`` is the sensing model (the bit names the cell to the right).  The
record counts, per plan, the cells the found rule alone left out
(found_rule_cells).  No other deduction: a column whose other cells are all
ruled out is not 'concluded' open, it simply stays the only passable cell.
"""
import contextlib
import io
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from doors.world import cell_cr                                # noqa: E402

DOMAIN = """(define (domain doors-sb)
  (:requirements :strips)
  (:predicates (at ?c) (adj ?a ?b) (passable ?c))
  (:action move
    :parameters (?a ?b)
    :precondition (and (at ?a) (adj ?a ?b) (passable ?b))
    :effect (and (not (at ?a)) (at ?b))))
"""
OPENING = 'opening'


class _Blind:
    _ALLOWED = frozenset(('cells', 'adjacent', 'robot_cell', 'goal_cell', 'open_columns',
                          'perceive', 'move'))

    def __init__(self, env):
        object.__setattr__(self, '_e', env)

    def __getattr__(self, name):
        if name in _Blind._ALLOWED:
            return getattr(self._e, name)
        raise AttributeError(f'the SB controller has no access to {name!r}')

    def __setattr__(self, name, value):
        raise AttributeError('the SB controller may not change its env')


PLANNER = 'ff-astar2'                               # run_logger's --planner default
# No stream is needed on a grid; the text is the one the published Doors runs used.
STREAM_PDDL = '(define (stream wumpus-grid))\n'
EFFORT_WEIGHT, INITIAL_COMPLEXITY = '1', 3          # run_logger's defaults, via search_options_from
_SUMMARY = re.compile(r'Summary: \{([^}]*)\}')


def solve(init, goal, max_time):
    """One planner call as ``PDDLStreamPlanner.plan`` makes it.  Returns (plan,
    seconds, the solver's summary line): plan is a list of (name, arg, ...)
    tuples or None."""
    from planning import pddlstream_planner as P    # adds pddlstream_lib to sys.path
    from pddlstream.language.constants import PDDLProblem
    problem = PDDLProblem(DOMAIN, {}, STREAM_PDDL, {}, init, goal)
    buf = io.StringIO()
    t0 = time.perf_counter()
    with contextlib.redirect_stdout(buf):
        plan, _cost, _cert = P.solve(
            problem, algorithm='adaptive', max_time=max_time, unit_costs=False,
            planner=PLANNER, verbose=False, search_sample_ratio=P.SEARCH_SAMPLE_RATIO,
            **P.search_options_from(EFFORT_WEIGHT, INITIAL_COMPLEXITY))
    dt = time.perf_counter() - t0
    m = None
    for m in _SUMMARY.finditer(buf.getvalue()):
        pass
    actions = None if plan is None else [(a.name,) + tuple(a.args) for a in plan]
    return actions, dt, (m.group(1) if m else '')


def run_sb_doors(env, max_steps=None, plan_max_time=60.0, max_time=600.0):
    from sensing.belief import BeliefState           # SB's own class, as is
    env = _Blind(env)
    t0 = time.time()
    cells = list(env.cells())
    n = max(cell_cr(c)[0] for c in cells)
    max_steps = max_steps or 10 * n * n
    adj = list(env.adjacent())
    open_cols = set(env.open_columns())
    goal = env.goal_cell()
    cols = {}
    for c in cells:
        col, _row = cell_cr(c)
        if col not in open_cols:
            cols.setdefault(col, []).append(c)
    beliefs = {col: BeliefState(cs, OPENING) for col, cs in cols.items()}
    st = {'actions': 0, 'moves': 0, 'blocked': 0, 'plans': [], 'trace': [], 'percepts': []}

    def passable(c):
        col, _ = cell_cr(c)
        if col in open_cols:
            return True
        b = beliefs[col]
        if b.target_found_in is not None:
            return b.target_found_in == c
        return b.shadow_status.get(c) == 'unknown'

    def learn(cell, bit):
        st['percepts'].append([st['actions'], cell, bit])
        if bit is None:
            return
        col, row = cell_cr(cell)
        right = f'p{col + 1}-{row}'
        beliefs[col + 1].mark_sensed(right, found=bool(bit))

    def done(outcome, reason):
        st['wall_s'] = time.time() - t0
        st['planner_calls'] = len(st['plans'])
        st['planning_s'] = sum(p['time_s'] for p in st['plans'])
        st['region_sizes'] = {str(col): len(b.get_unknown_shadows()) for col, b in beliefs.items()}
        return {'outcome': outcome, 'reason': reason, 'sb': dict(st, size=n)}

    r = env.perceive()                                 # LW1's start action senses once
    learn(r['cell'], r['door_in_my_row'])
    while env.robot_cell() != goal:
        if st['actions'] >= max_steps:
            return done('step_limit', f'{max_steps} actions')
        if time.time() - t0 > max_time:
            return done('timeout', f'{max_time:.0f} s')
        here = env.robot_cell()
        # cells left out only by the found rule (another cell of their column was found), per plan
        st.setdefault('found_rule_cells', []).append(sum(
            1 for c in cells if not passable(c) and cell_cr(c)[0] not in open_cols
            and beliefs[cell_cr(c)[0]].shadow_status.get(c) == 'unknown'))
        init = [('at', here)] + [('adj', a, b) for a, b in adj] + \
               [('passable', c) for c in cells if passable(c)]
        plan, dt, summary = solve(init, ('at', goal), plan_max_time)
        st['plans'].append({'n': len(st['plans']) + 1, 'here': here, 'time_s': dt,
                            'length': None if plan is None else len(plan), 'solver': summary})
        if plan is None:
            return done('stuck', 'the planner found no plan')
        for k, a in enumerate(plan):
            dest = a[2]
            if not passable(dest):
                break                                # the belief ruled this cell out: replan
            res = env.move(dest)
            st['actions'] += 1
            st['trace'].append(f'move {dest}')
            if not res.get('ok'):
                return done('error', f"move to {dest} failed: {res.get('why')}")
            if res.get('blocked'):
                st['blocked'] += 1
                col, _ = cell_cr(dest)
                beliefs[col].mark_sensed(dest, found=False)
                break
            st['moves'] += 1
            r = env.perceive()
            learn(r['cell'], r['door_in_my_row'])
            if env.robot_cell() == goal:
                break
            if any(not passable(b[2]) for b in plan[k + 1:]):
                break
    return done('success', 'at the goal')
