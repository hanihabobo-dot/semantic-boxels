"""The SB arm in the Wumpus world (path 10): our determinise-and-replan loop
driving the robot.

    run_sb(env, max_steps=500, narrate=None, arm='k0', seed=0, source='hidden')

PLAN.md of this track has the design; in short.  The domain is SB's own m8
domain (arm K0), or that text plus a declared delta (K0c, K1, K1d: wumpus/
sb_domain.py).  The planner call is ``pddlstream.algorithms.meta.solve`` with
the keywords ``PDDLStreamPlanner.plan`` uses and the defaults ``run boxels``
gives them; no stream is declared, the motions and the pick configurations
are static init facts (wumpus/sb_problem.py).  The belief is SB's own
``belief.BeliefState`` (per region: unknown, not_here, found; about the
gold only).  The loop is Phase 5 of test_full_pipeline.py for three actions:

    plan (optimistic: the gold is assumed in the cell that is sensed)
    execute action by action
      move   -> env.move(destination)           (a death or a failure ends it)
      sense  -> env.perceive(); the belief learns whether the gold is there;
                if it is not, the optimistic outcome is refuted: stop the plan
      pick   -> env.grab()
    replan with the updated belief, until the gold is held

Nothing edits a plan between the planner and the executor.  A move into an
unknown cell is allowed in K0 (SB's treatment of unknown space: ``move`` has
no precondition on the destination); K0c, K1 and K1d restrict it in the domain.

The controller reaches the world only through the env's cells(), adjacent(),
robot_cell(), perceive(), move(), grab(), registry and show_knowledge();
``_Blind`` hides everything else (there is no truth() to call, and the proxy
raises on any other attribute).  Besides the env, K1d gets ``declared``, the
cells where the problem rules out a hazard, read from the problem file and
not from the world.  The init shuffle uses a private RNG seeded
from (arm, source, size, seed), so a grid run and a robot run of the same
instance make the same plans.  What the floor shows (env.show_knowledge) is the
per-cell form of wumpus/knowledge.py, built from the percepts by
``knowledge_dict``; it is output only, and a test runs the same episodes with
the display on, with a no-op display and with none, and compares the planner
inputs and the traces.

Returns {'outcome': 'success' | 'death' | 'stuck' | 'step_limit' | 'error',
'reason': str, 'sb': the record (plans, trace, percept and belief logs for
wumpus/sb_audit.py)}.
"""
import contextlib
import io
import os
import random
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from wumpus import sb_domain, sb_problem                       # noqa: E402

PLANNER = 'ff-astar2'              # run_logger --planner default
PLAN_TIMEOUT_S = 60.0              # SB's --max-plan-time default is 1800 s (TAMP scale)
EPISODE_TIMEOUT_S = 600.0
STREAM_PDDL = '(define (stream wumpus-grid))\n'     # none of SB's four streams is needed on a grid
EFFORT_WEIGHT, INITIAL_COMPLEXITY = '1', 3          # run_logger defaults, via search_options_from
_SUMMARY = re.compile(r'Summary: \{([^}]*)\}')


class _Blind:
    """What a controller may touch of an env; everything else raises."""
    _ALLOWED = frozenset(('cells', 'adjacent', 'robot_cell', 'perceive', 'move', 'grab',
                          'registry', 'show_knowledge'))

    def __init__(self, env):
        object.__setattr__(self, '_e', env)

    def __getattr__(self, name):
        if name in _Blind._ALLOWED:
            return getattr(self._e, name)
        raise AttributeError(f'the SB controller has no access to {name!r}')

    def __setattr__(self, name, value):
        raise AttributeError('the SB controller may not change its env')


def safe_sets(arm, visited, no_breeze, no_stench, nbrs, declared=None):
    """(safe, cleared of pits, cleared of the wumpus): K0 and K0c know only the
    perceived cells; K1 adds the neighbours of a perceived cell that felt no
    breeze (pits) or no stench (wumpus); K1d also the cells where the problem
    rules out a hazard (declared: {'no_pit': cells, 'no_wumpus': cells}).  The same
    rule as the derived predicates of the K1 and K1d domains, in Python, for
    the display and the audit."""
    pit_ok, wum_ok = set(visited), set(visited)
    if arm in ('k1', 'k1d'):
        for c in no_breeze:
            pit_ok.update(nbrs[c])
        for c in no_stench:
            wum_ok.update(nbrs[c])
        if arm == 'k1d' and declared:
            pit_ok.update(declared.get('no_pit', ()))
            wum_ok.update(declared.get('no_wumpus', ()))
        return pit_ok & wum_ok, pit_ok, wum_ok
    return set(visited), pit_ok, wum_ok


def knowledge_dict(arm, percepts, nbrs, declared=None):
    """The belief in the painter's per-cell form (wumpus/knowledge.py, path 4):

        {cell: {'wumpus': V, 'pit': V, 'gold': V, 'visited': bool}}   V: 'yes' | 'no' | 'maybe'

    A cell left out, or a key left out, means 'maybe' (and 'visited' False): the
    controller sends only what it knows.  percepts: {perceived cell: (stench,
    breeze, glitter)}.  Built from ``safe_sets``, so the cells shown cleared are
    exactly the cells of the belief the audit checks:

      K0, K0c  each perceived cell: wumpus 'no' and pit 'no' (the robot stood
               there alive), gold 'yes' where it glittered and 'no' where it did
               not, visited; nothing else, because SB's belief has no place for
               a hazard
      K1       also every unperceived neighbour of a perceived cell that felt no
               breeze (pit 'no') or no stench (wumpus 'no'), each on its own;
               the gold is left out there, it may be in that cell
      K1d      also the cells where the problem rules out a pit or a wumpus

    Never 'yes' for a hazard: no arm ever concludes that one is present.  Pure
    and output only: nothing a decision reads comes back from it."""
    visited = set(percepts)
    no_breeze = [c for c, p in percepts.items() if not p[1]]
    no_stench = [c for c, p in percepts.items() if not p[0]]
    _safe, pit_ok, wum_ok = safe_sets(arm, visited, no_breeze, no_stench, nbrs, declared)
    out = {}
    for c in sorted(pit_ok | wum_ok):
        e = {}
        if c in pit_ok:
            e['pit'] = 'no'
        if c in wum_ok:
            e['wumpus'] = 'no'
        if c in percepts:
            e['gold'] = 'yes' if percepts[c][2] else 'no'
            e['visited'] = True
        out[c] = e
    return out


def solve_plan(domain_text, init, goal=sb_problem.GOAL, max_time=PLAN_TIMEOUT_S):
    """One planner call as ``PDDLStreamPlanner.plan`` makes it.  Returns (plan,
    seconds, the solver's summary line): plan is a list of (name, arg, ...)
    tuples or None."""
    from planning import pddlstream_planner as P    # adds pddlstream_lib to sys.path
    from pddlstream.language.constants import PDDLProblem
    problem = PDDLProblem(domain_text, {}, STREAM_PDDL, {}, init, goal)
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


def _console_actions(plan):
    """The plan in the console's words: move to a cell, perceive it, grab."""
    out = []
    for a in plan:
        if a[0] == 'move':
            out.append(('move', a[3]))
        elif a[0] == 'sense':
            out.append(('perceive', a[2]))
        elif a[0] == 'pick':
            out.append(('grab', a[2]))
        else:
            out.append((a[0],))
    return out


def run_sb(env, max_steps=500, log=print, narrate=None, arm='k0', seed=0, source='hidden',
           max_time=EPISODE_TIMEOUT_S, plan_max_time=PLAN_TIMEOUT_S, observer=None, declared=None,
           near=None):
    """The SB controller.  env: the WumpusEnv interface (the runner's wrapper, a
    GridEnv or a WumpusEnv).  observer(event, data), if given, is told of every
    planner input ('plan_input': plan_no, init as the planner got it, domain
    sha) and output ('plan_output'); it is for tests and never feeds a decision.
    declared (K1d only): {'no_pit': cells, 'no_wumpus': cells}, the cells where
    the problem rules out a pit or a wumpus (LW1 knows the same from its
    problem); it never says where the gold is, so the arm still looks for it."""
    from sensing.belief import BeliefState          # SB's own class, as is
    if arm not in sb_domain.ARMS:
        raise ValueError(f'unknown arm {arm!r}')
    if (arm == 'k1d') != (declared is not None):
        raise ValueError('declared facts go with arm k1d, and k1d needs them')
    declared = None if declared is None else {'no_pit': sorted(set(declared.get('no_pit', ()))),
                                              'no_wumpus': sorted(set(declared.get('no_wumpus', ())))}
    env = _Blind(env)
    t_start = time.time()
    cells = list(env.cells())
    n = int(round(len(cells) ** 0.5))
    nbrs = {}
    adj_pairs = list(env.adjacent())
    # near (the continuous Wumpus): the ordered pairs (c, b) where a percept taken in c tells
    # about b; the percept rules read them, the motions stay env.adjacent().  None: the grid,
    # where both are the cell adjacency.
    near = None if near is None else list(near)
    for c in cells:
        nbrs[c] = []
    for a, b in (adj_pairs if near is None else near):
        nbrs.setdefault(a, []).append(b)
    domain_text, domain_sha = sb_domain.domain_text(arm)
    writer = sb_problem.InitWriter(cells, adj_pairs, arm, near_pairs=near)
    rng = random.Random(f'sb:{arm}:{source}:{n}:{seed}')
    belief = BeliefState(cells, sb_problem.OBJ)
    percepts = {}                                   # perceived cell -> (stench, breeze, glitter)
    st = {'actions': 0, 'moves': 0, 'senses': 0, 'trace': [], 'plans': [], 'percepts_log': [],
          'knowledge_log': [], 'moves_log': []}
    has_show = hasattr(env, 'show_knowledge')

    def types():
        return {c: env.registry.get_boxel(c).boxel_type.value for c in cells}

    def beliefs(plan_no, snapshot=True):
        """The belief now: (safe, cleared of pits, cleared of the wumpus), logged and shown."""
        visited = set(percepts)
        nb = [c for c, p in percepts.items() if not p[1]]
        ns = [c for c, p in percepts.items() if not p[0]]
        safe, pit_ok, wum_ok = safe_sets(arm, visited, nb, ns, nbrs, declared)
        if snapshot:
            st['knowledge_log'].append({'at': st['actions'], 'plan': plan_no, 'safe': sorted(safe),
                                        'gold_known': belief.target_found_in is not None})
            if has_show:
                env.show_knowledge(knowledge_dict(arm, percepts, nbrs, declared))
        return safe, pit_ok, wum_ok

    def done(outcome, reason):
        st['wall_s'] = time.time() - t_start
        st['planner_calls'] = len(st['plans'])
        st['planning_s'] = sum(p['time_s'] for p in st['plans'])
        return {'outcome': outcome, 'reason': reason,
                'sb': dict(st, arm=arm, domain_sha=domain_sha, seed=seed, source=source, size=n,
                           declared=declared)}

    def act(name, arg):
        st['actions'] += 1
        st['trace'].append(f'{name} {arg}')

    plan_no = 0
    beliefs(0)
    while True:
        if st['actions'] >= max_steps:
            return done('step_limit', f'{max_steps} actions')
        if time.time() - t_start > max_time:
            return done('stuck', f'reached the episode time limit ({max_time:.0f} s)')
        if not belief.get_unknown_shadows():
            return done('stuck', 'every cell was sensed and the gold was not found')
        plan_no += 1
        here = env.robot_cell()
        ty = types()
        known_empty = {c for c in cells if ty[c] == 'free_space'} | set(belief.get_known_empty_shadows())
        safe, pit_ok, wum_ok = beliefs(plan_no, snapshot=False)
        init = writer.init(ty, known_empty, here,
                           no_breeze=[c for c, p in percepts.items() if not p[1]],
                           no_stench=[c for c, p in percepts.items() if not p[0]],
                           declared_no_pit=declared['no_pit'] if declared else (),
                           declared_no_wumpus=declared['no_wumpus'] if declared else ())
        rng.shuffle(init)
        if narrate is not None:
            narrate.thinking(plan_no=plan_no, visited=len(percepts), safe=len(safe),
                             maybe_pit=len(cells) - len(pit_ok),
                             maybe_wumpus=len(cells) - len(wum_ok), gold_known=False)
        if observer is not None:
            observer('plan_input', {'plan_no': plan_no, 'init': list(init), 'domain_sha': domain_sha,
                                    'here': here})
        plan, dt, summary = solve_plan(domain_text, init, max_time=plan_max_time)
        if observer is not None:
            observer('plan_output', {'plan_no': plan_no, 'plan': plan})
        if narrate is not None:
            narrate.plan(None if plan is None else _console_actions(plan), dt)
        st['plans'].append({'n': plan_no, 'time_s': dt, 'here': here, 'known_safe': len(safe),
                            'actions': None if plan is None else [' '.join(map(str, a)) for a in plan],
                            'solver': summary})
        if plan is None:
            return done('stuck', 'the planner found no plan')
        for a in plan:
            if st['actions'] >= max_steps:
                return done('step_limit', f'{max_steps} actions')
            name = a[0]
            if name == 'move':
                dest = a[3]
                st['moves_log'].append([st['actions'], dest])
                r = env.move(dest)
                act('move', dest)
                st['moves'] += 1
                if r.get('dead'):
                    return done('death', str(r['dead']))
                if not r.get('ok'):
                    return done('error', f"move to {dest} failed: {r.get('why')}")
            elif name == 'sense':
                cell = a[2]
                if env.robot_cell() != cell:
                    return done('error', f'a sense of {cell} planned away from it (robot at {env.robot_cell()})')
                r = env.perceive()
                act('perceive', cell)
                st['senses'] += 1
                if not r.get('ok'):
                    return done('error', f"perceive failed: {r.get('why')}")
                percepts[cell] = (bool(r['stench']), bool(r['breeze']), bool(r['glitter']))
                st['percepts_log'].append([st['actions'], cell, bool(r['stench']), bool(r['breeze']),
                                           bool(r['glitter'])])
                belief.mark_sensed(cell, bool(r['glitter']))
                beliefs(plan_no)
                if not r['glitter']:
                    break                       # the optimistic outcome is refuted: replan
            elif name == 'pick':
                cell = a[2]
                r = env.grab()
                act('grab', cell)
                if r.get('held'):
                    return done('success', 'the gold is held')
                return done('error', f"grab failed: {r.get('why')}")
            else:
                return done('error', f'an action the loop does not know: {a!r}')
