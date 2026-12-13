"""C-07: the record's plan_count is the number of planning rounds.

main()'s loop adds one to plan_count at the head of every round.  A round
that ends as all_searched (or as target_lost, its relabel) breaks before
any planner.plan() call, and a no_plan_while_holding round broke before
its planning time went into total_plan_time and plan_times.  So both
endings filed a plan_count one above len(plan_times), and the second lost
the time of its last two plan() calls.  The record now takes plan_count
from len(plan_times), and the no_plan_while_holding round's time counts.

main() builds a whole scene, so these tests run the loop's own statements
from its head to the classification of a failed plan (the dispatch of a
plan is left out): taken from the source by ast, compiled as they are, and
run with stand-ins for the names they use.  The record's plan_count is the
expression main() passes to report_run_outcome, evaluated after the loop.

Since main() was cut into functions these statements stand in three
places: the loop itself in main(), and plan_or_stop and
no_plan_ends_episode, which the loop calls before execute_plan (the
dispatch; its first statement is the "Plan:" print the loop was cut at).
The two functions are compiled from the source with the loop.  The names
the statements use are fields of the episode state st now, so the stand-ins
are fields of a stand-in st; what was a global of the file stays a name.
The report_run_outcome call stands in report_episode.
"""
import ast
import contextlib
import types
import typing
from pathlib import Path

from world import interior_regions
from world import uniform_grid
from world import voxbox
from sensing.belief import BeliefState

SOURCE_PATH = Path(__file__).resolve().parents[1] / 'test_full_pipeline.py'
TARGET = 'green_object'
HELD = 7
GOAL = ('holding', TARGET)


def _main():
    """The file's functions by name: main() and the functions cut out of it
    (their first parameter is the episode state st), defined in the file or
    in a file beside it that it imports them from by name."""
    tree = ast.parse(SOURCE_PATH.read_text(encoding='utf-8'))
    defs = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
    for imp in tree.body:
        other = SOURCE_PATH.parent / f'{getattr(imp, "module", None)}.py'
        if isinstance(imp, ast.ImportFrom) and other.exists():
            names = {a.name for a in imp.names}
            defs += [n for n in ast.parse(other.read_text(encoding='utf-8')).body
                     if isinstance(n, ast.FunctionDef) and n.name in names]
    fns = {n.name: n for n in defs if n.name == 'main'
           or [a.arg for a in n.args.args][:1] == ['st']}
    assert len(fns) == len([n for n in defs if n.name in fns])   # each name once
    return fns


def _planning_rounds(fns):
    """main()'s loop up to the dispatch of a plan, with the functions of the
    file these statements call, compiled with the file's own name and line
    numbers."""
    (loop,) = [n for n in fns['main'].body if isinstance(n, ast.While)
               and ast.unparse(n.test) == 'not _loop_done(st)']
    # the dispatch: the loop's call of execute_plan, whose first statement
    # is the print the loop was cut at
    (cut,) = [i for i, s in enumerate(loop.body)
              if isinstance(s, ast.If)
              and ast.unparse(s.test) == 'execute_plan(st, env)']
    first = fns['execute_plan'].body[0]
    assert isinstance(first, ast.Expr)
    assert ast.unparse(first).startswith("print(f'Plan: ")
    rounds = ast.copy_location(
        ast.While(test=loop.test, body=loop.body[:cut], orelse=[]), loop)
    called = dict.fromkeys(c.func.id for s in rounds.body for c in ast.walk(s)
                           if isinstance(c, ast.Call) and isinstance(c.func, ast.Name))
    cut_out = [fns[name] for name in called if name in fns]
    assert cut_out                         # plan_or_stop, no_plan_ends_episode
    return compile(ast.Module(body=cut_out + [rounds], type_ignores=[]),
                   str(SOURCE_PATH), 'exec')


def _record_plan_count(fns):
    """The plan_count main() passes to report_run_outcome (through
    report_episode: the one call in main() and the functions cut out of
    it)."""
    (call,) = [n for fn in fns.values() for n in ast.walk(fn)
               if isinstance(n, ast.Call)
               and ast.unparse(n.func) == 'report_run_outcome']
    (value,) = [k.value for k in call.keywords if k.arg == 'plan_count']
    return compile(ast.Expression(body=value), str(SOURCE_PATH), 'eval')


class _Clock:
    """time.perf_counter; only the planner moves it on."""
    def __init__(self):
        self.now = 0.0

    def perf_counter(self):
        return self.now


class _Planner:
    """planner.plan returns the given plans in turn, and each call takes
    the given seconds on the clock."""
    def __init__(self, clock, plans, seconds):
        self.clock, self.plans, self.seconds = clock, list(plans), list(seconds)
        self.goals = []
        self.held = []                  # the held object each call was told
        self.m8_views = self.last_m8_stats = self.last_init = None
        self.last_look_stats = None            # path 9's per-plan look stats (track/look)
        self.last_no_plan_binding_death = None
        self.streams = types.SimpleNamespace(ungraspable_objects=set())

    def plan(self, goal, **kwargs):
        self.goals.append(goal)
        self.held.append(kwargs.get('held_obj'))
        self.clock.now += self.seconds.pop(0)
        return self.plans.pop(0)


def _ignore(*args, **kwargs):
    return None


def _run(unknown_shadows, plans, seconds, held_body_id=None, belief=None,
         clock_now=0.0, held_name=None):
    """The rounds of a holding goal; unknown_shadows is what the belief
    reports at the head of each round, or belief is a real BeliefState (M7's
    suspension) and clock_now the clock at the first head.  Returns the
    episode state after the loop, the record's plan_count and the planner."""
    main = _main()
    clock = _Clock()
    clock.now = clock_now
    planner = _Planner(clock, plans, seconds)
    heads = iter(unknown_shadows or [])
    if belief is None:
        belief = types.SimpleNamespace(
            get_unknown_shadows=lambda: next(heads),
            get_known_empty_shadows=lambda: [],
            get_parked_shadows=lambda: [], occluders_moved={},
            release_suspended=lambda now: [], get_suspended_shadows=lambda: [])
    # The stand-ins that were names of main() are fields of st, each in the
    # group episode_state.py gives it; st.round is bound by plan_or_stop.
    st = types.SimpleNamespace(
        counts=types.SimpleNamespace(
            plan_count=0, plan_times=[], total_plan_time=0.0,
            observe_strikes={}, m8_per_plan=[],
            boxel_counts_per_replan=[]),
        ending=types.SimpleNamespace(exit_reason=None),
        opts=types.SimpleNamespace(gui=False, goal_kind='holding',
                                   unit_costs=False, show_free=False),
        strikes=types.SimpleNamespace(
            disturbed_counts={}, pick_giveup_marked_at={},
            pick_giveup_objects=set(), pick_parole_counts={},
            blocked_giveup_shadows=set()),
        setup=types.SimpleNamespace(
            belief=belief,
            registry=types.SimpleNamespace(
                dirty=False, get_boxel=lambda name: None,
                get_object_boxels=lambda: [], get_shadow_boxels=lambda: [],
                get_free_space_boxels=lambda: []),
            planner=planner,
            goal=GOAL, target_name=TARGET,
            planner_target_objects=[TARGET], stack_target_objects=[],
            on_relations={}, shadows=['s1', 's2'],
            shadow_occluder_map={}, body_id_to_name={HELD: 'red_object'},
            visible_target_locations={}, viz=None),
        hand=types.SimpleNamespace(held_body_id=held_body_id, held_name=held_name),
        arm=types.SimpleNamespace(current_config=None),
        round=types.SimpleNamespace())
    names = {
        'st': st,
        '_loop_done': lambda st: False,
        # M7's suspension (Hani, 2026-11-20): the channel of a release and
        # the suspension length in its line
        'provenance': lambda *a, **k: contextlib.nullcontext(),
        'execution': types.SimpleNamespace(M7_SUSPEND_S=120.0),
        'env': types.SimpleNamespace(
            sync_to_plan_client=_ignore,
            objects={n: types.SimpleNamespace(object_id=i)
                     for n, i in (('red_object', HELD), ('blue_object', HELD + 1))}),
        'world_eye': types.SimpleNamespace(snapshot=_ignore),
        'ledger_event': _ignore, 'ledger_plan': _ignore,
        'time': clock, 'Optional': typing.Optional,
        # BF#65's module (merged with C-07 on track/evalfinal): the rounds call it; off by default
        'interior_regions': interior_regions,
        # --grid-scope (Hani 9 Dec, the grid of cells only): the rounds label
        # the cells before the plan call; a no-op here (env has no grid)
        'uniform_grid': uniform_grid,
        # --grid-merge (Hani 12 Dec, voxbox): the rounds give the planner its
        # places; off here, so the registry itself
        'voxbox': voxbox,
        # stage 2 (Hani 13 Dec, voxel info): the planner's ids follow the
        # depth-box twins after the sync; a no-op here (no twins)
        '_refresh_plan_ids': _ignore,
        'args': types.SimpleNamespace(max_plan_time=60.0, log_level='quiet',
                                      planner='default'),
    }
    exec(_planning_rounds(main), names)
    return st, eval(_record_plan_count(main), names), planner


def test_all_searched_files_only_the_rounds_that_planned(capsys):
    # round 1 plans a sense; round 2 finds no unknown shadow and stops
    st, record, planner = _run([['s1'], []], [[('sense', 's1')]], [2.5])
    assert st.ending.exit_reason == 'all_searched'
    assert planner.goals == [GOAL]
    assert st.counts.plan_times == [2.5] and st.counts.total_plan_time == 2.5
    assert record == len(st.counts.plan_times) == 1
    # inside the loop the count is as it was: the last round is PLAN #2
    assert st.counts.plan_count == 2
    out = capsys.readouterr().out
    assert '=== PLAN #2 ===' in out and 'Searched all shadows' in out


def test_no_plan_while_holding_counts_its_last_round():
    # no mission plan (3 s) with an object held, and no disposal (1.25 s)
    st, record, planner = _run([['s1']], [None, None], [3.0, 1.25],
                               held_body_id=HELD, held_name='red_object')
    assert st.ending.exit_reason == 'no_plan_while_holding'
    assert planner.goals == [GOAL, ('handempty',)]
    assert st.counts.plan_times == [4.25]          # both calls of the round
    assert st.counts.total_plan_time == 4.25
    assert record == len(st.counts.plan_times) == 1
    assert st.counts.plan_count == 1


def test_planner_failed_counts_agree_as_before():
    # the endings after the time is counted are unchanged
    st, record, planner = _run([['s1'], ['s1']], [[('sense', 's1')], None],
                               [1.0, 2.0])
    assert st.ending.exit_reason == 'planner_failed'
    assert st.counts.plan_times == [1.0, 2.0] and st.counts.total_plan_time == 3.0
    assert record == st.counts.plan_count == 2


# ----- M7's suspension at the loop's head (Hani, 2026-11-20) -----------------

def _suspended_belief():
    """s1 seen empty, s2 suspended at the F9 give-up at t = 0 for 120 s."""
    b = BeliefState(['s1', 's2'], TARGET)
    b.mark_sensed('s1', found=False)
    b.suspend('s2', bodies={'red_object': 3}, now=0.0, seconds=120.0)
    return b


def test_only_a_suspended_region_left_ends_as_a_rediscovery_giveup(capsys):
    # the round ends before any planner call, failed, with its own reason
    st, record, planner = _run(None, [], [], belief=_suspended_belief(),
                               clock_now=60.0)
    assert st.ending.exit_reason == 'rediscovery_giveup'
    assert planner.goals == [] and record == 0
    out = capsys.readouterr().out
    assert "['s2'] suspended at the F9 give-up (M7), not searched" in out
    assert 'Searched all shadows' not in out


def test_a_suspension_whose_time_is_up_is_planned_for_again(capsys):
    b = _suspended_belief()
    st, record, planner = _run(None, [None], [1.0], belief=b, clock_now=120.0)
    assert b.shadow_status['s2'] == 'unknown' and not b.get_suspended_shadows()
    assert planner.goals == [GOAL]                   # the round planned, for s2
    assert st.ending.exit_reason == 'planner_failed'
    assert ('[M7] s2 is back in the search: its 120 s suspension at the F9 '
            'give-up is over') in capsys.readouterr().out


def test_the_planner_holds_the_name_the_plan_picked():
    # the pads hold body HELD (red_object's body), the pick was of
    # blue_object: both planner calls are told blue_object
    st, record, planner = _run([['s1']], [None, None], [3.0, 1.25],
                               held_body_id=HELD, held_name='blue_object')
    assert planner.held == ['blue_object', 'blue_object']
    assert st.ending.exit_reason == 'no_plan_while_holding'


def test_a_holding_goal_stops_on_the_planned_name_not_the_body():
    names = {}
    exec(compile(ast.Module(body=[_main()['_loop_done']], type_ignores=[]),
                 str(SOURCE_PATH), 'exec'), names)

    def done(held_body_id, held_name):
        return names['_loop_done'](types.SimpleNamespace(
            opts=types.SimpleNamespace(goal_kind='holding', goal_at_home=False),
            setup=types.SimpleNamespace(target_name=TARGET),
            hand=types.SimpleNamespace(held_body_id=held_body_id, held_name=held_name),
            arm=types.SimpleNamespace(at_home_ok=False)))
    assert done(HELD + 1, TARGET)        # the pads hold another body: the belief decides
    assert not done(HELD, 'red_object')
    assert not done(None, None)
