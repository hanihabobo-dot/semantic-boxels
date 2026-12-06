"""Plan B, step 2: the binding of the two names, the switch's route, and the
stand-ins' own rules (tracks/lw1boxels/planB/BUILDER_BRIEF.md, step 2).

Runs with the suites: no FF process and no Fast Downward process here (those
calls are in tests/test_ff_seam_calls.py, which runs apart).  The binding is
global to the process and the suites solve through PDDLStream inside pytest
(tests/test_look_domain.py:108-121), so every test that binds the names of
plan_streams takes the fixture `names`, whose monkeypatch puts the library's
own two objects back after the test; one test asserts that inside a single
test, and the last test of this file asserts it after all the others.  The
stand-ins' own rules are tested on pairs that are not bound (the library's
functions replaced by recorders) and on hand-built grounded tasks with the
attributes the seam reads, as in tests/test_ff_seam.py.
"""
import ast
import inspect
import json
import logging
import os
import subprocess
import sys
import textwrap
import types
from collections import namedtuple
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from planning import ff_seam  # noqa: E402

PDDLSTREAM = Path(os.environ.get('PDDLSTREAM_PATH', str(ROOT.parent / 'pddlstream_lib')))
needs_library = pytest.mark.skipif(not (PDDLSTREAM / 'pddlstream').is_dir(),
                                   reason='pddlstream_lib is not there')
INF = float('inf')
NAMES = ('sas_from_instantiated', 'solve_from_task')
DRIVER = ROOT / 'tampura_bridge' / 'run_bridge_on_finddice.py'


# --- the library's objects and the fixture every binding test takes --------

@pytest.fixture
def library():
    """The binding code and the library's own two functions, imported here,
    in the test file (planning/ff_seam.py imports none of them)."""
    from planning.pddlstream_planner import _bind_task_search
    from pddlstream.algorithms.scheduling import plan_streams
    from pddlstream.algorithms.instantiate_task import sas_from_instantiated
    from pddlstream.algorithms.search import solve_from_task
    from pddlstream.utils import INF as library_inf
    return types.SimpleNamespace(bind=_bind_task_search, plan_streams=plan_streams,
                                 sas=sas_from_instantiated, solve=solve_from_task,
                                 inf=library_inf)


@pytest.fixture
def names(library, monkeypatch):
    """EVERY test that binds takes this one: monkeypatch notes the two names
    as they are now, the library's own, and puts them back after the test."""
    for name in NAMES:
        monkeypatch.setattr(library.plan_streams, name, getattr(library.plan_streams, name))
    assert library.plan_streams.sas_from_instantiated is library.sas
    assert library.plan_streams.solve_from_task is library.solve
    return library


def bound_pair(library):
    return library.plan_streams.sas_from_instantiated, library.plan_streams.solve_from_task


# --- 'off' ---------------------------------------------------------------

CHILD_OFF = textwrap.dedent('''
    import sys
    from planning import planner_setup          # the route: it imports the planner
    import pipeline_args
    from planning.pddlstream_planner import _bind_task_search
    from pddlstream.algorithms.scheduling import plan_streams
    from pddlstream.algorithms.instantiate_task import sas_from_instantiated
    from pddlstream.algorithms.search import solve_from_task
    args = pipeline_args.parse_pipeline_args(['--no-gui'])
    _bind_task_search(args.task_search, None)
    print('value', args.task_search)
    print('sas is the library own', plan_streams.sas_from_instantiated is sas_from_instantiated)
    print('solve is the library own', plan_streams.solve_from_task is solve_from_task)
    print('ff_seam loaded', 'planning.ff_seam' in sys.modules)
''')


@needs_library
def test_off_binds_nothing_and_the_new_module_is_not_loaded():
    """In a fresh process (this one has the module loaded by the other test
    files): the route's modules imported, the pipeline's default value
    parsed and handed to the binding, as plan() hands it.  The two names
    stay the library's own objects and planning.ff_seam is not in
    sys.modules (brief section 4 and step 6 (b))."""
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(ROOT), str(PDDLSTREAM)]),
               PYTHONDONTWRITEBYTECODE='1')
    proc = subprocess.run([sys.executable, '-c', CHILD_OFF], cwd=str(ROOT), env=env,
                          capture_output=True, text=True, timeout=300)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    lines = proc.stdout.splitlines()
    assert lines[-4:] == ['value off', 'sas is the library own True',
                          'solve is the library own True', 'ff_seam loaded False'], proc.stdout


def test_plan_hands_the_planners_value_to_the_binding_before_its_solve():
    """plan() asks the binding before its solve( call, with 'off' when
    nothing set the planner's attribute (a planner built without
    planner_setup)."""
    src = (ROOT / 'planning' / 'pddlstream_planner.py').read_text(encoding='utf-8')
    call = ("_bind_task_search(getattr(self, 'task_search', 'off'), "
            "getattr(self, 'task_search_dir', None))")
    assert src.count(call) == 1
    plan_start = src.index('    def plan(self,')
    assert plan_start < src.index(call) < src.index('solution = solve(', plan_start)
    # the binding function imports pddlstream and the seam only past 'off'
    tree = ast.parse(src)
    bind = next(node for node in tree.body
                if isinstance(node, ast.FunctionDef) and node.name == '_bind_task_search')
    first = bind.body[1]                       # body[0] is the docstring
    assert isinstance(first, ast.If) and ast.unparse(first.test) == "value == 'off'"
    assert [type(s).__name__ for s in first.body] == ['Return']
    inside = [node for node in ast.walk(bind) if isinstance(node, (ast.Import, ast.ImportFrom))]
    assert inside and all(node.lineno > first.lineno for node in inside)

    def seam_imports(root):
        return [node.lineno for node in ast.walk(root) if isinstance(node, (ast.Import, ast.ImportFrom))
                and 'ff_seam' in ast.unparse(node)]

    assert len(seam_imports(bind)) == 1 and seam_imports(tree) == seam_imports(bind)


# --- binding ---------------------------------------------------------------

@needs_library
@pytest.mark.parametrize('value', ff_seam.TASK_SEARCH_VALUES[1:])
def test_a_value_that_binds_puts_the_seams_two_stand_ins_there(names, tmp_path, value):
    names.bind(value, str(tmp_path))
    sas, solve = bound_pair(names)
    assert ff_seam.bound_value(sas) == value and ff_seam.bound_value(solve) == value
    assert sas is not names.sas and solve is not names.solve
    seam = sas.ff_seam
    assert solve.ff_seam is seam
    # the originals are kept for the diagnostic values (brief section 4)
    assert seam.library_sas is names.sas and seam.library_solve is names.solve
    assert seam.inf is names.inf
    assert seam.run_dir == os.path.abspath(str(tmp_path))
    assert seam.plan_call == 1 and seam.search_call == 0


@needs_library
def test_a_second_bind_of_the_same_value_goes_on(names, tmp_path):
    """plan() runs once per replan and asks the binding each time."""
    names.bind('ff', str(tmp_path))
    first = bound_pair(names)
    names.bind('ff', str(tmp_path))
    names.bind('ff', str(tmp_path))
    now = bound_pair(names)
    assert now[0] is first[0] and now[1] is first[1]
    assert first[0].ff_seam.plan_call == 3


@needs_library
def test_another_run_folder_for_the_same_value_stops_with_a_cause(names, tmp_path):
    """A second episode in one process would append to the first one's
    record and copy no first files (review A, R6)."""
    names.bind('ff', str(tmp_path))
    first = bound_pair(names)
    other = tmp_path / 'other'
    with pytest.raises(ff_seam.FFSeamError) as stop:
        names.bind('ff', str(other))
    assert str(stop.value) == (
        "plan_streams is bound already for --task-search ff with the run folder %s, and this "
        "plan() call asks for the run folder %s: one episode per process"
        % (os.path.abspath(str(tmp_path)), os.path.abspath(str(other))))
    now = bound_pair(names)
    assert now[0] is first[0] and now[1] is first[1] and first[0].ff_seam.plan_call == 1


@needs_library
def test_another_value_in_the_same_process_stops_with_a_cause(names, tmp_path):
    names.bind('ff', str(tmp_path))
    first = bound_pair(names)
    with pytest.raises(ff_seam.FFSeamError) as stop:
        names.bind('fd-unit', str(tmp_path))
    assert str(stop.value) == (
        "plan_streams is bound already (sas_from_instantiated: the seam's stand-in for "
        "--task-search ff; solve_from_task: the seam's stand-in for --task-search ff) and "
        "this process asks for --task-search fd-unit: one value per process")
    now = bound_pair(names)
    assert now[0] is first[0] and now[1] is first[1]


@needs_library
@pytest.mark.parametrize('name', NAMES)
def test_a_foreign_object_in_either_name_stops_with_a_cause_and_binds_nothing(
        names, tmp_path, monkeypatch, name):
    def foreign(*args, **kwargs):
        raise AssertionError('never called')

    monkeypatch.setattr(names.plan_streams, name, foreign)
    with pytest.raises(ff_seam.FFSeamError,
                       match=r"plan_streams\.%s is <function .*foreign.*> of module "
                             r"\S*test_ff_seam_binding, not the library's own function: "
                             r"not bound$" % name):
        names.bind('ff', str(tmp_path))
    assert getattr(names.plan_streams, name) is foreign
    other = NAMES[1 - NAMES.index(name)]
    assert getattr(names.plan_streams, other) is getattr(names, 'solve' if other == NAMES[1] else 'sas')


@needs_library
def test_one_name_bound_and_the_other_the_librarys_stops_with_a_cause(names, tmp_path, monkeypatch):
    sas, _ = ff_seam.stand_ins_to_bind('ff', names.sas, names.solve, names.sas, names.solve,
                                       INF, str(tmp_path))
    monkeypatch.setattr(names.plan_streams, 'sas_from_instantiated', sas)
    with pytest.raises(ff_seam.FFSeamError, match=r"bound already \(sas_from_instantiated: the "
                                                  r"seam's stand-in for --task-search ff; "
                                                  r"solve_from_task: <function solve_from_task"):
        names.bind('ff', str(tmp_path))
    assert names.plan_streams.solve_from_task is names.solve


@needs_library
@pytest.mark.parametrize('name', NAMES)
def test_a_missing_name_stops_with_a_cause(names, tmp_path, monkeypatch, name):
    monkeypatch.delattr(names.plan_streams, name)
    with pytest.raises(ff_seam.FFSeamError,
                       match=r'^plan_streams has no name %s to bind \(moved by the migrated '
                             r'code or a library update\?\): not bound$' % name):
        names.bind('ff', str(tmp_path))
    assert not hasattr(names.plan_streams, name)


@pytest.mark.parametrize('value', ['off', 'fast', None])
def test_the_rule_takes_only_the_values_that_bind(value):
    with pytest.raises(ff_seam.FFSeamError, match=r'binds nothing; the values that bind are '
                                                  r'ff, ff-30s, fd-unit, ff\+fd$'):
        ff_seam.stand_ins_to_bind(value, None, None, None, None, INF)


@needs_library
def test_a_binding_under_monkeypatch_is_undone_when_the_monkeypatch_ends(library, tmp_path):
    """The restoration asserted inside one test: bound, then the monkeypatch
    ends, and the two names are the library's own objects again."""
    with pytest.MonkeyPatch.context() as mp:
        for name in NAMES:
            mp.setattr(library.plan_streams, name, getattr(library.plan_streams, name))
        library.bind('ff', str(tmp_path))
        assert ff_seam.bound_value(library.plan_streams.sas_from_instantiated) == 'ff'
        assert ff_seam.bound_value(library.plan_streams.solve_from_task) == 'ff'
    assert library.plan_streams.sas_from_instantiated is library.sas
    assert library.plan_streams.solve_from_task is library.solve


# --- hand-built grounded tasks (the attributes the seam reads) ---------------

class Lit(object):
    def __init__(self, predicate, args=(), negated=False):
        self.predicate, self.args, self.negated = predicate, tuple(args), negated

    def __repr__(self):
        return '%s%s%r' % ('not ' if self.negated else '', self.predicate, self.args)


class Act(object):
    def __init__(self, pre=(), add=(), dele=()):
        self.name = None
        self.precondition = list(pre)
        self.add_effects = [([], e) for e in add]
        self.del_effects = [([], e) for e in dele]
        self.cost = 1
        self.action = None
        self.var_mapping = {}


class Task(object):
    def __init__(self, init):
        self.init, self.axioms = list(init), []


Inst = namedtuple('InstantiatedTask', ['task', 'atoms', 'actions', 'axioms',
                                       'reachable_action_params', 'goal_list'])


def task(actions, init, goal):
    for i, action in enumerate(actions):
        action.name = '(a%d)' % i
    return Inst(Task(init), set(), list(actions), [], {}, list(goal))


def goal_false_task():
    """(fixed) is in the goal, not in the init, and no action adds it."""
    s, g = Lit('s'), Lit('g')
    return task([Act(pre=[s], add=[g], dele=[s])], [s], [g, Lit('fixed')])


def goal_true_task():
    s, g, fixed = Lit('s'), Lit('g'), Lit('fixed')
    return task([Act(pre=[s], add=[g], dele=[s])], [s, fixed], [fixed])


def writer_stop_task():
    """A goal FF would search for and no declared atom in the init: the
    writer's stop for an empty (:init (tests/test_ff_seam.py:868-869)."""
    return task([Act(pre=[Lit('s', negated=True)], add=[Lit('g')])], [], [Lit('g')])


class FakeSAS(object):
    """What the library's translation returns, as far as the seam touches it."""

    def __init__(self):
        self.metric = True


def never_translate(instantiated):
    raise AssertionError("the library's translation ran")


def never_search(sas_task, **keywords):
    raise AssertionError("the library's search ran")


def pair_for(value, run_dir, library_sas=never_translate, library_solve=never_search):
    """A pair of stand-ins, not bound anywhere, over recorders in place of
    the library's two functions."""
    return ff_seam.stand_ins_to_bind(value, library_sas, library_solve, library_sas,
                                     library_solve, INF, None if run_dir is None else str(run_dir))


def rows(folder):
    with open(os.path.join(str(folder), ff_seam.CALLS_FILE), encoding='utf-8') as f:
        return [json.loads(line) for line in f]


# --- the stand-ins' own rules -------------------------------------------------

def test_the_stand_in_for_318_holds_the_task_and_takes_the_attribute_320_sets(tmp_path):
    sas, _ = pair_for('ff', tmp_path)
    inst = goal_false_task()
    held = sas(inst)
    assert isinstance(held, ff_seam.TaskHolder)
    assert held.instantiated is inst and held.sas_task is None
    held.metric = True                         # plan_streams.py:320


@pytest.mark.parametrize('value', ff_seam.TASK_SEARCH_VALUES[1:])
def test_a_finite_cost_bound_stops_in_every_value_that_binds(tmp_path, value):
    sas, solve = pair_for(value, tmp_path, library_sas=lambda instantiated: FakeSAS())
    held = sas(goal_false_task())
    with pytest.raises(ff_seam.FFSeamError,
                       match=r'^a finite cost bound reached the search \(max_cost=12\): under '
                             r'--task-search %s the search reads no costs' % value.replace('+', r'\+')):
        solve(held, debug=False, max_cost=12)
    assert not (tmp_path / ff_seam.CALLS_FILE).exists()     # no search call began


def test_a_keyword_the_library_does_not_take_is_refused_as_the_library_refuses_it(tmp_path):
    sas, solve = pair_for('ff', tmp_path)
    with pytest.raises(TypeError, match='unexpected keyword arguments: unit_costs'):
        solve(sas(goal_false_task()), debug=False, unit_costs=True)


def test_the_stand_in_for_324_takes_only_the_holder_of_the_stand_in_for_318(tmp_path):
    _, solve = pair_for('ff', tmp_path)
    with pytest.raises(ff_seam.FFSeamError, match='got a FakeSAS, not the holder'):
        solve(FakeSAS(), debug=False)


@needs_library
def test_the_keywords_and_the_default_limit_are_the_librarys():
    from pddlstream.algorithms import downward, search
    taken = [p for p in inspect.signature(search.solve_from_task).parameters
             if p not in ('sas_task', 'search_args')]
    taken += [p for p in inspect.signature(downward.run_search).parameters
              if p not in ('temp_dir', 'debug')]
    assert tuple(taken) == ff_seam.SOLVE_KEYWORDS
    assert ff_seam.LIBRARY_MAX_PLANNER_TIME == downward.DEFAULT_MAX_TIME


@pytest.mark.parametrize('path, text', [
    ('downward/src/search/search_engine.cc', ff_seam.FD_TIME_LIMIT),
    ('downward/src/search/search_engines/eager_search.cc', ff_seam.FD_EXHAUSTED),
    ('downward/src/search/plan_manager.cc', 'Plan cost: '),
])
def test_fast_downwards_texts_are_its_own(path, text):
    source = PDDLSTREAM / path
    if not source.is_file():
        pytest.skip('%s is not there' % source)
    assert text in source.read_text(encoding='utf-8', errors='replace')


def test_ffs_cpu_seconds_per_search_by_value_and_keyword():
    seam = lambda value: ff_seam._Seam(value, None, None, INF, None)    # noqa: E731
    for value in ('ff', 'ff+fd'):
        assert seam(value).cpu_limit({}) is None               # as LW1 calls FF
        assert seam(value).cpu_limit({'max_planner_time': INF}) is None
        assert seam(value).cpu_limit({'max_planner_time': 2.5}) == 3      # whole seconds, up
        assert seam(value).cpu_limit({'max_planner_time': 0.2}) == 1
        assert seam(value).cpu_limit({'max_planner_time': 30}) == 30
    assert seam('ff-30s').cpu_limit({}) == 30 == ff_seam.LIBRARY_MAX_PLANNER_TIME
    assert seam('ff-30s').cpu_limit({'max_planner_time': 5}) == 5         # an explicit one wins


def test_a_goal_decided_false_is_no_plan_without_ff_and_its_line_is_appended(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    run = tmp_path / 'run'
    run.mkdir()
    sas, solve = pair_for('ff', run)
    held = sas(goal_false_task())
    held.metric = True
    assert solve(held, debug=False, planner='ff-astar2', max_cost=INF) == (None, INF)
    (row,) = rows(run)
    assert row['outcome'] == 'goal_false' and row['ff_called'] is False
    assert (row['value'], row['search_call'], row['plan_call'], row['attempt']) == ('ff', 1, 1, 1)
    assert row['main_thread'] is True and row['pid'] == os.getpid()
    assert row['engine'] == 'ff' and row['cpu_limit_s'] is None
    assert row['counts']['actions'] == 1 and row['counts']['goal_literals_decided_true'] == 0
    assert 'wall_s' in row and 'start' in row
    # no file was written for FF, so none is copied and no folder is made
    assert sorted(os.listdir(str(run))) == [ff_seam.CALLS_FILE]
    assert sorted(os.listdir(str(tmp_path))) == ['run']


def test_a_goal_decided_true_is_the_empty_plan_checked_without_ff(tmp_path):
    sas, solve = pair_for('ff', tmp_path)
    assert solve(sas(goal_true_task()), debug=False, max_cost=INF) == ([], 0.0)
    (row,) = rows(tmp_path)
    assert row['outcome'] == 'goal_true' and row['ff_called'] is False
    assert row['plan_length'] == 0 and row['plan_length_counts_deduction_steps'] is True
    assert row['picks'] == [] and row['deduction_steps'] == 0


def test_a_stop_of_the_writer_ends_the_call_with_its_cause_and_its_line(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    sas, solve = pair_for('ff', tmp_path)
    with pytest.raises(ff_seam.WriterStop) as stop:
        solve(sas(writer_stop_task()), debug=False, max_cost=INF)
    (row,) = rows(tmp_path)
    assert row['outcome'] == 'writer stop' and row['cause'] == str(stop.value)
    assert sorted(os.listdir(str(tmp_path))) == [ff_seam.CALLS_FILE]   # no call folder


def test_one_line_per_search_call_with_the_counters_of_the_record(tmp_path):
    sas, solve = pair_for('ff', tmp_path)
    for _ in range(2):
        solve(sas(goal_false_task()), debug=False, max_cost=INF)
    # the next plan(): the binding finds the same stand-ins and goes on
    assert ff_seam.stand_ins_to_bind('ff', sas, solve, never_translate, never_search, INF,
                                     str(tmp_path)) is None
    solve(sas(goal_false_task()), debug=False, max_cost=INF)
    got = rows(tmp_path)
    assert [(r['search_call'], r['plan_call'], r['attempt']) for r in got] == [
        (1, 1, 1), (2, 1, 2), (3, 2, 1)]


def test_the_record_goes_to_the_working_directory_when_there_is_no_run_folder(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    sas, solve = pair_for('ff', None)
    solve(sas(goal_false_task()), debug=False, max_cost=INF)
    assert [r['outcome'] for r in rows(tmp_path)] == ['goal_false']


def test_the_planner_keyword_is_logged_once_as_ignored(tmp_path, caplog):
    caplog.set_level('INFO', logger='planning.ff_seam')
    sas, solve = pair_for('ff', tmp_path)
    for _ in range(3):
        solve(sas(goal_false_task()), debug=False, planner='ff-astar2', max_cost=INF)
    said = [r.getMessage() for r in caplog.records if 'ignores the search keyword' in r.getMessage()]
    assert said == ["Plan B (--task-search ff): FF ignores the search keyword "
                    "planner='ff-astar2'; it is called as LW1 calls it (-o, -f, nothing else)"]


# --- 'fd-unit' ------------------------------------------------------------------

def test_fd_unit_translates_with_the_library_and_assigns_metric_false_before_its_search(tmp_path):
    seen = {}
    made = FakeSAS()

    def library_sas(instantiated):
        seen['translated'] = instantiated
        return made

    def library_solve(sas_task, **keywords):
        seen['task'], seen['metric'], seen['keywords'] = sas_task, sas_task.metric, keywords
        return [('a3', ()), ('a1', ())], 2

    sas, solve = pair_for('fd-unit', tmp_path, library_sas, library_solve)
    inst = object()
    held = sas(inst)
    assert seen['translated'] is inst and held.sas_task is made and held.instantiated is inst
    held.metric = True                         # plan_streams.py:320 sets it on the holder
    assert made.metric is True                 # the translation's own value, as the library returns it
    plan, cost = solve(held, debug=False, planner='ff-astar2', max_cost=INF)
    assert (plan, cost) == ([('a3', ()), ('a1', ())], 2)
    assert seen['task'] is made and seen['metric'] is False
    assert seen['keywords'] == {'debug': False, 'planner': 'ff-astar2', 'max_cost': INF}
    (row,) = rows(tmp_path)
    assert row['engine'] == 'fast downward, cost 1' and row['outcome'] == 'plan'
    assert row['plan_length'] == 2


def test_fd_unit_without_a_plan_cannot_tell_no_plan_from_a_stop(tmp_path):
    sas, solve = pair_for('fd-unit', tmp_path, lambda instantiated: FakeSAS(),
                          lambda sas_task, **keywords: (None, INF))
    assert solve(sas(object()), debug=False, max_cost=INF) == (None, INF)
    (row,) = rows(tmp_path)
    assert row['outcome'] == 'no plan or stopped' and row['plan_length'] is None


def test_a_line_of_the_record_that_cannot_be_written_stops_the_run(tmp_path):
    """The lines are the evidence of checks c and d (review A, R11): a run
    folder that is a file takes no line, and the call raises."""
    not_a_folder = tmp_path / 'run'
    not_a_folder.write_text('a file, not a folder')
    sas, solve = pair_for('ff', not_a_folder)
    with pytest.raises(ff_seam.FFSeamError) as stop:
        solve(sas(goal_false_task()), debug=False, max_cost=INF)
    assert str(stop.value).startswith('the line of search call 1 was not written to %s: '
                                      % os.path.join(str(not_a_folder), ff_seam.CALLS_FILE))


@pytest.mark.parametrize('own', [KeyboardInterrupt, RuntimeError])
def test_a_line_that_cannot_be_written_does_not_replace_the_calls_own_exception(tmp_path, caplog, own):
    """Review A, round 2, N1: a call that ends with an exception of its own
    keeps it when its line cannot be written; the failure is logged."""
    not_a_folder = tmp_path / 'run'
    not_a_folder.write_text('a file, not a folder')

    def library_solve(sas_task, **keywords):
        raise own('the call itself')

    sas, solve = pair_for('fd-unit', not_a_folder, lambda instantiated: FakeSAS(), library_solve)
    with caplog.at_level(logging.WARNING, logger='planning.ff_seam'):
        with pytest.raises(own, match='the call itself'):
            solve(sas(object()), debug=False, max_cost=INF)
    (record,) = [r for r in caplog.records if r.name == 'planning.ff_seam']
    message = record.getMessage()
    assert 'the line of search call 1 was not written to' in message
    assert message.endswith("the call's own %s goes on" % own.__name__)


# --- 'ff+fd' (check f): the second engine, read from its own text --------------

@pytest.mark.parametrize('text, plan, answer', [
    ('Solution found!\nPlan length: 3 step(s).\nPlan cost: 3\n', [('a0', ())] * 3,
     {'answer': 'plan', 'plan_length': 3, 'plan_cost': 3}),
    ('Time limit reached. Abort search.\n', None, {'answer': 'stopped at its limit'}),
    ('Completely explored state space -- no solution!\n', None, {'answer': 'no plan'}),
    ('Search stopped without finding a solution.\n', None, {'answer': 'unknown'}),
])
def test_ff_plus_fd_runs_the_librarys_two_functions_and_reads_their_text(
        tmp_path, capsys, text, plan, answer):
    """FF is not started here (the goal is decided false against the init);
    the order with a real FF, FF first, is
    tests/test_ff_seam_calls.py::test_ff_plus_fd_runs_ff_first_then_the_librarys_two_functions_on_the_same_task
    (review A, R8)."""
    calls = []
    made = FakeSAS()

    def library_sas(instantiated):
        print('the translation talks')
        calls.append(('translate', instantiated))
        return made

    def library_solve(sas_task, **keywords):
        calls.append(('search', sas_task is made, sas_task.metric, keywords))
        if keywords.get('debug'):
            print(text)                        # downward.py:471 prints only with debug
        return (plan, len(plan)) if plan else (None, INF)

    sas, solve = pair_for('ff+fd', tmp_path, library_sas, library_solve)
    inst = goal_false_task()
    held = sas(inst)
    assert held.sas_task is None and calls == []          # :318 only holds the task here
    held.metric = True
    # FF's answer is the one returned: here the goal is decided false
    assert solve(held, debug=False, temp_dir='elsewhere/', planner='ff-astar2',
                 max_cost=INF) == (None, INF)
    assert calls[0] == ('translate', inst)
    # metric assigned False, debug True, and the library's default temp_dir
    assert calls[1] == ('search', True, False, {'debug': True, 'planner': 'ff-astar2',
                                                 'max_cost': INF})
    out = capsys.readouterr().out
    assert 'the translation talks' not in out and text.strip() not in out
    (row,) = rows(tmp_path)
    assert row['outcome'] == 'goal_false'
    for key, value in answer.items():
        assert row['fd'][key] == value
    assert row['fd']['translate_s'] >= 0 and row['fd']['search_s'] >= 0
    if answer['answer'] == 'unknown':
        assert row['fd']['text_tail'].strip() == text.strip()


def test_a_raise_of_the_library_in_ff_plus_fd_is_recorded_and_not_passed_on(tmp_path):
    def library_sas(instantiated):
        raise RuntimeError('the translation broke')

    sas, solve = pair_for('ff+fd', tmp_path, library_sas)
    assert solve(sas(goal_false_task()), debug=False, max_cost=INF) == (None, INF)
    (row,) = rows(tmp_path)
    assert row['fd'] == {'answer': 'error', 'cause': 'RuntimeError: the translation broke'}


def test_in_ff_plus_fd_a_stop_of_the_seam_is_raised_after_fast_downwards_answer(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    sas, solve = pair_for('ff+fd', tmp_path, lambda instantiated: FakeSAS(),
                          lambda sas_task, **keywords: (None, INF))
    with pytest.raises(ff_seam.WriterStop):
        solve(sas(writer_stop_task()), debug=False, max_cost=INF)
    (row,) = rows(tmp_path)
    assert row['outcome'] == 'writer stop' and row['fd']['answer'] == 'unknown'


# --- the switch's route (brief step 2, THE ROUTE) -----------------------------

def _driver_tree():
    return ast.parse(DRIVER.read_text(encoding='utf-8'))


def test_the_pipeline_flag_its_values_and_its_default():
    import pipeline_args
    assert pipeline_args.parse_pipeline_args(['--no-gui']).task_search == 'off'
    for value in ff_seam.TASK_SEARCH_VALUES:
        assert pipeline_args.parse_pipeline_args(['--no-gui', '--task-search', value]).task_search == value
    with pytest.raises(SystemExit):
        pipeline_args.parse_pipeline_args(['--no-gui', '--task-search', 'fast'])


def test_the_driver_takes_the_same_flag_and_adds_the_key_always():
    tree = _driver_tree()
    calls = [node for node in ast.walk(tree)
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
             and node.func.attr == 'add_argument' and node.args
             and isinstance(node.args[0], ast.Constant) and node.args[0].value == '--task-search']
    assert len(calls) == 1
    keywords = {k.arg: ast.literal_eval(k.value) for k in calls[0].keywords}
    assert tuple(keywords['choices']) == ff_seam.TASK_SEARCH_VALUES and keywords['default'] == 'off'
    # not in the switches dict literal (tests/test_bridge_corridor_passthrough.py reads it) ...
    literal = [k.value for node in ast.walk(tree) if isinstance(node, ast.Call)
               for k in node.keywords if k.arg == 'switches' and isinstance(k.value, ast.Dict)]
    assert len(literal) == 1
    assert 'task_search' not in [k.value for k in literal[0].keys if k is not None]
    # ... but added after it, as eye's and lw1's keys are, always, 'off' too
    # (Hani 26 Nov: every switch in every record)
    writes = [ast.unparse(n) for n in ast.walk(tree) if isinstance(n, ast.Assign)
              and "'task_search'" in ast.unparse(n.targets[0])]
    assert writes == ["cfg.switches['task_search'] = a.task_search"]
    assert not [node for node in ast.walk(tree) if isinstance(node, ast.If)
                and ast.unparse(node.test) == "a.task_search != 'off'"]


def test_the_bridge_argv_carries_the_value():
    """The pipeline's argv as policy.py:280-284 builds it from the switches;
    the driver writes the switch always, so the argv names it, 'off' too."""
    import pipeline_args
    src = (ROOT / 'tampura_bridge' / 'policy.py').read_text(encoding='utf-8')
    assert "+ [x for k, v in sorted(cfg.switches.items())" in src
    assert """for x in (f"--{k.replace('_', '-')}", v)])""" in src

    def argv(switches):
        return (['--no-gui', '--goal', 'holding', '--log-level', 'quiet', '--max-plan-time', '900.0']
                + [x for k, v in sorted(switches.items()) for x in (f"--{k.replace('_', '-')}", v)])

    base = {'m8': 'on', 'look': 'boxel', 'eye': 'arm', 'interior_regions': 'on'}
    assert '--task-search' not in argv(base)
    assert pipeline_args.parse_pipeline_args(argv(base)).task_search == 'off'
    off = argv(dict(base, task_search='off'))
    assert off[off.index('--task-search') + 1] == 'off'
    assert pipeline_args.parse_pipeline_args(off).task_search == 'off'
    on = argv(dict(base, task_search='ff'))
    assert on[on.index('--task-search') + 1] == 'ff'
    assert pipeline_args.parse_pipeline_args(on).task_search == 'ff'


def test_planner_setup_hands_the_value_and_the_run_folder_to_the_planner_only_when_on():
    """With off the planner gets neither attribute (plan() reads both with
    defaults): the clean-up's recorder writes every planner attribute into
    first_plan.json, so arm R's record keeps its keys (review B1)."""
    src = (ROOT / 'planning' / 'planner_setup.py').read_text(encoding='utf-8')
    tree = ast.parse(src)
    ifs = [node for node in ast.walk(tree) if isinstance(node, ast.If)
           and ast.unparse(node.test) == "getattr(args, 'task_search', 'off') != 'off'"]
    assert len(ifs) == 1 and not ifs[0].orelse
    assert [ast.unparse(s) for s in ifs[0].body] == [
        "st.setup.planner.task_search = getattr(args, 'task_search', 'off')",
        "st.setup.planner.task_search_dir = str(st.opts.run_logger.run_dir) if st.opts.run_logger else None"]
    # no other assignment of the two attributes in the file
    targets = [ast.unparse(t) for node in ast.walk(tree) if isinstance(node, ast.Assign)
               for t in node.targets]
    assert targets.count('st.setup.planner.task_search') == 1
    assert targets.count('st.setup.planner.task_search_dir') == 1
    # the ledger's domain event names it always, 'off' too, as look at the next line
    assert src.count("task_search=getattr(args, 'task_search', 'off'),") == 1
    assert (ROOT / 'test_full_pipeline.py').read_text(encoding='utf-8').count(
        'build_planner(st, env, slip_fixes, args)') == 1


def test_the_real_driver_names_the_flag_and_refuses_another_value(tmp_path):
    """The driver's own parser: --help and a refused value, two calls that
    argparse ends before any scene is loaded (as
    tests/test_bridge_corridor_passthrough.py:154-164 asks the corridor flag)."""
    pytest.importorskip('tampura')             # the driver imports their trees (WSL)
    env = dict(os.environ, HOME=str(tmp_path))
    proc = subprocess.run([sys.executable, str(DRIVER), '--help'], capture_output=True,
                          text=True, timeout=300, env=env)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert '--task-search {off,ff,ff-30s,fd-unit,ff+fd}' in proc.stdout, proc.stdout
    proc = subprocess.run([sys.executable, str(DRIVER), '--global-seed', '0', '--task-search', 'fast'],
                          capture_output=True, text=True, timeout=300, env=env)
    assert proc.returncode == 2, proc.stdout + proc.stderr
    assert "invalid choice: 'fast'" in proc.stdout + proc.stderr


# --- last: the names are the library's own after every binding test above ----

@needs_library
def test_zz_after_this_files_binding_tests_the_two_names_are_the_librarys_own_objects(library):
    assert library.plan_streams.sas_from_instantiated is library.sas
    assert library.plan_streams.solve_from_task is library.solve
    assert ff_seam.bound_value(library.plan_streams.sas_from_instantiated) is None
    assert ff_seam.bound_value(library.plan_streams.solve_from_task) is None
