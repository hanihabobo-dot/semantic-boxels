"""Plan B, step 2: the seam's calls of FF and of Fast Downward
(tracks/lw1boxels/planB/BUILDER_BRIEF.md, step 2 and section 4).

These tests start processes: FF v2.3 (/root/lw1-work/ff/FF-v2.3/ff), Fast
Downward of pddlstream_lib, and small stand-in programs for FF that the
tests write (Python scripts started directly, as FF is).  FF has no time
limit of its own, so this file runs APART from the suites, in a pytest
process of its own under `nice -n 10 timeout -k 5 60` (brief step 2), and
only when PLANB_FF_TESTS=1 is set: the suites skip it.  Linux only (prctl,
wait4).  Every test that binds the names of plan_streams restores them
through monkeypatch, as in tests/test_ff_seam_binding.py.
"""
import json
import os
import re
import signal
import subprocess
import sys
import textwrap
import time
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from planning import ff_seam  # noqa: E402
from test_ff_seam import LOOK_GOAL, LOOK_INIT, LOOK_TEXT, PDDLSTREAM, Real  # noqa: E402

pytestmark = [
    pytest.mark.skipif(os.environ.get('PLANB_FF_TESTS') != '1',
                       reason='calls FF: run apart from the suites with PLANB_FF_TESTS=1, '
                              'under nice -n 10 timeout -k 5 60'),
    pytest.mark.skipif(not sys.platform.startswith('linux'), reason='Linux only'),
    pytest.mark.skipif(not os.path.isfile(ff_seam.FF_BINARY), reason='FF v2.3 is not there'),
    pytest.mark.skipif(not (PDDLSTREAM / 'downward' / 'builds' / 'release' / 'bin').is_dir(),
                       reason='pddlstream_lib with Fast Downward is not there'),
]

FF_SHA256 = '3ecb914f06c908de97add43c14d6585a7a2d4709a3de202bf9d9205fdcf47e83'
NAMES = ('sas_from_instantiated', 'solve_from_task')
INF = float('inf')
STREAM_TEXT = (ROOT / 'pddl' / 'stream.pddl').read_text(encoding='utf-8')


# --- fixtures and helpers ------------------------------------------------------

@pytest.fixture
def library():
    """The binding code and the library's own objects (the planner module
    puts pddlstream_lib on the path, planning/pddlstream_planner.py:21-26)."""
    from planning.pddlstream_planner import _bind_task_search
    from pddlstream.algorithms.scheduling import plan_streams
    from pddlstream.algorithms.instantiate_task import sas_from_instantiated
    from pddlstream.algorithms.search import solve_from_task
    from pddlstream.utils import INF as library_inf
    return types.SimpleNamespace(bind=_bind_task_search, plan_streams=plan_streams,
                                 sas=sas_from_instantiated, solve=solve_from_task,
                                 inf=library_inf)


@pytest.fixture
def run_dir(tmp_path):
    folder = tmp_path / 'run'
    folder.mkdir()
    return folder


@pytest.fixture
def look(tmp_path, monkeypatch):
    """Arm R's look domain on a toy problem, grounded by PDDLStream's own
    instantiation (tests/test_ff_seam.py, Real); the working directory is
    tmp_path, so the call folders and Fast Downward's temp/ go there."""
    return Real(LOOK_TEXT, LOOK_INIT, LOOK_GOAL, tmp_path, monkeypatch)


def pair(value, library, run_dir):
    """The two stand-ins over the library's own functions, not bound."""
    return ff_seam.stand_ins_to_bind(value, library.sas, library.solve, library.sas,
                                     library.solve, library.inf, str(run_dir))


def rows(folder):
    with open(os.path.join(str(folder), ff_seam.CALLS_FILE), encoding='utf-8') as f:
        return [json.loads(line) for line in f]


def call_folders(folder):
    return sorted(name for name in os.listdir(str(folder)) if name.startswith('ff_call_'))


def alive(pid):
    """Whether the process runs (a zombie has ended)."""
    try:
        with open('/proc/%d/stat' % pid) as f:
            state = f.read().rsplit(')', 1)[1].split()[0]
    except FileNotFoundError:
        return False
    return state != 'Z'


def fake_ff(folder, body):
    """A stand-in program for FF, started directly as FF is: a Python
    script with its interpreter on the first line.  It writes what it is
    asked to the file named by FAKE_FF_OUT (written whole, then renamed)."""
    folder = Path(folder)
    folder.mkdir(exist_ok=True)
    path = folder / 'fake_ff'
    head = textwrap.dedent('''
        import ctypes, json, os, resource, sys, time
        def report(value):
            out = os.environ['FAKE_FF_OUT']
            with open(out + '.part', 'w') as f:
                f.write(json.dumps(value))
            os.replace(out + '.part', out)
    ''')
    path.write_text('#!%s\n%s\n%s' % (sys.executable, head, textwrap.dedent(body)))
    path.chmod(0o755)
    return str(path)


GOAL_FALSE_TEXT = ("print('\\nff: parsing domain file')\n"
                   "print('goal can be simplified to FALSE. No plan will solve it')\n"
                   "sys.exit(1)\n")

ARGV = textwrap.dedent('''
    pdeathsig = ctypes.c_int(0)
    ctypes.CDLL('libc.so.6').prctl(2, ctypes.byref(pdeathsig), 0, 0, 0)    # PR_GET_PDEATHSIG
    report({'argv': sys.argv, 'cwd': os.getcwd(), 'ppid': os.getppid(), 'pgid': os.getpgid(0),
            'sid': os.getsid(0), 'pdeathsig': pdeathsig.value,
            'core': list(resource.getrlimit(resource.RLIMIT_CORE)),
            'cpu': list(resource.getrlimit(resource.RLIMIT_CPU)),
            'files': sorted(os.listdir('.'))})
    print('to stdout')
    print('to stderr', file=sys.stderr)
''') + GOAL_FALSE_TEXT

BURN = '''
    while True:
        pass
'''

SLEEP = '''
    report(os.getpid())
    time.sleep(30)
'''

CRASH = '''
    print('ff: a text of no known outcome')
    sys.exit(3)
'''

BIG = textwrap.dedent('''
    block = bytearray(200 * 1024 * 1024)
    for i in range(0, len(block), 4096):
        block[i] = 1
    time.sleep(0.5)
''') + GOAL_FALSE_TEXT

SMALL = textwrap.dedent('''
    block = bytearray(16 * 1024 * 1024)
    for i in range(0, len(block), 4096):
        block[i] = 1
    time.sleep(0.5)
''') + GOAL_FALSE_TEXT


# --- FF on arm R's look domain ------------------------------------------------

def test_ff_plans_the_look_toy_through_the_two_stand_ins(look, library, run_dir, tmp_path):
    sas, solve = pair('ff', library, run_dir)
    held = sas(look.inst)
    held.metric = True                                     # plan_streams.py:320
    plan, cost = solve(held, debug=False, planner='ff-astar2', max_cost=library.inf)
    # the names plan_streams.py:328 looks up, 'a<i>' of the renamed actions
    assert plan == [(look.step('move', 'q0', 'qv', 'cell', 't1'), ()),
                    (look.step('look', 'target', 'region', 'cell', 'qv'), ())]
    assert cost == 2.0
    (row,) = rows(run_dir)
    assert row['outcome'] == 'plan' and row['ff_called'] is True and row['returncode'] == 0
    assert row['plan_length'] == 2 and row['plan_length_counts_deduction_steps'] is True
    assert row['deduction_steps'] == 0 and row['ehc_failed'] is False
    assert row['ff_sha256'] == FF_SHA256
    assert row['cpu_s'] >= 0 and row['wall_s'] > 0
    assert row['cpu_user_s'] >= 0 and row['cpu_sys_s'] >= 0                  # review A, R2
    assert abs(row['cpu_user_s'] + row['cpu_sys_s'] - row['cpu_s']) <= 0.002
    # FF's own peak (None when FF ended before the first read), never the
    # forked copy of this process, which holds about 100 MiB (review A1: FF's
    # own peak on this toy is under 2 MiB)
    assert row['peak_kib'] is None or 0 < row['peak_kib'] < 16 * 1024
    assert row['peak_reads'] >= (0 if row['peak_kib'] is None else 1)        # review A, R3
    assert row['ff']['total_s'] >= 0 and row['ff']['facts'] > 0
    assert row['counts']['ff_operators'] == row['counts']['actions_written'] > 0
    assert row['main_thread'] is True and row['cpu_limit_s'] is None
    # the first call's two files in the run's folder; the call's folder is gone
    written = ff_seam.write_ff_task(look.inst)
    assert row['first_files_copied'] is True and row['call_folder_deleted'] is True
    assert (run_dir / ff_seam.FIRST_DOMAIN).read_text(encoding='ascii') == written.domain_text
    assert (run_dir / ff_seam.FIRST_PROBLEM).read_text(encoding='ascii') == written.problem_text
    assert os.path.dirname(row['call_folder']) == str(tmp_path)        # under the working directory
    assert not os.path.exists(row['call_folder']) and call_folders(tmp_path) == []


def test_only_the_first_search_calls_files_are_kept(look, library, run_dir, tmp_path, monkeypatch):
    sas, solve = pair('ff', library, run_dir)
    first = ff_seam.write_ff_task(look.inst)
    assert solve(sas(look.inst), debug=False, max_cost=INF)[0] is not None
    # a second task: a body that hides the view and that nothing moves
    blocked = Real(LOOK_TEXT, LOOK_INIT + [('obj_at_boxel', 'other', 'other'),
                                           ('blocks_look_at', 'other', 'other', 'qv', 'region')],
                   LOOK_GOAL, tmp_path, monkeypatch)
    assert ff_seam.write_ff_task(blocked.inst).domain_text != first.domain_text
    assert solve(sas(blocked.inst), debug=False, max_cost=INF) == (None, INF)
    one, two = rows(run_dir)
    assert one['first_files_copied'] is True and two['first_files_copied'] is False
    assert two['ff_called'] is True and two['outcome'] in ('goal_false', 'unsolvable')
    assert two['call_folder_deleted'] is True and call_folders(tmp_path) == []
    assert (run_dir / ff_seam.FIRST_DOMAIN).read_text(encoding='ascii') == first.domain_text
    assert (run_dir / ff_seam.FIRST_PROBLEM).read_text(encoding='ascii') == first.problem_text


def test_ff_30s_gives_ff_30_cpu_seconds_and_plans_the_toy(look, library, run_dir):
    sas, solve = pair('ff-30s', library, run_dir)
    plan, _ = solve(sas(look.inst), debug=False, planner='ff-astar2', max_cost=INF)
    assert len(plan) == 2
    (row,) = rows(run_dir)
    assert row['value'] == 'ff-30s' and row['cpu_limit_s'] == 30 and row['outcome'] == 'plan'


def test_ff_30s_sets_the_childs_cpu_limit_to_30_seconds(look, library, run_dir, tmp_path, monkeypatch):
    """The limit the kernel enforces, read in the child (review A, R8): 30 s
    soft and 35 s hard (in_child in planning/ff_seam.py)."""
    out = tmp_path / 'seen.json'
    monkeypatch.setenv('FAKE_FF_OUT', str(out))
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', ARGV))
    sas, solve = pair('ff-30s', library, run_dir)
    assert solve(sas(look.inst), debug=False, max_cost=INF) == (None, INF)
    assert json.loads(out.read_text())['cpu'] == [30, 35]
    (row,) = rows(run_dir)
    assert row['cpu_limit_s'] == 30 and row['outcome'] == 'goal_false'


def test_the_episode_log_names_the_call_and_its_folder_before_ff_starts(look, library, run_dir,
                                                                          monkeypatch, caplog):
    caplog.set_level('INFO', logger='planning.ff_seam')
    real_run = ff_seam.run_ff_process
    said_before = []

    def run(folder, cpu_limit=None, binary=None, info=None):
        said_before.append([r.getMessage() for r in caplog.records])
        return real_run(folder, cpu_limit, binary, info)

    monkeypatch.setattr(ff_seam, 'run_ff_process', run)
    sas, solve = pair('ff', library, run_dir)
    solve(sas(look.inst), debug=False, max_cost=INF)
    (row,) = rows(run_dir)
    started = [m for m in said_before[0] if m.startswith(
        'Plan B: FF search call 1 (plan() call 1, attempt 1) started ')]
    assert len(started) == 1 and started[0].endswith(' in ' + row['call_folder'])


# --- how FF is started, stopped and cleaned up after (stand-in programs) -------

def test_ff_is_started_directly_in_its_folder_with_the_bare_names_in_this_process_group(
        look, library, run_dir, tmp_path, monkeypatch, capfd):
    out = tmp_path / 'seen.json'
    monkeypatch.setenv('FAKE_FF_OUT', str(out))
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', ARGV))
    sas, solve = pair('ff', library, run_dir)
    assert solve(sas(look.inst), debug=False, max_cost=INF) == (None, INF)
    seen = json.loads(out.read_text())
    (row,) = rows(run_dir)
    assert seen['argv'] == [ff_seam.FF_BINARY, '-o', 'domain.pddl', '-f', 'problem.pddl']
    assert seen['cwd'] == row['call_folder']
    assert seen['files'] == ['domain.pddl', 'ff_output.txt', 'problem.pddl']
    assert seen['ppid'] == os.getpid()                      # no shell in between
    assert seen['pgid'] == os.getpgid(0) and seen['sid'] == os.getsid(0)
    assert seen['pdeathsig'] == signal.SIGKILL
    assert seen['core'] == [0, 0]
    import resource
    assert seen['cpu'] == list(resource.getrlimit(resource.RLIMIT_CPU))   # no limit set under 'ff'
    assert row['outcome'] == 'goal_false' and row['returncode'] == 1
    assert row['call_folder_deleted'] is True and call_folders(tmp_path) == []
    # its stdout and stderr went to its file, not to the console
    captured = capfd.readouterr()
    assert 'to stdout' not in captured.out + captured.err
    assert 'to stderr' not in captured.out + captured.err


def test_with_the_keep_variable_the_call_folder_stays_with_ffs_text(look, library, run_dir, tmp_path,
                                                                    monkeypatch):
    monkeypatch.setenv(ff_seam.KEEP_ENV, '1')
    monkeypatch.setenv('FAKE_FF_OUT', str(tmp_path / 'seen.json'))
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', ARGV))
    sas, solve = pair('ff', library, run_dir)
    solve(sas(look.inst), debug=False, max_cost=INF)
    (row,) = rows(run_dir)
    assert row['call_folder_deleted'] is False and call_folders(tmp_path)
    text = (Path(row['call_folder']) / ff_seam.FF_OUTPUT).read_text()
    assert 'to stdout' in text and 'to stderr' in text and 'simplified to FALSE' in text
    assert sorted(os.listdir(row['call_folder'])) == ['domain.pddl', 'ff_output.txt', 'problem.pddl']


def test_the_peak_memory_recorded_is_ffs_own_not_this_processs(look, library, run_dir, tmp_path,
                                                               monkeypatch):
    """A stand-in that holds 200 MiB for half a second: the record has its
    peak (VmHWM after its exec), not the size of the forked copy of this
    process (wait4's ru_maxrss counts that, kernel exec_mmap)."""
    import resource
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', BIG))
    sas, solve = pair('ff', library, run_dir)
    solve(sas(look.inst), debug=False, max_cost=INF)
    (row,) = rows(run_dir)
    own = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    assert 200 * 1024 <= row['peak_kib'] < 200 * 1024 + 64 * 1024, (row['peak_kib'], own)
    assert row['peak_reads'] >= 1


def test_the_peak_memory_is_not_the_forked_copy_of_a_larger_process(look, library, run_dir, tmp_path,
                                                                    monkeypatch):
    """The other way round (review A1, the verifier's design): this process
    holds 96 MiB, the stand-in 16 MiB.  wait4's ru_maxrss counts the forked
    copy of this process, so it holds at least the 96 MiB; FF's own VmHWM is
    the stand-in's block and its interpreter, under 64 MiB.  With the test
    above it shows the reading follows the child's own growth and is not
    wait4's."""
    held = bytearray(96 * 1024 * 1024)
    for i in range(0, len(held), 4096):
        held[i] = 1
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', SMALL))
    sas, solve = pair('ff', library, run_dir)
    solve(sas(look.inst), debug=False, max_cost=INF)
    (row,) = rows(run_dir)
    assert 16 * 1024 <= row['peak_kib'] < 64 * 1024, row['peak_kib']
    assert held[4096] == 1                                 # held until FF has ended


def test_at_its_cpu_limit_ff_is_ended_by_the_kernel_and_the_call_is_no_plan(look, library, run_dir,
                                                                           tmp_path, monkeypatch):
    """An explicit max_planner_time is honoured as CPU seconds (brief
    section 4): SIGXCPU at the limit, read as Fast Downward's stop at its
    limit, no plan."""
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', BURN))
    sas, solve = pair('ff', library, run_dir)
    assert solve(sas(look.inst), debug=False, max_planner_time=1, max_cost=INF) == (None, INF)
    (row,) = rows(run_dir)
    assert row['cpu_limit_s'] == 1 and row['returncode'] == -signal.SIGXCPU
    assert row['cpu_s'] >= 0.9 and row['outcome'] == 'stopped at its cpu limit'
    assert row['call_folder_deleted'] is True and call_folders(tmp_path) == []


@pytest.mark.parametrize('error, outcome', [(RuntimeError('a stop'), 'error'),
                                            (KeyboardInterrupt(), 'interrupted')])
def test_a_raise_while_ff_runs_ends_ff_by_its_pid_and_its_folder_goes(look, library, run_dir, tmp_path,
                                                                      monkeypatch, error, outcome):
    out = tmp_path / 'pid.json'
    monkeypatch.setenv('FAKE_FF_OUT', str(out))
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', SLEEP))
    started = {}

    def wait_then_raise(pid):
        deadline = time.monotonic() + 10
        while not out.exists() and time.monotonic() < deadline:
            time.sleep(0.05)
        started['pid'] = pid
        raise error

    monkeypatch.setattr(ff_seam, '_wait', wait_then_raise)
    sas, solve = pair('ff', library, run_dir)
    with pytest.raises(type(error)):
        solve(sas(look.inst), debug=False, max_cost=INF)
    assert json.loads(out.read_text()) == started['pid']
    assert not alive(started['pid'])
    (row,) = rows(run_dir)
    assert row['outcome'] == outcome and row['call_folder_deleted'] is True
    assert call_folders(tmp_path) == []


@pytest.mark.parametrize('error, outcome', [(RuntimeError("can't start new thread"), 'error'),
                                            (KeyboardInterrupt(), 'interrupted')])
def test_a_raise_while_the_peak_watch_starts_ends_ff_by_its_pid(look, library, run_dir, tmp_path,
                                                                monkeypatch, error, outcome):
    """The watcher is built inside the try (review A2): a raise in it ends
    FF by its PID.  FF is ended before the stand-in can write its PID, so the
    PID is taken from the Popen (the verifier's note)."""
    monkeypatch.setenv('FAKE_FF_OUT', str(tmp_path / 'pid.json'))
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', SLEEP))
    started = []

    class Recorded(subprocess.Popen):
        def __init__(self, *args, **keywords):
            super().__init__(*args, **keywords)
            started.append(self.pid)

    def failing_watch(pid):
        raise error

    monkeypatch.setattr(ff_seam.subprocess, 'Popen', Recorded)
    monkeypatch.setattr(ff_seam, '_PeakWatch', failing_watch)
    sas, solve = pair('ff', library, run_dir)
    with pytest.raises(type(error)):
        solve(sas(look.inst), debug=False, max_cost=INF)
    assert len(started) == 1 and not alive(started[0])
    (row,) = rows(run_dir)
    assert row['outcome'] == outcome and row['call_folder_deleted'] is True
    assert call_folders(tmp_path) == []


def test_an_ff_at_the_builds_path_with_another_hash_is_not_called(look, library, run_dir, tmp_path,
                                                                  monkeypatch):
    """Brief section 2 (review A, R4): the hash is compared with the
    build's before FF is started, and before the call makes its folder,
    copies the first files or counts FF as called (round 2, N2)."""
    monkeypatch.setattr(ff_seam, 'FF_SHA256', '0' * 64)
    started = []
    monkeypatch.setattr(ff_seam, 'run_ff_process', lambda *args, **keywords: started.append(args))
    sas, solve = pair('ff', library, run_dir)
    with pytest.raises(ff_seam.FFSeamError, match="^FF at %s has the SHA-256 %s, not the build's %s "
                       % (re.escape(ff_seam.FF_BINARY), FF_SHA256, '0' * 64)):
        solve(sas(look.inst), debug=False, max_cost=INF)
    assert started == []
    (row,) = rows(run_dir)
    assert row['outcome'] == 'stop' and row['ff_sha256'] == FF_SHA256
    assert 'returncode' not in row and 'ff_called' not in row and 'call_folder' not in row
    assert not (run_dir / ff_seam.FIRST_DOMAIN).exists() and not (run_dir / ff_seam.FIRST_PROBLEM).exists()
    assert call_folders(tmp_path) == []


ADD_DELETE_TEXT = """(define (domain adddel)
  (:requirements :strips :negative-preconditions :conditional-effects)
  (:predicates (c1) (c2) (p) (done))
  (:action a :parameters () :precondition (and) :effect (and (when (c1) (p)) (when (c2) (not (p)))))
  (:action b :parameters () :precondition (not (p)) :effect (done))
  (:action drop1 :parameters () :precondition (done) :effect (not (c1)))
  (:action drop2 :parameters () :precondition (done) :effect (not (c2)))
)
"""


def test_a_plan_the_check_refuses_ends_the_call_with_its_cause_and_its_folder_goes(
        library, run_dir, tmp_path, monkeypatch):
    """Step 3's first toy (BUILD_REPORT.md, "Step 3", case 1): FF's state
    after `a` holds p and NOT-p, so FF plans a, b; Fast Downward's rule keeps
    p, so the check refuses the plan (review B, BR12)."""
    real = Real(ADD_DELETE_TEXT, [('c1',), ('c2',), ('p',)], ('done',), tmp_path, monkeypatch)
    sas, solve = pair('ff', library, run_dir)
    with pytest.raises(ff_seam.PlanRefused) as refused:
        solve(sas(real.inst), debug=False, max_cost=INF)
    assert str(refused.value) == ("step 1, %s (b): its precondition does not hold: (not (p)) "
                                  "(this task has 1 add and delete pairs of one atom: brief section 8)"
                                  % real.step('b'))
    (row,) = rows(run_dir)
    assert row['outcome'] == 'plan refused' and row['ff_called'] is True and row['returncode'] == 0
    assert row['counts']['add_delete_pairs'] == 1
    assert row['call_folder_deleted'] is True and call_folders(tmp_path) == []


PARENT = textwrap.dedent('''
    import os, sys
    sys.path.insert(0, {root!r})
    from planning import ff_seam
    folder = sys.argv[1]
    for name in (ff_seam.DOMAIN_FILE, ff_seam.PROBLEM_FILE):
        open(os.path.join(folder, name), 'w').close()
    ff_seam.run_ff_process(folder, None, binary=sys.argv[2])
''')


def test_ff_does_not_outlive_the_process_that_started_it(tmp_path, monkeypatch):
    """Linux's parent-death signal: the process that started FF is killed
    (as the harness's cap kills an episode) and FF ends with it."""
    out = tmp_path / 'pid.json'
    monkeypatch.setenv('FAKE_FF_OUT', str(out))
    fake = fake_ff(tmp_path / 'bin', SLEEP)
    folder = tmp_path / 'call'
    folder.mkdir()
    parent = subprocess.Popen([sys.executable, '-c', PARENT.format(root=str(ROOT)), str(folder), fake])
    child = None
    try:
        deadline = time.monotonic() + 20
        while not out.exists() and time.monotonic() < deadline:
            time.sleep(0.05)
        child = json.loads(out.read_text())
        assert alive(child)
        assert os.getpgid(child) == os.getpgid(parent.pid) == os.getpgid(0)
        parent.kill()
        parent.wait()
        deadline = time.monotonic() + 10
        while alive(child) and time.monotonic() < deadline:
            time.sleep(0.05)
        assert not alive(child)
    finally:
        if parent.poll() is None:
            parent.kill()
            parent.wait()
        if child is not None and alive(child):
            os.kill(child, signal.SIGKILL)                  # this test's own child, by its PID


def test_an_exit_that_is_not_0_without_a_known_text_is_a_crash_with_its_cause(look, library, run_dir,
                                                                             tmp_path, monkeypatch):
    monkeypatch.setattr(ff_seam, 'FF_BINARY', fake_ff(tmp_path / 'bin', CRASH))
    sas, solve = pair('ff', library, run_dir)
    with pytest.raises(ff_seam.FFCrash, match=r'^FF ended with exit code 3: ff: a text of no known outcome$'):
        solve(sas(look.inst), debug=False, max_cost=INF)
    (row,) = rows(run_dir)
    assert row['outcome'] == 'crash' and row['returncode'] == 3
    assert row['cause'] == 'FF ended with exit code 3: ff: a text of no known outcome'
    assert row['call_folder_deleted'] is True and call_folders(tmp_path) == []


# --- Fast Downward: 'fd-unit' and 'ff+fd' --------------------------------------

COST_TEXT = """(define (domain costly)
  (:requirements :strips :action-costs)
  (:predicates (p) (q) (r))
  (:functions (total-cost))
  (:action one :parameters () :precondition (p) :effect (and (q) (increase (total-cost) 5)))
  (:action two :parameters () :precondition (q) :effect (and (r) (increase (total-cost) 7)))
)
"""


def metric_block(path):
    lines = Path(path).read_text().splitlines()
    assert lines.count('begin_metric') == 1
    start = lines.index('begin_metric')
    return lines[start:start + 3]


def test_fd_unit_writes_metric_0_and_fast_downwards_plan_cost_is_the_plan_length(
        library, run_dir, tmp_path, monkeypatch, capsys):
    """Brief step 2, 'fd-unit': confirmed once and quoted (the printed lines
    are the quote).  On a task whose two actions cost 5 and 7, arm R's way
    (the metric as the translation leaves it) and fd-unit's way."""
    real = Real(COST_TEXT, [('p',)], ('r',), tmp_path, monkeypatch)
    # arm R's way: the library's own two functions, the metric left True
    sas_task = library.sas(real.inst)
    sas_task.metric = True
    capsys.readouterr()
    r_plan, _ = library.solve(sas_task, debug=True, planner='ff-astar2', max_cost=library.inf)
    r_text = capsys.readouterr().out
    r_block = metric_block(tmp_path / 'temp' / 'output.sas')
    r_costs = re.findall(r'Plan cost: (\d+)', r_text)
    # fd-unit through the stand-ins (a fresh grounding of the same task)
    real = Real(COST_TEXT, [('p',)], ('r',), tmp_path, monkeypatch)
    sas, solve = pair('fd-unit', library, run_dir)
    held = sas(real.inst)
    held.metric = True                                     # plan_streams.py:320, on the holder
    capsys.readouterr()
    plan, _ = solve(held, debug=True, planner='ff-astar2', max_cost=library.inf)
    text = capsys.readouterr().out
    block = metric_block(tmp_path / 'temp' / 'output.sas')
    costs = re.findall(r'Plan cost: (\d+)', text)
    with capsys.disabled():
        print('\nQUOTE arm R  temp/output.sas: %s; Fast Downward: Plan cost: %s; plan length %d'
              % (r_block, r_costs[-1] if r_costs else None, len(r_plan)))
        print('QUOTE fd-unit temp/output.sas: %s; Fast Downward: Plan cost: %s; plan length %d'
              % (block, costs[-1] if costs else None, len(plan)))
    assert r_block == ['begin_metric', '1', 'end_metric']
    assert block == ['begin_metric', '0', 'end_metric']
    assert len(plan) == len(r_plan) == 2
    assert int(costs[-1]) == len(plan)
    assert int(r_costs[-1]) != len(r_plan)                 # with the metric the costs 5 and 7 count
    (row,) = rows(run_dir)
    assert row['engine'] == 'fast downward, cost 1' and row['outcome'] == 'plan'


def test_ff_plus_fd_runs_ff_first_then_the_librarys_two_functions_on_the_same_task(
        look, library, run_dir, tmp_path, monkeypatch):
    order = []
    real_run = ff_seam.run_ff_process

    def run(folder, cpu_limit=None, binary=None, info=None):
        order.append('ff')
        return real_run(folder, cpu_limit, binary, info)

    def library_sas(instantiated):
        order.append(('translate', instantiated is look.inst))
        return library.sas(instantiated)

    def library_solve(sas_task, **keywords):
        order.append(('search', sas_task.metric, sorted(keywords)))
        return library.solve(sas_task, **keywords)

    monkeypatch.setattr(ff_seam, 'run_ff_process', run)
    sas, solve = ff_seam.stand_ins_to_bind('ff+fd', library_sas, library_solve, library_sas,
                                           library_solve, library.inf, str(run_dir))
    held = sas(look.inst)
    held.metric = True
    plan, _ = solve(held, debug=False, planner='ff-astar2', max_cost=library.inf)
    assert order == ['ff', ('translate', True), ('search', False, ['debug', 'max_cost', 'planner'])]
    # FF's plan is the one returned
    assert plan == [(look.step('move', 'q0', 'qv', 'cell', 't1'), ()),
                    (look.step('look', 'target', 'region', 'cell', 'qv'), ())]
    (row,) = rows(run_dir)
    assert row['outcome'] == 'plan' and row['plan_length'] == 2
    assert row['fd']['answer'] == 'plan' and row['fd']['plan_length'] == 2
    assert row['fd']['plan_cost'] == 2                     # cost 1 per step: metric False
    # the library's search wrote where the default temp_dir points, under the working directory
    assert metric_block(tmp_path / 'temp' / 'output.sas') == ['begin_metric', '0', 'end_metric']
    assert call_folders(tmp_path) == []


# --- end to end: PDDLStream's own solve with FF bound ----------------------------

def test_pddlstream_plans_the_look_toy_with_ff_in_its_optimistic_search(library, tmp_path, monkeypatch,
                                                                        capsys):
    """tests/test_look_domain.py's toy (dummy streams), solved by
    PDDLStream's adaptive algorithm with --task-search ff bound by the
    planner's own binding code; the names are restored by monkeypatch."""
    monkeypatch.chdir(tmp_path)
    for name in NAMES:
        monkeypatch.setattr(library.plan_streams, name, getattr(library.plan_streams, name))
    run = tmp_path / 'run'
    run.mkdir()
    library.bind('ff', str(run))
    assert ff_seam.bound_value(library.plan_streams.solve_from_task) == 'ff'
    from pddlstream.algorithms.meta import solve
    from pddlstream.language.constants import PDDLProblem
    from pddlstream.language.generator import from_gen_fn
    stream_map = {
        'sample-grasp': from_gen_fn(lambda o: iter([('g_' + o,)])),
        'plan-motion': from_gen_fn(lambda q1, q2: iter([('t_%s_%s' % (q1, q2),)])),
        'compute-kin': from_gen_fn(lambda o, b, g: iter([])),
        'compute-stack-kin': from_gen_fn(lambda o, on, g: iter([])),
    }
    init = [('Boxel', 'home'), ('Boxel', 'cell'), ('Boxel', 'region'), ('Boxel', 'region2'),
            ('Boxel', 'target'), ('Boxel', 'other'), ('Obj', 'target'), ('Obj', 'other'),
            ('Config', 'q0'), ('Config', 'qv'), ('at_config', 'q0'), ('handempty',),
            ('config_for_boxel', 'q0', 'home'), ('config_for_boxel', 'qv', 'cell'),
            ('is_free_space', 'cell'), ('look_for', 'target', 'region'), ('reveals', 'qv', 'region')]
    problem = PDDLProblem(LOOK_TEXT, {}, STREAM_TEXT, stream_map, init, LOOK_GOAL)
    plan, _cost, _cert = solve(problem, algorithm='adaptive', max_time=30, verbose=False)
    assert plan is not None and [action.name for action in plan] == ['move', 'look']
    got = rows(run)
    assert got and all(r['value'] == 'ff' and r['plan_call'] == 1 for r in got)
    assert [r['search_call'] for r in got] == list(range(1, len(got) + 1))
    assert [r['attempt'] for r in got] == list(range(1, len(got) + 1))
    # a call decided without FF writes no files; the first call that ran FF copied its two
    with_ff = [r for r in got if r['ff_called']]
    assert with_ff and [r['first_files_copied'] for r in with_ff] == [True] + [False] * (len(with_ff) - 1)
    assert (run / ff_seam.FIRST_DOMAIN).is_file() and (run / ff_seam.FIRST_PROBLEM).is_file()
    assert any(r['outcome'] == 'plan' for r in got)
    assert all(r['call_folder_deleted'] for r in with_ff) and call_folders(tmp_path) == []
    with capsys.disabled():
        print('\nE2E search calls: %s' % [(r['search_call'], r['outcome'], r['ff_called']) for r in got])
