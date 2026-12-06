"""Phase 0 pins, group "episode" (PLAN 5.2 pins 30, 34, 46, 47 and 24.3 (a)
to (d); index phase0/index/episode_path.md).

Pin 47: whole episodes recorded live on the checkpoint by
tools/readable/record_episode.py (each solver answer and the solver's
printed text per call, in call order) and replayed with
tests/readable/replay_stub.py.  The tests below

  * (a) compare each replay's ``step`` and ``step_end`` rows with the live
    episode the tape was recorded from; a difference fails unless it is in
    KNOWN_LIVE_DIFFERENCES with its cause;
  * (c) check that every solver call of the replay got the live call's init
    facts and goal and the live RNG state, and that the replay asked the
    solver exactly as often as the live episode did (a call beyond the tape
    is ReplayTapeError, never a None plan);
  * (d) rely on record_episode's normalisation: plan_obj ints and Type@id
    strings mapped to their order of first use, times and pids removed;
  * compare the whole generation with READABLE_GOLDEN/<pin> when that is set.

No golden output is stored before tag refactor-checkpoint-2 (R's condition),
so the golden comparison skips without READABLE_GOLDEN, and the episode
tests skip without READABLE_TAPES (the folder written by
``record_episode.py --record-set <folder>``).  On the checkpoint, in WSL,
under the pipeline lock and through the health gate (PLAN rule 17):

    python tools/readable/record_episode.py --record-set <tapes>
    READABLE_TAPES=<tapes> python tools/readable/pin_outputs.py --group episode --out <folder>
    READABLE_TAPES=<tapes> READABLE_GOLDEN=<folder> PYTHONHASHSEED=0 \\
        flock /root/sb_pipeline.lock /root/armO-venvA/bin/python -m pytest -q tests/readable/test_pin_replay.py

READABLE_EPISODE_ONLY=p47_replay_rpP0_look,p30_planner_failed limits the fresh
generation (an id the group does not hold is refused).  The unit tests
at the top need neither folder, start no
physics client and import no pipeline module (they run on Windows too).
"""
import collections
import difflib
import importlib.util
import json
import os
import pickle
import random
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent


def _load(name, path):
    mod = sys.modules.get(name)
    if mod is None:
        spec = importlib.util.spec_from_file_location(name, str(path))
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
    return mod


rec = _load('readable_record_episode', REPO / 'tools' / 'readable' / 'record_episode.py')
stub = _load('readable_replay_stub', HERE / 'replay_stub.py')
sys.path.insert(0, str(REPO / 'tools' / 'readable'))
import pin_outputs as po  # noqa: E402

GOLDEN = po.readable_path(po.GOLDEN_VAR)   # absolute, or None when unset (SPEC D11)
TAPES = os.environ.get('READABLE_TAPES')
ONLY = [s for s in os.environ.get('READABLE_EPISODE_ONLY', '').split(',') if s]
if [s for s in ONLY if s not in po.GROUPS['episode']]:
    raise ValueError(f'READABLE_EPISODE_ONLY names no pin of the group episode: '
                     f'{[s for s in ONLY if s not in po.GROUPS["episode"]]}')
PINS = [p for p in po.GROUPS['episode'] if not ONLY or p in ONLY]
REPLAY_PINS = [p for p in PINS if p.startswith('p47_replay_')]
SCRIPTED_PINS = [p for p in PINS if p.startswith('p47_scripted_')]
scripted_tapes = _load('readable_scripted_tapes', REPO / 'tools' / 'readable' / 'scripted_tapes.py')
executor_stubs = _load('readable_executor_stubs', HERE / 'executor_stubs.py')
planted = _load('readable_planted_changes', REPO / 'tools' / 'readable' / 'planted_changes.py')

# REVIEW_PHASE0 B3: the branch each scripted tape must reach (PLAN 5.2 row
# 47, 24.3 (b)): ledger step_end statuses and look results it must hold,
# and the episode's exit reason (None: success; a tuple: any of them).
# A scripted no-plan end on the tabletop, where the blocked pick is on, ends
# the episode with planner_failed, or with pick_blocked when the last start
# state blocks a pick of the goal object (test_full_pipeline
# no_plan_ends_episode, after the dead-end reboxelize's tries): either is
# that end; the branch is the step end before it.
NO_PLAN_END = ('planner_failed', 'pick_blocked')
SCRIPTED_EXPECT = {
    'empty_hand_place': {'look': [], 'ends': ['empty_hand'], 'exit': NO_PLAN_END},
    'empty_hand_carry': {'look': [], 'ends': ['empty_hand'], 'exit': NO_PLAN_END},
    'empty_hand_stack': {'look': [], 'ends': ['empty_hand'], 'exit': NO_PLAN_END},
    'integrity_replan': {'look': [], 'ends': ['integrity_replan'], 'exit': NO_PLAN_END},
    'knocked_off_table': {'look': [], 'ends': ['integrity_replan'], 'exit': 'knocked_off_table'},
    'integrity_after_place': {'look': [], 'ends': ['integrity_replan'], 'exit': NO_PLAN_END,
                              'site': ('integrity_replan', 'place')},
    # the stack is the stack recording's last action: on_relations holds the goal
    # before the integrity check, so the break ends the loop as a success
    'integrity_after_stack': {'look': [], 'ends': ['integrity_replan'], 'exit': None,
                              'site': ('integrity_replan', 'stack')},
    'knocked_after_pick': {'look': [], 'ends': ['integrity_replan'], 'exit': 'knocked_off_table',
                           'site': ('integrity_replan', 'pick')},
    'pick_giveup': {'look': [scripted_tapes.LOOK_OK], 'ends': ['pick_failure'] * 3,
                    'exit': 'pick_giveup'},
    'home_split': {'look': [], 'ends': [], 'exit': None},
    'home_not_reached': {'look': [], 'ends': ['home_not_reached'], 'exit': 'home_not_reached'},
}

# PLAN 24.3 (a): differences between a replay's step/step_end rows and the
# live episode's, each with its cause.  Key: (episode, row index).  Empty:
# on refactor-checkpoint-1 every replay's rows equal the live rows (record
# phase0/build/episode.md).
KNOWN_LIVE_DIFFERENCES = {}

# The seven recordings of the paper's setup (the look, the robot camera): four
# on find_dice and three on the tabletop, made again on Hani's word of 4 Dec
# 2026 ("7 runs again with today's code"; the tapes of 25 Nov are kept,
# record_episode.ARM_R_EPISODES_25NOV, and no longer replay).
# A recording and its replay are made by the same code, so a replay equals
# its live recording in every compared record: any difference that the
# tables below do not name fails
# test_paper_recordings_differ_from_live_only_by_accepted_off_entries.
# The tables are for a later change after which a run writes a switch these
# seven lack (one that is off in the paper's setup).  It names the entry here
# with its value, by the record that holds it, and a replay may then differ
# from its live recording by that entry alone.  Two such switches are named
# (the port of track/lw1main-ff onto main 1cdbad8, 6 Dec 2026; the seven were
# recorded before it and ran our own arm with Fast Downward):
#       lw1 'off': LW1's planning model (Plan A, --lw1);
#       task_search 'off': FF in place of Fast Downward (Plan B, --task-search).
# A run writes both always, 'off' too, into its run record, the bridge's
# switches and the ledger's domain row.  The tables by record:
#   * 'run_config': entries of the run record.  The test accepts each only
#     as an entry that the replay's timing_summary.json holds and the live
#     one lacks, and checks its value there.  A tabletop replay stores the
#     run record in timing_summary.json; a find_dice replay stores none.
#   * 'bridge_episode.json' and 'domain_row': switches of the bridge's
#     record and of the ledger's domain row.
#   * 'bridge_record': the bridge record's own top entries beside its
#     switches.
# The tables take nothing else: a new field of timing_summary.json outside
# the run record, of world_counts.json or of a ledger row needs its own lines
# in the test.
# A red of that test is read first: the cause is found and written down, the
# unequal outputs are kept, and neither a second recording nor an entry here
# is made to turn it green.
PAPER_RECORDINGS = rec.ARM_R_EPISODES
ACCEPTED_OFF_ENTRIES = {'run_config': {'lw1': 'off', 'task_search': 'off'},
                        'bridge_episode.json': {'lw1': 'off', 'task_search': 'off'},
                        'domain_row': {'lw1': 'off', 'task_search': 'off'},
                        'bridge_record': {}}
EQUAL_TO_LIVE = ('facts', 'eye.json', 'world_counts.json', 'boxel_data.json', 'problem_initial.pddl')

needs_golden = pytest.mark.skipif(
    not GOLDEN, reason='READABLE_GOLDEN is not set: no stored golden output exists before tag '
                       'refactor-checkpoint-2 (R\'s condition)')
needs_tapes = pytest.mark.skipif(
    not TAPES, reason='READABLE_TAPES is not set: record the live tapes first with '
                      '"record_episode.py --record-set <folder>" (in WSL, under the lock)')


# ---------------------------------------------------------------------------
# Unit tests: the stub, the recorder and the normalisation (no pipeline)
# ---------------------------------------------------------------------------

Problem = collections.namedtuple('Problem', 'init goal')


class _StdoutTee:
    """Same name and shape as pddlstream_planner._StdoutTee."""

    def __init__(self, stream):
        self._stream = stream
        self.chunks = []

    def write(self, s):
        self._stream.write(s)
        self.chunks.append(s)

    def flush(self):
        self._stream.flush()


class _Sink:
    def __init__(self):
        self.parts = []

    def write(self, s):
        self.parts.append(s)

    def flush(self):
        pass


@pytest.fixture
def tee_on():
    """tee_on() sets a tee as sys.stdout from inside the test body (pytest's
    capture sets sys.stdout again between the setup and the call phase, so a
    fixture cannot set it); the old stream is put back after the test."""
    saved = []

    def install():
        saved.append(sys.stdout)
        t = _StdoutTee(_Sink())
        sys.stdout = t
        return t
    yield install
    if saved:
        sys.stdout = saved[0]


def _np_or_skip():
    return pytest.importorskip('numpy')


def test_recorder_stores_each_call_at_call_time(tmp_path, tee_on):
    tee = tee_on()
    np = _np_or_skip()
    tape = tmp_path / 'tape'
    sys.stdout.write('printed before solve\n')         # plan()'s own print, not the solver's

    def real_solve(problem, max_time=None):
        print('Stream plan (1, 0, 0.000): [x]')
        random.random()
        np.random.random()
        return ([('move', 'q0', 'q1')], 1.0, None)
    solve = rec.make_recorder(real_solve, tape)
    got = solve(Problem([('Conf', 'q0'), ('at', 'a', 1)], ('holding', 'a')), max_time=5.0)
    assert got == ([('move', 'q0', 'q1')], 1.0, None)
    calls = rec.tape_calls(tape)
    assert len(calls) == 1 and calls[0]['k'] == 0
    assert calls[0]['facts'] == ['(Conf q0)', '(at a 1)'] and calls[0]['goal'] == '(holding a)'
    assert calls[0]['kwargs'] == {'max_time': 5.0}
    assert calls[0]['rng_before'] != calls[0]['rng_after']
    text = json.loads((tape / 'text_0000.json').read_text(encoding='utf-8'))
    assert ''.join(text) == 'Stream plan (1, 0, 0.000): [x]\n'   # only this call's chunks
    assert pickle.loads((tape / 'solution_0000.pkl').read_bytes()) == got


def test_stub_replays_in_order_prints_text_and_restores_rng(tmp_path, tee_on):
    tee = tee_on()
    np = _np_or_skip()
    tape, out = tmp_path / 'tape', tmp_path / 'rec'
    answers = [([('move', 'q0', 'q1')], 1.0, None), (None, float('inf'), None)]
    texts = [['a\n'], ['Stream plan (1, 0, 0.000): [y]\n', 'Summary: {skeletons: 1}\n']]

    def real_solve(problem):
        k = len(rec.tape_calls(tape))
        for c in texts[k]:
            sys.stdout.write(c)
        random.random()
        np.random.random()
        return answers[k]
    recorder = rec.make_recorder(real_solve, tape)
    states_after = []
    random.seed(7)
    np.random.seed(7)
    for i in range(2):
        recorder(Problem([('f', i)], ('g',)))
        states_after.append(rec.rng_digest())

    random.seed(7)
    np.random.seed(7)
    s = stub.make_stub(tape, out, rng='restore')
    tee.chunks.clear()
    first = s(Problem([('f', 0)], ('g',)))
    assert first == answers[0] and first is not answers[0]
    assert rec.rng_digest() == states_after[0]
    second = s(Problem([('f', 1)], ('g',)))
    assert second[0] is None
    assert ''.join(tee.chunks) == 'a\nStream plan (1, 0, 0.000): [y]\nSummary: {skeletons: 1}\n'
    assert rec.rng_digest() == states_after[1]
    rows = [json.loads(x) for x in (out / 'calls.jsonl').read_text(encoding='utf-8').splitlines()]
    assert [r['facts_equal_tape'] for r in rows] == [True, True]
    assert [r['rng_before_equal_tape'] for r in rows] == [True, True]
    with pytest.raises(stub.ReplayTapeError, match='tape holds 2 calls'):
        s(Problem([], ('g',)))
    assert stub.calls_used(out) == 3


def test_stub_flags_a_different_fact_list(tmp_path, tee_on):
    tee = tee_on()
    tape, out = tmp_path / 'tape', tmp_path / 'rec'
    rec.make_recorder(lambda p: (None, 0.0, None), tape)(Problem([('a',), ('b',)], ('g',)))
    s = stub.make_stub(tape, out, rng='keep')
    s(Problem([('b',), ('a',)], ('g',)))       # the same facts, another order
    row = json.loads((out / 'calls.jsonl').read_text(encoding='utf-8').splitlines()[0])
    assert row['facts_equal_tape'] is False and row['goal_equal_tape'] is True


def test_stub_installed_before_the_gate_wrapper_keeps_plan_as_the_caller(tmp_path, tee_on):
    tee = tee_on()
    """G11 (gate_hooks._make_solve) reads sys._getframe(1).f_code: with the
    stub set first and the gate wrapper around it, plan() is still the
    caller of the outermost solve."""
    import types
    tape = tmp_path / 'tape'
    rec.write_synthetic_tape(tape, [((None, float('inf'), None), [])])
    mod = types.ModuleType('fake_planner')
    exec('def plan():\n    return solve(None)\n', mod.__dict__)
    mod.solve = lambda problem: (None, 0.0, None)
    stub.install(mod, tape, tmp_path / 'rec')
    seen = []
    inner = mod.solve

    def gate_solve(*a, **k):
        seen.append(sys._getframe(1).f_code)
        return inner(*a, **k)
    mod.solve = gate_solve                       # what gate_hooks.install does next
    assert mod.plan() == (None, float('inf'), None)
    assert seen == [mod.plan.__code__]


def test_stub_restores_the_stream_counters_the_live_search_left(tmp_path, tee_on):
    """The live search advances planner.streams' name counters; the stub
    sets them to their values after the live call, found through the
    plan() frame up the stack."""
    tee_on()
    import types
    tape = tmp_path / 'tape'
    mod = types.ModuleType('fake_planner2')
    exec('class Streams:\n    def __init__(self):\n        self._config_counter = 0\n'
         '        self.view_kin_skips = 0\n        self.name = "s"\n'
         'class Planner:\n    def __init__(self):\n        self.streams = Streams()\n'
         '    def plan(self):\n        return solve(None)\n', mod.__dict__)

    def live_solve(problem):
        p = rec.planner_on_stack()
        p.streams._config_counter += 5
        p.streams.view_kin_skips += 2
        return (None, 0.0, None)
    mod.solve = rec.make_recorder(live_solve, tape)
    live = mod.Planner()
    live.plan()
    row = rec.tape_calls(tape)[0]
    assert row['stream_ints_before'] == {'_config_counter': 0, 'view_kin_skips': 0}
    assert row['stream_ints_after'] == {'_config_counter': 5, 'view_kin_skips': 2}
    stub.install(mod, tape, tmp_path / 'rec')
    again = mod.Planner()
    again.plan()
    assert (again.streams._config_counter, again.streams.view_kin_skips) == (5, 2)
    check = json.loads((tmp_path / 'rec' / 'calls.jsonl').read_text(encoding='utf-8').splitlines()[0])
    assert check['stream_ints_before_equal_tape'] is True


def test_synthetic_binding_death_text_takes_the_branch():
    """The text of pin 30's binding-death run matches the regexes of
    pddlstream_planner.py:1356-1369 (re-stated here; pin 39 pins the code)."""
    import re
    captured = ''.join(po.BINDING_DEATH_TEXT)
    lines = [ln for ln in captured.splitlines()
             if ln.startswith('Stream plan (') and not ln.rstrip().endswith((': None', ': False'))]
    m = None
    for m in re.finditer(r'Summary: \{([^}]*)\}', captured):
        pass
    assert len(lines) == 2 and m is not None
    assert re.search(r'skeletons: (\d+)', m.group(1)).group(1) == '2'


def test_ledger_normalisation_maps_ids_by_first_use():
    rows = [
        {'t': 1.0, 'wall': 2.0, 'kind': 'ledger_open', 'pid': 99},
        {'t': 1.0, 'wall': 2.0, 'kind': 'plan', 'plan_id': 1, 'call': 'mission', 'plan_time_s': 3.2,
         'plan_obj': 140001, 'actions': [['move', 'q0', 'Trajectory@555'], ['pick', 'a', 'Grasp@777']]},
        {'t': 1.0, 'wall': 2.0, 'kind': 'step', 'plan': 1, 'step': 1, 'action': 'move',
         'args': ['q0', 'Trajectory@555'], 'plan_obj': 140001},
        {'t': 1.0, 'wall': 2.0, 'kind': 'step_end', 'plan': 1, 'step': 1, 'status': 'ok'},
        {'t': 1.0, 'wall': 2.0, 'kind': 'plan', 'plan_id': 2, 'call': 'mission', 'plan_time_s': 1.0,
         'plan_obj': 140001, 'actions': [['move', 'q1', 'Trajectory@555']]},
        {'t': 1.0, 'wall': 2.0, 'kind': 'note', 'text': '<obj at 0x7f00deadbeef>'},
    ]
    n = rec.norm_ledger(rows, lambda s: s)
    assert n[0] == {'t': '<s>', 'wall': '<s>', 'kind': 'ledger_open'}           # SPEC D6: masked, pid removed
    assert n[1]['plan_obj'] == 'obj#1' and n[1]['plan_time_s'] == '<s>' and n[1]['t'] == '<s>'
    assert n[1]['actions'] == [['move', 'q0', 'Trajectory@#1'], ['pick', 'a', 'Grasp@#2']]
    assert n[2]['plan_obj'] == 'obj#1' and n[2]['args'] == ['q0', 'Trajectory@#1']
    # A reused address in a later plan is a new token (keyed by plan id).
    assert n[4]['plan_obj'] == 'obj#2' and n[4]['actions'] == [['move', 'q1', 'Trajectory@#3']]
    assert n[5]['text'] == '<obj at 0x#1>'
    # The same rows with other addresses normalise to the same result.
    other = json.loads(json.dumps(rows).replace('140001', '150002').replace('555', '556')
                       .replace('777', '778').replace('deadbeef', 'feedbeef'))
    assert rec.norm_ledger(other, lambda s: s) == n


def test_console_masks_times_only():
    text = ('  [#76-diag] outcome=plan_found, elapsed=12.345s, plan_len=3, cost=3\n'
            '  [timing] planner.plan() #1: 12.400s (cumulative 12.400s)\n'
            '  Per-call (s)             : [12.400, 1.000]\n'
            'Plan: 3 actions\n')
    got = rec.norm_console(text, lambda s: s)
    assert 'elapsed=<T>s, plan_len=3' in got and '#1: <T>s (cumulative <T>s)' in got
    assert 'Per-call (s)             : [<T>]' in got and 'Plan: 3 actions' in got


def test_group_episode_registers_pins_30_34_46_47():
    ids = list(po.GROUPS['episode'])
    assert [i for i in ids if i.startswith('p30_')] == ['p30_planner_failed', 'p30_binding_death']
    assert [i for i in ids if i.startswith('p34_')] == ['p34_start_rpP0_look']
    assert [i for i in ids if i.startswith('p46_')] == ['p46_bridge_start_r140']
    arms = rec.ARM_R_EPISODES
    assert [i for i in ids if i.startswith('p47_replay_')] == [f'p47_replay_{e}' for e in arms]
    assert [i for i in ids if i.startswith('p47_scripted_')] == [
        f'p47_scripted_{s}' for s in scripted_tapes.SCENARIOS]
    assert sorted(SCRIPTED_EXPECT) == sorted(scripted_tapes.SCENARIOS)
    for source in (scripted_tapes.BOXELS + scripted_tapes.BRIDGE + scripted_tapes.PICK_GIVEUP_ONLY
                   + (scripted_tapes.STACK,)):
        rec.entry(source)                    # a source the recorder cannot record is a mistyped name
    for pid in ids:
        if pid.startswith('p46_') or pid in ('p47_scripted_home_split', 'p47_scripted_home_not_reached') or (
                pid[len('p47_replay_'):] in arms and not pid.endswith('_look')):
            assert 'needs the bridge venv' in po.GROUPS['episode'][pid].about


# ---------------------------------------------------------------------------
# Unit tests of the scripted tapes and the executor stubs (no pipeline)
# ---------------------------------------------------------------------------

Action = collections.namedtuple('Action', 'name args')
# The rows of a scripted no-plan end: one, and one per try of the loop's dead-end reboxelize.
END = 1 + scripted_tapes.dead_end_tries()


def test_no_plan_end_covers_the_dead_end_reboxelize(tmp_path):
    """After a no plan the episode loop may cut the free space again and plan
    again (test_full_pipeline.dead_end_reboxelize) up to
    DEAD_END_REBOXELIZE_MAX times, so a scripted end holds a no-plan row for
    each of those plans, the count read from the pipeline's own constant.
    Catches a tape that ends before the dead end's plans (ReplayTapeError,
    child exit 5) when a pick of the goal object is blocked."""
    tfp = (REPO / 'test_full_pipeline.py').read_text(encoding='utf-8').replace('\r\n', '\n')
    assert tfp.count('\nDEAD_END_REBOXELIZE_MAX = ') == 1
    assert END == 1 + int(tfp.split('\nDEAD_END_REBOXELIZE_MAX = ')[1].split('\n')[0])
    copy = tmp_path / 'tfp.py'
    copy.write_text('X = 1\nDEAD_END_REBOXELIZE_MAX = 3\n', encoding='utf-8')
    assert scripted_tapes.dead_end_tries(copy) == 3
    copy.write_text('X = 1\n', encoding='utf-8')
    with pytest.raises(ValueError, match='DEAD_END_REBOXELIZE_MAX'):
        scripted_tapes.dead_end_tries(copy)
    b = scripted_tapes.Builder(tmp_path / 't', None)
    b.no_plan('guard')
    assert [r['no_plan'] for r in b.rows] == [True] * END and [r['k'] for r in b.rows] == list(range(END))
    assert b.rows[0]['scripted'] == 'guard' and all(r['scripted'].startswith('guard') for r in b.rows)
    assert all((tmp_path / 't' / f'solution_{k:04d}.pkl').exists() for k in range(END))


def test_scripted_solution_cuts_replaces_and_ends():
    plan = [Action('move', ('q0', 'q1', 'b', 'T')), Action('sense', ('t', 'shadow_of_a', 'q1')),
            Action('pick', ('t', 'shadow_of_a', 'g', 'q1'))]
    sol = (plan, 3.0, 'cert')
    assert stub.scripted_solution(sol, {'k': 0}) is sol
    got = stub.scripted_solution(sol, {'actions': [1], 'replace_args': {'0': {'1': 'nope'}}})
    assert got == ([Action('sense', ('t', 'nope', 'q1'))], 1.0, 'cert')
    assert plan[1].args[1] == 'shadow_of_a'                 # the live plan is not changed
    got = stub.scripted_solution(sol, {'actions': [0, 1]})
    assert [a.name for a in got[0]] == ['move', 'sense']
    assert stub.scripted_solution(sol, {'no_plan': True}) == (None, float('inf'), None)


def _fake_live(root, name, plans, steps):
    """A live run folder as record_episode writes it: tape rows, solution
    pickles of plain Action tuples, the normalised ledger."""
    d = root / name
    (d / 'tape').mkdir(parents=True)
    (d / 'norm').mkdir()
    ledger = []
    with open(d / 'tape' / 'calls.jsonl', 'w', encoding='utf-8') as f:
        for k, acts in enumerate(plans):
            f.write(json.dumps({'k': k, 'facts': [f'(f{k})'], 'goal': 'g', 'rng_before': 'r',
                                'stream_ints_after': {'_c': k}}) + '\n')
            (d / 'tape' / f'solution_{k:04d}.pkl').write_bytes(
                pickle.dumps(([tuple(a) for a in acts], float(len(acts)), None)))
            (d / 'tape' / f'text_{k:04d}.json').write_text('[]', encoding='utf-8')
            (d / 'tape' / f'rng_{k:04d}.pkl').write_bytes(b'rng')
            ledger.append({'kind': 'plan', 'plan_id': k + 1, 'call': 'mission',
                           'actions': [list(a) for a in acts]})
            for i, a in enumerate(acts):
                st = steps.get((k, i))
                if st is None:
                    continue
                ledger.append({'kind': 'step', 'plan': k + 1, 'step': i + 1, 'action': a[0]})
                if a[0] == 'look':
                    ledger.append({'kind': 'look_result', 'plan': k + 1, 'step': i + 1, 'reason': st})
                ledger.append({'kind': 'step_end', 'plan': k + 1, 'step': i + 1,
                               'status': 'look_outcome' if a[0] == 'look' and st != 'look_ok' else 'ok'})
    (d / 'norm' / 'ledger.json').write_text(json.dumps(ledger), encoding='utf-8')


def _rows(tape):
    return [json.loads(x) for x in (tape / 'calls.jsonl').read_text(encoding='utf-8').splitlines()]


def test_scripted_tape_rules(tmp_path):
    root = tmp_path / 'tapes'
    # call 0: a look into shadow_of_red that did not find orange (orange is
    # the goal object); call 1: a pose look of green (?h = ?o, green is not
    # the goal object), then a look into shadow_of_green that found orange
    # and went on
    rp = [[('move', 'q0', 'q1', 'red', 'T'), ('pick', 'red', 'red', 'G', 'q1'),
           ('move', 'q1', 'q2', 'free_1', 'T'), ('place', 'red', 'free_1', 'G', 'q2'),
           ('move', 'q2', 'q3', 'v3', 'T'), ('look', 'orange', 'shadow_of_red', 'v3', 'q3'),
           ('pick', 'orange', 'shadow_of_red', 'G', 'q3')],
          [('look', 'green', 'green', 'v3', 'q3'), ('move', 'q3', 'q4', 'green', 'T'),
           ('pick', 'green', 'green', 'G', 'q4'), ('move', 'q4', 'q5', 'v5', 'T'),
           ('look', 'orange', 'shadow_of_green', 'v5', 'q5'), ('pick', 'orange', 'shadow_of_green', 'G', 'q5')]]
    name = scripted_tapes.BOXELS[0]
    _fake_live(root, name, rp, {(0, i): 'ok' for i in range(5)} | {(0, 5): 'look_not_found', (1, 0): 'look_ok',
                                                                  (1, 4): 'look_ok'})
    # pick give-up: live call 0, call 1 up to the pick after its look into a
    # hiding region (not the pick after the pose look of green), the pick
    # alone twice, no plan
    info = scripted_tapes.build('pick_giveup', root, tmp_path / 't6')
    rows = _rows(tmp_path / 't6')
    assert info['episode'] == name and rows[0]['facts'] == ['(f0)'] and rows[0].get('actions') is None
    assert [r.get('actions') for r in rows][1:] == [[0, 1, 2, 3, 4, 5], [5], [5]] + [None] * END
    assert rows[1]['stream_ints_after'] == {'_c': 1} and rows[2]['stream_ints_after'] is None
    assert (tmp_path / 't6' / 'rng_0001.pkl').exists() and not (tmp_path / 't6' / 'rng_0002.pkl').exists()
    assert info['stubs']['stubs'][0] == {'name': 'pick_fail', 'object': 'orange'}
    # knocked off the table: live call 0, the object of its first look into a
    # hiding region knocked off
    info = scripted_tapes.build('knocked_off_table', root, tmp_path / 't5')
    assert [r.get('source_call') for r in _rows(tmp_path / 't5')] == [0]
    assert info['stubs'] == {'stubs': [{'name': 'integrity_event', 'kind': 'knocked_off_table',
                                        'object': 'orange'}]}
    # integrity after the first place that ended ok, and knocked after a pick
    info = scripted_tapes.build('integrity_after_place', root, tmp_path / 't8')
    assert [r.get('no_plan') for r in _rows(tmp_path / 't8')] == [None] + [True] * END
    assert info['stubs'] == {'stubs': [{'name': 'integrity_event', 'kind': 'disturbed',
                                        'after': 'plan#1 place('}]}
    info = scripted_tapes.build('knocked_after_pick', root, tmp_path / 't9')
    assert len(_rows(tmp_path / 't9')) == 1 and _rows(tmp_path / 't9')[0]['facts'] == ['(f0)']
    assert info['stubs'] == {'stubs': [{'name': 'integrity_event', 'kind': 'knocked_off_table',
                                        'object': 'orange', 'after': 'plan#1 pick('}]}
    # a rule with no source in the set errors with its name
    with pytest.raises(scripted_tapes.NoSource, match='q_home'):
        scripted_tapes.build('home_split', root, tmp_path / 't7')
    with pytest.raises(scripted_tapes.NoSource, match=scripted_tapes.STACK):
        scripted_tapes.build('integrity_after_stack', root, tmp_path / 't10')
    _fake_live(root, scripted_tapes.STACK, [[('move', 'q0', 'q1', 'red', 'T'), ('pick', 'red', 'red', 'G', 'q1'),
                                 ('move', 'q1', 'q2', 'blue', 'T'), ('stack', 'red', 'blue', 'G', 'q2')]],
               {(0, i): 'ok' for i in range(4)})
    info = scripted_tapes.build('integrity_after_stack', root, tmp_path / 't10')
    assert info['stubs']['stubs'][0]['after'] == 'plan#1 stack('


def test_pick_giveup_takes_a_pose_look_of_the_goal_object(tmp_path):
    """A move that sees the goal object registers it, and the plan then fixes
    its place with a pose look (?h = ?o) instead of a look into a hiding
    region.  That pose look, LOOK_OK and ended ok, with the pick of the
    object after it in the same plan, is pick_giveup's source; a pose look
    of another object is not, nor a pose look that did not end ok, nor one
    whose plan does not pick the object after it, nor a pose look in an
    episode that never searched for its object."""
    root = tmp_path / 'tapes'
    # call 0: a look into shadow_of_red that did not find orange (so orange
    # is the goal object); call 1: a pose look of green that found it, a
    # move, a pose look of orange that did not end ok; call 2: a pose look of
    # orange that found it, then a move and no pick; call 3: a pose look of
    # orange that found it and went on, then its pick
    plans = [[('move', 'q0', 'q1', 'v1', 'T'), ('look', 'orange', 'shadow_of_red', 'v1', 'q1')],
             [('look', 'green', 'green', 'v1', 'q1'), ('move', 'q1', 'q2', 'orange', 'T'),
              ('look', 'orange', 'orange', 'v2', 'q2')],
             [('move', 'q2', 'q3', 'orange', 'T'), ('look', 'orange', 'orange', 'v3', 'q3'),
              ('move', 'q3', 'q4', 'free_1', 'T')],
             [('move', 'q4', 'q5', 'orange', 'T'), ('look', 'orange', 'orange', 'v5', 'q5'),
              ('pick', 'orange', 'orange', 'G', 'q5')]]
    name = scripted_tapes.BOXELS[0]
    _fake_live(root, name, plans, {(0, 0): 'ok', (0, 1): 'look_not_found', (1, 0): 'look_ok', (1, 1): 'ok',
                                   (1, 2): 'look_not_found', (2, 0): 'ok', (2, 1): 'look_ok', (2, 2): 'ok',
                                   (3, 0): 'ok', (3, 1): 'look_ok', (3, 2): 'ok'})
    info = scripted_tapes.build('pick_giveup', root, tmp_path / 't')
    rows = _rows(tmp_path / 't')
    assert info['episode'] == name
    assert [r.get('source_call') for r in rows] == [0, 1, 2, 3, 3, 3] + [None] * END
    assert [r.get('actions') for r in rows] == [None, None, None, [0, 1, 2], [2], [2]] + [None] * END
    assert info['stubs']['stubs'][0] == {'name': 'pick_fail', 'object': 'orange'}
    # the same pose look and pick in an episode without a look into a hiding
    # region: its object is not known to be the goal object
    _fake_live(tmp_path / 'tapes2', name, plans[3:], {(0, 0): 'ok', (0, 1): 'look_ok', (0, 2): 'ok'})
    with pytest.raises(scripted_tapes.NoSource, match='or a pose look'):
        scripted_tapes.build('pick_giveup', tmp_path / 'tapes2', tmp_path / 't2')


def test_home_split_rule(tmp_path):
    root = tmp_path / 'tapes'
    br = [[('move', 'q_home', 'look', 'v', 'T'), ('look', 'dice', 'shadow_of_cup', 'v', 'look')],
          [('move', 'look', 'q_kin_dice', 'dice', 'T'), ('pick', 'dice', 'dice', 'G', 'q_kin_dice'),
           ('move', 'q_kin_dice', 'cfg:q_home', 'view__q_home', 'T')]]
    _fake_live(root, scripted_tapes.BRIDGE[0], br, {})
    scripted_tapes.build('home_split', root, tmp_path / 't')
    rows = _rows(tmp_path / 't')
    assert [r.get('actions') for r in rows] == [None, [0, 1], [2]] + [None] * END


def test_executor_stubs_patch_only_the_named_attributes(tmp_path):
    import types
    mod = types.ModuleType('execution')

    class EmptyHandError(Exception):
        pass
    mod.EmptyHandError = EmptyHandError
    mod.PickResult = collections.namedtuple('PickResult', 'held_body_id config touched')
    mod.execute_place = lambda *a, **k: 'placed'
    mod.execute_pick = lambda robot_id, env, name, *a, **k: mod.PickResult(1, 'q', frozenset())
    hooks = {}
    executor_stubs.install({'stubs': [{'name': 'place_empty_hand'},
                                      {'name': 'pick_fail', 'object': 'orange'}]},
                           tmp_path, lambda name, fn: hooks.setdefault(name, fn))
    assert sorted(hooks) == ['execution']
    hooks['execution'](mod)
    with pytest.raises(EmptyHandError):
        mod.execute_place(1, 2)
    assert mod.execute_place(1, 2) == 'placed'               # once only
    assert mod.execute_pick(0, None, 'orange').held_body_id is None
    assert mod.execute_pick(0, None, 'red').held_body_id == 1
    rows = [json.loads(x) for x in (tmp_path / 'stubs.jsonl').read_text(encoding='utf-8').splitlines()]
    assert [r['stub'] for r in rows] == ['execute_place', 'execute_pick']
    with pytest.raises(ValueError):
        executor_stubs.install({'stubs': [{'name': 'nope'}]}, tmp_path, lambda n, f: None)


def test_planted_changes_match_once_and_touch_only_their_lines(tmp_path):
    """PLAN 24.3 (e), REVIEW_PHASE0 B3: each plant is one replacement found
    exactly once in the checkout's test_full_pipeline.py (read, never
    written); its copy differs from the file in that place only."""
    tfp = (REPO / 'test_full_pipeline.py').read_text(encoding='utf-8')
    for name, (what, old, new, red) in planted.PLANTS.items():
        assert tfp.count(old) == 1, name
        assert red and all(r in po.GROUPS['episode'] for r in red), name
        path, diff = planted.write(name, tmp_path)
        assert path == tmp_path / name / 'test_full_pipeline.py' and diff, name
        copy = path.read_text(encoding='utf-8')
        assert copy != tfp and copy.count(new) == 1, name
        assert copy.replace(new, old, 1) == tfp, name        # that place only
    with pytest.raises(planted.PlantError, match='found 0 times'):
        planted.planted_text('at_home_drop', 'nothing here\n')
    _, old, _, _ = planted.PLANTS['at_home_drop']
    with pytest.raises(planted.PlantError, match='found 2 times'):
        planted.planted_text('at_home_drop', old + old)


def test_integrity_stub_fires_once_at_the_named_label(tmp_path):
    import types
    mod = types.ModuleType('execution')
    mod.world_integrity_check = lambda **k: ([{'kind': 'real'}], 'dets', 'render')
    hooks = {}
    executor_stubs.install({'stubs': [{'name': 'integrity_event', 'kind': 'knocked_off_table',
                                       'object': 'orange', 'after': 'plan#2 place('}]},
                           tmp_path, lambda name, fn: hooks.setdefault(name, fn))
    hooks['execution'](mod)
    call = mod.world_integrity_check
    assert call(label='plan#2 move(free_1)', held_name=None)[0] == [{'kind': 'real'}]
    assert call(label='plan#1 place(red)', held_name=None)[0] == [{'kind': 'real'}]
    ev = call(label='plan#2 place(red)', held_name=None)[0]
    assert ev == [{'kind': 'real'}, {'kind': 'knocked_off_table', 'object': 'orange',
                                     'label': 'plan#2 place(red)'}]
    assert call(label='plan#2 place(red)', held_name=None)[0] == [{'kind': 'real'}]   # once only
    rows = [json.loads(x) for x in (tmp_path / 'stubs.jsonl').read_text(encoding='utf-8').splitlines()]
    assert [r['event']['label'] for r in rows] == ['plan#2 place(red)']


def test_coverage_sites_are_read_from_main():
    sites = rec.main_sites()
    statuses = {s['status'] for s in sites['dispatch_end']}
    assert {'ok', 'sense_outcome', 'pick_failure', 'unlabelled'} <= statuses
    assert {s['value'] for s in sites['exit_reason']} >= {'planner_failed', 'no_plan_binding_death',
                                                          'all_searched', 'home_not_reached'}
    assert sites['break'] and sites['branch']


# ---------------------------------------------------------------------------
# Episode tests: a fresh generation of the group (each pin in its own child)
# ---------------------------------------------------------------------------

@pytest.fixture(scope='module')
def fresh(tmp_path_factory):
    """Only what a test here reads: the replay pins with READABLE_TAPES, every
    pin with READABLE_GOLDEN."""
    out = tmp_path_factory.mktemp('pins_episode')
    for pid in PINS:
        if pid.startswith('p47_') and not TAPES:
            continue
        if not pid.startswith('p47_') and not GOLDEN:
            continue
        po.run_group('episode', out, only=[pid], log=lambda s: None)
    return out


def _status(fresh, pid):
    manifest = json.loads((fresh / 'MANIFEST.json').read_text(encoding='utf-8'))
    err = fresh / pid / 'ERROR.txt'
    text = err.read_text(encoding='utf-8') if err.exists() else ''
    if 'needs the bridge venv' in text:
        pytest.skip(f'{pid} needs the bridge venv (TAMPURA\'s tree at {po.TW_ENVS})')
    return manifest['pins'][pid]['status'], text


@needs_tapes
@pytest.mark.parametrize('pin_id', REPLAY_PINS)
def test_replay_steps_equal_the_live_episode(fresh, pin_id):
    status, text = _status(fresh, pin_id)
    assert status == 'ok', f'{pin_id} did not run: {status}\n{text}'
    episode = pin_id[len('p47_replay_'):]
    vs = json.loads((fresh / pin_id / 'vs_live.json').read_text(encoding='utf-8'))
    unexplained = [d for d in vs['steps']['differences']
                   if (episode, d['index']) not in KNOWN_LIVE_DIFFERENCES]
    assert vs['steps']['live_rows'] == vs['steps']['replay_rows'] or unexplained, vs['steps']
    assert not unexplained, f'{pin_id}: step rows differ from the live episode: {unexplained[:3]}'


def _without(switches, accepted):
    """switches without the accepted entries (key and value both as accepted)."""
    return {k: v for k, v in (switches or {}).items() if accepted.get(k, object()) != v}


@needs_tapes
@pytest.mark.parametrize('pin_id', [p for p in REPLAY_PINS
                                    if p[len('p47_replay_'):] in PAPER_RECORDINGS])
def test_paper_recordings_differ_from_live_only_by_accepted_off_entries(fresh, pin_id):
    """The comparison of the seven recordings (see PAPER_RECORDINGS above)."""
    status, text = _status(fresh, pin_id)
    assert status == 'ok', f'{pin_id} did not run: {status}\n{text}'
    vs = json.loads((fresh / pin_id / 'vs_live.json').read_text(encoding='utf-8'))
    for name in EQUAL_TO_LIVE:
        assert name not in vs or vs[name]['equal'], f'{pin_id}: {name} differs from the live episode'
    for key in ('status', 'rc', 'child_exit', 'exit_reason', 'success', 'solve_calls', 'outcome'):
        assert vs['result']['replay'][key] == vs['result']['live'][key], \
            f'{pin_id}: result.json {key} differs from the live episode: {vs["result"]}'
    led = vs['ledger']
    assert led['live_rows'] == led['replay_rows'] and led['kinds_live'] == led['kinds_replay'], led
    assert len(led['first_differences']) < 5, 'more ledger rows differ than the comparison lists'
    for d in led['first_differences']:
        live, rep = d['live'], d['replay']
        assert live['kind'] == rep['kind'] == 'domain', f'{pin_id}: ledger row {d["index"]} differs: {d}'
        rep = dict(rep, switches=_without(rep.get('switches'), ACCEPTED_OFF_ENTRIES['domain_row']))
        assert rep == live, f'{pin_id}: the domain row differs by more than the accepted entries: {d}'
    accepted = {f'/switches/{k}: only in replay' for k in ACCEPTED_OFF_ENTRIES['bridge_episode.json']}
    beside = ACCEPTED_OFF_ENTRIES['bridge_record']
    accepted |= {f'/{k}: only in replay' for k in beside}
    assert len(vs.get('bridge_episode.json', {}).get('paths', [])) < 30, \
        'more bridge_episode.json paths differ than the comparison lists'
    extra = [p for p in vs.get('bridge_episode.json', {}).get('paths', []) if p not in accepted]
    assert not extra, f'{pin_id}: bridge_episode.json differs by more than the accepted entries: {extra}'
    if vs.get('bridge_episode.json', {}).get('paths'):
        stored = json.loads((fresh / pin_id / 'bridge_episode.json').read_text(encoding='utf-8'))
        for k, v in beside.items():
            assert stored[k] == v, f'{pin_id}: bridge_episode.json {k} is {stored[k]!r}'
    run = ACCEPTED_OFF_ENTRIES['run_config']
    assert len(vs.get('timing_summary.json', {}).get('paths', [])) < 30, \
        'more timing_summary.json paths differ than the comparison lists'
    extra = [p for p in vs.get('timing_summary.json', {}).get('paths', [])
             if p not in {f'/run_config/{k}: only in replay' for k in run}]
    assert not extra, f'{pin_id}: timing_summary.json differs by more than the accepted entries: {extra}'
    if vs.get('timing_summary.json', {}).get('paths'):
        stored = json.loads((fresh / pin_id / 'timing_summary.json').read_text(encoding='utf-8'))
        for k, v in run.items():
            assert stored['run_config'][k] == v, f'{pin_id}: run_config {k} is {stored["run_config"][k]!r}'


@needs_tapes
@pytest.mark.parametrize('pin_id', REPLAY_PINS)
def test_replay_asks_the_solver_as_the_live_episode_did(fresh, pin_id):
    status, text = _status(fresh, pin_id)
    assert status == 'ok', f'{pin_id} did not run: {status}\n{text}'
    res = json.loads((fresh / pin_id / 'result.json').read_text(encoding='utf-8'))
    assert res['solve_calls'] == res['tape_calls'], res
    checks = json.loads((fresh / pin_id / 'stub_checks.json').read_text(encoding='utf-8')) \
        if (fresh / pin_id / 'stub_checks.json').exists() else []
    for c in checks:
        assert c['error'] is None, c
        assert c['facts_equal_tape'] in (True, None), f'call {c["k"]}: the init facts differ from live'
        assert c['goal_equal_tape'] in (True, None), f'call {c["k"]}: the goal differs from live'
        assert c['rng_before_equal_tape'] in (True, None), f'call {c["k"]}: the RNG state differs from live'
        assert c.get('stream_ints_before_equal_tape') in (True, None), \
            f'call {c["k"]}: the streams\' counters differ from live before the call'


@needs_tapes
@pytest.mark.parametrize('pin_id', SCRIPTED_PINS)
def test_scripted_tape_reaches_its_branch(fresh, pin_id):
    """REVIEW_PHASE0 B3: each scripted tape reaches the branch it is for,
    its live calls are asked as live, and it never asks beyond its last call."""
    status, text = _status(fresh, pin_id)
    assert status == 'ok', f'{pin_id} did not run: {status}\n{text}'
    want = SCRIPTED_EXPECT[pin_id[len('p47_scripted_'):]]
    ledger = json.loads((fresh / pin_id / 'ledger.json').read_text(encoding='utf-8'))
    looks = [r['reason'] for r in ledger if r.get('kind') == 'look_result']
    ends = [r['status'] for r in ledger if r.get('kind') == 'step_end' and r['status'] not in
            ('ok', 'observe_ok')]
    for s in want['look']:
        assert s in looks, f'{pin_id}: no look with result {s} (looks {looks})'
    for e in set(want['ends']):
        assert ends.count(e) >= want['ends'].count(e), f'{pin_id}: step ends {ends}, want {want["ends"]}'
    if 'site' in want:
        status, action = want['site']
        acts = {(r.get('plan'), r.get('step')): r.get('action') for r in ledger if r.get('kind') == 'step'}
        sites = [acts.get((r.get('plan'), r.get('step'))) for r in ledger
                 if r.get('kind') == 'step_end' and r['status'] == status]
        assert action in sites, f'{pin_id}: {status} ends after {sites}, want one after a {action}'
    res = json.loads((fresh / pin_id / 'result.json').read_text(encoding='utf-8'))
    exits = want['exit'] if isinstance(want['exit'], tuple) else (want['exit'],)
    assert res['exit_reason'] in exits, res
    assert res['child_exit']['code'] in (0, 1), res              # never the tape error (5)
    for c in json.loads((fresh / pin_id / 'stub_checks.json').read_text(encoding='utf-8')):
        assert c['error'] is None, c
        assert c['facts_equal_tape'] in (True, None) and c['rng_before_equal_tape'] in (True, None), c
    if pin_id == 'p47_scripted_home_split':
        plans = [r for r in ledger if r.get('kind') == 'plan']
        assert [a[0] for a in plans[-1]['actions']] == ['move'] and res['success'] is True, \
            (f'{pin_id}: success must come with the split final move to q_home alone, not '
             f'before it (last plan {[a[0] for a in plans[-1]["actions"]]}, success '
             f'{res["success"]})')


def _first_difference(a, b):
    la = a.read_text(encoding='utf-8', errors='replace').splitlines()
    lb = b.read_text(encoding='utf-8', errors='replace').splitlines()
    return '\n'.join(list(difflib.unified_diff(la, lb, 'golden', 'fresh', lineterm='', n=2))[:40])


@needs_golden
@pytest.mark.parametrize('pin_id', PINS)
def test_pin_equals_golden(fresh, pin_id):
    if pin_id.startswith('p47_') and not TAPES:
        pytest.skip('READABLE_TAPES is not set')
    golden = Path(GOLDEN) / pin_id
    assert golden.is_dir(), f'the golden folder {GOLDEN} has no {pin_id}'
    status, text = _status(fresh, pin_id)
    assert status == 'ok', f'{pin_id} did not run: {status}\n{text}'
    want, have = po.pin_files(golden), po.pin_files(fresh / pin_id)
    assert sorted(want) == sorted(have), f'file sets differ: golden {sorted(want)}, fresh {sorted(have)}'
    for name in sorted(want):
        if want[name].read_bytes() != have[name].read_bytes():
            pytest.fail(f'{pin_id}/{name} differs from the golden copy:\n'
                        + _first_difference(want[name], have[name]))
