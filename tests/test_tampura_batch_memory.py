"""tampura_on_sb/batch.py's memory guard (rule 16), the control flow only: the Linux calls
(Popen, waitid, wait4, killpg, /proc) are replaced by scripted fakes, so no process starts and
the file runs on Windows too (without pytest: `python -I -B scripts/run_plain_tests.py
tests/test_tampura_batch_memory.py`, or with pytest anywhere).  Real processes, real signals and
the lock are tested in test_tampura_batch.py (WSL only)."""
import argparse
import contextlib
import io
import json
import os
import signal
import sys
import tempfile
import types
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tampura_on_sb'))
try:
    import fcntl  # noqa: F401
    _stub = None
except ImportError:         # Windows: batch.py needs fcntl only for the lock, which these tests never take
    _stub = types.ModuleType('fcntl')
    sys.modules['fcntl'] = _stub
import batch  # noqa: E402
import memguard  # noqa: E402
if _stub is not None:       # so that the WSL-only test files still skip themselves in the same pytest run
    del sys.modules['fcntl']

GB = memguard.KB_PER_GB


class FakeProc:
    """Stands for the Popen object of the episode."""

    def __init__(self, sim, cmd, **kw):
        self.cmd, self.kw, self.pid, self.returncode = cmd, kw, 4242, None
        if sim.console_text:
            kw['stdout'].write(sim.console_text)
            kw['stdout'].flush()


class Sim:
    """Scripts one episode: the MemAvailable readings in order (the last repeats), how many polls the
    process is still alive for, the group's summed RSS at each poll, its peak RSS and exit code."""

    def __init__(self, avail=(16 * GB,), polls=1, group=(2 * GB,), peak_kb=2 * GB, rc=0, leftover=(),
                 shm_start=(), shm_end=(), console_text='', wait_raises=None, lock_fd=None):
        self.avail, self.polls_left, self.group = list(avail), polls, list(group)
        self.peak_kb, self.rc, self.leftover = peak_kb, rc, list(leftover)
        self.shm = [set(shm_start), set(shm_end)]
        self.console_text, self.wait_raises, self.lock_fd = console_text, wait_raises, lock_fd
        self.started, self.killed, self.kills, self.released, self.waits = [], [], [], [], []

    @staticmethod
    def _next(seq):
        return seq.pop(0) if len(seq) > 1 else seq[0]

    def popen(self, cmd, **kw):
        p = FakeProc(self, cmd, **kw)
        self.started.append(p)
        return p

    def wait_exit(self, pid, timeout):
        self.waits.append((pid, timeout))
        if self.wait_raises is not None:
            raise self.wait_raises()
        if self.polls_left > 0:
            self.polls_left -= 1
            return False
        return True

    def reap(self, proc):
        proc.returncode = self.rc
        return self.rc, self.peak_kb

    def scan_group(self, pgid, proc_root='/proc'):
        return [{'pid': pgid, 'comm': 'python', 'state': 'S', 'ppid': 1, 'pgrp': pgid,
                 'rss_kb': self._next(self.group)}]

    def __enter__(self):
        self.stack = contextlib.ExitStack()
        P = self.stack.enter_context
        P(mock.patch.object(batch.subprocess, 'Popen', self.popen))
        P(mock.patch.object(memguard, 'wait_exit', self.wait_exit))
        P(mock.patch.object(memguard, 'reap', self.reap))
        P(mock.patch.object(memguard, 'scan_group', self.scan_group))
        P(mock.patch.object(memguard, 'end_leftovers', lambda pgid, grace=5: list(self.leftover)))
        P(mock.patch.object(memguard, 'mem_available_kb', lambda *a, **k: self._next(self.avail)))
        P(mock.patch.object(memguard, 'shm_names', lambda *a, **k: self._next(self.shm)))
        P(mock.patch.object(memguard, 'self_rss_kb', lambda *a, **k: 50000))
        P(mock.patch.object(memguard, 'kill_and_reap', lambda proc, grace=15: self.killed.append(proc)))
        P(mock.patch.object(batch.os, 'killpg', lambda pgid, sig: self.kills.append((pgid, sig)), create=True))
        P(mock.patch.object(batch, 'acquire_lock', lambda a: (self.lock_fd, 0.0)))
        P(mock.patch.object(batch, 'release_lock', lambda fd: self.released.append(fd)))
        P(mock.patch.object(batch, 'loadavg', lambda: None))
        P(mock.patch.object(batch.time, 'sleep', lambda s: None))
        P(contextlib.redirect_stdout(io.StringIO()))
        self.stdout = None
        return self

    def __exit__(self, *exc):
        return self.stack.__exit__(*exc)


def _args(tmp, **kw):
    ns = dict(no_lock=True, glue='x', wait_max=1, sb_snapshot=None, out=tmp, occluders=2, cap=60,
              camera='fixed', setup='c2', code='test', min_avail_gb=4.0, peak_report_gb=6.0, seeds='3',
              arms='T', targets=None)
    ns.update(kw)
    return argparse.Namespace(**ns)


def _run(tmp, sim, **kw):
    """run_under_lock over the fake episode; returns (result, mem)."""
    mem = {}
    out = batch.run_under_lock(_args(tmp), ['x'], tmp, {}, os.path.join(tmp, 'c.log'), kw.pop('cap', 60),
                               mem=mem, label='seed 3 arm T', **kw)
    return out, mem


def test_a_normal_episode_gets_its_memory_record():
    with tempfile.TemporaryDirectory() as tmp, \
            Sim(avail=[16 * GB, 15 * GB, 14 * GB, 15 * GB + 512], polls=2, group=[2 * GB, 3 * GB]) as sim:
        (rc, wall, timed_out, waited, load), mem = _run(tmp, sim)
        assert rc == 0 and timed_out is False and len(sim.started) == 1
        assert mem['avail_start_kb'] == 16 * GB and mem['avail_end_kb'] == 15 * GB + 512
        assert mem['avail_min_kb'] == 14 * GB                         # read at the second poll
        assert mem['peak_rss_kb'] == 2 * GB and mem['group_peak_kb'] == 3 * GB and mem['polls'] == 2
        assert mem['batch_rss_kb'] == 50000 and mem['leftover'] == [] and mem['shm_new'] == []
        assert mem['min_avail_limit_kb'] == 4 * GB and mem['peak_limit_kb'] == 6 * GB
        assert mem['peak_over_limit'] is False and memguard.row_fields(mem)['peak_over_6gb'] is False
        json.dumps(mem)


def test_a_peak_over_the_limit_sets_the_flag_whether_it_is_one_process_or_the_group():
    for peak, group in ((7 * GB, [1 * GB]), (1 * GB, [7 * GB])):
        with tempfile.TemporaryDirectory() as tmp, Sim(peak_kb=peak, group=group) as sim:
            _, mem = _run(tmp, sim)
            assert mem['peak_over_limit'] is True and memguard.row_fields(mem)['peak_over_6gb'] is True
    with tempfile.TemporaryDirectory() as tmp, Sim(peak_kb=6 * GB, group=[6 * GB]) as sim:
        _, mem = _run(tmp, sim)
        assert mem['peak_over_limit'] is False                       # exactly at the limit is not over


def test_under_the_limit_at_the_start_nothing_starts_and_the_lock_is_released():
    with tempfile.TemporaryDirectory() as tmp, Sim(avail=[3 * GB], lock_fd=7) as sim:
        mem = {}
        console = os.path.join(tmp, 'c.log')
        try:
            batch.run_under_lock(_args(tmp), ['x'], tmp, {}, console, 60, mem=mem, label='seed 3 arm T')
            raise AssertionError('memguard.LowMemory was expected')
        except memguard.LowMemory as e:
            assert (e.where, e.avail_kb, e.min_kb, e.label) == ('start', 3 * GB, 4 * GB, 'seed 3 arm T')
        assert sim.started == [] and sim.released == [7]
        assert mem['avail_start_kb'] == 3 * GB and not os.path.exists(console)


def test_with_the_limit_at_zero_a_low_reading_is_recorded_but_stops_nothing():
    with tempfile.TemporaryDirectory() as tmp, Sim(avail=[1 * GB, 1 * GB]) as sim:
        mem = {}
        batch.run_under_lock(_args(tmp, min_avail_gb=0.0), ['x'], tmp, {}, os.path.join(tmp, 'c.log'), 60,
                             mem=mem, label='x')
        assert len(sim.started) == 1 and mem['avail_min_kb'] == 1 * GB and mem['min_avail_limit_kb'] == 0


def test_the_lock_is_released_after_a_normal_episode_once_its_outputs_are_in():
    with tempfile.TemporaryDirectory() as tmp, Sim(lock_fd=9) as sim:
        posted = []
        batch.run_under_lock(_args(tmp, no_lock=False), ['x'], tmp, {}, os.path.join(tmp, 'c.log'), 60,
                             post=lambda: posted.append(sim.released[:]), mem={})
        assert posted == [[]]                      # post() runs while the lock is still held
        assert sim.released == [9]


def test_an_interrupt_or_sigterm_ends_the_episode_group_and_frees_the_lock():
    for exc in (KeyboardInterrupt, SystemExit):
        with tempfile.TemporaryDirectory() as tmp, Sim(lock_fd=9, wait_raises=exc) as sim:
            posted = []
            try:
                batch.run_under_lock(_args(tmp, no_lock=False), ['x'], tmp, {}, os.path.join(tmp, 'c.log'), 60,
                                     post=lambda: posted.append(1), mem={})
                raise AssertionError('the interrupt was expected to propagate')
            except exc:
                pass
            assert sim.killed == sim.started and len(sim.started) == 1      # our child, and nothing else
            assert posted == [1] and sim.released == [9]


def test_sigterm_handler_raises_system_exit_with_the_shell_code():
    try:
        batch._terminate(signal.SIGTERM, None)
        raise AssertionError('SystemExit was expected')
    except SystemExit as e:
        assert e.code == 128 + signal.SIGTERM


def test_the_console_line_that_stops_the_episode_ends_its_group_with_sigterm():
    with tempfile.TemporaryDirectory() as tmp, Sim(polls=1, console_text='Target: orange_object\n') as sim:
        (rc, wall, timed_out, waited, load), mem = _run(tmp, sim, stop_at=batch.TARGET_RE)
        assert rc == -2 and timed_out is False
        assert sim.kills == [(4242, signal.SIGTERM)]
        assert mem['polls'] == 1 and mem['peak_rss_kb'] == 2 * GB     # the killed child is reaped for its peak


def test_the_cap_ends_the_episode_group_and_counts_as_a_timeout():
    with tempfile.TemporaryDirectory() as tmp, Sim(polls=1) as sim:
        (rc, wall, timed_out, waited, load), mem = _run(tmp, sim, cap=-1)
        assert rc == -1 and timed_out is True and sim.kills == [(4242, signal.SIGTERM)]


def test_a_child_that_ignores_sigterm_gets_sigkill():
    with tempfile.TemporaryDirectory() as tmp, Sim(polls=1) as sim:
        calls = []

        def wait_exit(pid, timeout):                     # alive at the poll, still alive 15 s after SIGTERM
            calls.append(timeout)
            return len(calls) > 2
        # (Windows' signal module has no SIGKILL: the fake gives it one there, and leaves Linux's alone)
        with mock.patch.object(memguard, 'wait_exit', wait_exit), \
                mock.patch.object(signal, 'SIGKILL', getattr(signal, 'SIGKILL', 9), create=True):
            (rc, wall, timed_out, waited, load), mem = _run(tmp, sim, cap=-1)
            assert rc == -1 and sim.kills == [(4242, signal.SIGTERM), (4242, signal.SIGKILL)]


def test_leftover_processes_and_new_shm_names_reach_the_record_and_the_log():
    left = [{'pid': 5, 'comm': 'sleep', 'state': 'S', 'ppid': 1, 'pgrp': 4242, 'rss_kb': 1000}]
    with tempfile.TemporaryDirectory() as tmp, \
            Sim(leftover=left, shm_start={'a'}, shm_end={'a', 'sem.mp-x'}) as sim:
        _, mem = _run(tmp, sim)
        assert mem['leftover'] == [{'pid': 5, 'comm': 'sleep', 'rss_kb': 1000}]
        assert mem['shm_new'] == ['sem.mp-x']
        json.dumps(mem)


def test_episode_t_rows_carry_mem_and_the_flag_and_stay_json():
    with tempfile.TemporaryDirectory() as tmp, Sim(peak_kb=7 * GB) as sim:
        row = batch.episode_t(_args(tmp), 3, 'STAMP', 'orange_object', 'S record')
        assert row['arm'] == 'T' and row['status'] == 'crashed'        # no episode record: the fake child wrote none
        assert row['mem']['peak_rss_kb'] == 7 * GB and row['peak_over_6gb'] is True
        assert row['mem']['avail_start_kb'] == 16 * GB
        assert json.loads(json.dumps(row))['mem'] == row['mem']


def test_episode_s_rows_carry_mem_and_the_flag_too():
    with tempfile.TemporaryDirectory() as tmp, Sim() as sim:
        stable = os.path.join(tmp, 'stable')
        os.makedirs(stable)
        open(os.path.join(stable, 'test_full_pipeline.py'), 'w').close()
        a = _args(tmp, sb_snapshot=stable)
        os.makedirs(os.path.join(tmp, 'runs'))
        row = batch.episode_s(a, 3, 'STAMP')
        assert row['arm'] == 'S' and row['mem']['peak_rss_kb'] == 2 * GB and row['peak_over_6gb'] is False
        assert json.loads(json.dumps(row))['mem'] == row['mem']


def _fake_episode_t(avail_min_kb, calls):
    def fake(a, seed, stamp, target, source):
        calls.append(seed)
        em = memguard.EpisodeMem(4 * GB, 6 * GB)
        em.start(16 * GB)
        em.sample(avail_min_kb, 1 * GB)
        em.end(16 * GB, 1 * GB)
        row = {'arm': 'T', 'seed': seed, 'attempt': 0, 'status': 'failure', 'success': False,
               'wall_s': 1.0, 'target': target}
        row.update(memguard.row_fields(em.as_row()))
        return row
    return fake


def test_run_seeds_stops_after_the_row_of_an_episode_that_read_low_memory():
    calls = []
    with tempfile.TemporaryDirectory() as tmp, \
            mock.patch.object(batch, 'episode_t', _fake_episode_t(3 * GB + 7, calls)), \
            contextlib.redirect_stdout(io.StringIO()):
        results, produced = os.path.join(tmp, 'results.jsonl'), []
        try:
            batch.run_seeds(_args(tmp, seeds='3,4'), ['T'], {'3': 'orange_object', '4': 'orange_object'},
                            {}, results, produced)
            raise AssertionError('memguard.LowMemory was expected')
        except memguard.LowMemory as e:
            assert (e.where, e.avail_kb, e.min_kb, e.label) == ('end', 3 * GB + 7, 4 * GB, 'seed 3 arm T')
        assert calls == [3] and len(produced) == 1                     # seed 4 never started
        with open(results) as f:
            rows = [json.loads(line) for line in f]
        assert len(rows) == 1 and rows[0]['mem']['avail_min_kb'] == 3 * GB + 7   # its row is kept


def test_run_seeds_runs_every_seed_when_memory_is_fine():
    calls = []
    with tempfile.TemporaryDirectory() as tmp, \
            mock.patch.object(batch, 'episode_t', _fake_episode_t(15 * GB, calls)), \
            contextlib.redirect_stdout(io.StringIO()):
        results, produced = os.path.join(tmp, 'results.jsonl'), []
        batch.run_seeds(_args(tmp, seeds='3,4'), ['T'], {'3': 'orange_object', '4': 'orange_object'},
                        {}, results, produced)
        assert calls == [3, 4] and len(produced) == 2


def _main(argv, run_seeds=None):
    """batch.main() with the given command line; returns (exit code or None, what it printed).
    The check before the first episode is switched off: no interpreter or library of the laptop is
    there under the test (tests/test_tampura_batch.py tests the check itself)."""
    out = io.StringIO()
    with mock.patch.object(sys, 'argv', ['batch.py'] + argv), \
            mock.patch.object(batch, 'run_seeds', run_seeds or (lambda *a: None)), \
            mock.patch.object(batch, 'preflight', lambda a, arms: []), \
            mock.patch.object(signal, 'signal', lambda *a: None), \
            mock.patch.object(signal, 'SIGHUP', 1, create=True), \
            contextlib.redirect_stdout(out):
        try:
            batch.main()
            code = None
        except SystemExit as e:
            code = e.code
    return code, out.getvalue()


def test_main_stops_with_code_4_and_leaves_the_stop_file_and_a_later_batch_mentions_it():
    em = memguard.EpisodeMem(4 * GB, 6 * GB)
    em.start(16 * GB)
    em.end(15 * GB, 2 * GB, (), (), 52000)
    argv_tail = ['--glue', 'x', '--arms', 'T', '--seeds', '3']

    def stops(a, arms, given, done, results, produced):
        produced.append({'seed': 3, 'arm': 'T', 'mem': em.as_row(), 'peak_over_6gb': False})
        raise memguard.LowMemory('end', 3 * GB, 4 * GB, 'seed 3 arm T')

    with tempfile.TemporaryDirectory() as tmp:
        code, text = _main(['--out', tmp] + argv_tail, stops)
        assert code == memguard.EXIT_LOW_MEMORY == 4
        assert 'STOPPED_LOW_MEMORY seed 3 arm T' in text and 'memory: 1 episodes' in text
        assert 'processes of this batch left: none' in text           # the report is printed on the way out
        with open(os.path.join(tmp, 'STOPPED_LOW_MEMORY.txt')) as f:
            content = f.read()
        assert content.startswith('20') and 'STOPPED_LOW_MEMORY seed 3 arm T' in content    # time stamp, then the line
        code2, text2 = _main(['--out', tmp] + argv_tail)                # the next batch runs and says so
        assert code2 is None and 'an earlier batch in this folder stopped for low memory' in text2


def test_main_prints_the_summary_and_exits_normally_when_nothing_stops():
    with tempfile.TemporaryDirectory() as tmp:
        code, text = _main(['--out', tmp, '--glue', 'x', '--arms', 'T', '--seeds', '3'])
        assert code is None and 'memory: no episode ran in this batch' in text
        assert 'memory: stop under 4.00 GB MemAvailable, flag over 6.00 GB peak RSS' in text
        assert not os.path.exists(os.path.join(tmp, 'STOPPED_LOW_MEMORY.txt'))


def test_dry_run_prints_the_memory_limits_and_starts_and_writes_nothing():
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'out')
        code, text = _main(['--out', out, '--glue', '/g', '--arms', 'T', '--seeds', '3', '--dry-run',
                            '--setup', 'none', '--camera', 'hand', '--min-avail-gb', '3',
                            '--peak-report-gb', '5'])
        assert code is None
        assert 'memory guard: stop under 3.00 GB MemAvailable' in text and 'flag over 5.00 GB peak RSS' in text
        assert '--sb-camera hand' in text and '--sb-setup' not in text and not os.path.exists(out)
        # the default is the comparison's set-up, with no camera flag of its own
        code, text = _main(['--out', out, '--glue', '/g', '--arms', 'T', '--seeds', '3', '--dry-run'])
        assert code is None and '--sb-setup c2' in text and '--sb-camera' not in text
        assert 'nice -n 10 ' in text and not os.path.exists(out)


def test_the_stop_line_and_the_closing_report():
    start = memguard.LowMemory('start', 3 * GB, 4 * GB, 'seed 3 arm T')
    end = memguard.LowMemory('end', 3 * GB, 4 * GB, 'seed 2 arm T')
    s1, s2 = batch.stop_line(start), batch.stop_line(end)
    assert s1.startswith('STOPPED_LOW_MEMORY seed 3 arm T: MemAvailable 3.00 GB at the start of the episode')
    assert 'under the limit 4.00 GB' in s1 and 'the lock is free' in s1
    assert 'at a reading during the episode (the lowest one)' in s2
    em = memguard.EpisodeMem(4 * GB, 6 * GB)
    em.start(16 * GB, ())
    em.end(15 * GB, 2 * GB, (), (), 52000)
    out = io.StringIO()
    with contextlib.redirect_stdout(out), mock.patch.object(memguard, 'scan_children', lambda ppid: []), \
            mock.patch.object(memguard, 'shm_names', lambda *a: {'a', 'sem.new'}):
        batch.batch_report([{'seed': 0, 'arm': 'T', 'mem': em.as_row(), 'peak_over_6gb': False}], {'a'})
    text = out.getvalue()
    assert 'memory: 1 episodes' in text and 'processes of this batch left: none' in text
    assert "new in /dev/shm since the batch started: ['sem.new']" in text


# ---- a first attempt the batch was stopped in: one row, never a second run ---------------------------

def _stopped_episode_t(calls, stop_on=3, exc=SystemExit(128 + 15)):
    """An episode_t whose process starts (its console exists) and that is stopped on seed stop_on,
    as SIGTERM to the batch stops it; on any other seed it ends with a failure row."""
    def fake(a, seed, stamp, target, source):
        calls.append(seed)
        d = batch.run_dir_of(a, seed, stamp, 'T')
        os.makedirs(d, exist_ok=True)              # as episode_t makes it
        with open(os.path.join(d, 'console.log'), 'w') as f:
            f.write('started\n')
        if seed == stop_on:
            raise exc
        return {'arm': 'T', 'seed': seed, 'attempt': 0, 'status': 'failure', 'success': False,
                'wall_s': 1.0, 'target': target}
    return fake


def _rows(results):
    with open(results) as f:
        return [json.loads(line) for line in f]


def test_a_batch_stopped_in_an_episode_writes_its_row_and_no_later_batch_runs_it_again():
    calls = []
    given = {'3': 'orange_object', '4': 'blue_object'}
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        results = os.path.join(tmp, 'results.jsonl')
        a = _args(tmp, seeds='3,4')
        with mock.patch.object(batch, 'episode_t', _stopped_episode_t(calls)):
            try:
                batch.run_seeds(a, ['T'], given, {}, results, [])
                raise AssertionError('the stop was expected to pass through')
            except SystemExit as e:
                assert e.code == 143
        rows = _rows(results)
        assert calls == [3] and len(rows) == 1                       # seed 4 never started
        r = rows[0]
        assert (r['arm'], r['seed'], r['attempt'], r['status'], r['success']) == ('T', 3, 0, 'interrupted', False)
        assert 'SystemExit(143)' in r['interrupted'] and r['own_record'] is None
        assert (r['target'], r['target_source']) == ('orange_object', 'given (targets file)')
        assert r['run_dir'].endswith('_T') and r['code'] == 'test'
        # the batch is started again: seed 3 is on file and is not run, seed 4 runs
        with mock.patch.object(batch, 'episode_t', _stopped_episode_t(calls, stop_on=None)):
            batch.run_seeds(a, ['T'], given, batch.load_rows(results), results, [])
        assert calls == [3, 4]
        assert [(r['seed'], r['status']) for r in _rows(results)] == [(3, 'interrupted'), (4, 'failure')]


def test_an_episode_a_killed_batch_left_without_a_row_gets_its_row_at_the_next_start():
    calls = []
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        results = os.path.join(tmp, 'results.jsonl')
        a = _args(tmp, seeds='3,4')
        left = batch.run_dir_of(a, 3, '2026-12-04_10-00-00', 'T')    # what SIGKILL or a shutdown leaves
        os.makedirs(os.path.join(left, 'run'))
        with open(os.path.join(left, 'console.log'), 'w') as f:
            f.write('started\n')
        with open(os.path.join(left, 'run', 'tampura_on_sb_episode.json'), 'w') as f:
            json.dump({'status': 'done', 'world_held': True, 'tampura_reward': True}, f)
        other = batch.run_dir_of(a, 33, '2026-12-04_10-00-00', 'T')  # another seed's: not seed 3's
        os.makedirs(other)
        open(os.path.join(other, 'console.log'), 'w').close()
        produced = []
        with mock.patch.object(batch, 'episode_t', _stopped_episode_t(calls, stop_on=None)):
            batch.run_seeds(a, ['T'], {'3': 'orange_object', '4': 'blue_object'}, {}, results, produced)
        assert calls == [4]                                          # seed 3 is not run a second time
        rows = _rows(results)
        assert [(r['seed'], r['status']) for r in rows] == [(3, 'interrupted'), (4, 'failure')]
        assert rows[0]['run_dir'] == left and 'found at the start of a batch' in rows[0]['interrupted']
        assert rows[0]['own_record'] == {'status': 'done', 'world_held': True, 'tampura_reward': True}
        assert len(produced) == 2 and json.loads(json.dumps(rows[0])) == rows[0]


def test_a_run_directory_without_a_console_is_an_episode_that_never_started_and_runs():
    calls = []
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        results = os.path.join(tmp, 'results.jsonl')
        a = _args(tmp)
        os.makedirs(batch.run_dir_of(a, 3, '2026-12-04_10-00-00', 'T'))    # stopped while it queued for the lock
        with mock.patch.object(batch, 'episode_t', _stopped_episode_t(calls, stop_on=None)):
            batch.run_seeds(a, ['T'], {'3': 'orange_object'}, {}, results, [])
        assert calls == [3] and [(r['status'], r['attempt']) for r in _rows(results)] == [('failure', 0)]


def test_low_memory_before_the_episode_starts_leaves_no_row_and_the_seed_runs_later():
    def low(a, seed, stamp, target, source):
        os.makedirs(batch.run_dir_of(a, seed, stamp, 'T'))                 # the folder, no console: nothing started
        raise memguard.LowMemory('start', 3 * GB, 4 * GB, 'seed %d arm T' % seed)

    calls = []
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        results = os.path.join(tmp, 'results.jsonl')
        a = _args(tmp)
        with mock.patch.object(batch, 'episode_t', low):
            try:
                batch.run_seeds(a, ['T'], {'3': 'orange_object'}, {}, results, [])
                raise AssertionError('memguard.LowMemory was expected')
            except memguard.LowMemory:
                pass
        assert not os.path.exists(results)
        with mock.patch.object(batch, 'episode_t', _stopped_episode_t(calls, stop_on=None)):
            batch.run_seeds(a, ['T'], {'3': 'orange_object'}, {}, results, [])
        assert calls == [3] and [r['status'] for r in _rows(results)] == ['failure']


def test_our_arms_stopped_episode_still_gives_the_target_its_console_named_to_the_planner():
    seen = []

    def fake_t(a, seed, stamp, target, source):
        seen.append((seed, target, source))
        return {'arm': 'T', 'seed': seed, 'attempt': 0, 'status': 'failure', 'success': False,
                'wall_s': 1.0, 'target': target}

    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        results = os.path.join(tmp, 'results.jsonl')
        a = _args(tmp)
        left = batch.run_dir_of(a, 3, '2026-12-04_10-00-00', 'S')
        os.makedirs(left)
        with open(os.path.join(left, 'console.log'), 'w') as f:
            f.write('  Target: blue_object\n')
        with mock.patch.object(batch, 'episode_t', fake_t), \
                mock.patch.object(batch, 'episode_s', lambda *x: (_ for _ in ()).throw(AssertionError('ran again'))):
            batch.run_seeds(a, ['S', 'T'], {}, {}, results, [])
        rows = _rows(results)
        assert [(r['arm'], r['status'], r['target']) for r in rows] == \
            [('S', 'interrupted', 'blue_object'), ('T', 'failure', 'blue_object')]
        assert seen == [(3, 'blue_object', 'S record')] and rows[0]['own_record'] is None


def test_the_first_row_of_a_seed_and_arm_is_its_result():
    with tempfile.TemporaryDirectory() as tmp:
        results = os.path.join(tmp, 'results.jsonl')
        batch.append_row(results, {'arm': 'T', 'seed': 3, 'status': 'crashed'})
        batch.append_row(results, {'arm': 'T', 'seed': 3, 'status': 'success'})
        assert batch.load_rows(results)[('T', 3)]['status'] == 'crashed'
