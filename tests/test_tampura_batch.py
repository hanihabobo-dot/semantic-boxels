"""tampura_on_sb/batch.py with real processes, real signals and the real lock
(WSL only).  Our arm's harness: the pipeline runs in place in its checkout (any
other working directory crashes it at its first debug export) and what it
writes there (logs/, temp/, statistics/, boxel_data.json, all gitignored) is
moved into the episode's run directory.  The lock: queued for first, free for
the pause before the next queueing.  The memory guard.  The two arms' commands,
their order and the one attempt per seed and arm, a batch stopped in an
episode included.  The check before the first episode, PDDLStream for our arm,
and what our arm's row reads from its run's own records.  No episode of either
arm is started: the 'pipeline' is a stub that writes the same kinds of files."""
import argparse
import json
import os
import signal
import subprocess
import sys
import textwrap
import time

import pytest

pytest.importorskip('fcntl')       # batch.py runs in WSL and on the cluster, not on Windows

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tampura_on_sb'))
import batch  # noqa: E402
import memguard  # noqa: E402

STUB = textwrap.dedent('''
    import os, sys, time
    os.makedirs('logs/run_NEW', exist_ok=True)
    open('logs/run_NEW/timing_summary.json', 'w').write('{}')
    open('boxel_data.json', 'w').write('{"new": 1}')
    if 'stats' in sys.argv:         # what a solve does with PDDLStream's stream statistics
        seen = os.path.isfile('statistics/py3/boxel-streams.pkl')
        os.makedirs('statistics/py3', exist_ok=True)
        open('statistics/py3/boxel-streams.pkl', 'w').write('new')
        print('statistics at start:', seen, flush=True)
    if 'stray' in sys.argv:
        open('stray.txt', 'w').write('x')
    print('cwd', os.getcwd(), flush=True)
    print('Target: orange_object', flush=True)
    if 'sleep' in sys.argv:
        time.sleep(60)
''')


@pytest.fixture(autouse=True)
def no_pause_left_from_another_test():
    """acquire_lock waits out the rest of the pause since this process last let go of the lock."""
    batch._released_at[0] = None
    yield
    batch._released_at[0] = None


def _setup(tmp_path, monkeypatch, *extra):
    checkout = tmp_path / 'stable'
    checkout.mkdir()
    (checkout / 'test_full_pipeline.py').write_text('# stub checkout\n')
    out = tmp_path / 'out'
    d = out / 'runs' / 's0_headless_x_S'
    d.mkdir(parents=True)
    a = argparse.Namespace(no_lock=True, glue=str(tmp_path), wait_max=1, sb_snapshot=str(checkout),
                           out=str(out), occluders=2, cap=60,
                           min_avail_gb=0.0)      # the guard records, but a low reading must not fail these tests
    monkeypatch.setattr(batch, 'sb_command',
                        lambda a, seed, arm='S': ([sys.executable, '-c', STUB, *extra], os.environ.copy()))
    return a, checkout, d


def test_runs_in_the_checkout_and_moves_the_outputs(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch)
    cmd, rc, wall, timed_out, waited, load, h = batch.run_sb(a, 0, str(d), 60)
    assert rc == 0 and not timed_out
    assert 'cwd ' + str(checkout) in (d / 'console.log').read_text()      # cwd = the checkout
    assert sorted(os.listdir(checkout)) == ['test_full_pipeline.py']        # nothing stays behind
    assert (d / 'logs' / 'run_NEW' / 'timing_summary.json').is_file()
    assert (d / 'boxel_data.json').read_text() == '{"new": 1}'
    assert h == {'moved': ['boxel_data.json', 'logs'], 'unexpected': [], 'statistics_found_before': False}


def test_older_outputs_of_other_runs_stay(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch)
    (checkout / 'logs' / 'run_OLD').mkdir(parents=True)
    (checkout / 'logs' / 'run_OLD' / 'f.txt').write_text('old')
    (checkout / 'boxel_data.json').write_text('{"old": 1}')
    os.utime(checkout / 'boxel_data.json', (1, 1))
    h = batch.run_sb(a, 0, str(d), 60)[-1]
    assert (checkout / 'logs' / 'run_OLD' / 'f.txt').read_text() == 'old'  # not ours: not moved
    assert not (checkout / 'logs' / 'run_NEW').exists()
    assert (d / 'logs' / 'run_NEW' / 'timing_summary.json').is_file()
    assert not (checkout / 'boxel_data.json').exists()                      # rewritten by this run: moved
    assert (d / 'boxel_data.json').read_text() == '{"new": 1}'
    assert h['moved'] == ['logs/run_NEW', 'boxel_data.json'] and h['unexpected'] == []


def test_an_unexpected_new_entry_is_reported_and_left(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch, 'stray')
    h = batch.run_sb(a, 0, str(d), 60)[-1]
    assert h['unexpected'] == ['stray.txt']
    assert (checkout / 'stray.txt').is_file()


def test_each_episode_starts_without_stream_statistics_and_its_own_leave_with_it(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch, 'stats')
    h = batch.run_sb(a, 0, str(d), 60)[-1]
    assert 'statistics at start: False' in (d / 'console.log').read_text()
    assert (d / 'statistics' / 'py3' / 'boxel-streams.pkl').read_text() == 'new'     # moved with the outputs
    assert not (checkout / 'statistics').exists() and h['statistics_found_before'] is False
    d2 = tmp_path / 'out' / 'runs' / 's1_headless_x_S'
    d2.mkdir()
    h = batch.run_sb(a, 1, str(d2), 60)[-1]
    assert 'statistics at start: False' in (d2 / 'console.log').read_text()           # nothing carried over
    assert h['statistics_found_before'] is False


def test_statistics_left_in_the_checkout_by_another_run_are_moved_aside_and_reported(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch, 'stats')
    (checkout / 'statistics' / 'py3').mkdir(parents=True)
    (checkout / 'statistics' / 'py3' / 'boxel-streams.pkl').write_text('old')
    h = batch.run_sb(a, 0, str(d), 60)[-1]
    assert 'statistics at start: False' in (d / 'console.log').read_text()           # it did not load them
    assert h['statistics_found_before'] is True
    assert (d / 'statistics_found_before' / 'py3' / 'boxel-streams.pkl').read_text() == 'old'
    assert (d / 'statistics' / 'py3' / 'boxel-streams.pkl').read_text() == 'new'
    assert not (checkout / 'statistics').exists()


def _lock_args(tmp_path, monkeypatch, busy, wait_max=3600):
    import fcntl
    monkeypatch.setattr(batch, 'LOCK', str(tmp_path / 'lock'))
    seq = iter(busy)
    monkeypatch.setattr(batch, 'foreign_pipelines', lambda glue: next(seq, ''))
    monkeypatch.setattr(batch.time, 'sleep', lambda s: None)
    return argparse.Namespace(no_lock=False, glue='x', wait_max=wait_max, min_avail_gb=0.0), fcntl


def test_lock_is_queued_for_first_and_held_when_the_machine_is_quiet(tmp_path, monkeypatch):
    # one run without the lock (started by hand) is alive at the first two looks: the lock is released between them
    a, fcntl = _lock_args(tmp_path, monkeypatch, ['pid 1 python run', 'pid 1 python run'])
    fd, waited = batch.acquire_lock(a)
    other = os.open(str(tmp_path / 'lock'), os.O_RDWR)
    with pytest.raises(BlockingIOError):                        # held now
        fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
    fcntl.flock(fd, fcntl.LOCK_UN)
    os.close(fd)
    os.close(other)


def test_the_lock_is_free_for_the_pause_before_the_batch_queues_for_it_again(tmp_path, monkeypatch):
    a, fcntl = _lock_args(tmp_path, monkeypatch, ['', ''])
    monkeypatch.setattr(batch, 'LOCK_YIELD_S', 1000)               # so the pause stands out from any poll
    pauses = []

    def fake_sleep(s):
        if s < 900:
            return
        other = os.open(str(tmp_path / 'lock'), os.O_RDWR)
        try:
            fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)      # a waiting job could take it now
            pauses.append((True, s))
        except BlockingIOError:
            pauses.append((False, s))
        finally:
            os.close(other)                                        # closing it lets go of it again

    monkeypatch.setattr(batch.time, 'sleep', fake_sleep)
    batch.run_under_lock(a, ['true'], str(tmp_path), os.environ.copy(), str(tmp_path / 'c.log'), 30)
    assert pauses == []                        # none after the episode: its row is written at once
    fd, waited = batch.acquire_lock(a)         # the next episode queues: the rest of the pause first
    assert len(pauses) == 1 and pauses[0][0] is True and 990 < pauses[0][1] <= 1000
    batch.release_lock(fd)


def test_the_first_episode_of_a_batch_queues_without_a_pause(tmp_path, monkeypatch):
    a, fcntl = _lock_args(tmp_path, monkeypatch, [''])
    slept = []
    monkeypatch.setattr(batch.time, 'sleep', slept.append)
    fd, waited = batch.acquire_lock(a)
    assert slept == []
    batch.release_lock(fd)


def test_a_run_without_the_lock_that_never_ends_stops_the_wait(tmp_path, monkeypatch):
    a, fcntl = _lock_args(tmp_path, monkeypatch, ['pid 1 python run'] * 50, wait_max=-1)
    with pytest.raises(SystemExit):
        batch.acquire_lock(a)
    other = os.open(str(tmp_path / 'lock'), os.O_RDWR)           # and the lock is free again
    fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
    os.close(other)


def test_stop_at_target_still_harvests(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch, 'sleep')
    cmd, rc, wall, timed_out, waited, load, h = batch.run_sb(a, 0, str(d), 60, stop_at=batch.TARGET_RE)
    assert rc == -2 and not timed_out and wall < 30
    assert (d / 'logs' / 'run_NEW').is_dir() and not (checkout / 'logs').exists()


# ---- memory guard (rule 16): real processes, real signals, the real lock ---------------------------
# (the control flow with fakes is tests/test_tampura_batch_memory.py, which also runs on Windows)

def _alive(pid):
    """A process that is running or sleeping; a zombie and a missing one are not."""
    try:
        with open('/proc/%d/stat' % pid) as f:
            st = memguard.stat_fields(f.read())
    except OSError:
        return False
    return st is not None and st['state'] not in memguard.DEAD_STATES


def _quiet_args(**kw):
    ns = dict(no_lock=True, glue='x', wait_max=1, min_avail_gb=0.0, peak_report_gb=6.0)
    ns.update(kw)
    return argparse.Namespace(**ns)


def test_reap_gives_the_exit_code_and_the_peak_rss_of_the_child():
    proc = subprocess.Popen([sys.executable, '-c', 'x = b"x" * (80 << 20); raise SystemExit(3)'],
                            start_new_session=True)
    assert memguard.wait_exit(proc.pid, 30) is True
    rc, peak_kb = memguard.reap(proc)
    assert rc == 3 and proc.returncode == 3
    assert peak_kb >= 80 * 1024              # the 80 MiB it held, in kB (what /usr/bin/time -v counts)


def test_wait_exit_times_out_while_the_child_runs_and_reap_gives_minus_the_signal():
    proc = subprocess.Popen(['sleep', '60'], start_new_session=True)
    assert memguard.wait_exit(proc.pid, 0.3) is False
    os.killpg(proc.pid, signal.SIGKILL)
    assert memguard.wait_exit(proc.pid, 30) is True
    assert memguard.reap(proc)[0] == -signal.SIGKILL


LEFTOVER_STUB = textwrap.dedent('''
    import subprocess, sys, time
    x = b'x' * (64 << 20)
    g = subprocess.Popen(['sleep', '300'])        # same process group, and it outlives this child
    open(sys.argv[1], 'w').write(str(g.pid))
    time.sleep(3)
''')


def test_a_running_episode_is_measured_and_a_leftover_in_its_group_is_ended(tmp_path):
    pidfile = tmp_path / 'grandchild.pid'
    mem = {}
    rc, wall, timed_out, waited, load = batch.run_under_lock(
        _quiet_args(), [sys.executable, '-c', LEFTOVER_STUB, str(pidfile)], str(tmp_path),
        os.environ.copy(), str(tmp_path / 'c.log'), 60, mem=mem, label='t')
    assert rc == 0 and not timed_out
    assert mem['peak_rss_kb'] >= 64 * 1024 and mem['group_peak_kb'] >= 64 * 1024 and mem['polls'] >= 1
    assert mem['avail_start_kb'] and mem['avail_end_kb'] and mem['batch_rss_kb']
    gpid = int(pidfile.read_text())
    assert [p['pid'] for p in mem['leftover']] == [gpid]       # recorded, and ended: nothing of it runs
    assert not _alive(gpid)


def test_under_the_limit_at_the_start_nothing_starts_and_the_real_lock_is_free(tmp_path, monkeypatch):
    import fcntl
    monkeypatch.setattr(batch, 'LOCK', str(tmp_path / 'lock'))
    monkeypatch.setattr(batch, 'foreign_pipelines', lambda glue: '')
    monkeypatch.setattr(memguard, 'mem_available_kb', lambda *a, **k: 1000000)
    marker = tmp_path / 'started'
    with pytest.raises(memguard.LowMemory) as e:
        batch.run_under_lock(_quiet_args(no_lock=False, min_avail_gb=4.0),
                             [sys.executable, '-c', 'open(%r, "w").write("x")' % str(marker)], str(tmp_path),
                             os.environ.copy(), str(tmp_path / 'c.log'), 30, label='seed 3 arm T')
    assert e.value.where == 'start' and e.value.avail_kb == 1000000
    assert not marker.exists()
    other = os.open(str(tmp_path / 'lock'), os.O_RDWR)
    fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)          # free: the lock went back at once
    os.close(other)


HARNESS = textwrap.dedent('''
    import argparse, os, signal, sys
    sys.path.insert(0, {tools!r})
    import batch
    signal.signal(signal.SIGTERM, batch._terminate)
    batch.LOCK = sys.argv[1]
    batch.LOCK_YIELD_S = 0
    batch.foreign_pipelines = lambda glue: ''
    batch.memguard.mem_available_kb = lambda *a, **k: 16 * 1024 * 1024
    a = argparse.Namespace(no_lock=False, glue='x', wait_max=1, min_avail_gb=0.0, peak_report_gb=6.0)
    batch.run_under_lock(a, ['sleep', '300'], '.', os.environ.copy(), sys.argv[2], 600, label='h')
''')


def test_sigterm_to_the_batch_ends_the_episode_group_and_frees_the_lock(tmp_path):
    import fcntl
    tools = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tampura_on_sb')
    h = subprocess.Popen([sys.executable, '-c', HARNESS.format(tools=tools), str(tmp_path / 'lock'),
                          str(tmp_path / 'c.log')], cwd=str(tmp_path))
    try:
        kids = []
        for _ in range(100):                                   # up to 10 s for the episode to start
            kids = memguard.scan_children(h.pid)
            if kids:
                break
            time.sleep(0.1)
        assert [k['comm'] for k in kids] == ['sleep']
        child = kids[0]['pid']
        os.kill(h.pid, signal.SIGTERM)
        assert h.wait(timeout=60) == 128 + signal.SIGTERM
        assert not _alive(child)
    finally:
        if h.poll() is None:
            h.kill()
            h.wait()
    other = os.open(str(tmp_path / 'lock'), os.O_RDWR)
    fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)          # free: the batch let go before it exited
    os.close(other)

# ---- the comparison on our table (C2): the two commands, the order, one attempt per seed and arm -------

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


def _c2_args(tmp_path, **kw):
    ns = dict(no_lock=True, glue='/g', wait_max=1, sb_snapshot='/s', out=str(tmp_path), occluders=2,
              cap=60, setup='c2', camera='fixed', code='test', min_avail_gb=0.0, peak_report_gb=6.0,
              seeds='3', targets=None)
    ns.update(kw)
    return argparse.Namespace(**ns)


def test_our_arm_runs_the_launchers_command_for_the_papers_table_at_nice_10(tmp_path):
    cmd, env = batch.sb_command(_c2_args(tmp_path), 7)
    assert cmd == ['nice', '-n', '10', batch.PY_O, '/s/test_full_pipeline.py', '--no-gui',
                   '--scene', 'random-pairs', '--seed', '7', '--goal', 'holding', '--n-occluders', '2',
                   '--look', 'boxel', '--eye', 'arm', '--interior-regions', 'on', '--hide-from', 'arm']
    assert env['PYTHONHASHSEED'] == '0'


def test_the_tampura_planner_runs_the_named_setup_with_our_arms_target(tmp_path):
    cmd, env = batch.t_command(_c2_args(tmp_path), '/d', 7, 'blue_object')
    assert cmd[:3] == ['nice', '-n', '10'] and cmd[3] == batch.PY_T
    assert cmd[cmd.index('--sb-setup') + 1] == 'c2' and '--sb-camera' not in cmd
    assert cmd[cmd.index('--sb-target') + 1] == 'blue_object'
    assert cmd[cmd.index('--sb-seed') + 1] == cmd[cmd.index('--global-seed') + 1] == '7'
    assert env['PYTHONPATH'] == '/g' and env['PATH'].startswith(batch.TW + '/.venv/bin')
    old, _ = batch.t_command(_c2_args(tmp_path, setup='none', camera='hand'), '/d', 7, None)
    assert old[old.index('--sb-camera') + 1] == 'hand'
    assert '--sb-setup' not in old and '--sb-target' not in old


def _fake_episodes(log, s_target='orange_object'):
    def fake_s(a, seed, stamp, arm='S', s_target_seen=None):
        log.append(('S', seed) if arm == 'S' else (arm, seed, s_target_seen))
        return {'arm': arm, 'seed': seed, 'attempt': 0, 'status': 'crashed', 'success': False,
                'wall_s': 1.0, 'target': s_target}

    def fake_t(a, seed, stamp, target, source):
        log.append(('T', seed, target, source))
        return {'arm': 'T', 'seed': seed, 'attempt': 0, 'status': 'crashed', 'success': False,
                'wall_s': 1.0, 'target': target}
    return fake_s, fake_t


def test_each_arm_runs_a_seed_once_ours_first_and_a_crash_is_never_run_again(tmp_path, monkeypatch, capsys):
    log = []
    fake_s, fake_t = _fake_episodes(log)
    monkeypatch.setattr(batch, 'episode_s', fake_s)
    monkeypatch.setattr(batch, 'episode_t', fake_t)
    results = str(tmp_path / 'results.jsonl')
    a = _c2_args(tmp_path, seeds='5,3')
    batch.run_seeds(a, ['S', 'T'], {}, batch.load_rows(results), results, [])
    assert log == [('S', 5), ('T', 5, 'orange_object', 'S record'),          # both arms, then the next seed
                   ('S', 3), ('T', 3, 'orange_object', 'S record')]
    rows = batch.load_rows(results)
    assert sorted(rows) == [('S', 3), ('S', 5), ('T', 3), ('T', 5)]
    batch.run_seeds(a, ['S', 'T'], {}, rows, results, [])                     # the batch is started again
    assert len(log) == 4                                                       # no crashed episode ran again
    with open(results) as f:
        assert len(f.readlines()) == 4


def test_a_seed_whose_s_row_is_on_file_gives_its_target_to_arm_t(tmp_path, monkeypatch, capsys):
    log = []
    fake_s, fake_t = _fake_episodes(log)
    monkeypatch.setattr(batch, 'episode_s', fake_s)
    monkeypatch.setattr(batch, 'episode_t', fake_t)
    results = str(tmp_path / 'results.jsonl')
    batch.append_row(results, {'arm': 'S', 'seed': 3, 'attempt': 0, 'status': 'success', 'success': True,
                               'target': 'blue_object'})
    batch.run_seeds(_c2_args(tmp_path), ['S', 'T'], {}, batch.load_rows(results), results, [])
    assert log == [('T', 3, 'blue_object', 'S record')]


def test_when_our_run_names_no_target_the_setup_only_pass_does(tmp_path, monkeypatch, capsys):
    log = []
    fake_s, fake_t = _fake_episodes(log, s_target=None)
    monkeypatch.setattr(batch, 'episode_s', fake_s)
    monkeypatch.setattr(batch, 'episode_t', fake_t)
    monkeypatch.setattr(batch, 'derive_target', lambda a, seed, stamp: 'blue_object')
    results = str(tmp_path / 'results.jsonl')
    batch.run_seeds(_c2_args(tmp_path), ['S', 'T'], {}, {}, results, [])
    assert log == [('S', 3), ('T', 3, 'blue_object', 'derived from the SB setup')]


def test_the_merged_table_runs_ours_then_ours_on_the_grid_then_the_planner_on_each_seed(tmp_path, monkeypatch, capsys):
    log = []
    fake_s, fake_t = _fake_episodes(log)
    monkeypatch.setattr(batch, 'episode_s', fake_s)
    monkeypatch.setattr(batch, 'episode_t', fake_t)
    results = str(tmp_path / 'results.jsonl')
    a = _c2_args(tmp_path, seeds='5,3')
    batch.run_seeds(a, ['S', 'U', 'T'], {}, batch.load_rows(results), results, [])
    assert log == [('S', 5), ('U', 5, 'orange_object'), ('T', 5, 'orange_object', 'S record'),
                   ('S', 3), ('U', 3, 'orange_object'), ('T', 3, 'orange_object', 'S record')]
    assert sorted(batch.load_rows(results)) == [(x, s) for x in 'STU' for s in (3, 5)]
    batch.run_seeds(a, ['S', 'U', 'T'], {}, batch.load_rows(results), results, [])
    assert len(log) == 6                                                       # each once, crashes too


def test_arm_u_without_an_s_row_compares_with_nothing_and_t_still_gets_a_target(tmp_path, monkeypatch, capsys):
    log = []
    fake_s, fake_t = _fake_episodes(log)
    monkeypatch.setattr(batch, 'episode_s', fake_s)
    monkeypatch.setattr(batch, 'episode_t', fake_t)
    monkeypatch.setattr(batch, 'derive_target', lambda a, seed, stamp: 'blue_object')
    batch.run_seeds(_c2_args(tmp_path), ['U', 'T'], {}, {}, str(tmp_path / 'results.jsonl'), [])
    assert log == [('U', 3, None), ('T', 3, 'blue_object', 'derived from the SB setup')]


def test_our_arm_on_the_grid_adds_the_uniform_baseline_and_both_take_the_extra_args(tmp_path):
    s, _ = batch.sb_command(_c2_args(tmp_path, sb_extra_args='--grasp-width-outline top'), 7, 'S')
    u, env = batch.sb_command(_c2_args(tmp_path, sb_extra_args='--grasp-width-outline top'), 7, 'U')
    table = ['--look', 'boxel', '--eye', 'arm', '--interior-regions', 'on', '--hide-from', 'arm']
    assert s[-10:] == table + ['--grasp-width-outline', 'top']
    assert u[-12:] == table + ['--baseline', 'uniform', '--grasp-width-outline', 'top']
    assert u[:len(s) - 2] == s[:len(s) - 2] and env['PYTHONHASHSEED'] == '0'
    assert batch.sb_command(_c2_args(tmp_path), 7, 'U')[0][-2:] == ['--baseline', 'uniform']
    assert batch.common_fields(_c2_args(tmp_path, sb_extra_args=' a  b '))['sb_extra_args'] == ['a', 'b']


@pytest.mark.parametrize('arms', ['U,S', 'S,T,U,S', 'S,X', 'T,S'])
def test_an_arm_list_out_of_order_or_unknown_is_refused(tmp_path, monkeypatch, arms):
    monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x', '--arms', arms])
    with pytest.raises(SystemExit):
        batch.main()
    assert not (tmp_path / 'o').exists()


UNIFORM_STUB = textwrap.dedent('''
    import json, os, sys
    os.makedirs('logs/run_NEW', exist_ok=True)
    grid = 'uniform' if '--baseline' in sys.argv else 'semantic'
    open('logs/run_NEW/timing_summary.json', 'w').write(json.dumps({
        'success': False, 'exit_reason': 'planner_failed', 'plan_count': 6,
        'n_object_boxels': 3, 'n_shadow_boxels': 4, 'n_free_space_boxels': 61, 'n_init_state_facts': 290,
        'n_facts_by_predicate': {'Boxel': 68, 'look_for': 12},
        'boxel_counts_per_replan': [
            {'plan_index': 1, 'n_object_boxels': 2, 'n_shadow_boxels': 5, 'n_free_space_boxels': 55},
            {'plan_index': 2, 'n_object_boxels': 3, 'n_shadow_boxels': 4, 'n_free_space_boxels': 61}],
        'run_config': {'baseline': grid, 'effective_min_boxel_size': 0.149}}))
    print('Target: ' + os.environ.get('STUB_TARGET', 'blue_object'), flush=True)
''')


def test_arm_us_row_says_whether_it_drew_arm_ss_target_and_what_grid_it_ran(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch)
    a.code, a.peak_report_gb = 'test', 6.0
    monkeypatch.setattr(batch, 'sb_command', lambda a, seed, arm='S': (
        [sys.executable, '-c', UNIFORM_STUB] + batch.ARM_FLAGS[arm], os.environ.copy()))
    row = batch.episode_s(a, 0, 'SAME', 'U', 'blue_object')
    assert (row['arm'], row['target'], row['target_S'], row['target_matches_S']) == ('U', 'blue_object', 'blue_object', True)
    assert row['baseline'] == 'uniform' and row['run_dir'].endswith('s0_headless_SAME_U')
    # the first planner call's partition, the end, and the last call's facts, each under its own name
    assert row['boxels'] == {'first_call': {'object': 2, 'shadow': 5, 'free_space': 55},
                             'at_end': {'object': 3, 'shadow': 4, 'free_space': 61},
                             'facts_last_call': 290,
                             'facts_last_call_by_predicate': {'Boxel': 68, 'look_for': 12},
                             'effective_min_boxel_size': 0.149}
    monkeypatch.setenv('STUB_TARGET', 'orange_object')
    other = batch.episode_s(a, 0, 'OTHER', 'U', 'blue_object')
    assert other['target_matches_S'] is False
    assert batch.episode_s(a, 0, 'NONE', 'U', None)['target_matches_S'] is None
    s_row = batch.episode_s(a, 0, 'S1', 'S')
    assert s_row['baseline'] == 'semantic' and 'target_matches_S' not in s_row


def test_arm_t_before_arm_s_is_refused(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x', '--arms', 'T,S'])
    with pytest.raises(SystemExit) as e:
        batch.main()
    assert 'S runs before U and T' in str(e.value) and not (tmp_path / 'o').exists()


def _fake_t_process(rc, timed_out, record):
    def fake_run(a, cmd, cwd, env, console, cap, stop_at=None, pre=None, post=None, mem=None, label=''):
        if record is not None:
            os.makedirs(os.path.join(cwd, 'run'))
            with open(os.path.join(cwd, 'run', 'tampura_on_sb_episode.json'), 'w') as f:
                json.dump(record, f)
        with open(console, 'w') as f:
            f.write('first line\nlast line of the console\n')
        return rc, 12.0, timed_out, 0.0, {'start': [1.0, 1.0, 1.0], 'end': [1.0, 1.0, 1.0]}
    return fake_run


DONE = {'status': 'done', 'world_held': True, 'tampura_reward': True, 'actions': ['pick(a, g)'],
        'n_actions_executed': 1, 't_first_reward': 1, 'max_steps': 20,
        'scene': {'target_replica': 'blue_object', 'target_matches_replica': True},
        'setup': {'sb_goal': 'held'}}


def test_a_process_that_dies_after_writing_its_record_keeps_that_result(tmp_path, monkeypatch):
    monkeypatch.setattr(batch, 'run_under_lock', _fake_t_process(139, False, DONE))
    row = batch.episode_t(_c2_args(tmp_path, glue=REPO, sb_snapshot=REPO), 3, 'STAMP', 'blue_object', 'S record')
    assert (row['rc'], row['status'], row['success']) == (139, 'success', True)
    assert row['target_matches_replica'] is True and row['setup_resolved'] == {'sb_goal': 'held'}
    assert row['nice'] == 10 and row['code'] == 'test' and row['attempt'] == 0
    # their carry is kinematic: no drop can happen, a collision is not detected, so a success is "not known"
    assert row['drops'] == 0 and row['collisions'] is None and row['partial_success'] is None
    assert json.loads(json.dumps(row)) == row


def test_an_episode_over_the_cap_is_a_failure_even_when_its_record_was_written(tmp_path, monkeypatch):
    monkeypatch.setattr(batch, 'run_under_lock', _fake_t_process(-1, True, DONE))
    row = batch.episode_t(_c2_args(tmp_path, glue=REPO, sb_snapshot=REPO), 3, 'STAMP', 'blue_object', 'S record')
    assert (row['status'], row['success'], row['record_written_before_cap']) == ('cap', False, True)
    assert row['partial_success'] is False


def test_a_row_without_a_handed_over_target_names_the_one_its_scene_record_holds(tmp_path, monkeypatch):
    rec = dict(DONE, scene=dict(DONE['scene'], target='blue_object'))
    monkeypatch.setattr(batch, 'run_under_lock', _fake_t_process(0, False, rec))
    row = batch.episode_t(_c2_args(tmp_path, glue=REPO, sb_snapshot=REPO), 3, 'STAMP', None,
                          'scene default (replicated draw)')
    assert (row['target'], row['target_source']) == ('blue_object', 'scene default (replicated draw)')
    row = batch.episode_t(_c2_args(tmp_path, glue=REPO, sb_snapshot=REPO), 3, 'STAMP2', 'orange_object', 'S record')
    assert row['target'] == 'orange_object'           # a handed-over target stays what was handed over


def test_a_crash_without_a_record_is_a_failure_with_the_consoles_end(tmp_path, monkeypatch):
    monkeypatch.setattr(batch, 'run_under_lock', _fake_t_process(1, False, None))
    row = batch.episode_t(_c2_args(tmp_path, glue=REPO, sb_snapshot=REPO), 3, 'STAMP', 'blue_object', 'S record')
    assert (row['status'], row['success']) == ('crashed', False)
    assert row['crash'].endswith('last line of the console\n') and row['target_replica'] is None


def test_a_record_cut_off_while_it_was_written_is_no_record_and_the_episode_a_crash(tmp_path, monkeypatch):
    def fake_run(a, cmd, cwd, env, console, cap, stop_at=None, pre=None, post=None, mem=None, label=''):
        os.makedirs(os.path.join(cwd, 'run'))
        with open(os.path.join(cwd, 'run', 'tampura_on_sb_episode.json'), 'w') as f:
            f.write('{"status": "done", "world_he')
        with open(console, 'w') as f:
            f.write('killed while writing\n')
        return -9, 12.0, False, 0.0, {'start': [1.0, 1.0, 1.0], 'end': [1.0, 1.0, 1.0]}
    monkeypatch.setattr(batch, 'run_under_lock', fake_run)
    row = batch.episode_t(_c2_args(tmp_path, glue=REPO, sb_snapshot=REPO), 3, 'STAMP', 'blue_object', 'S record')
    assert (row['status'], row['success'], row['record_unreadable']) == ('crashed', False, True)
    assert row['crash'] == 'killed while writing\n'

# ---- PDDLStream for our arm, and the check before the first episode -------------------------------

def test_our_arm_gets_the_named_library_else_the_environments_else_the_snapshots_sibling(tmp_path, monkeypatch):
    monkeypatch.delenv('PDDLSTREAM_PATH', raising=False)
    a = _c2_args(tmp_path, sb_snapshot='/snap/abc')
    assert batch.pddlstream_lib(a) == '/snap/pddlstream_lib'
    assert batch.sb_command(a, 7)[1]['PDDLSTREAM_PATH'] == '/snap/pddlstream_lib'
    monkeypatch.setenv('PDDLSTREAM_PATH', '/env/lib')
    assert batch.pddlstream_lib(a) == '/env/lib'
    a = _c2_args(tmp_path, sb_snapshot='/snap/abc', pddlstream_lib='/named/lib')
    assert batch.pddlstream_lib(a) == '/named/lib'
    assert batch.sb_command(a, 7)[1]['PDDLSTREAM_PATH'] == '/named/lib'
    assert batch.common_fields(a)['pddlstream_lib'] == '/named/lib'


def _places(tmp_path, monkeypatch):
    """A snapshot, a glue, a library and the two interpreters as empty files where the batch looks."""
    snap, glue, lib = tmp_path / 'snap', tmp_path / 'glue', tmp_path / 'lib'
    (snap).mkdir()
    (snap / 'test_full_pipeline.py').write_text('')
    (glue / 'tampura_on_sb').mkdir(parents=True)
    (glue / 'tampura_on_sb' / 'run_planner.py').write_text('')
    (lib / 'pddlstream' / 'algorithms').mkdir(parents=True)
    (lib / 'pddlstream' / 'algorithms' / 'meta.py').write_text('')
    for name in ('PY_O', 'PY_T', 'CONFIG'):
        f = tmp_path / name
        f.write_text('')
        monkeypatch.setattr(batch, name, str(f))
    monkeypatch.delenv('PDDLSTREAM_PATH', raising=False)
    return snap, glue, lib


def test_the_check_before_the_first_episode_passes_when_all_is_in_place(tmp_path, monkeypatch):
    snap, glue, lib = _places(tmp_path, monkeypatch)
    a = _c2_args(tmp_path, sb_snapshot=str(snap), glue=str(glue), pddlstream_lib=str(lib))
    assert batch.preflight(a, ['S', 'T']) == []


def test_the_check_names_each_missing_piece(tmp_path, monkeypatch):
    snap, glue, lib = _places(tmp_path, monkeypatch)
    a = _c2_args(tmp_path, sb_snapshot=str(snap), glue=str(glue))           # no library named: the sibling
    assert [m.split(':')[0] for m in batch.preflight(a, ['S', 'T'])] == \
        ["PDDLStream (--pddlstream-lib, PDDLSTREAM_PATH or the snapshot's sibling pddlstream_lib)"]
    monkeypatch.setattr(batch, 'PY_T', str(tmp_path / 'no_python'))
    a = _c2_args(tmp_path, sb_snapshot=str(snap), glue=str(tmp_path / 'no_glue'), pddlstream_lib=str(lib))
    assert [m.split(':')[0] for m in batch.preflight(a, ['S', 'T'])] == \
        ["the TAMPURA planner's interpreter (TAMPURA_WORK)", "the glue's driver (--glue)"]
    assert batch.preflight(a, ['S']) == []                                    # arm T's pieces are not asked for
    assert batch.preflight(_c2_args(tmp_path, sb_snapshot=None, glue=str(glue)), ['S'])[0].startswith('--sb-snapshot')


def test_a_batch_with_a_missing_piece_starts_nothing_and_writes_nothing(tmp_path, monkeypatch):
    snap, glue, lib = _places(tmp_path, monkeypatch)
    out = tmp_path / 'o'
    monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(out), '--glue', str(glue),
                                      '--sb-snapshot', str(snap), '--seeds', '3'])
    monkeypatch.setattr(batch, 'run_seeds', lambda *x: pytest.fail('an episode loop started'))
    with pytest.raises(SystemExit) as e:
        batch.main()
    assert 'nothing started, missing: PDDLStream' in str(e.value) and not out.exists()


PARSER_STUB = textwrap.dedent('''
    import argparse
    def parse_pipeline_args(argv=None):
        p = argparse.ArgumentParser()
        p.add_argument('--no-gui', action='store_true')
        for flag in ('--scene', '--seed', '--goal', '--n-occluders', '--look', '--eye', '--interior-regions',
                     '--hide-from', '--baseline'):
            p.add_argument(flag)
        return p.parse_args(argv)
''')


def test_an_argument_the_snapshots_driver_does_not_take_stops_the_batch_before_it_starts(tmp_path, monkeypatch):
    snap, glue, lib = _places(tmp_path, monkeypatch)
    (snap / 'pipeline_args.py').write_text(PARSER_STUB)
    monkeypatch.setattr(batch, 'PY_O', sys.executable)
    a = _c2_args(tmp_path, sb_snapshot=str(snap), glue=str(glue), pddlstream_lib=str(lib))
    assert batch.preflight(a, ['S', 'U', 'T']) == []                       # the grid flag is known to it
    a.sb_extra_args = '--grasp-width-outline top'
    refused = batch.preflight(a, ['S', 'U', 'T'])
    assert [m.split(':')[0] for m in refused] == ['arm S', 'arm U']
    assert 'unrecognized arguments: --grasp-width-outline top' in refused[1]
    assert [m.split(':')[0] for m in batch.preflight(a, ['U', 'T'])] == ['arm S', 'arm U']   # S: the set-up pass
    (snap / 'pipeline_args.py').write_text('raise SystemExit("no parser here")\n')
    a.sb_extra_args = ''
    assert batch.preflight(a, ['S', 'T']) == []           # nothing added to `run boxels`: not asked
    assert batch.preflight(a, ['S', 'U'])[0].startswith('arm S: ')


def test_a_grid_flag_in_the_extra_arguments_is_refused(tmp_path, monkeypatch):
    for extra in ('--baseline uniform', '--min-boxel-size=0.05', '--uniform-cell-size 0.1', '--base uniform'):
        monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                          '--arms', 'S,U', '--sb-extra-args=' + extra])
        with pytest.raises(SystemExit) as e:
            batch.main()
        assert "would set arm S's grid as well as U's" in str(e.value) and not (tmp_path / 'o').exists()


def test_a_cell_size_in_the_extra_arguments_is_refused_unless_the_arms_are_c_alone(tmp_path, monkeypatch):
    """The driver's parser takes --grid-cell-cm, and the driver refuses it at its start without
    --grid-scope cells: beside another arm, every episode of that arm would end at once."""
    for arms in ('S,C', 'S', 'U', 'G', 'C,T', 'S,U,T'):
        for extra in ('--grid-cell-cm 5', '--grid-cell-cm=5', '--grid-c 5'):
            monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                              '--arms', arms, '--sb-extra-args=' + extra])
            with pytest.raises(SystemExit) as e:
                batch.main()
            assert 'is the cell size of arm C alone' in str(e.value) and not (tmp_path / 'o').exists()
    # arm C alone: the cell size passes this refusal and the batch reaches its preflight
    monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                      '--arms', 'C', '--sb-extra-args=--grid-cell-cm 5'])
    seen = []
    monkeypatch.setattr(batch, 'preflight', lambda a, arms: seen.append(list(arms)) or ['stop here'])
    with pytest.raises(SystemExit) as e:
        batch.main()
    assert str(e.value) == 'nothing started, missing: stop here' and seen == [['C']]
    assert not (tmp_path / 'o').exists()


def test_the_group_look_in_the_extra_arguments_is_refused_unless_the_arms_are_c_alone(tmp_path, monkeypatch):
    """Hani 11 Dec: --grid-look group, the full grid's group look; the driver refuses it at its
    start without --grid-scope cells, as it refuses the cell size."""
    for arms in ('S,C', 'S', 'U', 'G', 'C,T'):
        for extra in ('--grid-look group', '--grid-look=group', '--grid-l group'):
            monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                              '--arms', arms, '--sb-extra-args=' + extra])
            with pytest.raises(SystemExit) as e:
                batch.main()
            assert 'is the look of arm C alone' in str(e.value) and not (tmp_path / 'o').exists()
    monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                      '--arms', 'C', '--sb-extra-args=--grid-look group --grid-cell-cm 5'])
    seen = []
    monkeypatch.setattr(batch, 'preflight', lambda a, arms: seen.append(list(arms)) or ['stop here'])
    with pytest.raises(SystemExit) as e:
        batch.main()
    assert str(e.value) == 'nothing started, missing: stop here' and seen == [['C']]
    assert not (tmp_path / 'o').exists()


def test_the_hidden_rule_in_the_extra_arguments_is_refused_unless_the_arms_are_c_or_v(tmp_path, monkeypatch):
    """Hani 11 Dec: --grid-hidden-rule, when a cell of the full grid is unknown; the driver refuses
    5pct at its start without --grid-scope cells.  Arm V labels the same cells and only then merges
    them, so it takes the rule too (Hani 13 Dec)."""
    for arms in ('S,C', 'S', 'U', 'G', 'C,T', 'S,V'):
        for extra in ('--grid-hidden-rule 5pct', '--grid-hidden-rule=any', '--grid-h 5pct'):
            monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x',
                                              '--arms', arms, '--sb-extra-args=' + extra])
            with pytest.raises(SystemExit) as e:
                batch.main()
            assert 'is the hidden rule of arm C' in str(e.value) and not (tmp_path / 'o').exists()
    for arms in ('C', 'V', 'C,V'):
        monkeypatch.setattr(sys, 'argv', ['batch.py', '--out', str(tmp_path / 'o'), '--glue', 'x', '--arms', arms,
                                          '--sb-extra-args=--grid-hidden-rule 5pct --grid-cell-cm 5'])
        seen = []
        monkeypatch.setattr(batch, 'preflight', lambda a, arms: seen.append(list(arms)) or ['stop here'])
        with pytest.raises(SystemExit) as e:
            batch.main()
        assert str(e.value) == 'nothing started, missing: stop here' and seen == [arms.split(',')]
        assert not (tmp_path / 'o').exists()


def test_a_planner_run_found_at_the_next_start_without_a_row_keeps_our_runs_target(tmp_path, monkeypatch, capsys):
    log = []
    fake_s, fake_t = _fake_episodes(log)
    monkeypatch.setattr(batch, 'episode_s', fake_s)
    monkeypatch.setattr(batch, 'episode_t', fake_t)
    results = str(tmp_path / 'results.jsonl')
    batch.append_row(results, {'arm': 'S', 'seed': 3, 'attempt': 0, 'status': 'failure', 'success': False,
                               'target': 'blue_object'})
    started = tmp_path / 'runs' / 's3_headless_OLD_T'
    started.mkdir(parents=True)
    (started / 'console.log').write_text('started\n')
    batch.run_seeds(_c2_args(tmp_path), ['S', 'T'], {}, batch.load_rows(results), results, [])
    row = batch.load_rows(results)[('T', 3)]
    assert log == [] and row['status'] == 'interrupted'
    assert (row['target'], row['target_source']) == ('blue_object', 'S record')

# ---- our arm's looks: counted from its own ledger ----------------------------------------------------

def test_our_arms_steps_are_counted_from_its_ledger_by_action_name(tmp_path):
    run = tmp_path / 'run_x'
    run.mkdir()
    rows = [{'kind': 'ledger_open'}, {'kind': 'step', 'action': 'move'}, {'kind': 'step', 'action': 'look'},
            {'kind': 'step_end', 'action': 'look'}, {'kind': 'step', 'action': 'pick'},
            {'kind': 'step', 'action': 'look'}, {'kind': 'step', 'action': 'sense'}]
    (run / 'ledger.jsonl').write_text('\n'.join(json.dumps(r) for r in rows) + '\nnot json\n')
    assert batch.ledger_steps(str(run)) == {'move': 1, 'look': 2, 'pick': 1, 'sense': 1}
    assert batch.ledger_steps(str(tmp_path / 'none')) is None and batch.ledger_steps(None) is None


LEDGER_STUB = textwrap.dedent('''
    import json, os
    os.makedirs('logs/run_NEW', exist_ok=True)
    open('logs/run_NEW/timing_summary.json', 'w').write(json.dumps({'success': True, 'plan_count': 2}))
    with open('logs/run_NEW/ledger.jsonl', 'w') as f:
        for a in ('move', 'look', 'move', 'pick', 'look'):
            f.write(json.dumps({'kind': 'step', 'action': a}) + chr(10))
    print('Target: blue_object', flush=True)
''')


def test_our_arms_row_counts_every_look_action_of_its_ledger(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch)
    monkeypatch.setattr(batch, 'sb_command',
                        lambda a, seed, arm='S': ([sys.executable, '-c', LEDGER_STUB], os.environ.copy()))
    a.code, a.peak_report_gb = 'test', 6.0
    row = batch.episode_s(a, 0, 'STAMP')
    assert (row['status'], row['target'], row['plan_count']) == ('success', 'blue_object', 2)
    assert row['steps_by_action'] == {'move': 2, 'look': 2, 'pick': 1} and row['looks'] == 2
    assert json.loads(json.dumps(row)) == row

def test_our_arms_first_eye_record_gives_the_scene_it_saw(tmp_path):
    run = tmp_path / 'run_x'
    run.mkdir()
    first = {'k': 1, 'tag': 'initial observation (phase 2-4)',
             'camera': {'position': [-0.22, 0.06, 0.67], 'target': [0.6, 0.06, 0.17]},
             'robot': {'q': [0.1] * 7, 'ee_pos': [0, 0, 0]},
             'objects': [{'name': 'red_object', 'true_pos': [0.17, 0.01, 0.39], 'visible_px': 10653, 'role': 'occluder'},
                         {'name': 'blue_object', 'true_pos': [0.24, 0.0, 0.34], 'visible_px': 0, 'role': 'target'}]}
    (run / 'eye.jsonl').write_text(json.dumps(first) + '\n' + json.dumps({'k': 2, 'objects': []}) + '\n')
    assert batch.first_view(str(run)) == {
        'tag': 'initial observation (phase 2-4)', 'camera_position': [-0.22, 0.06, 0.67], 'q': [0.1] * 7,
        'objects': {'red_object': {'pos': [0.17, 0.01, 0.39], 'px': 10653},
                    'blue_object': {'pos': [0.24, 0.0, 0.34], 'px': 0}}}
    (run / 'eye.jsonl').write_text('not json\n')
    assert batch.first_view(str(run)) is None
    assert batch.first_view(str(tmp_path / 'none')) is None and batch.first_view(None) is None


# ---- a batch stopped in an episode: a real SIGTERM, the row, and no second run ---------------------------

HARNESS_SEEDS = textwrap.dedent('''
    import argparse, os, signal, sys
    sys.path.insert(0, {tools!r})
    import batch
    signal.signal(signal.SIGTERM, batch._terminate)
    batch.LOCK = sys.argv[1]
    batch.foreign_pipelines = lambda glue: ''
    batch.memguard.mem_available_kb = lambda *a, **k: 16 * 1024 * 1024
    batch.t_command = lambda a, d, seed, target: (['sleep', '300'], os.environ.copy())
    a = argparse.Namespace(no_lock=False, glue='x', wait_max=1, min_avail_gb=0.0, peak_report_gb=6.0,
                           out=sys.argv[2], seeds='3,4', cap=600, setup='c2', occluders=2, code='t',
                           sb_snapshot=None)
    os.makedirs(os.path.join(a.out, 'runs'))
    batch.run_seeds(a, ['T'], {{'3': 'orange_object', '4': 'blue_object'}}, {{}},
                    os.path.join(a.out, 'results.jsonl'), [])
''')


def test_sigterm_to_a_batch_in_an_episode_leaves_its_row_and_a_later_batch_does_not_run_it(tmp_path, monkeypatch):
    tools = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tampura_on_sb')
    out = tmp_path / 'out'
    h = subprocess.Popen([sys.executable, '-c', HARNESS_SEEDS.format(tools=tools), str(tmp_path / 'lock'),
                          str(out)], cwd=str(tmp_path), stdout=subprocess.DEVNULL)
    try:
        kids = []
        for _ in range(100):                                   # up to 10 s for the episode to start
            kids = memguard.scan_children(h.pid)
            if kids:
                break
            time.sleep(0.1)
        assert [k['comm'] for k in kids] == ['sleep']
        os.kill(h.pid, signal.SIGTERM)
        assert h.wait(timeout=60) == 128 + signal.SIGTERM
        assert not _alive(kids[0]['pid'])
    finally:
        if h.poll() is None:
            h.kill()
            h.wait()
    results = str(out / 'results.jsonl')
    with open(results) as f:
        rows = [json.loads(line) for line in f]
    assert [(r['arm'], r['seed'], r['attempt'], r['status'], r['success']) for r in rows] == \
        [('T', 3, 0, 'interrupted', False)]                    # seed 4 never started
    assert 'SystemExit(143)' in rows[0]['interrupted'] and rows[0]['target'] == 'orange_object'
    assert os.path.isfile(os.path.join(rows[0]['run_dir'], 'console.log'))
    # the batch is started again: seed 3 is not run a second time, seed 4 runs as its first attempt
    ran = []

    def fake_t(a, seed, stamp, target, source):
        ran.append(seed)
        return {'arm': 'T', 'seed': seed, 'attempt': 0, 'status': 'failure', 'success': False,
                'wall_s': 1.0, 'target': target}

    monkeypatch.setattr(batch, 'episode_t', fake_t)
    a = _c2_args(out, seeds='3,4')
    batch.run_seeds(a, ['T'], {'3': 'orange_object', '4': 'blue_object'}, batch.load_rows(results), results, [])
    assert ran == [4]
    assert [(r['seed'], r['status']) for r in batch.load_rows(results).values()] == \
        [(3, 'interrupted'), (4, 'failure')]


# ---- our arm's row for a crash, the cap, and a death after its summary ---------------------------------

def _s_args(tmp_path, monkeypatch, body, cap=60):
    a, checkout, d = _setup(tmp_path, monkeypatch)
    monkeypatch.setattr(batch, 'sb_command', lambda a, seed, arm='S': ([sys.executable, '-c', body], os.environ.copy()))
    a.code, a.peak_report_gb, a.cap = 'test', 6.0, cap
    return a


SUMMARY = ("import json, os; os.makedirs('logs/run_NEW', exist_ok=True); "
           "open('logs/run_NEW/timing_summary.json', 'w').write(json.dumps({'success': True})); "
           "print('Target: blue_object', flush=True); ")


def test_our_run_that_crashes_before_its_summary_is_a_failure_with_the_consoles_end(tmp_path, monkeypatch):
    a = _s_args(tmp_path, monkeypatch, "print('Traceback'); print('ValueError: boom'); raise SystemExit(1)")
    row = batch.episode_s(a, 0, 'STAMP')
    assert (row['status'], row['success'], row['rc'], row['target']) == ('crashed', False, 1, None)
    assert row['crash'].endswith('ValueError: boom\n') and row['first_view'] is None and row['looks'] is None
    assert json.loads(json.dumps(row)) == row


def test_our_run_that_dies_after_writing_its_summary_keeps_that_result(tmp_path, monkeypatch):
    a = _s_args(tmp_path, monkeypatch, SUMMARY + 'raise SystemExit(3)')
    row = batch.episode_s(a, 0, 'STAMP')
    assert (row['status'], row['success'], row['rc'], row['target']) == ('success', True, 3, 'blue_object')


def test_our_run_whose_summary_was_cut_off_while_it_was_written_is_a_crash(tmp_path, monkeypatch):
    a = _s_args(tmp_path, monkeypatch, "import os; os.makedirs('logs/run_NEW', exist_ok=True); "
                "open('logs/run_NEW/timing_summary.json', 'w').write('{\"success\": tr'); "
                "print('Target: blue_object', flush=True); raise SystemExit(-9)")
    row = batch.episode_s(a, 0, 'STAMP')
    assert (row['status'], row['success'], row['summary_unreadable']) == ('crashed', False, True)
    assert row['target'] == 'blue_object' and 'boxels' not in row


def test_our_run_over_the_cap_is_a_failure_even_when_its_summary_was_written(tmp_path, monkeypatch):
    a = _s_args(tmp_path, monkeypatch, SUMMARY + 'import time; time.sleep(60)', cap=1)
    row = batch.episode_s(a, 0, 'STAMP')
    assert (row['status'], row['success'], row['timed_out']) == ('cap', False, True)
    assert row['record_written_before_cap'] is True and row['wall_s'] < 30


# ---- the target when our own episode named none -----------------------------------------------------------

def test_the_setup_only_pass_names_the_target_its_console_prints_and_is_ended(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch, 'sleep')    # the stub prints `Target:` and would run on for 60 s
    a.peak_report_gb = 6.0
    t0 = time.time()
    assert batch.derive_target(a, 0, 'STAMP') == 'orange_object'
    assert time.time() - t0 < 30
    assert (tmp_path / 'out' / 'runs' / 's0_headless_STAMP_D' / 'console.log').is_file()
    assert batch.started_before(a, 0, 'S') == []               # the pass is no attempt of our arm


def test_when_even_the_setup_only_pass_names_none_the_glues_own_draw_is_the_target(tmp_path, monkeypatch, capsys):
    log = []
    fake_s, fake_t = _fake_episodes(log, s_target=None)
    monkeypatch.setattr(batch, 'episode_s', fake_s)
    monkeypatch.setattr(batch, 'episode_t', fake_t)
    monkeypatch.setattr(batch, 'derive_target', lambda a, seed, stamp: None)
    batch.run_seeds(_c2_args(tmp_path), ['S', 'T'], {}, {}, str(tmp_path / 'results.jsonl'), [])
    assert log == [('S', 3), ('T', 3, None, 'scene default (replicated draw)')]
