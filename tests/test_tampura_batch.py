"""tampura_on_sb/batch.py, arm S harness: the stable pipeline runs in place in
its checkout (any other working directory crashes it at its first debug export,
found 2026-11-06) and what it writes there (logs/, temp/, boxel_data.json, all
gitignored) is moved into the episode's run directory.  No episode is started:
the 'pipeline' is a stub that writes the same kinds of files."""
import argparse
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
    if 'stray' in sys.argv:
        open('stray.txt', 'w').write('x')
    print('cwd', os.getcwd(), flush=True)
    print('Target: orange_object', flush=True)
    if 'sleep' in sys.argv:
        time.sleep(60)
''')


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
                        lambda a, seed: ([sys.executable, '-c', STUB, *extra], os.environ.copy()))
    return a, checkout, d


def test_runs_in_the_checkout_and_moves_the_outputs(tmp_path, monkeypatch):
    a, checkout, d = _setup(tmp_path, monkeypatch)
    cmd, rc, wall, timed_out, waited, load, h = batch.run_sb(a, 0, str(d), 60)
    assert rc == 0 and not timed_out
    assert 'cwd ' + str(checkout) in (d / 'console.log').read_text()      # cwd = the checkout
    assert sorted(os.listdir(checkout)) == ['test_full_pipeline.py']        # nothing stays behind
    assert (d / 'logs' / 'run_NEW' / 'timing_summary.json').is_file()
    assert (d / 'boxel_data.json').read_text() == '{"new": 1}'
    assert h == {'moved': ['boxel_data.json', 'logs'], 'unexpected': []}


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


def _lock_args(tmp_path, monkeypatch, busy, wait_max=3600):
    import fcntl
    monkeypatch.setattr(batch, 'LOCK', str(tmp_path / 'lock'))
    seq = iter(busy)
    monkeypatch.setattr(batch, 'foreign_pipelines', lambda glue: next(seq, ''))
    monkeypatch.setattr(batch.time, 'sleep', lambda s: None)
    return argparse.Namespace(no_lock=False, glue='x', wait_max=wait_max, min_avail_gb=0.0), fcntl


def test_lock_is_queued_for_first_and_held_when_the_machine_is_quiet(tmp_path, monkeypatch):
    # one run without the lock (Hani's) is alive at the first two looks: the lock is released between them
    a, fcntl = _lock_args(tmp_path, monkeypatch, ['pid 1 python run', 'pid 1 python run'])
    fd, waited = batch.acquire_lock(a)
    other = os.open(str(tmp_path / 'lock'), os.O_RDWR)
    with pytest.raises(BlockingIOError):                        # held now
        fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
    fcntl.flock(fd, fcntl.LOCK_UN)
    os.close(fd)
    os.close(other)


def test_the_lock_is_free_while_the_batch_yields_between_two_episodes(tmp_path, monkeypatch):
    a, fcntl = _lock_args(tmp_path, monkeypatch, [''])
    seen = {}

    def fake_sleep(s):
        other = os.open(str(tmp_path / 'lock'), os.O_RDWR)
        try:
            fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)      # a waiting job could take it now
            seen['free'] = True
        except BlockingIOError:
            seen['free'] = False
        finally:
            os.close(other)
        seen['slept'] = s

    monkeypatch.setattr(batch.time, 'sleep', fake_sleep)
    batch.run_under_lock(a, ['true'], str(tmp_path), os.environ.copy(), str(tmp_path / 'c.log'), 30)
    assert seen == {'free': True, 'slept': batch.LOCK_YIELD_S}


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
