"""tampura_on_sb/memguard.py (rule 16, the memory guard of batch.py): the parsers, the /proc
scans over a fake tree, the stop and flag decisions, and one episode's record.  Plain functions
over text and temp files, no process is started, so the file runs on Windows too (without
pytest: `python -I -B scripts/run_plain_tests.py tests/test_tampura_memguard.py`, or with
pytest anywhere)."""
import json
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tampura_on_sb'))
import memguard  # noqa: E402

GB = memguard.KB_PER_GB


def _write(path, text):
    with open(path, 'w', newline='\n') as f:
        f.write(text)


def _proc(root, pid, comm, state, ppid, pgrp, rss_kb=None):
    """One fake /proc/<pid>: the real stat line's layout (pid (comm) state ppid pgrp session ...)."""
    d = os.path.join(root, str(pid))
    os.makedirs(d)
    _write(os.path.join(d, 'stat'), '%d (%s) %s %d %d %d 0 -1 4194560 100 0 0 0 1 2 0 0 20 0 1 0 12345 1000000 %d\n'
           % (pid, comm, state, ppid, pgrp, pgrp, (rss_kb or 0) // 4))
    if rss_kb is not None:
        _write(os.path.join(d, 'status'), 'Name:\t%s\nState:\t%s\nVmPeak:\t%d kB\nVmRSS:\t%d kB\nThreads:\t1\n'
               % (comm, state, rss_kb * 2, rss_kb))


MEMINFO = ('MemTotal:       32310784 kB\nMemFree:          812344 kB\nMemAvailable:   20000012 kB\n'
           'Buffers:          102400 kB\nHugePages_Total:       0\nthis line is not a field\n')


def test_parse_meminfo_reads_the_kb_lines_and_skips_the_rest():
    m = memguard.parse_meminfo(MEMINFO)
    assert m['MemTotal'] == 32310784 and m['MemAvailable'] == 20000012 and m['HugePages_Total'] == 0
    assert len(m) == 5


def test_mem_available_is_read_from_a_file_and_none_when_it_cannot_be():
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, 'meminfo')
        _write(p, MEMINFO)
        assert memguard.mem_available_kb(p) == 20000012
        _write(p, 'MemTotal: 1 kB\n')                      # an old kernel: no MemAvailable line
        assert memguard.mem_available_kb(p) is None
        assert memguard.mem_available_kb(os.path.join(d, 'missing')) is None


def test_status_kb_reads_one_line_and_none_for_a_task_without_it():
    text = 'Name:\tpython\nVmPeak:\t  900 kB\nVmHWM:\t  700 kB\nVmRSS:\t  612 kB\n'
    assert memguard.status_kb(text) == 612
    assert memguard.status_kb(text, 'VmHWM') == 700
    assert memguard.status_kb('Name:\tkworker\nState:\tS\n') is None      # kernel thread, zombie
    assert memguard.status_kb('VmRSS:\tmany kB\n') is None


def test_self_rss_reads_a_status_file():
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, 'status')
        _write(p, 'Name:\tbatch\nVmRSS:\t 4321 kB\n')
        assert memguard.self_rss_kb(p) == 4321
        assert memguard.self_rss_kb(os.path.join(d, 'missing')) is None


def test_stat_fields_counts_from_the_last_parenthesis():
    st = memguard.stat_fields('1234 (my) prog (x)) S 77 1200 1100 0 -1 4194560 1 2 3')
    assert st == {'comm': 'my) prog (x)', 'state': 'S', 'ppid': 77, 'pgrp': 1200, 'session': 1100}
    assert memguard.stat_fields('garbage') is None
    assert memguard.stat_fields('12 (x) S 1') is None                  # too short
    assert memguard.stat_fields('12 (x) S one 2 3 4') is None


def test_scan_group_finds_the_leader_and_its_descendants_only():
    with tempfile.TemporaryDirectory() as root:
        _proc(root, 100, 'python', 'S', 50, 100, rss_kb=5000)           # the episode's leader
        _proc(root, 101, 'downward', 'R', 100, 100, rss_kb=7000)        # SymK's Fast Downward, same group
        _proc(root, 102, 'bash', 'S', 1, 102, rss_kb=900)               # somebody else's group
        _proc(root, 103, 'sh', 'Z', 100, 100)                            # a zombie of the group: no status lines
        os.makedirs(os.path.join(root, 'self'))                          # not a pid
        os.makedirs(os.path.join(root, '104'))                           # vanished: no stat file
        procs = memguard.scan_group(100, root)
        assert [p['pid'] for p in procs] == [100, 101, 103]
        assert memguard.rss_sum_kb(procs) == 12000
        assert [p['pid'] for p in memguard.alive(procs)] == [100, 101]   # the zombie holds no memory
        assert memguard.scan_group(999, root) == []
        assert [p['pid'] for p in memguard.scan_children(100, root)] == [101, 103]
        assert memguard.scan_group(100, os.path.join(root, 'nowhere')) == []


def test_the_stop_decision_is_under_the_limit_and_never_on_an_unknown_reading():
    limit = 4 * GB
    assert memguard.low_memory(limit - 1, limit) is True
    assert memguard.low_memory(limit, limit) is False
    assert memguard.low_memory(10 * GB, limit) is False
    assert memguard.low_memory(None, limit) is False
    assert memguard.low_memory(0, 0) is False                         # --min-avail-gb 0 never stops


def test_limits_come_from_the_options_with_the_defaults_when_there_are_none():
    class A:
        min_avail_gb = 2.5
        peak_report_gb = None
    assert memguard.limit_kb(A, 'min_avail_gb', 4.0) == int(2.5 * GB)
    assert memguard.limit_kb(A, 'peak_report_gb', 6.0) == 6 * GB
    assert memguard.limit_kb(A, 'not_there', 4.0) == 4 * GB
    assert memguard.fmt_gb(None) == 'n/a' and memguard.fmt_gb(3 * GB // 2) == '1.50 GB'


def _episode(avail, polls, peak, shm_start=(), shm_end=(), leftover=()):
    em = memguard.EpisodeMem(4 * GB, 6 * GB)
    em.start(avail[0], shm_start)
    for av, grp in polls:
        em.sample(av, grp)
    em.end(avail[1], peak, leftover, shm_end, 52000)
    return em


def test_the_episode_record_keeps_the_lowest_reading_and_the_peaks():
    em = _episode((16 * GB, 15 * GB), [(15 * GB, 2 * GB), (3 * GB, 3 * GB), (14 * GB, 1 * GB)], 2 * GB)
    row = em.as_row()
    assert row['avail_start_kb'] == 16 * GB and row['avail_end_kb'] == 15 * GB
    assert row['avail_min_kb'] == 3 * GB                              # the dip at a poll is not lost
    assert row['peak_rss_kb'] == 2 * GB and row['group_peak_kb'] == 3 * GB and row['polls'] == 3
    assert row['batch_rss_kb'] == 52000 and row['leftover'] == [] and row['shm_new'] == []
    assert row['min_avail_limit_kb'] == 4 * GB and row['peak_limit_kb'] == 6 * GB
    assert row['peak_over_limit'] is False
    assert em.low() is True                                           # 3 GB at a poll is under 4 GB
    json.dumps(row)                                                   # rows go to results.jsonl as JSON


def test_the_peak_flag_is_set_by_either_peak_and_not_at_the_limit_itself():
    assert _episode((16 * GB, 16 * GB), [(16 * GB, 1 * GB)], 7 * GB).over() is True      # one big process
    assert _episode((16 * GB, 16 * GB), [(16 * GB, 7 * GB)], 1 * GB).over() is True      # the group's sum
    assert _episode((16 * GB, 16 * GB), [(16 * GB, 6 * GB)], 6 * GB).over() is False
    assert _episode((16 * GB, 16 * GB), [], None).over() is False
    assert _episode((16 * GB, 16 * GB), [(16 * GB, 1 * GB)], 1 * GB).low() is False


def test_leftovers_and_new_shm_names_are_recorded():
    left = [{'pid': 5, 'comm': 'sleep', 'state': 'S', 'ppid': 1, 'pgrp': 4, 'rss_kb': 1000}]
    em = _episode((16 * GB, 16 * GB), [(16 * GB, 1 * GB)], 1 * GB, shm_start={'a'}, shm_end={'a', 'sem.mp-x'},
                  leftover=left)
    row = em.as_row()
    assert row['leftover'] == [{'pid': 5, 'comm': 'sleep', 'rss_kb': 1000}]    # only what the row needs
    assert row['shm_new'] == ['sem.mp-x']
    text = '\n'.join(em.end_lines('seed 3 arm T'))
    assert 'LEFTOVER' in text and 'pid 5 sleep' in text and 'NEW in /dev/shm' in text and 'OVER 6 GB' not in text
    assert 'OVER 6 GB' in '\n'.join(_episode((16 * GB, 16 * GB), [], 7 * GB).end_lines('x'))


def test_the_row_takes_mem_and_the_flag_from_the_record():
    over = _episode((16 * GB, 16 * GB), [], 7 * GB).as_row()
    fine = _episode((16 * GB, 16 * GB), [], 1 * GB).as_row()
    assert memguard.row_fields(over) == {'mem': over, 'peak_over_6gb': True}
    assert memguard.row_fields(fine)['peak_over_6gb'] is False
    assert memguard.row_fields({}) == {'mem': {}, 'peak_over_6gb': False}


def test_the_batch_summary_names_the_extremes_and_what_went_wrong():
    ok = {'seed': 0, 'arm': 'T', 'mem': _episode((16 * GB, 15 * GB), [(15 * GB, 2 * GB)], 2 * GB).as_row(),
          'peak_over_6gb': False}
    big = {'seed': 2, 'arm': 'T', 'mem': _episode((15 * GB, 12 * GB), [(9 * GB, 8 * GB)], 7 * GB, shm_start=(),
                                                  shm_end={'sem.x'}).as_row(), 'peak_over_6gb': True}
    lines = memguard.summarize([ok, big])
    assert lines[0].startswith('memory: 2 episodes; lowest MemAvailable 9.00 GB')
    assert 'highest single-process peak RSS 7.00 GB, highest group sum 8.00 GB' in lines[0]
    assert any('OVER the peak limit: seed 2 arm T' in x for x in lines)
    assert any('new in /dev/shm' in x and 'sem.x' in x for x in lines)
    assert memguard.summarize([]) == ['memory: no episode ran in this batch']
    assert memguard.summarize([{'seed': 1, 'arm': 'S'}]) == ['memory: no episode ran in this batch']


def test_the_low_memory_exception_carries_where_and_the_numbers():
    e = memguard.LowMemory('start', 3 * GB, 4 * GB, 'seed 3 arm T')
    assert (e.where, e.avail_kb, e.min_kb, e.label) == ('start', 3 * GB, 4 * GB, 'seed 3 arm T')
    assert '3.00 GB' in str(e) and '4.00 GB' in str(e) and 'seed 3 arm T' in str(e)
    assert memguard.EXIT_LOW_MEMORY == 4


def test_shm_names_lists_a_directory_and_is_empty_when_there_is_none():
    with tempfile.TemporaryDirectory() as d:
        open(os.path.join(d, 'sem.a'), 'w').close()
        assert memguard.shm_names(d) == {'sem.a'}
        assert memguard.shm_names(os.path.join(d, 'nowhere')) == set()
