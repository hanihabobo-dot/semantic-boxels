"""Rule 16 of the dev tracks (Hani, 2026-11-07 about 14:08: "make sure runs dont
lead to massive memory buildup anyhwhere"): what batch.py measures and decides
about memory.

Standard library only and nothing that needs fcntl, so the parsers and the
decisions run (and are tested) on Windows as well.  The /proc readers take their
root as an argument, so a test can hand them a fake tree.  The four helpers
that wait for or end a child (wait_exit, reap, kill_and_reap, end_leftovers)
need Linux (os.waitid, os.wait4, os.killpg).

Units: every number is in kB, as /proc/meminfo, /proc/<pid>/status and
/usr/bin/time -v count.  1 GB in a limit is 1024 * 1024 kB.

One episode's record, the row's `mem` (EpisodeMem.as_row):
  avail_start_kb     MemAvailable when the lock was held, just before the episode started
  avail_end_kb       MemAvailable after the episode ended and its process group was reaped
  avail_min_kb       the lowest MemAvailable seen at the start, at any poll (every 2 s) and at the end
  peak_rss_kb        the biggest resident set of any single process of the episode: wait4's
                     ru_maxrss, the number /usr/bin/time -v prints as "Maximum resident set size"
  group_peak_kb      the highest SUM of VmRSS over the episode's process group at a poll (python,
                     SymK's Fast Downward, any worker); a page shared by two processes is counted
                     twice, so this is an upper bound; it is sampled every 2 s, so a short spike
                     can be missed (peak_rss_kb is exact, but only for one process)
  polls              how many group samples
  batch_rss_kb       the batch process's own resident set at the episode's end (flat across the
                     seeds means nothing accumulates in the batch)
  leftover           processes of the episode's group still alive after its leader was reaped
                     ([{pid, comm, rss_kb}]): they were ended, and this is the record that they
                     existed
  shm_new            names that appeared in /dev/shm during the episode (reported, never deleted)
  min_avail_limit_kb, peak_limit_kb   the two limits in force
  peak_over_limit    the larger of the two peaks is over peak_limit_kb
and the row's top-level flag `peak_over_6gb` (named after the default limit), the same value.

The stop rule: MemAvailable under the limit (4 GB) at any reading of an episode (start, polls,
end) stops the batch after that episode; under it at the start of an episode, nothing starts.

Names alike with path 7's guard (tracks/modes/HANDOFF.md section 11): the row field `mem`
(kB), the flag `peak_over_6gb`, the log line `STOPPED_LOW_MEMORY`, exit code 4.
"""
import os
import signal
import time

KB_PER_GB = 1024 * 1024
MIN_AVAIL_GB = 4.0       # MemAvailable under this: nothing starts, and the batch stops after the episode
PEAK_REPORT_GB = 6.0     # a peak RSS over this is flagged (`peak_over_6gb`) and reported
EXIT_LOW_MEMORY = 4      # the batch's exit code after STOPPED_LOW_MEMORY (path 7's guard uses it too)
DEAD_STATES = ('Z', 'X')


def fmt_gb(kb):
    return 'n/a' if kb is None else '%.2f GB' % (kb / KB_PER_GB)


class LowMemory(Exception):
    """MemAvailable is under the limit.  where: 'start' (the episode did not start, the lock
    is released) or 'end' (the episode ended and its row is written); label names the episode."""

    def __init__(self, where, avail_kb, min_kb, label=''):
        super().__init__('%s %s: MemAvailable %s under the limit %s'
                         % (label, where, fmt_gb(avail_kb), fmt_gb(min_kb)))
        self.where, self.avail_kb, self.min_kb, self.label = where, avail_kb, min_kb, label


def limit_kb(a, name, default_gb):
    """A limit in kB from the option `name` (GB) of the argparse namespace; the default when the
    namespace has no such option or it is None."""
    v = getattr(a, name, None)
    return int((default_gb if v is None else v) * KB_PER_GB)


def low_memory(avail_kb, min_kb):
    """True when MemAvailable is known and under the limit (an unreadable /proc/meminfo is not a stop)."""
    return avail_kb is not None and avail_kb < min_kb


# ---- readers of /proc (plain functions over text, so they run on Windows) -------------------

def parse_meminfo(text):
    """{'MemAvailable': kB, ...} from the text of /proc/meminfo (lines 'Name:   123 kB')."""
    out = {}
    for line in text.splitlines():
        name, sep, rest = line.partition(':')
        parts = rest.split()
        if sep and parts and parts[0].isdigit():
            out[name.strip()] = int(parts[0])
    return out


def mem_available_kb(path='/proc/meminfo'):
    """MemAvailable in kB, or None when it cannot be read."""
    try:
        with open(path, errors='replace') as f:
            return parse_meminfo(f.read()).get('MemAvailable')
    except OSError:
        return None


def status_kb(text, key='VmRSS'):
    """One kB value (VmRSS, VmHWM, ...) from the text of /proc/<pid>/status, None if the line
    is missing (a kernel thread, a zombie)."""
    for line in text.splitlines():
        if line.startswith(key + ':'):
            parts = line.split(':', 1)[1].split()
            if parts and parts[0].isdigit():
                return int(parts[0])
    return None


def self_rss_kb(path='/proc/self/status'):
    """This process's own resident set in kB, or None."""
    try:
        with open(path, errors='replace') as f:
            return status_kb(f.read())
    except OSError:
        return None


def stat_fields(text):
    """{comm, state, ppid, pgrp, session} from the text of /proc/<pid>/stat.  The command name
    sits in parentheses and may hold spaces and parentheses itself, so the fields after it are
    counted from the LAST ')'.  None if the text does not parse."""
    j, i = text.find('('), text.rfind(')')
    if j < 0 or i < j:
        return None
    rest = text[i + 1:].split()
    if len(rest) < 4:
        return None
    try:
        return {'comm': text[j + 1:i], 'state': rest[0], 'ppid': int(rest[1]),
                'pgrp': int(rest[2]), 'session': int(rest[3])}
    except ValueError:
        return None


def scan_procs(want, proc_root='/proc'):
    """The processes whose /proc/<pid>/stat fields satisfy want(fields), as a list of
    {pid, comm, state, ppid, pgrp, rss_kb} by pid.  A process that vanishes while it is being read
    is skipped; one without a VmRSS line (a zombie) counts 0."""
    out = []
    try:
        names = os.listdir(proc_root)
    except OSError:
        return out
    for n in names:
        if not n.isdigit():
            continue
        try:
            with open(os.path.join(proc_root, n, 'stat'), errors='replace') as f:
                st = stat_fields(f.read())
            if st is None or not want(st):
                continue
            rss = 0
            try:
                with open(os.path.join(proc_root, n, 'status'), errors='replace') as f:
                    rss = status_kb(f.read()) or 0
            except OSError:
                pass
        except OSError:
            continue
        out.append({'pid': int(n), 'comm': st['comm'], 'state': st['state'], 'ppid': st['ppid'],
                    'pgrp': st['pgrp'], 'rss_kb': rss})
    out.sort(key=lambda p: p['pid'])
    return out


def scan_group(pgid, proc_root='/proc'):
    """The processes of process group pgid (a child started with start_new_session=True is the
    leader of its own group, so this is the child and everything it started)."""
    return scan_procs(lambda st: st['pgrp'] == pgid, proc_root)


def scan_children(ppid, proc_root='/proc'):
    return scan_procs(lambda st: st['ppid'] == ppid, proc_root)


def alive(procs):
    """Without the zombies and the dead: they hold no memory."""
    return [p for p in procs if p['state'] not in DEAD_STATES]


def rss_sum_kb(procs):
    return sum(p['rss_kb'] for p in procs)


def shm_names(path='/dev/shm'):
    try:
        return set(os.listdir(path))
    except OSError:
        return set()


# ---- one episode's record --------------------------------------------------------------------

class EpisodeMem:
    """Fed by batch.run_under_lock (start, a sample at every poll, end); as_row() is the row's `mem`."""

    def __init__(self, min_avail_kb, peak_limit_kb):
        self.min_avail_kb = min_avail_kb
        self.peak_limit_kb = peak_limit_kb
        self.avail_start_kb = None
        self.avail_end_kb = None
        self.avail_min_kb = None
        self.peak_rss_kb = None
        self.group_peak_kb = 0
        self.polls = 0
        self.batch_rss_kb = None
        self.leftover = []
        self.shm_new = []
        self._shm_start = set()

    def _seen(self, avail_kb):
        if avail_kb is not None and (self.avail_min_kb is None or avail_kb < self.avail_min_kb):
            self.avail_min_kb = avail_kb

    def start(self, avail_kb, shm=()):
        self.avail_start_kb = avail_kb
        self._shm_start = set(shm)
        self._seen(avail_kb)

    def sample(self, avail_kb, group_kb):
        self.polls += 1
        self.group_peak_kb = max(self.group_peak_kb, group_kb)
        self._seen(avail_kb)

    def end(self, avail_kb, peak_rss_kb, leftover=(), shm=(), batch_rss_kb=None):
        self.avail_end_kb = avail_kb
        self.peak_rss_kb = peak_rss_kb
        self.leftover = [{'pid': p['pid'], 'comm': p['comm'], 'rss_kb': p['rss_kb']} for p in leftover]
        self.shm_new = sorted(set(shm) - self._shm_start)
        self.batch_rss_kb = batch_rss_kb
        self._seen(avail_kb)

    def over(self):
        return max(self.peak_rss_kb or 0, self.group_peak_kb) > self.peak_limit_kb

    def low(self):
        return low_memory(self.avail_min_kb, self.min_avail_kb)

    def as_row(self):
        return {'avail_start_kb': self.avail_start_kb, 'avail_end_kb': self.avail_end_kb,
                'avail_min_kb': self.avail_min_kb, 'peak_rss_kb': self.peak_rss_kb,
                'group_peak_kb': self.group_peak_kb, 'polls': self.polls,
                'batch_rss_kb': self.batch_rss_kb, 'leftover': self.leftover,
                'shm_new': self.shm_new, 'min_avail_limit_kb': self.min_avail_kb,
                'peak_limit_kb': self.peak_limit_kb, 'peak_over_limit': self.over()}

    def end_lines(self, label):
        """The log lines for the end of the episode."""
        lines = ['mem %s end: MemAvailable %s (lowest %s), peak RSS %s, process group peak %s%s'
                 % (label, fmt_gb(self.avail_end_kb), fmt_gb(self.avail_min_kb),
                    fmt_gb(self.peak_rss_kb), fmt_gb(self.group_peak_kb),
                    ', OVER %.0f GB (report it)' % (self.peak_limit_kb / KB_PER_GB) if self.over() else '')]
        if self.leftover:
            lines.append('mem %s LEFTOVER, ended with the episode (its own process group): %s' % (
                label, ', '.join('pid %d %s %s' % (p['pid'], p['comm'], fmt_gb(p['rss_kb']))
                                 for p in self.leftover)))
        if self.shm_new:
            lines.append('mem %s NEW in /dev/shm during the episode: %s' % (label, self.shm_new))
        return lines


def row_fields(mem):
    """What an episode row takes from the episode's record: `mem` and the flag `peak_over_6gb`."""
    return {'mem': mem, 'peak_over_6gb': bool((mem or {}).get('peak_over_limit'))}


def summarize(rows):
    """The batch's memory lines from the rows it wrote in this run (each with a `mem`)."""
    ms = [(r, r['mem']) for r in rows if r.get('mem')]
    if not ms:
        return ['memory: no episode ran in this batch']

    def vals(key):
        return [m[key] for _, m in ms if m.get(key) is not None]

    lo = lambda key: (min(vals(key)) if vals(key) else None)       # noqa: E731
    hi = lambda key: (max(vals(key)) if vals(key) else None)       # noqa: E731
    lines = ['memory: %d episodes; lowest MemAvailable %s (any reading), at an episode end %s; '
             'highest single-process peak RSS %s, highest group sum %s; batch process RSS %s to %s'
             % (len(ms), fmt_gb(lo('avail_min_kb')), fmt_gb(lo('avail_end_kb')), fmt_gb(hi('peak_rss_kb')),
                fmt_gb(hi('group_peak_kb')), fmt_gb(lo('batch_rss_kb')), fmt_gb(hi('batch_rss_kb')))]
    for r, m in ms:
        if r.get('peak_over_6gb'):
            lines.append('memory: OVER the peak limit: seed %s arm %s, peak RSS %s, group %s'
                         % (r.get('seed'), r.get('arm'), fmt_gb(m.get('peak_rss_kb')), fmt_gb(m.get('group_peak_kb'))))
        if m.get('leftover'):
            lines.append('memory: seed %s arm %s left %d process(es) in its group (ended): %s'
                         % (r.get('seed'), r.get('arm'), len(m['leftover']), m['leftover']))
        if m.get('shm_new'):
            lines.append('memory: seed %s arm %s: new in /dev/shm: %s' % (r.get('seed'), r.get('arm'), m['shm_new']))
    return lines


# ---- Linux only: waiting for a child, reaping it, ending its group ------------------------------

def wait_exit(pid, timeout):
    """True once child pid has exited (it stays unreaped, so reap() can still read its resource
    usage); False after timeout seconds."""
    end = time.monotonic() + timeout
    delay = 0.001
    while True:
        if os.waitid(os.P_PID, pid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is not None:
            return True
        left = end - time.monotonic()
        if left <= 0:
            return False
        time.sleep(min(delay, left))
        delay = min(delay * 2, 0.05)


def reap(proc):
    """Reap the exited Popen child with os.wait4: (returncode, ru_maxrss in kB).  The returncode
    is what Popen.wait() would give (the exit code, or minus the signal number).  ru_maxrss is the
    biggest resident set of the child or of any descendant it waited for: the number
    /usr/bin/time -v prints as "Maximum resident set size", so no `time` binary is needed.
    proc.returncode is set, so Popen does not wait for the child again."""
    _, status, ru = os.wait4(proc.pid, 0)
    rc = -os.WTERMSIG(status) if os.WIFSIGNALED(status) else os.WEXITSTATUS(status)
    proc.returncode = rc
    return rc, ru.ru_maxrss


def kill_and_reap(proc, grace=15):
    """For the error paths (Ctrl-C, SIGTERM or SIGHUP to the batch, an exception): end our own
    child's process group, SIGTERM first and SIGKILL after `grace` s, and reap the child, so
    that an episode never outlives the batch and its lock.  Never raises."""
    try:
        for sig, wait in ((signal.SIGTERM, grace), (signal.SIGKILL, 60)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
            if wait_exit(proc.pid, wait):
                break
        reap(proc)
        try:
            os.killpg(proc.pid, signal.SIGKILL)      # what the leader left behind, if anything
        except ProcessLookupError:
            pass
    except Exception:
        pass


def end_leftovers(pgid, grace=5):
    """After the episode's leader was reaped: the processes of its group that are still alive
    (zombies hold no memory and do not count) are listed and then ended, SIGTERM first and SIGKILL
    after `grace` s; our own child's group only.  Returns the list found (empty: the group is gone)."""
    found = alive(scan_group(pgid))
    if not found:
        return []
    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        return found
    end = time.monotonic() + grace
    while time.monotonic() < end:
        if not alive(scan_group(pgid)):
            return found
        time.sleep(0.2)
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        return found
    end = time.monotonic() + 3             # let them die, so that MemAvailable is read after they are gone
    while time.monotonic() < end and alive(scan_group(pgid)):
        time.sleep(0.1)
    return found
