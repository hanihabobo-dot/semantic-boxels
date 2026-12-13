#!/usr/bin/env python3
"""The arms on the same seeds of `run boxels`, under the pipeline lock (or,
in a cluster job, without it): ours, ours on the uniform grid, and the TAMPURA
planner on our table (card C2, and since the meeting of 4 Dec 2026 the merged
table of the paper's eval plan, E2; the rules are
tracks/paper_jobs/C2_DECLARATION.md, sections 5 and 6).  Run it inside WSL
with any python3 (standard library only):

  python3 tampura_on_sb/batch.py --out /root/c2glue_runs/dev1 --seeds 3,197 \
      --sb-snapshot /root/c2glue_snap/<commit> --glue /root/c2glue_snap/<commit>

Per seed, one after another (the machine is shared, the lock is exclusive),
every arm of --arms (default S,T; the merged table: S,U,T) before the next
seed starts:
  S  our arm, the command `run boxels -Seed N -Headless` prints, with the
     snapshot's path: test_full_pipeline.py --no-gui --scene random-pairs
     --seed N --goal holding --n-occluders 2 --look boxel --eye arm
     --interior-regions on --hide-from arm, arm O's venv, PYTHONHASHSEED=0.
     The harness adds PYTHONDONTWRITEBYTECODE=1 (nothing is written into the
     snapshot, so every episode compiles its modules inside its wall time)
     and PYTHONUNBUFFERED=1 (the console shows `Target:` when it is printed).
     It runs first on every seed, because its console names the target it
     drew, and that object is TAMPURA's "dice" for the seed.
     It runs IN the snapshot (cwd = the checkout, as under the launcher): the
     pipeline writes its run folder relative to its working directory.  What
     it writes there (logs/, temp/, statistics/, boxel_data.json, all
     gitignored) is moved into the episode's run directory before the lock is
     released, so nothing stays in the snapshot.  That includes PDDLStream's
     stream statistics (statistics/py3/boxel-streams.pkl), which a solve loads
     from its working directory and writes back: every episode of our arm
     starts without that file, so no episode plans with the measured times of
     the ones before it (the project's bug TB-24).  A statistics folder found
     in the snapshot before an episode is moved aside and the row says so.
  U  our arm on the uniform free-space grid: arm S's command, environment,
     snapshot and handling, with `--baseline uniform` added (the driver's
     uniform-grid baseline: object and shadow boxels and the planner as in S,
     free space a fixed lattice).  It runs after S on the seed and draws its
     own target with the same driver; its row says whether that is the object
     S named (`target_matches_S`), and the tables void the seed's U pairs when
     it is not.
  --sb-extra-args (a string, split on spaces) is added to the commands of S
  and U alike, after the table flags (for example the pick fix the final
  evals run with), and written into every row.  The grid flags are refused
  there (they would change S too).
  T  the TAMPURA planner on our scene: tampura_on_sb/run_planner.py in arm T's
     venv with find_dice.yml unchanged, --task find_dice_sb, --sb-setup c2
     (Hani's picks, sb_env.SETUPS), --sb-target the object S drew.

Each episode takes the lock (fcntl.flock on /root/sb_pipeline.lock, the same
lock `flock` uses, queued for like the other threads' runs) for its own run
only, runs at nice 10, and starts only if no pipeline process is alive that
does not hold the lock (a run started by hand without it: it comes first),
under a wall cap (default 1800 s; over the cap is a failure of that arm, also
when its record was already written).  After each episode the lock stays free
for 10 s before this batch queues for it again.  A run directory per episode,
named s<seed>_headless_<stamp>_<arm> (a name tools/prune_runs.ps1 knows),
holds its console and its records; one row per episode goes to
OUT/results.jsonl the moment the episode ends, with the load average at its
start and end.

One result per seed and arm: the first attempt.  A crash or a hang is a
failure of that arm and is never run again (Hani's rule; no rerun counts).  A
process that dies after it wrote its result record keeps that result.  A rerun
of the batch skips the episodes results.jsonl already holds, crashed ones
included.

An episode that was running when the batch itself was stopped (SIGTERM, SIGHUP,
Ctrl-C, a kill, a shutdown) is a first attempt too.  It gets a row with status
`interrupted`: at once when the batch can still write, else at the next start
of the batch, which looks for a run directory of the seed and arm that holds a
console (the episode's process was started) and has no row.  It is never run
again.  The tables take its pair out of the counts and list it; whether it
counts is Hani's call.  A run directory without a console is an episode that
never started (the batch was stopped while it queued for the lock, or memory
was low): that seed and arm runs at the next start, as its first attempt.

Memory (rule 16 of the dev tracks, Hani 2026-11-07: no memory build-up in any run;
memguard.py has the record's fields).  Every episode is its own child in its own process
group and ends at its end; the batch keeps only the row dicts.  Once the lock is held,
MemAvailable (/proc/meminfo) is read: under --min-avail-gb (default 4) nothing starts, the lock
is released, and the batch exits with the line STOPPED_LOW_MEMORY and code 4.  While the episode
runs, every 2 s poll reads MemAvailable and the summed VmRSS of its process group; at its end the
child is reaped with os.wait4 (its own peak RSS, the number /usr/bin/time -v prints, so no `time`
binary is needed), any process of its group still alive is ended and recorded, and MemAvailable is
read again.  The row carries `mem` (kB) and the flag `peak_over_6gb` (a peak over --peak-report-gb,
default 6); the log has a line at each episode's start and end.  MemAvailable under the limit at
any reading of an episode stops the batch after that episode's row is written.  SIGTERM or SIGHUP
to the batch ends the running episode's process group and releases the lock before it exits (kill
the batch by its own pid only, and never with SIGKILL, which would leave its episode running
without the lock).  At its end the batch prints the memory summary, the processes of its own left
(none expected) and the new /dev/shm names (reported, never deleted).

The target: arm T takes the object arm S named (its `Target:` line).  If no S
episode of the seed named one, the snapshot's own driver runs up to its draw
(suffix _D, ended at the first 2 s poll after its console prints `Target:`: a
set-up-only pass that writes no row) and the row says target_source =
'derived from the SB setup'; only if that fails too does the glue's own
default (its replica of SB's draw, `sb_scene.sb_draw`) apply.  Every T row
also carries the replica draw (`target_matches_replica`).  The replica draws
among the targets the scene generator hid, our driver among the targets its
ray check and its first image call hidden, so the two can name different
objects on a scene with two hidden targets; the tables list such seeds and
void the pair only when the target did not come from our own driver.

PDDLStream: our pipeline looks for it beside its checkout (../pddlstream_lib)
or where PDDLSTREAM_PATH points.  A snapshot has no such sibling, so the batch
names the library itself (--pddlstream-lib, else PDDLSTREAM_PATH, else the
snapshot's sibling), hands it to our arm as PDDLSTREAM_PATH and writes it into
every row.  Before the first episode the batch checks that the interpreters,
the drivers, the config and that library are in place, and, when it adds to
`run boxels`'s command (arm U, --sb-extra-args), that the snapshot's own
argument parser takes our arms' commands; it refuses to start otherwise: a
missing piece or an unknown argument would end every episode as a crash, and
a crash is a counted failure of its arm.

Environment overrides (the cluster snapshot has other places): SB_PIPELINE_LOCK,
TAMPURA_WORK, SB_ARM_O_PYTHON, PDDLSTREAM_PATH.
"""
import argparse
import fcntl
import glob
import importlib.util
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import time
from datetime import datetime

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:       # `python3 -I` does not put the script's own directory on sys.path
    sys.path.insert(0, _HERE)
import memguard  # noqa: E402

# The laptop's places; the environment overrides them (the glue modules
# themselves carry no absolute path, so a cluster snapshot runs the same).
LOCK = os.environ.get('SB_PIPELINE_LOCK', '/root/sb_pipeline.lock')
# flock is not FIFO: a batch that released the lock and re-queued in the same
# millisecond would win it again and again against other threads' waiting jobs.
# After it let go of the lock it does not queue again for this long, so the
# waiters the unlock woke take it first; its next episode then queues behind
# them (the Paper coordinator's rule of 27 Nov 2026: 10 s).  The pause is taken
# before the next queueing, not after the release: the episode's row is written
# first, so a batch stopped in the pause has lost no result.
LOCK_YIELD_S = 10
NICE = ['nice', '-n', '10']     # every episode of either arm (C2_DECLARATION.md section 5)
TW = os.environ.get('TAMPURA_WORK', '/root/tampura-work')
PY_O = os.environ.get('SB_ARM_O_PYTHON', '/root/armO-venvA/bin/python')
PY_T = TW + '/.venv/bin/python'
CONFIG = TW + '/tampura_environments/env_configs/find_dice.yml'
TARGET_RE = re.compile(r'^\s*Target: (\w+)', re.M)
# What `run boxels` adds to the pipeline's command for the paper's table (run.ps1:
# the look from a boxel, the arm camera, interior regions on, the targets hidden
# from the arm camera's start view).
SB_TABLE_FLAGS = ['--look', 'boxel', '--eye', 'arm', '--interior-regions', 'on',
                  '--hide-from', 'arm']
# Our pipeline's arms and what each adds to the command: S as `run boxels` runs it, U on the
# driver's uniform free-space grid, G on the same grid over the whole workspace (Hani 8 Dec),
# C on the grid of cells only (Hani 9 Dec; its cell size, when not the automatic one, is
# --grid-cell-cm in --sb-extra-args of a batch that runs arm C alone, and so is its group
# look, --grid-look group, Hani 11 Dec).
# V (Hani 12 Dec 2026) is voxbox: C with its cells merged into boxels before every plan call
# (--grid-merge on, world/voxbox.py); it takes the cell size of --sb-extra-args as C does.
ARM_FLAGS = {'S': [], 'U': ['--baseline', 'uniform'],
             'G': ['--baseline', 'uniform', '--grid-scope', 'all'],
             'C': ['--baseline', 'uniform', '--grid-scope', 'cells'],
             'V': ['--baseline', 'uniform', '--grid-scope', 'cells', '--grid-merge', 'on']}
OUR_ARMS = tuple(ARM_FLAGS)
ARMS = OUR_ARMS + ('T',)        # the run order on a seed: S names the target, U and T come after
# The driver's grid choices (pipeline_args.py): in --sb-extra-args they would set arm S's grid as
# well as U's, so they are refused there.
GRID_FLAGS = ('--baseline', '--grid-scope', '--uniform-cell-size', '--min-boxel-size',
              '--grid-merge')
# Parses an argument list with the snapshot's own parser, the driver's first step
# (pipeline_args.parse_pipeline_args): exit 0 when the driver takes it, else argparse's exit 2.
PARSE_CHECK = ('import sys; sys.path.insert(0, sys.argv[1]); import pipeline_args; '
               'pipeline_args.parse_pipeline_args(sys.argv[2:])')
# The block count a seed draws under --occluders, by the snapshot's own rule
# (world_scenes.occluder_count): both arms build it, and a row whose run
# wrote no record still carries it.
OCCLUDER_COUNT = ('import sys; sys.path.insert(0, sys.argv[1]); '
                  'from world.world_scenes import occluder_count; '
                  'print(occluder_count(sys.argv[2], int(sys.argv[3])))')


def occluders_drawn(a, seed):
    """The block count of `seed` under `--occluders` (None when it cannot be read)."""
    if not a.sb_snapshot:
        return None
    try:
        out = subprocess.run([PY_O, '-I', '-B', '-c', OCCLUDER_COUNT, a.sb_snapshot,
                              str(a.occluders), str(seed)],
                             capture_output=True, text=True, timeout=120)
        return int(out.stdout.strip()) if out.returncode == 0 else None
    except Exception:      # a record field only: never stops the batch (the run's own record has the count)
        return None
# What the pipeline writes relative to its working directory (the checkout
# it runs in; all four are gitignored there), moved into the run directory.
SB_OUTPUTS = ('logs', 'temp', 'boxel_data.json', 'statistics')
STATS = 'statistics'            # PDDLStream's stream statistics, loaded from the cwd by every solve (TB-24)
INTERRUPTED = 'interrupted'     # the status of a first attempt the batch was stopped in
_released_at = [None]           # when this batch last let go of the lock (see LOCK_YIELD_S)


def log(*a):
    print(datetime.now().strftime('%H:%M:%S'), *a, flush=True)


def parse_seeds(s):
    out = []
    for part in str(s).split(','):
        part = part.strip()
        if '-' in part:
            a, b = part.split('-')
            out.extend(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def foreign_pipelines(glue):
    """Pipeline processes alive now (tools/run_procs.sh list; the lock queue's
    waiting `flock` processes are not python and are not listed)."""
    script = os.path.join(glue, 'tools', 'run_procs.sh')
    with open(script, 'rb') as f:
        text = f.read().replace(b'\r', b'')
    out = subprocess.run(['bash', '-s', '--', 'list'], input=text, capture_output=True)
    return out.stdout.decode(errors='replace').strip()


def loadavg():
    """The machine's 1, 5 and 15 minute load averages (other threads' runs do not
    all take the lock, so the wall time of an episode depends on them)."""
    try:
        with open('/proc/loadavg') as f:
            return [float(x) for x in f.read().split()[:3]]
    except OSError:
        return None


def load_rows(path):
    """{(arm, seed): row} of a results file: the first row of a pair is its result (the batch
    writes one; analysis.load reads a hand-joined file the same way)."""
    rows = {}
    if os.path.isfile(path):
        with open(path, encoding='utf-8') as f:
            for line in f:
                if line.strip():
                    r = json.loads(line)
                    rows.setdefault((r['arm'], r['seed']), r)
    return rows


def append_row(path, row):
    with open(path, 'a', encoding='utf-8') as f:
        f.write(json.dumps(row) + '\n')


def world_counts_module(snapshot):
    """world/world_counts.py of the snapshot, loaded by its path (it imports no
    simulator; `import world` would run the package's own imports)."""
    path = os.path.join(snapshot, 'world', 'world_counts.py')
    spec = importlib.util.spec_from_file_location('sb_world_counts', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def acquire_lock(a):
    """Take the lock, then check that no pipeline process without it is alive;
    returns (fd, waited_s).  The lock is queued for first, like every other
    thread's run does: polling for a quiet machine before queueing starves
    behind runs that follow one another (the first S episode waited 44 min).
    While we hold the lock every pipeline process that is alive holds none
    (a run started by hand without it): it comes first, so the lock is
    released and the check repeated every 20 s, for at most wait_max s.
    Before queueing, the rest of LOCK_YIELD_S since this batch's last release
    is waited out.  With --no-lock (a cluster batch job: one episode at a time
    per node by construction) nothing is waited for and there is no fd."""
    if a.no_lock:
        return None, 0.0
    if _released_at[0] is not None:
        rest = LOCK_YIELD_S - (time.time() - _released_at[0])
        if rest > 0:
            time.sleep(rest)
    t_wait = time.time()
    t_busy = None
    fd = os.open(LOCK, os.O_RDWR | os.O_CREAT)
    while True:
        fcntl.flock(fd, fcntl.LOCK_EX)
        busy = foreign_pipelines(a.glue)
        if not busy:
            return fd, time.time() - t_wait
        fcntl.flock(fd, fcntl.LOCK_UN)
        t_busy = t_busy or time.time()
        if time.time() - t_busy > a.wait_max:
            os.close(fd)
            raise SystemExit('a pipeline run without the lock stayed alive for %d s: %s' % (a.wait_max, busy))
        log('waiting, a pipeline run without the lock is alive:', busy.splitlines()[0][:120])
        time.sleep(20)


def release_lock(fd):
    """Let go of the lock acquire_lock took (fd None: --no-lock, nothing is held)."""
    if fd is not None:
        fcntl.flock(fd, fcntl.LOCK_UN)
        os.close(fd)
        _released_at[0] = time.time()


def common_fields(a):
    """What every row carries: where it ran, on which code, which scene family."""
    return {'host': socket.gethostname(), 'slurm_job_id': os.environ.get('SLURM_JOB_ID'),
            'occluders': a.occluders, 'code': a.code, 'nice': 10, 'pddlstream_lib': pddlstream_lib(a),
            'sb_extra_args': sb_extra_args(a)}


def sb_extra_args(a):
    """What --sb-extra-args adds to the commands of arms S and U, as a list (empty without it)."""
    return str(getattr(a, 'sb_extra_args', None) or '').split()


def pddlstream_lib(a):
    """Where our arm finds PDDLStream: --pddlstream-lib, else PDDLSTREAM_PATH, else the
    snapshot's sibling pddlstream_lib (the pipeline's own default, test_full_pipeline.py and
    planning/pddlstream_planner.py).  None without any of the three."""
    given = getattr(a, 'pddlstream_lib', None) or os.environ.get('PDDLSTREAM_PATH')
    if given:
        return os.path.abspath(given)
    if getattr(a, 'sb_snapshot', None):
        return os.path.abspath(os.path.join(a.sb_snapshot, '..', 'pddlstream_lib'))
    return None


def preflight(a, arms):
    """What has to be in place before the first episode, as a list of what is missing or refused
    (empty: go).  Without it a missing interpreter or library, or an argument our driver does not
    know (driver_refuses), ends every episode as a crash, and a crash is a counted failure of its
    arm."""
    missing = []

    def need(path, what):
        if not path or not os.path.exists(path):
            missing.append('%s: %s' % (what, path))

    for arm in OUR_ARMS:
        if arm in arms and not a.sb_snapshot:
            missing.append('--sb-snapshot (arm %s runs in it)' % arm)
    if a.sb_snapshot:           # arms S and U, and the set-up-only pass that names a target for arm T
        need(PY_O, "our arm's interpreter (SB_ARM_O_PYTHON)")
        need(os.path.join(a.sb_snapshot, 'test_full_pipeline.py'), "our pipeline's driver")
        lib = pddlstream_lib(a)
        need(lib and os.path.join(lib, 'pddlstream', 'algorithms', 'meta.py'),
             'PDDLStream (--pddlstream-lib, PDDLSTREAM_PATH or the snapshot\'s sibling pddlstream_lib)')
        if os.path.exists(PY_O) and os.path.isfile(os.path.join(a.sb_snapshot, 'test_full_pipeline.py')):
            missing.extend(driver_refuses(a, arms))
    if 'T' in arms:
        need(PY_T, "the TAMPURA planner's interpreter (TAMPURA_WORK)")
        need(CONFIG, 'find_dice.yml')
        need(os.path.join(a.glue, 'tampura_on_sb', 'run_planner.py'), "the glue's driver (--glue)")
    return missing


def driver_refuses(a, arms):
    """Our arms' commands that the snapshot's own argument parser refuses, as a list of what is
    wrong (empty: it takes them all).  An argument the driver does not know ends every episode of
    that arm in argparse, before its timing summary, and each such episode is a counted crash, so
    the batch does not start.  Asked only when the batch adds to `run boxels`'s command (arm U's
    grid, --sb-extra-args); S's command also serves the set-up-only pass that names arm T's
    target."""
    ours = [arm for arm in OUR_ARMS if arm in arms or (arm == 'S' and 'T' in arms)]
    if not (sb_extra_args(a) or 'U' in ours or 'G' in ours or 'C' in ours or 'V' in ours):
        return []
    seed = (parse_seeds(getattr(a, 'seeds', None) or '0') or [0])[0]
    driver = os.path.join(a.sb_snapshot, 'test_full_pipeline.py')
    refused = []
    for arm in ours:
        cmd, env = sb_command(a, seed, arm)
        argv = cmd[cmd.index(driver) + 1:]
        out = subprocess.run([PY_O, '-I', '-B', '-c', PARSE_CHECK, a.sb_snapshot] + argv, env=env,
                             capture_output=True, text=True, timeout=120)
        if out.returncode != 0:
            tail = (out.stderr or out.stdout or '').strip().splitlines()
            refused.append("arm %s: the snapshot's driver refuses its arguments (%s): %s"
                           % (arm, ' '.join(argv), tail[-1] if tail else 'exit code %d' % out.returncode))
    return refused


def watch(proc, console, cap, stop_at, em):
    """Wait for the episode's process.  Every 2 s: sample memory (em), and end the process
    (SIGTERM to its process group, SIGKILL after 15 s) when the console shows stop_at or the cap
    is over.  Returns None when it ended by itself, else -2 (stopped at stop_at) or -1 (the cap).
    The child is not reaped here: memguard.reap does that next, for its resource usage."""
    deadline = time.time() + cap
    while True:
        if memguard.wait_exit(proc.pid, 2):
            return None
        em.sample(memguard.mem_available_kb(), memguard.rss_sum_kb(memguard.scan_group(proc.pid)))
        stopped = False
        if stop_at is not None:
            with open(console, errors='replace') as rf:
                stopped = stop_at.search(rf.read()) is not None
        if stopped or time.time() > deadline:
            try:
                os.killpg(proc.pid, signal.SIGTERM)       # our own child's group only
                if not memguard.wait_exit(proc.pid, 15):
                    os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:                    # it ended on its own just now
                pass
            return -2 if stopped else -1


def run_under_lock(a, cmd, cwd, env, console, cap, stop_at=None, pre=None, post=None,
                   mem=None, label=''):
    """Wait for no other pipeline process, take the lock, run cmd under the
    cap (and, with stop_at, a compiled regex, only until the console shows it);
    pre() runs once the lock is held, post() after the process ended and before
    the lock is released; returns (rc, wall_s, timed_out, waited_s, loadavg).

    Memory (rule 16, memguard.py): once the lock is held MemAvailable is read, and under the
    limit nothing starts: the lock is released and memguard.LowMemory is raised.  While the episode
    runs, every poll samples MemAvailable and its process group's summed VmRSS; at its end the
    child is reaped with os.wait4 (its own peak RSS), any process of its group still alive is
    ended and recorded, and MemAvailable is read again.  mem, a dict the caller gives, is filled
    with the episode's record (it becomes the row's `mem`); label names the episode in the log."""
    fd, waited = acquire_lock(a)
    em = memguard.EpisodeMem(memguard.limit_kb(a, 'min_avail_gb', memguard.MIN_AVAIL_GB),
                             memguard.limit_kb(a, 'peak_report_gb', memguard.PEAK_REPORT_GB))
    em.start(memguard.mem_available_kb(), memguard.shm_names())
    log('mem', label, 'start: MemAvailable', memguard.fmt_gb(em.avail_start_kb),
        '(limit %s)' % memguard.fmt_gb(em.min_avail_kb))
    if memguard.low_memory(em.avail_start_kb, em.min_avail_kb):
        release_lock(fd)                      # nothing starts; the lock goes to the next job
        if mem is not None:
            mem.update(em.as_row())
        raise memguard.LowMemory('start', em.avail_start_kb, em.min_avail_kb, label)
    t0 = time.time()
    killed_rc = None
    load = {'start': loadavg()}
    try:
        if pre is not None:
            pre()
        with open(console, 'w') as cf:
            proc = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=cf, stderr=subprocess.STDOUT,
                                    start_new_session=True)
            try:
                killed_rc = watch(proc, console, cap, stop_at, em)
            except BaseException:             # Ctrl-C, SIGTERM or SIGHUP to the batch (SystemExit),
                memguard.kill_and_reap(proc)  # an error: the episode never outlives the batch and its lock
                raise
            rc, peak_kb = memguard.reap(proc)
        if killed_rc is not None:
            rc = killed_rc
        left = memguard.end_leftovers(proc.pid)
        em.end(memguard.mem_available_kb(), peak_kb, left, memguard.shm_names(), memguard.self_rss_kb())
        if mem is not None:
            mem.update(em.as_row())
        for line in em.end_lines(label):
            log(line)
    finally:
        wall = time.time() - t0
        load['end'] = loadavg()
        try:
            if post is not None:
                post()
        finally:
            release_lock(fd)                   # the pause before the next queueing: acquire_lock
    return rc, wall, killed_rc == -1, waited, load


def object_spacing(a, seed):
    """The spacing of this seed's scene in m, or None for the scene's own 0.15.
    'gradient' (Hani 8 Dec 2026): 0.15 up to 5 blocks, 1 cm less for every
    block more, never below 0.09 (a block is at most 6 cm wide: blocks never
    touch).  A number: that spacing for every seed."""
    s = getattr(a, 'object_spacing', None)   # a namespace without the flag: the scene's own
    if not s:
        return None
    if s == 'gradient':
        n = occluders_drawn(a, seed)
        if n is None:
            raise SystemExit('--object-spacing gradient: the block count of seed %d is unknown' % seed)
        return round(max(0.09, 0.15 - 0.01 * max(0, n - 5)), 3)
    return float(s)


def sb_command(a, seed, arm='S'):
    """Our arm's command: what `run boxels -Seed N -Headless` prints, with the
    snapshot's path (and arm O's interpreter), at nice 10; arm U adds the uniform
    grid (ARM_FLAGS); both get --sb-extra-args at the end."""
    env = os.environ.copy()
    env['PYTHONHASHSEED'] = '0'
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    env['PYTHONUNBUFFERED'] = '1'      # the console shows `Target:` the moment it is printed
    if object_spacing(a, seed):        # Hani 8 Dec: crowded scenes, every arm the same spacing
        env['SB_OBJECT_SPACING'] = str(object_spacing(a, seed))
    if getattr(a, 'scene_scale', None):                # Hani 8 Dec: smaller blocks, every arm the same factor
        env['SB_SCENE_SCALE'] = str(getattr(a, 'scene_scale', None))
    if getattr(a, 'edge_margin', None) is not None:    # Hani 11 Dec: blocks spread over the whole table, every arm the same
        env['SB_EDGE_MARGIN'] = str(getattr(a, 'edge_margin', None))
    env.pop('SB_BLOCK_LAYOUT', None)                   # the batch alone sets the layout, never its shell (review D1)
    if getattr(a, 'block_layout', None):               # Hani 11 Dec: the damage layout, every arm of ours the same
        env['SB_BLOCK_LAYOUT'] = str(getattr(a, 'block_layout', None))
    lib = pddlstream_lib(a)
    if lib:
        env['PDDLSTREAM_PATH'] = lib    # a snapshot has no ../pddlstream_lib of its own
    if not a.sb_snapshot:
        raise SystemExit('--sb-snapshot is needed for arm S and for deriving a target')
    cmd = NICE + [PY_O, os.path.join(a.sb_snapshot, 'test_full_pipeline.py'), '--no-gui',
                  '--scene', 'random-pairs', '--seed', str(seed), '--goal', 'holding',
                  '--n-occluders', str(a.occluders)] + SB_TABLE_FLAGS + ARM_FLAGS[arm] + sb_extra_args(a)
    return cmd, env


def sb_state(root):
    """The snapshot's top-level names, the children of its logs/ and temp/
    and the modification time of its boxel_data.json: taken under the lock right
    before an arm S process starts."""
    top = set(os.listdir(root))
    sub = {}
    for n in ('logs', 'temp'):
        p = os.path.join(root, n)
        if n in top and os.path.isdir(p):
            sub[n] = set(os.listdir(p))
    bd = os.path.join(root, 'boxel_data.json')
    return {'top': top, 'sub': sub, 'bd_mtime': os.stat(bd).st_mtime if os.path.isfile(bd) else None}


def harvest_sb(root, dest, before):
    """Move what the process wrote into the snapshot (SB_OUTPUTS) into the
    run directory dest, so that nothing stays in the snapshot.  Returns the moved
    names and the unexpected new top-level names, which stay where they are."""
    moved, unexpected = [], []
    top = set(os.listdir(root))
    for n in sorted(top - before['top']):
        if n in SB_OUTPUTS:
            shutil.move(os.path.join(root, n), os.path.join(dest, n))
            moved.append(n)
        elif not n.startswith('.'):
            unexpected.append(n)
    for n in ('logs', 'temp'):         # there before the process: only its new children move
        p = os.path.join(root, n)
        if n in before['sub'] and os.path.isdir(p):
            for c in sorted(set(os.listdir(p)) - before['sub'][n]):
                os.makedirs(os.path.join(dest, n), exist_ok=True)
                shutil.move(os.path.join(p, c), os.path.join(dest, n, c))
                moved.append(n + '/' + c)
    bd = os.path.join(root, 'boxel_data.json')
    if ('boxel_data.json' in before['top'] and os.path.isfile(bd)
            and os.stat(bd).st_mtime > (before['bd_mtime'] or 0)):
        shutil.move(bd, os.path.join(dest, 'boxel_data.json'))
        moved.append('boxel_data.json')
    return moved, unexpected


def run_sb(a, seed, d, cap, stop_at=None, mem=None, label='', arm='S'):
    """Arm S's (or U's) command in the snapshot (cwd = the checkout), under the lock;
    its outputs are moved into run directory d before the lock is released.
    Returns (cmd, rc, wall_s, timed_out, waited_s, loadavg, harvest) with
    harvest = {'moved': [...], 'unexpected': [...], 'statistics_found_before': bool}; mem and
    label as in run_under_lock.  The process starts without PDDLStream's statistics folder: one
    that is in the snapshot when the lock is taken (left by a run outside this harness) is moved
    into d as statistics_found_before, and the harvest says so."""
    cmd, env = sb_command(a, seed, arm)
    st = {}

    def pre():
        carried = os.path.join(a.sb_snapshot, STATS)
        if os.path.lexists(carried):
            shutil.move(carried, os.path.join(d, 'statistics_found_before'))
            st['stats_before'] = True
        st['before'] = sb_state(a.sb_snapshot)

    def post():
        st['moved'], st['unexpected'] = harvest_sb(a.sb_snapshot, d, st['before'])

    rc, wall, timed_out, waited, load = run_under_lock(
        a, cmd, a.sb_snapshot, env, os.path.join(d, 'console.log'), cap, stop_at, pre, post,
        mem=mem, label=label)
    if st.get('unexpected'):
        log('WARNING: new entries in the snapshot, left in place:', st['unexpected'])
    if st.get('stats_before'):
        log('WARNING: a statistics folder of an earlier run was in the snapshot; moved aside, the '
            'episode started without it:', os.path.join(d, 'statistics_found_before'))
    return cmd, rc, wall, timed_out, waited, load, {'moved': st.get('moved'),
                                                    'unexpected': st.get('unexpected'),
                                                    'statistics_found_before': bool(st.get('stats_before'))}


def run_dir_of(a, seed, stamp, arm):
    """An episode's run directory: OUT/runs/s<seed>_headless_<stamp>_<arm> (arm D: the set-up-only
    pass that names a target)."""
    return os.path.join(a.out, 'runs', 's%d_headless_%s_%s' % (seed, stamp, arm))


def started_before(a, seed, arm):
    """The run directories of this seed and arm whose episode process was started (the console
    file is opened right before the process starts), oldest first.  One that has no row is a
    first attempt the batch was stopped in."""
    pattern = os.path.join(a.out, 'runs', 's%d_headless_*_%s' % (seed, arm))
    return sorted(d for d in glob.glob(pattern) if os.path.isfile(os.path.join(d, 'console.log')))


def own_record(arm, d):
    """What the episode itself had written into run directory d when it was stopped: our run's
    timing summary, or the TAMPURA planner's episode record.  None without one (the usual case:
    the process was ended mid-run)."""
    try:
        if arm in OUR_ARMS:
            runs = sorted(glob.glob(os.path.join(d, 'logs', 'run_*')))
            path = os.path.join(runs[-1], 'timing_summary.json') if runs else None
            if not path or not os.path.isfile(path):
                return None
            with open(path) as f:
                s = json.load(f)
            return {'success': bool(s.get('success')), 'exit_reason': s.get('exit_reason')}
        path = os.path.join(d, 'run', 'tampura_on_sb_episode.json')
        if not os.path.isfile(path):
            return None
        with open(path) as f:
            rec = json.load(f)
        return {'status': rec.get('status'), 'world_held': rec.get('world_held'),
                'tampura_reward': rec.get('tampura_reward')}
    except (OSError, ValueError, AttributeError):
        return None


def interrupted_row(a, arm, seed, d, why, target=None, target_source=None):
    """The row of a first attempt that was started in run directory d and has no result, because
    the batch was stopped while it ran (why says how that is known).  It is never run again; the
    tables take its pair out of the counts and list it.  Our arms' rows name the target their
    console printed, so the TAMPURA planner's episode of the seed can still take arm S's."""
    row = {'arm': arm, 'seed': seed, 'attempt': 0, 'run_dir': d, 'rc': None, 'wall_s': None,
           'timed_out': False, 'cap_s': a.cap, 'status': INTERRUPTED, 'success': False,
           'interrupted': why, 'own_record': own_record(arm, d), 'target': target}
    if arm in OUR_ARMS:
        try:
            with open(os.path.join(d, 'console.log'), errors='replace') as f:
                m = TARGET_RE.search(f.read())
            row['target'] = m.group(1) if m else None
        except OSError:
            pass
    else:
        row['target_source'] = target_source
        row['setup'] = getattr(a, 'setup', None)
    row.update(common_fields(a))
    return row


def derive_target(a, seed, stamp):
    """The target arm S draws for the seed, from the scene setup alone: the
    snapshot's own driver up to its draw (test_full_pipeline.py,
    `random.choice(hidden_targets_ordered)`), ended at the first 2 s poll after
    its console prints `Target:` (so up to 2 s of the episode run after the
    draw; its outputs go to this pass's own folder and no row is written).
    Used only when no S episode of the seed named its target.  None if even
    that prints no target (the setup itself fails)."""
    d = run_dir_of(a, seed, stamp, 'D')
    os.makedirs(d, exist_ok=True)
    console = os.path.join(d, 'console.log')
    cmd, rc, wall, timed_out, waited, load, _ = run_sb(
        a, seed, d, a.cap, stop_at=TARGET_RE, label='seed %d target derivation' % seed)
    with open(console, errors='replace') as f:
        m = TARGET_RE.search(f.read())
    log('seed', seed, 'target derived from the SB setup:', m.group(1) if m else None,
        '(wall %.0f s)' % wall)
    return m.group(1) if m else None


S_METRICS = ('wall_s', 'plan_calls', 'planning_s', 'exec_s', 'steps', 'moves', 'picks', 'places',
             'senses', 'observes', 'look_moves', 'outcome')
LOOK_ACTIONS = ('look', 'sense', 'observe')     # our pipeline's looking actions, old and new


def first_view(run_dir):
    """What our run saw at its first image, from its first eye record (eye.jsonl, line 1, the
    initial observation): every object's true position (our frame) and its pixels in that image,
    the camera's position and the arm's joints.  The tables compare it with the scene record of
    the TAMPURA planner's episode of the same seed.  None without such a record (a run that ended
    before its first image)."""
    path = os.path.join(run_dir, 'eye.jsonl') if run_dir else None
    if not path or not os.path.isfile(path):
        return None
    try:
        with open(path, errors='replace') as f:
            rec = json.loads(f.readline())
        return {'tag': rec.get('tag'),
                'camera_position': (rec.get('camera') or {}).get('position'),
                'q': (rec.get('robot') or {}).get('q'),
                'objects': {o['name']: {'pos': o.get('true_pos'), 'px': o.get('visible_px')}
                            for o in rec.get('objects') or []}}
    except (ValueError, KeyError, TypeError, AttributeError):
        return None


def ledger_steps(run_dir):
    """Our run's dispatched steps by action name, from its ledger (ledger.jsonl, kind 'step'),
    or None without a ledger.  The count is the ledger's own: on main a look is its own action
    `look` (--look boxel), which tools/episode_metrics.py's fixed list (sense, observe, moves to
    a view__look_ configuration) does not count.  A run ended at the wall cap has it too."""
    path = os.path.join(run_dir, 'ledger.jsonl') if run_dir else None
    if not path or not os.path.isfile(path):
        return None
    counts = {}
    with open(path, errors='replace') as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if isinstance(r, dict) and r.get('kind') == 'step':
                counts[str(r.get('action'))] = counts.get(str(r.get('action')), 0) + 1
    return counts


def episode_s(a, seed, stamp, arm='S', s_target=None):
    """Our arm: `run boxels -Seed N -Headless` with the snapshot's path (arm U: on the uniform
    grid).  For arm U, s_target is the object arm S named on the seed (None if no S row named
    one); the row says whether U drew the same (`target_matches_S`)."""
    d = run_dir_of(a, seed, stamp, arm)
    os.makedirs(d, exist_ok=True)
    # cwd is the snapshot, as under the launcher; logs/ etc. are moved into d afterwards.
    mem = {}
    cmd, rc, wall, timed_out, waited, load, harvest = run_sb(
        a, seed, d, a.cap, mem=mem, label='seed %d arm %s' % (seed, arm), arm=arm)
    row = {'arm': arm, 'seed': seed, 'attempt': 0, 'run_dir': d, 'rc': rc,
           'wall_s': round(wall, 3), 'lock_wait_s': round(waited, 1), 'timed_out': timed_out,
           'loadavg': load, 'cap_s': a.cap, 'cmd': ' '.join(cmd), 'scene': {'occluders': a.occluders, 'occluders_drawn': occluders_drawn(a, seed),
                     'object_spacing_m': round((object_spacing(a, seed) or 0.15) * (getattr(a, 'scene_scale', None) or 1.0), 4),
                     'scene_scale': getattr(a, 'scene_scale', None) or 1.0,
                     'edge_margin_m': 0.10 if getattr(a, 'edge_margin', None) is None else float(a.edge_margin),
                     'block_layout': getattr(a, 'block_layout', None) or 'uniform'},
           'harvest': harvest}
    text = ''
    runs = sorted(glob.glob(os.path.join(d, 'logs', 'run_*')))
    run_dir = runs[-1] if runs else None
    for p in [os.path.join(d, 'console.log')] + ([os.path.join(run_dir, 'console_debug.log')] if run_dir else []):
        if os.path.isfile(p):
            with open(p, errors='replace') as f:
                text += f.read()
    m = TARGET_RE.search(text)
    row['target'] = m.group(1) if m else None
    if arm in ('U', 'G', 'C', 'V'):
        row['target_S'] = s_target
        row['target_matches_S'] = (None if s_target is None or row['target'] is None
                                   else row['target'] == s_target)
    ts = os.path.join(run_dir, 'timing_summary.json') if run_dir else None
    s = None
    if ts and os.path.isfile(ts):
        try:
            with open(ts) as f:
                s = json.load(f)
        except ValueError:      # cut off by a process that died while writing it: not written
            row['summary_unreadable'] = True
    summary_written = s is not None
    if summary_written:
        row['success'] = bool(s.get('success'))
        row['exit_reason'] = s.get('exit_reason')
        row['plan_count'] = s.get('plan_count')
        row['planning_s'] = s.get('total_planning_time_s')
        row['merge_s'] = s.get('total_merge_time_s')    # voxbox's merge, outside planning_s (Hani 13 Dec 2026)
        row['status'] = 'success' if row['success'] else 'failure'
        rc_cfg = s.get('run_config') or {}
        first = (s.get('boxel_counts_per_replan') or [None])[0] or {}
        row['boxels'] = {
            # the partition the first planner call saw (taken right before it, after the reboxelize)
            'first_call': {'object': first.get('n_object_boxels'), 'shadow': first.get('n_shadow_boxels'),
                           'free_space': first.get('n_free_space_boxels')},
            # the registry when the summary was written: it depends on how far the episode got
            'at_end': {'object': s.get('n_object_boxels'), 'shadow': s.get('n_shadow_boxels'),
                       'free_space': s.get('n_free_space_boxels')},
            # the driver records the facts of its last planner call only (the first call's on a run
            # with one plan call)
            'facts_last_call': s.get('n_init_state_facts'),
            'facts_last_call_by_predicate': s.get('n_facts_by_predicate'),
            'effective_min_boxel_size': rc_cfg.get('effective_min_boxel_size')}
        row['baseline'] = rc_cfg.get('baseline')     # the driver's own record of the grid it ran
        sys.path.insert(0, os.path.join(a.sb_snapshot, 'tools'))
        try:
            import episode_metrics
            mm = episode_metrics.metrics(run_dir)
            row['metrics'] = {k: mm.get(k) for k in S_METRICS}
        except Exception as e:      # the record stays without the metrics
            row['metrics_error'] = repr(e)
    else:
        row['status'] = 'cap' if timed_out else 'crashed'
        row['success'] = False
        if not timed_out:       # the console's end names the cause (analysis.py classifies it)
            with open(os.path.join(d, 'console.log'), errors='replace') as f:
                row['crash'] = f.read()[-800:]
    if timed_out:
        row['status'] = 'cap'
        row['success'] = False
        row['record_written_before_cap'] = summary_written
    # every look is one action on both sides (C2_DECLARATION.md section 6)
    row['first_view'] = first_view(run_dir)
    row['steps_by_action'] = ledger_steps(run_dir)
    row['looks'] = (None if row['steps_by_action'] is None
                    else sum(row['steps_by_action'].get(k, 0) for k in LOOK_ACTIONS))
    # drops, collisions, clean and partial success (tracks rule 18; Hani 2026-12-01),
    # read by the snapshot's own reader, under this row's verdict
    try:
        row.update(world_counts_module(a.sb_snapshot).from_run_dir(run_dir, success=row['success']))
    except Exception as e:
        row['world_counts_error'] = repr(e)
    row.update(common_fields(a))
    row.update(memguard.row_fields(mem))
    return row


def t_command(a, d, seed, target):
    """Arm T's command and environment for one episode in run directory d, at nice 10."""
    env = os.environ.copy()
    env['PATH'] = TW + '/.venv/bin' + os.pathsep + env.get('PATH', '')
    env['VIRTUAL_ENV'] = TW + '/.venv'
    env['PYTHONPATH'] = a.glue
    env['PYTHONHASHSEED'] = '0'
    if object_spacing(a, seed):        # Hani 8 Dec: the same spacing as our arms (sb_env builds our scene)
        env['SB_OBJECT_SPACING'] = str(object_spacing(a, seed))
    if getattr(a, 'scene_scale', None):                # Hani 8 Dec: the same factor as our arms
        env['SB_SCENE_SCALE'] = str(getattr(a, 'scene_scale', None))
    if getattr(a, 'edge_margin', None) is not None:    # Hani 11 Dec: the same window as our arms
        env['SB_EDGE_MARGIN'] = str(getattr(a, 'edge_margin', None))
    env.pop('SB_BLOCK_LAYOUT', None)   # arm T never builds the damage layout (refused above; review D1)
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    env.pop('PYTHONHOME', None)
    cmd = NICE + [PY_T, '-u', os.path.join(a.glue, 'tampura_on_sb', 'run_planner.py'),
                  '--config', CONFIG, '--task', 'find_dice_sb', '--global-seed', str(seed),
                  '--sb-seed', str(seed), '--sb-occluders', str(a.occluders),
                  '--save-dir', os.path.join(d, 'run')]
    if a.setup != 'none':
        cmd += ['--sb-setup', a.setup]
    else:
        cmd += ['--sb-camera', a.camera]
    if target:
        cmd += ['--sb-target', target]
    return cmd, env


T_RECORD_KEYS = ('tampura_reward', 'world_held', 'arm_at_home_world', 'world_held_and_home',
                 'n_actions_executed', 't_first_reward', 'loop_s_at_first_reward',
                 'planning_s_at_first_reward', 'max_steps', 'loop_s', 'planning_s', 'actions',
                 'looks', 'world_held_detail', 'setup_s', 'wall_s_in_process')


def episode_t(a, seed, stamp, target, target_source):
    """The TAMPURA planner on our scene (the glue's driver), arm T's venv, find_dice.yml as is."""
    d = run_dir_of(a, seed, stamp, 'T')
    os.makedirs(d, exist_ok=True)
    cmd, env = t_command(a, d, seed, target)
    mem = {}
    # cwd is the run directory: TAMPURA writes temp/ relative to it, never into its tree
    rc, wall, timed_out, waited, load = run_under_lock(
        a, cmd, d, env, os.path.join(d, 'console.log'), a.cap, mem=mem, label='seed %d arm T' % seed)
    row = {'arm': 'T', 'seed': seed, 'attempt': 0, 'run_dir': d, 'rc': rc,
           'wall_s': round(wall, 3), 'lock_wait_s': round(waited, 1), 'timed_out': timed_out,
           'loadavg': load, 'cap_s': a.cap, 'cmd': ' '.join(cmd), 'target': target,
           'target_source': target_source, 'setup': a.setup}
    rec_path = os.path.join(d, 'run', 'tampura_on_sb_episode.json')
    rec = None
    if os.path.isfile(rec_path):
        try:
            with open(rec_path) as f:
                rec = json.load(f)
        except ValueError:      # cut off by a process that died while writing it: not written
            row['record_unreadable'] = True
    record_done = bool(rec and rec.get('status') == 'done')
    if record_done:         # also when the process died after writing it (rc != 0)
        row.update({k: rec.get(k) for k in T_RECORD_KEYS})
        row['success'] = bool(rec.get('world_held'))
        row['status'] = 'success' if row['success'] else 'failure'
        row['scene'] = rec.get('scene')
        row['setup_resolved'] = rec.get('setup')
    else:
        row['status'] = 'cap' if timed_out else 'crashed'
        row['success'] = False
        row['scene'] = (rec or {}).get('scene')
        row['setup_resolved'] = (rec or {}).get('setup')
        row['crash'] = (rec or {}).get('crash')
        if not row['crash'] and not timed_out:
            with open(os.path.join(d, 'console.log'), errors='replace') as f:
                row['crash'] = f.read()[-800:]
    if timed_out:
        row['status'] = 'cap'
        row['success'] = False
        row['record_written_before_cap'] = record_done
    row['occluders_drawn'] = occluders_drawn(a, seed)
    sc = row.get('scene') or {}
    if not row['target']:       # none was handed over: the glue's own default chose (its record says which)
        row['target'] = sc.get('target')
    row['target_replica'] = sc.get('target_replica')
    row['target_matches_replica'] = sc.get('target_matches_replica')
    # their carry is kinematic: a drop cannot happen, a collision is not detected (rule 18)
    try:
        row.update(world_counts_module(a.sb_snapshot or a.glue).kinematic_arm_fields(row['success']))
    except Exception as e:
        row['world_counts_error'] = repr(e)
    row.update(common_fields(a))
    row.update(memguard.row_fields(mem))
    return row


def run_seeds(a, arms, given, done, results, produced):
    """The batch's loop: seeds in order, the arms of a seed one after another, one episode at a
    time, each once.  Appends each row to results (and to produced); raises memguard.LowMemory
    before an episode starts or after its row is written when MemAvailable is under the limit.
    A first attempt the batch was stopped in gets its `interrupted` row (interrupted_row): here
    when the stop passes through this loop, else at the next start, from its run directory."""
    def keep(row):
        append_row(results, row)
        produced.append(row)
        done[(row['arm'], row['seed'])] = row

    for seed in parse_seeds(a.seeds):
        target, target_source = None, None
        for arm in arms:
            had = done.get((arm, seed))
            if had is None:
                earlier = started_before(a, seed, arm)
                if earlier:                 # started by an earlier batch that wrote no row for it
                    had = interrupted_row(a, arm, seed, earlier[0],
                                          'found at the start of a batch: its run directory holds a '
                                          'console and results.jsonl no row',
                                          target if arm == 'T' else None,
                                          target_source if arm == 'T' else None)
                    if len(earlier) > 1:
                        had['other_started_run_dirs'] = earlier[1:]
                    keep(had)
                    log('seed', seed, 'arm', arm, '-> interrupted in an earlier batch (%s): its row is '
                        'written now, it is not run again' % earlier[0])
            if had is not None:             # its first attempt is in the file: never run again
                if arm == 'S' and had.get('target'):
                    target, target_source = had['target'], 'S record'
                continue
            # arm U compares its own draw with the object an S row of this seed named
            s_target = target if target_source == 'S record' else None
            if arm == 'T' and target is None:
                # arm T never runs without the target arm S draws: the S row of the seed
                # first, then a targets file, then the driver's own set-up up to its draw
                if str(seed) in given:
                    target, target_source = given[str(seed)], 'given (targets file)'
                else:
                    stamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
                    target = derive_target(a, seed, stamp)
                    target_source = 'derived from the SB setup' if target else 'scene default (replicated draw)'
            stamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
            log('seed', seed, 'arm', arm, 'start')
            try:
                row = (episode_s(a, seed, stamp, arm, s_target) if arm in OUR_ARMS
                       else episode_t(a, seed, stamp, target, target_source))
            except BaseException as e:
                # SIGTERM, SIGHUP or Ctrl-C to the batch, or an error of the harness itself: if the
                # episode's process was started, this was its first attempt and its row says so
                d = run_dir_of(a, seed, stamp, arm)
                if os.path.isfile(os.path.join(d, 'console.log')):
                    keep(interrupted_row(a, arm, seed, d,
                                         'the batch stopped before this episode had a row: %r' % (e,),
                                         target if arm == 'T' else None,
                                         target_source if arm == 'T' else None))
                    log('seed', seed, 'arm', arm, '-> interrupted (%r): its row is written, it is not '
                        'run again' % (e,))
                raise
            keep(row)
            log('seed', seed, 'arm', arm, '->', row['status'],
                'wall %.0f s' % row['wall_s'], 'target', row.get('target'))
            if arm == 'S' and row.get('target'):
                target, target_source = row['target'], 'S record'
            m = row.get('mem') or {}
            if memguard.low_memory(m.get('avail_min_kb'), m.get('min_avail_limit_kb', 0)):
                raise memguard.LowMemory('end', m['avail_min_kb'], m['min_avail_limit_kb'],
                                         'seed %d arm %s' % (seed, arm))


def batch_report(produced, shm0):
    """The batch's closing lines: the memory summary of the rows it wrote, which processes of the
    batch are still alive (none expected) and the /dev/shm names that are new since its start."""
    for line in memguard.summarize(produced):
        log(line)
    mine = memguard.alive(memguard.scan_children(os.getpid()))
    log('batch end: processes of this batch left:',
        ', '.join('pid %d %s' % (p['pid'], p['comm']) for p in mine) or 'none',
        '| new in /dev/shm since the batch started:', sorted(memguard.shm_names() - shm0) or 'none')


def stop_line(low):
    """The STOPPED_LOW_MEMORY line for a memguard.LowMemory (path 7's guard prints the same word)."""
    when = {'start': 'at the start of the episode',
            'end': 'at a reading during the episode (the lowest one)'}.get(low.where, low.where)
    return ('STOPPED_LOW_MEMORY %s: MemAvailable %s %s is under the limit %s; the lock is free and '
            'nothing of this batch is running; tell the parent these numbers, then wait for its word '
            '(a rerun skips the rows already in results.jsonl)'
            % (low.label, memguard.fmt_gb(low.avail_kb), when, memguard.fmt_gb(low.min_kb)))


def _terminate(signum, frame):
    """SIGTERM and SIGHUP end the batch the orderly way: SystemExit runs the finally blocks, which
    end the running episode's process group and release the lock (see run_under_lock)."""
    raise SystemExit(128 + signum)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--seeds', default='0-4', help='in run order: a comma list, ranges as a-b')
    ap.add_argument('--sb-snapshot', help='the checkout our arm runs in, WSL path (arm S, the derivation '
                                          'of a target when no S row names one, and the reader of the '
                                          'drop and collision counts)')
    ap.add_argument('--glue', required=True, help='the checkout that holds tampura_on_sb, WSL path')
    ap.add_argument('--pddlstream-lib',
                    help='the PDDLStream checkout our arm plans with, WSL path (default: PDDLSTREAM_PATH, '
                         'else the sibling pddlstream_lib of --sb-snapshot); written into every row')
    ap.add_argument('--code', default='', help='the commit(s) the two checkouts hold, written into every row')
    ap.add_argument('--occluders', default='1-4',
                    help='blocks per instance: a count N or a range LO-HI drawn per instance '
                         '(world_scenes.occluder_count; Hani 2026-12-06: 1-4); both arms get '
                         'the same count for the same seed')
    ap.add_argument('--object-spacing', default=None,
                    help='centre-to-centre spacing of spawned objects: a number in m, or '
                         '"gradient" = 0.15 up to 5 blocks, 1 cm less per block more, at least '
                         '0.09 (default: the scene\'s 0.15); every arm gets the same '
                         '(Hani 8 Dec 2026: crowded scenes)')
    ap.add_argument('--scene-scale', type=float, default=None,
                    help='factor on the size of every block and target and on the spacing '
                         'between objects (default 1); every arm gets the same (Hani 8 Dec '
                         '2026: past the block count that places, keep it, make all smaller)')
    ap.add_argument('--edge-margin', type=float, default=None,
                    help='how far spawned objects stay from the workspace edge, in m (default: '
                         'the scene\'s 0.10; 0.03 = half the widest block, so the blocks spread '
                         'over the whole reachable table); every arm gets the same (Hani 11 Dec '
                         '2026: crowded scenes spread, not crowded in the middle); under 0.10 it is '
                         'refused with arm T')
    ap.add_argument('--block-layout', choices=['uniform', 'damage', 'middle', 'mustmove_arm', 'mustmove_fixed'],
                    default=None,
                    help='how the blocks are placed (default: the scene\'s uniform draw); "damage" puts '
                         'them one at a time where each takes away the most places to set a block down '
                         'at 20, then 10, then 5 cm, anywhere on the reachable table, and widens the '
                         'hidden cubes\' window to 2 cm from the edge (world_placement.BLOCK_LAYOUT); '
                         '"middle" stands the tallest blocks near the middles of the 20 cm cells in reach '
                         'and the rest by the damage rule, the same window; '
                         'every arm of ours gets the same; refused with arm T (Hani 11 Dec 2026: '
                         'crowded scenes that do the most damage to free space); "mustmove_arm" and '
                         '"mustmove_fixed" build the challenging family\'s proven instance the seed names '
                         '(world/mustmove_scenes.py: the robot camera\'s set, seeds 9001 to 9060, and the '
                         'fixed camera\'s, 9101 to 9160; a block to move first, no plan at 20 cm), also '
                         'refused with arm T')
    ap.add_argument('--cap', type=int, default=1800,
                    help='wall cap per episode, s (C2: 1800 on the laptop, Hani\'s pick D11 a); an '
                         'episode over it is ended and is a failure of its arm')
    ap.add_argument('--wait-max', type=int, default=3600, help='longest wait for a foreign run, s')
    ap.add_argument('--arms', default='S,T',
                    help='comma list in run order, from S, U, G, C, V, T (S before U, G, C, V and T: its console names '
                         'the target); the merged table runs S,U,T')
    ap.add_argument('--sb-extra-args', default='',
                    help='added to the commands of every one of our arms (S, U, G, C, V) alike, split on spaces '
                         '(for example --sb-extra-args="--grasp-width-outline top" on a snapshot that has '
                         'it; the = form, since the value starts with a dash); the snapshot\'s own '
                         'parser must take them before anything starts, the grid flags (%s) are '
                         'refused, and --grid-cell-cm is taken only when the arms are C, V or both, '
                         'and --grid-look and --grid-hidden-rule only when they are C alone; '
                         'written into every row' % ', '.join(GRID_FLAGS))
    ap.add_argument('--setup', choices=['c2', 'none'], default='c2',
                    help='arm T: c2 = Hani\'s picks for the comparison on our table (run_planner '
                         '--sb-setup c2); none = every switch at its default (sb_env.DEFAULTS) with '
                         '--camera; arm S is not affected')
    ap.add_argument('--camera', choices=['fixed', 'hand', 'hand_looks'], default='fixed',
                    help='arm T under --setup none only')
    ap.add_argument('--no-lock', action='store_true',
                    help='cluster batch job: no pipeline lock, no wait for foreign runs (one episode '
                         'at a time per node by construction)')
    ap.add_argument('--targets',
                    help='JSON file {"<seed>": "<target name>"} for this occluder count: the object arm S '
                         'drew for each seed (from an S run made elsewhere); used when no S row of this '
                         'batch names one, before any derivation')
    ap.add_argument('--dry-run', action='store_true',
                    help='print each episode\'s command line and stop; nothing runs, nothing is written')
    ap.add_argument('--min-avail-gb', type=float, default=memguard.MIN_AVAIL_GB,
                    help='rule 16: MemAvailable under this at any reading stops the batch (nothing starts '
                         'under it; after an episode that read it, the batch ends with STOPPED_LOW_MEMORY, '
                         'exit code %d); 0 never stops it, the numbers are still recorded' % memguard.EXIT_LOW_MEMORY)
    ap.add_argument('--peak-report-gb', type=float, default=memguard.PEAK_REPORT_GB,
                    help='rule 16: an episode whose peak RSS (one process, or the sum over its process '
                         'group at a poll) is over this gets peak_over_6gb in its row and a log line')
    a = ap.parse_args()
    arms = a.arms.split(',')
    unknown = [x for x in arms if x not in ARMS]
    if unknown or len(set(arms)) != len(arms):
        raise SystemExit('--arms: each of %s at most once, got %s' % ('/'.join(ARMS), a.arms))
    if 'S' in arms and any(arms.index('S') > arms.index(x) for x in ('U', 'G', 'C', 'V', 'T') if x in arms):
        raise SystemExit('--arms: S runs before U and T on every seed (they take or check the target '
                         'S names)')
    # argparse also takes a flag's unambiguous prefix (`--base`), so a prefix is refused too
    grid = [x for x in sb_extra_args(a) if x.startswith('--') and len(x.split('=')[0]) > 2
            and any(g.startswith(x.split('=')[0]) for g in GRID_FLAGS)]
    if grid:
        raise SystemExit('--sb-extra-args: %s would set arm S\'s grid as well as U\'s; arm U\'s grid is '
                         'ARM_FLAGS[\'U\']' % ' '.join(grid))
    # The cell size belongs to arm C alone: the driver takes --grid-cell-cm in its parser (so the
    # preflight passes) and refuses it at its start without --grid-scope cells, so beside another
    # arm every episode of that arm would end at once and count as its failure.
    # Arm V (Hani 11 Dec 2026) runs on the same grid of cells and takes it too.
    cell = [x for x in sb_extra_args(a) if len(x.split('=')[0]) > 2
            and '--grid-cell-cm'.startswith(x.split('=')[0])]
    if cell and not set(arms) <= {'C', 'V'}:
        raise SystemExit('--sb-extra-args: %s is the cell size of arm C alone (the grid of cells only) '
                         'and of arm V (the same grid, boxelized); run C, V or both in a batch of '
                         'their own, got --arms %s' % (' '.join(cell), a.arms))
    # The group look (Hani 11 Dec) likewise: the driver refuses --grid-look group without
    # --grid-scope cells.
    look = [x for x in sb_extra_args(a) if len(x.split('=')[0]) > 2
            and '--grid-look'.startswith(x.split('=')[0])]
    if look and arms != ['C']:
        raise SystemExit('--sb-extra-args: %s is the look of arm C alone (the grid of cells only); '
                         'run arm C in a batch of its own, got --arms %s' % (' '.join(look), a.arms))
    # The hidden rule (Hani 11 Dec) likewise: the driver refuses --grid-hidden-rule 5pct without
    # --grid-scope cells.  Arm V labels the same cells of the grid and only then merges them
    # (world/voxbox.py), so it takes the rule too (Hani 13 Dec: "run the 5% tolerance version on
    # same instaces, for both baselines").
    hidden = [x for x in sb_extra_args(a) if len(x.split('=')[0]) > 2
              and '--grid-hidden-rule'.startswith(x.split('=')[0])]
    if hidden and not set(arms) <= {'C', 'V'}:
        raise SystemExit('--sb-extra-args: %s is the hidden rule of arm C (the grid of cells only) and of '
                         'arm V (the same grid, boxelized); run C, V or both in a batch of their own, '
                         'got --arms %s' % (' '.join(hidden), a.arms))
    # The review of the spread diff (11 Dec 2026, F2): a block nearer the robot than x = -0.03
    # stands in front of TAMPURA's belief grid (sb_env.GRID_X_START), and analysis.py voids such
    # pairs, so the families that put blocks there are ours against the full grid only.
    if 'T' in arms and ((a.edge_margin is not None and a.edge_margin < 0.10)
                        or a.block_layout in ('damage', 'middle')):
        raise SystemExit("--edge-margin under 0.10 and --block-layout damage or middle put blocks in front of "
                         "TAMPURA's belief grid (sb_env.GRID_X_START), and analysis.py voids those "
                         "pairs; run them without arm T, got --arms %s" % a.arms)
    # The challenging family (world/mustmove_scenes.py): arm T's environment drops SB_BLOCK_LAYOUT (t_command), so
    # TAMPURA would run random-pairs' own draw for the seed, not the proven instance.
    if 'T' in arms and a.block_layout in ('mustmove_arm', 'mustmove_fixed'):
        raise SystemExit("--block-layout %s builds the challenging family's instances for our arms only (arm T's "
                         "environment drops SB_BLOCK_LAYOUT, so TAMPURA would run another scene); run it "
                         "without arm T, got --arms %s" % (a.block_layout, a.arms))
    given = {}
    if a.targets:
        with open(a.targets, encoding='utf-8') as f:
            given = {str(k): v for k, v in json.load(f).items()}
    missing = preflight(a, arms)
    if a.dry_run:
        print('preflight: ' + ('all in place' if not missing else 'MISSING, a batch would not start: '
                               + '; '.join(missing)))
        print('PDDLStream for our arm: %s' % pddlstream_lib(a))
        print('memory guard: stop under %s MemAvailable (any reading of an episode; code %d), flag over %s peak RSS'
              % (memguard.fmt_gb(memguard.limit_kb(a, 'min_avail_gb', memguard.MIN_AVAIL_GB)),
                 memguard.EXIT_LOW_MEMORY,
                 memguard.fmt_gb(memguard.limit_kb(a, 'peak_report_gb', memguard.PEAK_REPORT_GB))))
        for seed in parse_seeds(a.seeds):
            for arm in arms:
                d = os.path.join(a.out, 'runs', 's%d_headless_<stamp>_%s' % (seed, arm))
                if arm in OUR_ARMS:
                    cmd, _ = sb_command(a, seed, arm)
                    cwd = '%s (outputs moved into %s)' % (a.sb_snapshot, d)
                else:
                    cmd, _ = t_command(a, d, seed, given.get(str(seed)) or '<the S row\'s target>')
                    cwd = d
                print('seed %d arm %s, cwd %s:\n  %s' % (seed, arm, cwd, ' '.join(cmd)))
        return
    if missing:
        raise SystemExit('nothing started, missing: ' + '; '.join(missing))
    os.makedirs(os.path.join(a.out, 'runs'), exist_ok=True)
    results = os.path.join(a.out, 'results.jsonl')
    done = load_rows(results)
    stop_file = os.path.join(a.out, 'STOPPED_LOW_MEMORY.txt')
    if os.path.isfile(stop_file):
        with open(stop_file) as f:
            log('an earlier batch in this folder stopped for low memory:', f.read().strip()[:300])
    signal.signal(signal.SIGTERM, _terminate)          # see _terminate
    signal.signal(signal.SIGHUP, _terminate)
    log('batch', a.out, 'seeds', a.seeds, 'arms', arms, 'cap', a.cap, 'occluders', a.occluders,
        'setup', a.setup, 'no-lock' if a.no_lock else 'lock', 'targets file' if given else '',
        'our extra args', sb_extra_args(a) or 'none',
        'code', a.code or '(not given)', '| PDDLStream', pddlstream_lib(a),
        '| memory: stop under %s MemAvailable, flag over %s peak RSS'
        % (memguard.fmt_gb(memguard.limit_kb(a, 'min_avail_gb', memguard.MIN_AVAIL_GB)),
           memguard.fmt_gb(memguard.limit_kb(a, 'peak_report_gb', memguard.PEAK_REPORT_GB))))
    shm0 = memguard.shm_names()
    produced = []
    low = None
    try:
        run_seeds(a, arms, given, done, results, produced)
    except memguard.LowMemory as e:
        low = e
    finally:
        batch_report(produced, shm0)      # also on SIGTERM, SIGHUP and Ctrl-C
    if low is not None:
        line = stop_line(low)
        log(line)
        with open(stop_file, 'w') as f:
            f.write(datetime.now().strftime('%Y-%m-%d %H:%M:%S') + ' ' + line + '\n')
        sys.exit(memguard.EXIT_LOW_MEMORY)


if __name__ == '__main__':
    main()
