# tampura_on_sb: the TAMPURA planner on our table

TAMPURA's planner, its find_dice task model and `find_dice.yml`, run on the
scene `run boxels` builds (card C2: ours against the TAMPURA planner on our
table). The glue is data and a driver; TAMPURA's own tree is never edited.
First written 6 Nov 2026 on the code of that day, ported to this layout on
4 Dec 2026 with Hani's picks for the comparison as switches.

| file | what |
|---|---|
| `sb_scene.py` | builds our scene in our own `BoxelTestEnv` as our driver has it at its first image (arm at its start joints, 50 settle steps, the arm camera's view), reads it and shifts it rigidly into TAMPURA's frame (+0.4 m in x, the table top to z = 0) |
| `box_models.py` | box meshes with a saved-grasp library in TAMPURA's format: `top` (4 grasps from above) or `tilted` (28) |
| `sb_robot.py` | their Panda at our base pose; camera mode `hand`: their own hand camera for every image, as find_dice runs |
| `sb_env.py` | `find_dice_sb`: their `FindDiceEnv` with four swapped blocks in `initialize`, and the switches below |
| `run_planner.py` | their driver, copied, plus the glue's flags, a timer around `policy.get_action` and the episode record |
| `score.py` | TAMPURA's reward and the world test (target held at the end), the times up to the first reward |
| `batch.py`, `analysis.py` | the harness (both arms per seed, ours first) and the tables |
| `memguard.py` | the harness's memory guard (rule 16): readers of `/proc`, the stop and flag decisions, one episode's `mem` record; standard library only, so its tests run on Windows |

## The switches (each a deviation from find_dice as shipped)

| switch | default (the batches up to 12 Nov) | other value | Hani's pick for C2 |
|---|---|---|---|
| `--sb-camera` | `fixed`: our env's own camera | `hand`: their hand camera for every image; `hand_looks`: a variant | `hand` |
| `--sb-hide-from` | `fixed`: targets hidden from our env's own camera | `arm`: hidden from the arm camera's start view, as our own runs | `arm` |
| `--sb-start` | `home`: their arm starts at their home joints | `ours`: at our arm's start joints on our table; their home stays their home | `ours` |
| `--sb-floor` | `table`: find_dice's floor is our whole table top | `clip`: the part inside their own table's outline (x 0.15 to 0.865, y -0.5 to 0.5 in their frame); the whole top stays an obstacle | `clip` |
| `--sb-goal` | `shipped`: target held and arm at home | `held`: their `holding_die` expression alone | `held` |
| `--sb-grasps` | `top`: 4 saved grasps per box | `tilted`: 28 | `tilted` |

`--sb-setup c2` fixes all six to the picks; a switch that contradicts it is
refused. The episode record carries the resolved switches.

No absolute path of the laptop is in any module except `batch.py`'s defaults,
and those come from environment variables:

```
SB_PIPELINE_LOCK   the laptop's pipeline lock (unused with --no-lock)
TAMPURA_WORK       TAMPURA's tree with its .venv           (default /root/tampura-work)
SB_ARM_O_PYTHON    the interpreter of our pipeline (arm S) (default /root/armO-venvA/bin/python)
PDDLSTREAM_PATH    the PDDLStream checkout our pipeline plans with (default: the sibling
                   pddlstream_lib of --sb-snapshot; --pddlstream-lib names it on the command line)
```

## One episode

TAMPURA's venv (`$TAMPURA_WORK/.venv`, its bin first on `PATH`: SymK shells out
to a bare `python`), the checkout that holds `tampura_on_sb/` and our pipeline
on `PYTHONPATH`, the run directory as cwd (TAMPURA writes `temp/` relative to
it):

```
cd RUNDIR && PATH=$TW/.venv/bin:/usr/bin:/bin VIRTUAL_ENV=$TW/.venv PYTHONPATH=CHECKOUT PYTHONHASHSEED=0 \
  $TW/.venv/bin/python -u CHECKOUT/tampura_on_sb/run_planner.py \
  --config $TW/tampura_environments/env_configs/find_dice.yml --task find_dice_sb \
  --global-seed N --sb-seed N --sb-setup c2 --sb-target NAME --save-dir RUNDIR/run
```

`--sb-target` is the object our own run drew for the seed (`Target: <name>` in
its console). Without it the glue takes the only hidden target, or replicates
our driver's draw among several (`random.Random(seed).choice(hidden)`, flagged
in the record as `replicated_draw`); with it the replica is recorded beside it
as a cross-check (`target_replica`, `target_matches_replica`). `--vis 1` opens
the GUI. The record is `RUNDIR/run/tampura_on_sb_episode.json`: status done or
crashed, the switches, TAMPURA's reward, `world_held`, the actions, the looks,
planning and loop time (whole episode and up to the first reward), and the
scene record: the target's pixels in its first image and in ours, the grid's
size and box, the floor box, the start conf and what it touches, the two start
views and their gap, each object's footprint against the grid's start, the
grasps per object.

## Watching one episode

```
pwsh -NoProfile -File tampura_on_sb\watch.ps1 -Seed 3 [-Headless] [-Target NAME] [-DryRun]
```

The command above with `--vis 1`, for one seed, in a window (our own arm on the
same seed is `run boxels -Seed 3`). It takes the pipeline lock, shows in
`run ps`, ends with `run kill`, with Ctrl-C or when its window is closed, and
prints what the run recorded. A watched run is never scored: with a window
their executor animates every motion instead of teleporting. Its folder is
`watch_s<seed>_<stamp>_c2planner` in the main checkout's folder of watched
runs (`-SaveRoot` names another).
## A batch

```
python3 -I -B CHECKOUT/tampura_on_sb/batch.py --out OUT --seeds 33045,33087 \
  --sb-snapshot CHECKOUT --glue CHECKOUT --pddlstream-lib LIB --code "<commit>" [--cap 1800] \
  [--arms S,T] [--setup c2|none] [--targets targets.json] [--dry-run] [--min-avail-gb 4] \
  [--peak-report-gb 6]
```

- Before the first episode the batch checks that both interpreters, both
  drivers, `find_dice.yml` and PDDLStream are in place, and starts nothing
  otherwise (a missing piece would end every episode as a crash, and a crash
  counts). Our arm gets the library as `PDDLSTREAM_PATH`; every row names it.
- Both arms per seed, ours first (the TAMPURA planner's target is the one ours
  named), each episode under the pipeline lock for itself, at nice 10, with a
  10 s pause after it; `--dry-run` prints every command line and stops.
- One result per seed and arm: the first attempt. A crash, a hang and an
  episode over the cap are failures of that arm; nothing is run again. A
  process that dies after writing its result record keeps that result. A rerun
  of the batch skips every episode `results.jsonl` already holds.
- Our arm runs in place in `--sb-snapshot` (cwd = the checkout, as under the
  launcher). What it writes there (`logs/`, `temp/`, `statistics/`,
  `boxel_data.json`, all gitignored) is moved into the episode's run directory
  before the lock is released; any other new top-level entry stays and is
  reported (`harvest.unexpected` in the row).
- Every episode of our arm starts without PDDLStream's stream statistics
  (`statistics/py3/boxel-streams.pkl`, which a solve loads from its working
  directory and writes back): the file an episode wrote leaves with its other
  outputs, so no episode plans with the measured times of the ones before it
  (the project's bug TB-24). A statistics folder found in the snapshot before
  an episode is moved aside and reported (`harvest.statistics_found_before`;
  the tables list such seeds, and the list must be empty).
- `OUT/results.jsonl` gets one row per episode: seed, arm, status (success,
  failure, cap, crashed), `success` (target held at the end, in that arm's own
  world), `wall_s`, `loadavg` (start and end), `target` and `target_source`,
  the drop and collision fields of rule 18 with clean and partial success, the
  code, and per arm its own record's fields. Our arm's row counts its dispatched
  steps by action name from its own ledger (`steps_by_action`); `looks` is the
  sum of its looking actions (`look`, and the older `sense` and `observe`), so
  a look is one action on both sides.
- `python3 -I -B CHECKOUT/tampura_on_sb/analysis.py OUT` writes `OUT/summary.txt`:
  the checks that must be empty, success with Wilson intervals, the pairs,
  partial success, wall time and load, actions, how each failure ends, a line
  per seed.
- A TAMPURA episode folder is about 24 MB (their `pddl_t=*` folders): keep the
  records and `get_action_spans.jsonl`, drop the rest once the row is written.

### Memory guard (rule 16: no memory build-up in any run)

Every episode is its own child in its own process group and ends at its end; the
batch keeps only the row dicts. Per episode, `batch.py` reads `MemAvailable`
(`/proc/meminfo`) once the lock is held, every 2 s while the episode runs, and at its
end (after the child is reaped), and records in the row:

- `mem` (all kB): `avail_start_kb`, `avail_end_kb`, `avail_min_kb` (lowest reading),
  `peak_rss_kb` (the biggest single process, from `os.wait4`: the number
  `/usr/bin/time -v` prints as "Maximum resident set size", so no `time` binary is
  needed), `group_peak_kb` (highest sum of VmRSS over the episode's process group at a
  poll: python, SymK's Fast Downward, workers; an upper bound, shared pages count per
  process), `polls`, `batch_rss_kb` (the batch process's own RSS, flat across seeds),
  `leftover` (processes of the group still alive after the leader was reaped; they
  are ended and listed), `shm_new` (names that appeared in `/dev/shm`, reported only),
  the two limits.
- `peak_over_6gb`: either peak is over `--peak-report-gb` (default 6).
- Log lines `mem seed N arm A start: ...` and `... end: ...`, and a summary at the
  batch's end with the processes of the batch left (none expected) and new `/dev/shm` names.

Stop rule: `MemAvailable` under `--min-avail-gb` (default 4; 0 never stops) at the start
of an episode means nothing starts (the lock is released); under it at any reading
during an episode stops the batch after that episode's row is written. Either way the
log gets `STOPPED_LOW_MEMORY ...`, `OUT/STOPPED_LOW_MEMORY.txt` holds the line and the exit
code is 4; a rerun skips the rows already in `results.jsonl`. SIGTERM or SIGHUP to the
batch ends the running episode's process group and frees the lock before it exits
(kill the batch by its own pid, never with SIGKILL, which would leave the episode
running without the lock).

## Tests

No simulator (they run on Windows too): `tests/test_tampura_analysis.py`,
`test_tampura_memguard.py`, `test_tampura_batch_memory.py`. In WSL: the real
processes and the lock in `tests/test_tampura_batch.py`; in arm T's venv the
switches, the floor, the world, the reward and the first-reward times
(`test_tampura_c2_setup.py`), the cameras (`test_tampura_sb_camera.py`,
`test_hide_from_tampura.py`), the grasps (`test_tampura_sb_grasps.py`), the
table slab (`test_tampura_sb_table.py`); in either venv the scene loader
(`test_hide_from_glue.py`, `test_tampura_sb_scene.py`).
