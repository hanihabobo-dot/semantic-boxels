# tampura_on_sb: TAMPURA's planner and find_dice task model on our scene

Path 5 (2026-11-06). TAMPURA as released (planner, find_dice task model,
`find_dice.yml` unchanged), run on the scene `run boxels` builds. The glue is
data and a driver; the full list, with numbers and the diffs against TAMPURA's
own files, is `archive/tampura_bridge_plan_2026-10-25/tracks/reverse/GLUE.md`.

| file | what |
|---|---|
| `sb_scene.py` | reads the scene from our `BoxelTestEnv(random_pairs_scene(K, 0, seed))`, shifts it rigidly into TAMPURA's frame |
| `box_models.py` | box meshes with TAMPURA's own saved-grasp library |
| `sb_robot.py` | their Panda at our base pose, their `Camera` class at our camera; mode `hand`: their own hand camera for every image (deviation D-1); mode `hand_looks`: a variant, the hand camera at every conf but home |
| `sb_env.py` | `find_dice_sb`: their `FindDiceEnv` with four swapped blocks in `initialize` |
| `run_planner.py` | their driver, copied, plus the glue's flags and the episode record |
| `score.py` | TAMPURA's reward and the world-state test (target held at the end) |
| `batch.py`, `analysis.py` | the laptop and cluster batch runner and the tables |
| `memguard.py` | the batch's memory guard (rule 16): readers of `/proc`, the stop and flag decisions, one episode's `mem` record; standard library only, so its tests run on Windows |
| `compare_cameras.py` | the three-column table: our arm, TAMPURA with our fixed camera, TAMPURA with its hand camera (looks and look loops per seed, the first image, pairs), and a table of the `hand_looks` variant's rows |

No absolute path of the laptop is in any module except `batch.py`'s defaults,
and those come from environment variables:

```
SB_PIPELINE_LOCK   the laptop's pipeline lock (unused with --no-lock)
TAMPURA_WORK       TAMPURA's tree with its .venv           (default /root/tampura-work)
SB_ARM_O_PYTHON    the interpreter of our pipeline (arm S) (default /root/armO-venvA/bin/python)
```

## One episode

TAMPURA's venv (`$TAMPURA_WORK/.venv`, its bin first on `PATH`: SymK shells out
to a bare `python`), the checkout that holds `tampura_on_sb/` and `boxel_env.py`
on `PYTHONPATH`, the run directory as cwd (TAMPURA writes `temp/` relative to
it):

```
cd RUNDIR && PATH=$TW/.venv/bin:$PATH VIRTUAL_ENV=$TW/.venv PYTHONPATH=CHECKOUT PYTHONHASHSEED=0 \
  $TW/.venv/bin/python -u CHECKOUT/tampura_on_sb/run_planner.py \
  --config $TW/tampura_environments/env_configs/find_dice.yml --task find_dice_sb \
  --global-seed N --sb-seed N --sb-occluders K --sb-target NAME --save-dir RUNDIR/run
```

`--sb-target` is the object arm S drew for the cell (`Target: <name>` in its
console); without it the glue takes the only hidden target, or replicates SB's
draw among several (`random.Random(seed).choice(hidden)`, flagged in the record as
`replicated_draw`; checked on seeds 5, 7, 10, 11 at 2 occluders, so a batch or cell
passes the S row's own draw instead). `--sb-camera fixed` (default) takes every image
from our fixed camera; `--sb-camera hand` takes every image, the first one at the home
conf included, from TAMPURA's own hand camera and intrinsics, as find_dice runs, in the
executing world and in the belief's sim world alike (deviation D-1: a sensor SB does
not have; the record's `camera` and the per-look `looks` entries say what each look
showed); `--sb-camera hand_looks` is a variant that takes the first image (arm at home)
from our camera and every other image from the hand camera. `--vis 1` opens the GUI.
The record is
`RUNDIR/run/tampura_on_sb_episode.json` (status done/crashed, TAMPURA's reward,
`world_held`, `arm_at_home_world`, actions, planning and loop time, the scene).

## A batch

```
python3 -I -B CHECKOUT/tampura_on_sb/batch.py --out OUT --seeds 0,2,5,10-12 --occluders K \
  --glue CHECKOUT [--sb-snapshot STABLE_CHECKOUT] [--arms S,T | T] [--cap 1800] \
  [--camera fixed|hand|hand_looks] [--no-lock] [--targets targets.json] [--dry-run] \
  [--min-avail-gb 4] [--peak-report-gb 6]
```

- Laptop: both arms per seed, one after another, each episode under the
  pipeline lock (waits for Hani's runs). Cluster node: `--arms T --no-lock`
  (one episode at a time per node by construction) with `--targets`, a JSON
  `{"<seed>": "<target name>"}` for the occluder count; `--dry-run` prints
  every command line and stops.
- Arm S (laptop only) runs in place in `--sb-snapshot`: cwd = the frozen checkout, as
  under the launcher, because the stable pipeline joins a relative log path onto its
  module directory and crashes at its first debug export from any other cwd. What it
  writes there (`logs/`, `temp/`, `boxel_data.json`, all gitignored) is moved into the
  episode's run directory before the lock is released; any other new top-level entry
  stays and is reported (`harvest.unexpected` in the row).
- `--camera` is arm T's camera mode (`--sb-camera` of the driver; arm S has no such
  choice); every T row records it (`camera`) and the `looks` of its record.
- One `--out` per occluder count and camera mode. `OUT/results.jsonl` gets one row per
  episode: seed, occluders, arm, attempt, status (success, failure, cap,
  crashed), `success` (target held, kill cap `cap_s`), `success_900` (same,
  wall time at most 900 s), `wall_s`, `rc`, `loadavg` (start and end),
  `host`, `slurm_job_id`, `target` and `target_source`, TAMPURA's reward,
  steps, planning time, the actions; a crash keeps its traceback tail.
- A rerun skips every episode `results.jsonl` already holds. A crashed
  episode is run once more; if that crashes too, the seed leaves the pairs
  (`analysis.py` lists it apart).
- `python3 -I -B CHECKOUT/tampura_on_sb/analysis.py OUT` writes `OUT/summary.txt`
  (Wilson intervals, the pairs, exact McNemar, both wall budgets, crashes apart).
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
running without the lock). The names are the ones path 7's guard uses (`mem`,
`peak_over_6gb`, `STOPPED_LOW_MEMORY`, exit code 4).

Tests: `tests/test_tampura_memguard.py` and `tests/test_tampura_batch_memory.py` (fakes,
no process; they run on Windows: `python -I -B scripts/run_plain_tests.py <file>` from
the path 5 scripts folder, or pytest) and, in WSL only, the real-process tests at the
end of `tests/test_tampura_batch.py`.
