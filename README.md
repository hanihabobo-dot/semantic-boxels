# Semantic Boxels for Task and Motion Planning

A PyBullet-based system for generating **semantic boxels**: task-relevant 3D regions used for belief representation in Task and Motion Planning (TAMP) under partial observability. A Franka Panda robot searches for hidden objects: it moves blocks out of the way, looks at the regions its camera cannot see and picks the target, all planned with PDDLStream.

The pipeline runs on its own table scenes (`test_full_pipeline.py`) and inside TAMPURA's `find_dice` environment (`tampura_bridge/`). It can discretize the workspace three ways: octree boxels (the default), a full grid of cells, and voxbox, the grid's cells merged into boxels (the paper's semantic discretization); see [The arms](#the-arms). The repository also holds a 3-D Wumpus world (`wumpus/`) and LW1's Doors benchmark (`doors/`).

## Quick Start

### Installation (Linux and WSL)

Requirements: [uv](https://docs.astral.sh/uv/getting-started/installation/), git, cmake, make and a C++ compiler; for TAMPURA also autoconf, automake and libtool.

```bash
./scripts/setup.sh              # Python environment and PDDLStream (with FastDownward)
./scripts/setup.sh --tampura    # also TAMPURA and its find_dice environment
```

The script is idempotent. It creates `.venv` from `uv.lock` (Python 3.11, every package pinned), clones PDDLStream at a pinned commit into `~/.local/share/semantic-boxels/` (`$XDG_DATA_HOME` is respected), builds its FastDownward and links it to `pddlstream_lib`. With `--tampura` it also clones TAMPURA and `tampura_environments` at the commits used for the paper's runs into `~/.local/share/semantic-boxels/tampura-work`, applies the declared import fix (`tampura_bridge/patches/`) and installs TAMPURA into the environment through uv, which builds its SymK planner (CPU-only torch). The gates declare one more change, to TAMPURA's own code: a two-line fix of a crash when a belief set's counts sum to zero (`tampura/structs.py`, `tampura/solvers/policy_search.py`; `DECLARED_THEIR_CHANGES` in `tools/bridge_gates.py`). `scripts/setup.sh` does not apply it. `SB_DEPS_DIR`, `SB_TAMPURA` and `UV_PROJECT_ENVIRONMENT` move the checkouts, the TAMPURA workspace and the environment elsewhere. `PDDLSTREAM_PATH` points the pipeline at another PDDLStream checkout. For the GUI under WSL, `export DISPLAY=:0 LIBGL_ALWAYS_SOFTWARE=1`.

```bash
./run.sh boxels --headless                       # one episode on our own scene
./run.sh tampura --seed 113 --gen --headless     # one episode on a TAMPURA find_dice scene (needs --tampura)
uv run pytest                                    # the unit tests
```

Or directly: `uv run python -u test_full_pipeline.py --no-gui --scene random-pairs --seed 0 --goal holding --n-occluders 2`. Without `--no-gui` it opens the PyBullet GUI.

The pinned versions live in `uv.lock`; for a pip-style list, run `uv export --format requirements-txt --no-hashes --group tampura`.

### Linux without Windows

`run.sh` is the same launcher in bash, for a plain Linux machine (it also works inside WSL). It starts the same commands as `run.ps1`, takes the same words and nearly the same flags, in Linux spelling or in `run.ps1`'s (`--seed 7` and `-Seed 7` both work), and finds the checkout from its own place. A flag it does not know goes to the pipeline as it is. Three environment variables tell it about the machine, each with a default: `SB_PYTHON` (the Python that has the packages above; default `.venv/bin/python` in the checkout, then `/root/armO-venvA/bin/python` where that exists, else `python3`), `SB_TAMPURA` (the TAMPURA workspace holding `tampura/` and `tampura_environments/`, needed for `run tampura` only; default the `tampura-work` folder that `scripts/setup.sh --tampura` makes, `~/.local/share/semantic-boxels/tampura-work` unless `SB_DEPS_DIR` or `XDG_DATA_HOME` moves it, then `~/tampura-work`, then `/root/tampura-work`) and `SB_LOCK` (the lock file that keeps episodes one at a time; default `/root/sb_pipeline.lock` where `/root` is writable, else a file under `$XDG_RUNTIME_DIR` or `/tmp`). It needs `flock` (util-linux) and, to notice a closed GUI window, `xwininfo` (x11-utils).

```bash
./run.sh                           # our own boxels scene in the GUI, a seed drawn at random and printed (the same as ./run.sh boxels)
./run.sh tampura                   # the bridge episode on TAMPURA's find_dice in the GUI, a seed drawn at random and printed, the boxels drawn
./run.sh tampura --seed 118,102 --gen --headless   # several seeds, one run after another
./run.sh boxels --seed 3 --headless
./run.sh boxels --look boxel --eye arm
./run.sh wumpus --seed 3 --size 10
./run.sh ps                        # the pipeline processes alive;  ./run.sh kill  ends the ones run started
./run.sh help                      # the usage header of run.sh;  --dry-run prints the command instead
```

Four things of `run.ps1` are Windows only: the separate camera window of `-Draw cameras` (the pictures are still saved into the run's `cameras` folder, and the GUI still draws the view volumes), the sounds of `--music`, `--sfx` and `--voice` (played by Windows PowerShell through WSL; elsewhere the run is silent), the page held beside the simulator's window (`-NoPage`, `-LoosePage`; `./run.sh boxels --gui-page on` still serves the page and prints its address) and the options `-Tilt` and `-Layout` (here: `--args '--eye-start-tilt 20'` and `SB_BLOCK_LAYOUT=middle ./run.sh boxels`).

### Windows

`run.ps1` starts the pipeline inside WSL in one word, from PowerShell 7 (`pwsh`). From the repository root, `.\run.ps1` and `.\run.ps1 boxels` do it; a short pointer script on the PATH that calls the repository's `run.ps1` makes `run` and `boxels` work from anywhere. The checkout is found from the script's own folder. Three paths inside the WSL distribution are fixed in the script and have to be set for another machine: the Python interpreter (`$PY`, near the top), the TAMPURA workspace (`TW=/root/tampura-work` in the `tampura` command) and the pipeline lock (`/root/sb_pipeline.lock`, which `RUN_PROCS_LOCK` overrides). The four targets are `boxels`, `tampura`, `wumpus` and `doors`.

```powershell
run                          # our own boxels scene in the GUI with the page beside it, a seed drawn at random and printed (run boxels)
run tampura                  # the bridge episode on TAMPURA's find_dice in the GUI, a seed drawn at random and printed, the boxels drawn (-Draw none: not)
run tampura -Seed 7          # another seed
run tampura -Seed [118, 102, 103] -Gen   # several seeds, one run after another (also 118,102,103 or 118 102 103)
run tampura -Headless        # no GUI, the console only; a diagnostic run, never scored
run tampura -Seed 118 -Gen   # a scene from TAMPURA's own generator (seeds 100 to 339 are committed)
run tampura -Draw boxels     # the GUI also draws the boxels, as lines and labels that follow the registry
run tampura -Draw cameras    # its own window: what the arm camera saw at its latest render
boxels                       # our own random-pairs scene in the GUI, a seed drawn at random and printed (same as: run boxels)
run boxels -Seed 3 -Headless
run boxels -Scene stack -Goal stack -Occluders 0
run boxels -Args '--n-extra-distractors 1'   # more pipeline flags, one quoted string, as is
run boxels -Eye fixed        # the thesis camera setup: the table's fixed camera is the only camera
run boxels -Tilt 20          # the arm camera's start view 20 degrees below the horizon (-10 to 90; default 30)
run wumpus -Seed 3 -Size 10  # the 3-D Wumpus world, GUI (-Headless: console only)
run doors -Size 13 -Seed 1   # LW1's Doors benchmark: hidden state 1 at 13x13 (odd sizes 5 to 19; without `-Seed` a state from 1 to 10 is drawn)
run ps                       # the pipeline processes alive in WSL
run kill                     # end the ones run started (any other is named and left alone)
run help                     # the usage header of run.ps1
```

`boxels` runs `test_full_pipeline.py --scene random-pairs --seed <seed> --goal holding --n-occluders 1-4 --look boxel --eye arm --interior-regions on --hide-from arm` (the look from a boxel, the arm camera, and a scene whose targets are hidden from the arm camera's first view); no seed runs that the command does not name: without `-Seed` one is drawn at random and printed, and `-Seed` with that number runs it again. `-Scene`, `-Seed`, `-Goal` and `-Occluders` change those values, and a run's files land in `logs/run_<timestamp>/`. `run tampura` runs the bridge driver (below), with its files in a `gui_runs` folder under the repository's local `archive/` directory (git-ignored; the run's outcome line names the folder). With several seeds the runs go one after another and end with one line per seed (its outcome, wall time and, for `run tampura`, its folder); closing a GUI window goes on with the next seed, Ctrl-C stops the list, and so does a run started by `run` that is still going when the next seed is due.

| Switch | Effect |
|--------|--------|
| `-Look boxel\|centred\|on` / `-Eye arm\|fixed` | The look and the camera (`--look`, `--eye`); without them a run takes the paper's setup, the look from a boxel and the arm camera. `-Eye fixed` (`run boxels` only) is the thesis camera setup: the table's fixed camera is the only camera and the targets are hidden from it (`--hide-from fixed`) |
| `-Tilt DEG` | `run boxels` with the arm camera: the start view's tilt below the horizon, -10 to 90 (`--eye-start-tilt`; default 30) |
| `-Layout NAME` | `run boxels`: the table's block layout, the environment variable `SB_BLOCK_LAYOUT`: `uniform` (the default), `damage`, `middle`, `mustmove_arm` (seeds 9001 to 9060) or `mustmove_fixed` (with `-Eye fixed`, seeds 9101 to 9160) |
| `-NoPage` / `-LoosePage` | A window run of `boxels` or `tampura` opens a page beside the simulator's window (the console, the camera's three pictures, the boxels; `--gui-page on`) and holds the two side by side; `-NoPage` leaves the page out, `-LoosePage` gives it a window of its own |
| `-Squeeze MM` | The pick squeeze in mm (`--grip-squeeze-mm`) |
| `-Screenshots` | Also save the eye PNGs (`--save-screenshots on`) |
| `-Draw boxels` | `run tampura` in the GUI draws the registry's boxels (`--draw boxels`), also when `-Draw` is not given; `-Draw none` draws nothing, and `-Draw cameras` alone leaves the boxels out: wireframes and labels by kind (shadows grey, occluders red, other objects blue), redrawn as the registry changes. Debug lines only, so the run, its world and its camera images are the same with and without it; `-Headless` ignores it (and says so), and `run boxels` draws its boxels without it |
| `-Draw cameras` | `run tampura` in the GUI also opens its own window (`tools/camera_view.ps1`: flush right on the primary screen, at low priority, free to move; it closes 20 s after the run ends) with what the arm camera saw at its latest render (the bridge's only camera; the window and the files call it `wrist`): its image, its depth (near bright) and its segmentation (one colour per body). The GUI also shows the camera's view volume. The run reads what each render returns and writes the pictures under its `cameras/` folder (`--draw cameras`); it renders nothing and changes no body, random number or result. `-Draw boxels,cameras` (or a space between the two) does both; `-Headless` ignores it |
| `-Gen` | `run tampura` on a find_dice scene from TAMPURA's own generator (`tampura_bridge/gen_scenes/`, seeds 100 to 339), started in a directory that holds only that scene |
| `-Music` / `-Sfx` / `-Voice` | Sound that follows the run: music and effects, the effects only, and Windows' voice reading the narration as well |
| `-DryRun` | Print the command instead of running it |

The sound (quiet retro synth music and effects) is opt-in through the environment variables `SB_AUDIO` (`on`, `sfx`, `music`) and `SB_VOICE` (`on`). The pipeline synthesizes it and Windows plays it through WSL's interop (`tools/console_speaker.ps1`).

`run` refuses to start while a run that `run` started is alive, and every run takes the pipeline lock, so it waits (and says who holds the lock) while an episode started another way is going; two runs at once would race on PDDLStream's `temp/` directory. Closing the GUI window or pressing Ctrl-C ends the run. A closed PyBullet window would leave the process spinning at full CPU, so the launcher watches the window and ends what is left (`tools/run_procs.sh`), and the console makes Ctrl-C end the process at once. `run ps` flags a ghost run (its window closed) and `run kill` ends the pipeline processes that `run` started; a pipeline process started another way is named and left alone.

`tools/boxels.ico` is an icon for a desktop shortcut to `pwsh -NoExit -File run.ps1 tampura`.

### The arms

On our own table and on the bridge, `--baseline`, `--grid-scope`, `--grid-cell-cm`, `--grid-hidden-rule`, `--grid-xy` and `--grid-merge` choose which places the planner knows. The look action, the pick and place skills and the executor's code are the same for all of them. The octree arm and the grid scopes `free` and `all` plan with the boxel look's domain. The full grid and voxbox plan with a domain generated from it for cells (`pddl/domain_pddlstream_look_cells.pddl`, `planning/cells_domain.py`: a block covers several cells, and a place is refused while a block stands over one of the table cells under it), and they label their cells from the camera's rays and the objects' depth points instead of casting hidden regions.

| Arm | Flags | The planner's places |
|-----|-------|----------------------|
| Octree boxels (the default) | none (`--baseline semantic`) | Object boxels, hidden (shadow) boxels, and the free space cut by an octree and merged (`world/free_space.py`, `world/cell_merger.py`) |
| Full grid (the paper's uniform grid) | `--baseline uniform --grid-scope cells --grid-cell-cm N` | The cells of one fixed lattice over the workspace, up to a fixed height above the table (16 cm on our table, 8.1 cm on find_dice), each free, occupied (naming the blocks in it) or unknown (partly hidden); no object boxels, a seen block is named in the cells that hold its depth points (`world/uniform_grid.py`) |
| Voxbox (the paper's semantic discretization) | the full grid's flags and `--grid-merge on` | The same cells, merged again before every plan call: neighbouring cells of one type (free; occupied by the same blocks; unknown with the same hiders) merge while the merged region stays a box (`world/voxbox.py`) |

```bash
./run.sh boxels --headless --args '--baseline uniform --grid-scope cells --grid-cell-cm 5'                      # full grid, 5 cm cells
./run.sh boxels --headless --args '--baseline uniform --grid-scope cells --grid-cell-cm 5 --grid-merge on'     # voxbox, the same cells
```

`--grid-cell-cm` is the cell size in cm (0.5 to 80); without it the cell is the automatic size, the largest object plus 1 cm, rounded up to a whole cm (or `--uniform-cell-size`, 0.05 m by default, when that is larger). The lattice covers the table window cut at the arm's flat reach (0.80 m from the robot base), and the last cell of each axis is cut at the window's edge, so the cells fill the window exactly. With `--grid-scope cells` the lattice ends at a fixed height above the table (`GRID_TOP_M`: 16 cm on our table, 8.1 cm on find_dice; the other scopes reach 50 cm), and the look may still place the camera above it, up to 50 cm. `--grid-xy w|tampura` (default `w`, the table window) sets the x and y region the lattice is cut from; `tampura`, on the bridge only, is TAMPURA's visibility region (x from 0.37 m to their table's far edge minus 5 cm, y the table's whole width), and a place stays inside the bridge's workspace window. `--grid-hidden-rule any|5pct|51pct` (default `any`) sets when a cell counts as unknown, judged by the camera's rays through points strictly inside the cell: with `any` when at least one tested point lies outside the image or behind what the image shows, with `5pct` or `51pct` only when more than 5 % or 51 % of all its tested points do. On find_dice every cell that shares volume with the declared cavity of a seen cup is unknown, with that cup as its occluder. `--grid-cell-cm`, `--grid-hidden-rule`, `--grid-xy`, `--grid-look` and `--grid-merge` need `--grid-scope cells`, which needs `--baseline uniform`, `--look boxel`, `--lw1 off` and `--pick-blockers off` (its default). `--grid-merge on` refuses `--grid-look group`, the full grid's look aimed at a group of unknown cells (`--grid-look cell` is the default). `--grid-scope free` (the default) is the grid over free space only and `all` the same lattice over the whole workspace with the objects' own boxels kept; `--uniform-cell-size` is their cell size and the floor of the full grid's cell when `--grid-cell-cm` is absent; `--min-boxel-size` is the octree arm's finest cell. The bridge below runs the octree arm by default, and the full grid and voxbox with their flags. `tampura_on_sb/batch.py` runs several of these arms, and TAMPURA's own planner, on the same table seeds.

### The console and the run directory

`--log-level smart`, the default, shows a curated console: a banner, then the robot narrating its episode in the first person (what it is starting, what it sees, what it is thinking about before each plan and what the plan intends), one line per step with how the step went, the notable observations under it, warnings, and a closing verdict with one stats line. While the robot is busy, a colour pictogram of the action animates beside the status line and is erased when the activity ends. A terminal of at least 48 columns and 12 rows gets the pictogram, a smaller one gets a one-line status, and a captured console (a file or a pipe) gets plain text without colour or animation. `NO_COLOR` and `FORCE_COLOR` set the colour; `SB_CONSOLE_ASCII=1` swaps the glyphs for ASCII. The pictograms are data in `console/console_art.py`, generated by `tools/sprite_tool.py` from `tools/sprites/*.txt`.

The console reads events from the run logger and the narration; nothing in it feeds a decision. The raw stdout and stderr of the whole process (PyBullet, PDDLStream, FastDownward) go to `<run_dir>/console_debug.log`. `normal`, `quiet` and `verbose` leave the terminal raw. A script that reads the pipeline's stdout (`SUCCESS!`, the planning times) passes `--log-level normal`; under `smart` those lines are in the run's files.

Each run writes `logs/run_<timestamp>/`, which holds, among others:

| File | Content |
|------|---------|
| `run_<timestamp>.log` | Everything the run logged |
| `console_debug.log` | The raw stdout and stderr (`--log-level smart`) |
| `ledger.jsonl` | The event stream: plan results, dispatched steps with how they ended, belief changes of shadow fragments |
| `timing_summary.json` | Outcome, exit reason, plan count, planning times, voxbox's merge times (`total_merge_time_s`, `per_call_merge_time_s`, not in the planning times; 0 without `--grid-merge on`) and the run's configuration |
| `eye.log`, `eye.jsonl` | Textual snapshots of the world, the belief and the camera view, queried with `tools/eye.py` |
| `telemetry.log`, `telemetry.jsonl` | Frame-level poses, velocities, contacts and physical events |
| `boxel_data.json`, `problem_initial.pddl` | The boxel registry and the exported PDDL problem |

The eye PNGs (`eye_<k>_camera.png`, and `eye_<k>_gui.png` under the GUI) are written only with `--save-screenshots on`. `tools/prune_runs.ps1` compacts run data after 1 day and deletes run directories that hold no git-tracked file after 14 days; `tools/prune_screenshots.ps1` deletes eye PNGs after 7 days. Both only report what they would do unless run with `-Apply`.

### Flags

`parse_pipeline_args` in `pipeline_args.py` defines the flags of `test_full_pipeline.py` (`console/run_logger.py` re-exports it); the defaults below are the values in effect when a flag is absent. `python test_full_pipeline.py --help` lists all of them, and the Execution Pipeline page of the wiki has the full reference.

**Scene and goal**

| Flag | Default | Description |
|------|---------|-------------|
| `--scene default\|mixed\|scalability\|stack\|random-pairs` | `default` | Scene preset: the hand-placed scene (3 occluders, 4 targets, all boxes); diverse shapes; random placement with the counts below; N identical cubes without occluders; an occluder count drawn per seed from `--n-occluders` (a count or a range) with a hidden-target count drawn per seed from 1 to that count |
| `--goal holding\|stack\|find-and-tray-stack` | `holding` | Hold the target, hidden or visible; build a tower of `--stack-height` cubes; a two-cube tower on a tray (the base is a cube the first image shows, the top any other cube, seen or not) |
| `--n-occluders N\|LO-HI` | random-pairs `1-4`, else `3` | Occluders: a count, or for random-pairs a range drawn per seed, both ends included (scalability takes a count). Every target gets a colour no other object has, so at most 11 targets fit beside occluders, 12 without |
| `--n-targets N` | `4` | Targets (scalability scene) |
| `--n-hidden N` | `0` | Targets that must be hidden from the camera at spawn (scalability scene with `--goal holding` or `find-and-tray-stack`; needs `--n-occluders >= 1`; capped at `--n-targets`; 0 leaves it to the RNG) |
| `--n-extra-distractors N` | `0` | Visible distractor targets added to the hidden ones (random-pairs scene; `find-and-tray-stack` raises 0 to 1) |
| `--n-objects N` / `--stack-height N` | `3` / `2` | Cubes in the stack scene (at least the tower height) / tower height in cubes (at least 2; `--goal stack`) |
| `--seed N` | `0` | RNG seed for scene placement and for the global `random` and `numpy.random` generators. The random-pairs scene draws a fresh seed, and prints it, when the flag is absent. Seeds are pinned: a seed whose scene cannot be built fails the pre-flight (`[pre-flight] seed N rejected`) before the GUI opens |
| `--hide-from fixed\|arm` | `fixed` | The eye point a scene hides its hidden targets from (scalability and random-pairs scenes): the fixed overview camera, or the arm camera at its start configuration, so that a run with the arm camera starts with the target out of sight |
| `--allow-unwinnable` | off | No effect; kept so that command lines that pass it still parse. The pre-flight refuses a scene it cannot build, and a `find-and-tray-stack` scene that places no cube behind a block or fewer than two cubes |

With `--goal holding`, an explicit `--n-occluders` or `--n-targets`, or a positive `--n-hidden`, selects the scalability scene when `--scene` is left at `default`; `--goal stack` selects the stack scene. The random-pairs scene takes `--goal holding` or `find-and-tray-stack`, at least one occluder, and neither `--n-hidden` nor `--n-targets`.

**Planning**

| Flag | Default | Description |
|------|---------|-------------|
| `--planner ff-astar2\|ff-astar1\|ff-astar\|ff-wastar1\|ff-wastar2\|dijkstra` | `ff-astar2` | The FastDownward search PDDLStream runs for every action-plan search. `ff-astar2` is PDDLStream's own (eager weighted A* with the FF heuristic doubled, f = g + 2h); `ff-astar1` has f = g + h; `ff-astar` is plain A* with FF and no preferred operators; `dijkstra` is blind and cost-optimal. Plans execute as the planner returns them |
| `--max-plan-time F` | `1800` | Per-call PDDLStream budget in seconds |
| `--unit-costs` | off | Give every action cost 1 instead of the domain's costs (`place_hiding` 2, `stack` 3, all others 1) |
| `--search-sample-ratio F` | `0.25` | Sampling-to-search budget ratio of PDDLStream's adaptive loop (the library's own is 1.0) |
| `--search-effort-weight W\|off` | `1` | Weigh the effort of a stream result against action cost in the optimistic search, so the search prefers results already refined; `off` is PDDLStream's own, no weighting |
| `--search-initial-complexity N` | `3` | Stream complexity level the adaptive loop starts at; 0 is PDDLStream's own |
| `--sense-gate off\|strict` | `off` | Where a look may hypothesise a hidden target (and, in the M8 domain's `sense` path, what `(boxel_fits ?o ?shadow)` means): `off`, in every hidden fragment not known empty; `strict`, only in fragments in which a target-class box can rest fully occluded |
| `--corridor-test cell+object\|object` | `cell+object` | How placement-blocking corridor facts are tested: against the free cell's own bounding box and per-object virtual boxes, or against the per-object virtual boxes only |
| `--path-check-step F` | `0` | Resolution of every motion-plan collision check, in radians of the largest-moving joint between samples; 0 is a fixed 8 samples per edge, 0.0286 is what an RRT edge already gets |
| `--path-check-diag` | off | Report, for every trajectory the motion stream yields, how many interior segments pass only with the gripper relaxed |

**Discretization**

| Flag | Default | Description |
|------|---------|-------------|
| `--baseline semantic\|uniform` | `semantic` | Free-space discretization: octree with cell merging (the octree arm), or a static uniform 3D grid (`world/uniform_grid.py`) whose lattice stays fixed across replans while only the cell labels change |
| `--grid-scope free\|all\|cells` | `free` | With `--baseline uniform`: `free` cuts only free space into cells; `all` puts the lattice over the whole workspace, every hidden region becoming the whole cells it shares volume with, and objects keep their own boxels; `cells` is the full grid of cells only (see [The arms](#the-arms)). Refused without `--baseline uniform` |
| `--grid-cell-cm F` | auto | With `--grid-scope cells`: the cell size in cm, exactly, 0.5 to 80; unset, the larger of `--uniform-cell-size` and the automatic size (the largest object plus 1 cm, rounded up to a whole cm) |
| `--grid-hidden-rule any\|5pct\|51pct` | `any` | With `--grid-scope cells`: when a cell is unknown, by the camera's rays through points strictly inside the cell (`any`: one hidden point; `5pct`, `51pct`: more than 5 % or 51 % of all its points hidden) |
| `--grid-xy w\|tampura` | `w` | With `--grid-scope cells`: the x and y region the lattice is cut from before the cut at the arm's reach: the table window, or (bridge only) TAMPURA's visibility region |
| `--grid-look cell\|group` | `cell` | With `--grid-scope cells`: each look aims at one unknown cell, or at a group of unknown cells that share faces (at most 20 cm in x and y) |
| `--grid-merge on\|off` | `off` | With `--grid-scope cells`: `on` is voxbox, the cells merged into boxels before every plan call (`world/voxbox.py`) |
| `--uniform-cell-size F` | `0.05` | Edge of a cell of `--baseline uniform` when `--grid-cell-cm` is absent, in metres; raised to the automatic size (the largest object extent plus 1 cm, rounded up to a whole cm) so `place` can fit |
| `--min-boxel-size F` | auto | Smallest free-space octree leaf for the octree arm, in metres. Auto is the largest object extent plus 1 cm, rounded up to a whole cm; an explicit value is used as given, also below that. The hidden regions are split no finer than this size, and the unseen regions of the first image are this high. Object boxels are unaffected |

**Model tweaks**

| Flag | Default | Description |
|------|---------|-------------|
| `--m8 off\|on` | `on` | M8, the pose belief: a pick is gated on the object's pose being known. The look domains are generated from the M8 domain `pddl/domain_pddlstream_m8.pddl`, so every look needs `--m8 on` and a command line with `--m8 off` is refused; the M8 domain itself, with `sense` and the wrist-camera `observe`, is loaded only by a caller of `main()` that asks for no look |
| `--m9 off\|on` | `on` | M9: object-fitted grasps (yaw and extents of the top-face rectangle) instead of the bounding-box grasp candidates |
| `--m10 off\|on` | `on` | M10: a failed pick that touched the target makes its pose unknown, with no in-action retry |
| `--pick-aperture-from-pose off\|on` | `on` | M8's aperture rule: open the pads to the pinch half-width plus the pose radius plus 8 mm, capped at the finger limit |
| `--sense-over-region off\|on` | `on` | In the M8 domain's `sense` path only (no command-line run has it): sense a region from the target's pick configuration over it when the arm there keeps out of the eye's view, then pick from there; `off` returns the arm to a static view spot before every sense |
| `--m7 off\|on` | `on` | In the M8 domain's `sense` path only (a look does not run this code): a sense that finds a registered body again keeps its still-hidden fragments and carves the new ones against every fragment, or drops them unrendered (`off`) |
| `--grasp-width-outline off\|on\|top` | `top` with `--m9 on`, else `off` | Pick fix A: size the pinch on the body's outline instead of the wider of the fitted rectangle and the registry box; `top` uses only the pixels in the top 16.25 mm, the band the pads can touch |
| `--grasp-aim-fitted off\|on` | `on` with `--m9 on`, else `off` | Pick fix C: the reach check, the blocked-pick descent and the pick aim at one point, the fitted centre |
| `--grasp-fit-first off\|on` / `--fitted-size-uncapped off\|on` | `off` / `off` | Pick fix B (a body with no fitted pose is not picked from its box until one complete wrist view; needs `--m8 on --m9 on`) and fix D (the fused top-face rectangle is not cut at the 76 mm grip limit) |
| `--pick-arrival-check off\|on` | `on` | A pick whose hand ends, by the arm's joint readings, farther from its grip pose than half the object's estimated width plus 10 mm fails before the fingers close |
| `--pick-floor-mm F` | 13.25 | The pick's contact floor: the lowest height above the table of the grasp point; a scene that declares its own floor keeps it (find_dice: 13.2) |
| `--pick-blockers off\|on` | `off` | On: before every plan the hand's way down to each pick is tested in the plan twin, and a body in it blocks that pick until a plan moves it (needs `--look boxel`) |
| `--slip-fixes NAMES` | the four defaults | Comma list of the die-slip fixes. The four defaults are `solver_iters`, `force_hold`, `pose_radius_keep` and `grasp_wrist_home`; `carry_hold_check` and `carry_trapezoid` are off unless named (`default,carry_trapezoid` adds one to the defaults); `none` switches all off |
| `--grip-squeeze-mm F` | `0.5` | How far inside the measured width the pick's close holds the pads, in mm |
| `--look boxel\|centred\|on` | `boxel` | The look action: from a free-space boxel (the generated domain `pddl/domain_pddlstream_look.pddl`; `on` is the same) or the object-centred look (`pddl/domain_pddlstream_look_centred.pddl`) |
| `--eye arm\|fixed` | `arm` | The camera: `arm`, every image comes from the arm camera, the first at the start configuration; `fixed`, the thesis camera setup: the table's fixed camera is the only camera and the hand camera renders nothing (needs `--look boxel` and `--lw1 off`, takes none of the arm camera's switches). `--eye-start-tilt DEG` and `--eye-start-joints` set the arm camera's start view (default 30 degrees below the horizon on our table) |
| `--interior-regions off\|on` | `on` | The space under an object whose class declares a cavity is a hiding region, searched by moving the object away (`on`), or no such region (`off`) |
| `--seen-rule off\|on` | `off` | At the first picture, a partly seen voxel the minimum boxel size keeps whole counts as seen when its part out of sight cannot hold a whole cube of the scene's smallest object: it is left out of the hidden regions and out of the first free space. The octree arm only (refused with `--baseline uniform`) |
| `--depth-noise off\|kinect` | `off` | Axial Kinect-style noise on the executing camera's depth, seeded by the scene seed |
| `--truth-tripwire off\|count\|strict` | `off` | Which code reads the simulator's true state: `count` counts every such read by label into the run record, `strict` ends the run on a read from code not declared simulator side |
| `--lw1 off\|literals\|fluents` | `off` | Plan the boxel look with LW1's planning model, written by hand as PDDL (needs `--pick-blockers off`) |
| `--task-search off\|ff\|ff-30s\|fd-unit\|ff+fd` | `off` | What runs the optimistic search: Fast Downward (`off`) or FF v2.3 (`ff`, `ff-30s`); `fd-unit` and `ff+fd` are diagnostics |

**Output and logging**

| Flag | Default | Description |
|------|---------|-------------|
| `--no-gui` | off | Headless: no PyBullet window |
| `--setup-only` | off | Build the scene and the boxels, draw them, and stop before any planning; with the GUI the window stays open for 30 minutes |
| `--no-boxel-viz` | off | Keep the GUI but skip drawing the boxel boxes and labels |
| `--show-free` | off | Include free-space boxels in the overlay |
| `--gui-page off\|on` | `off` | Under the GUI: open our own window without PyBullet's panels and serve a page for a browser beside it, with the console and the robot camera's three pictures (`console/gui_page.py`; the address is printed). Display only; `run` asks for it in a window run |
| `--log-level smart\|normal\|quiet\|verbose` | `smart` | Console style (see above). `normal`, `quiet` and `verbose` leave stdout raw and set the console log level to INFO, WARNING and DEBUG. The run log always captures everything |
| `--save-screenshots off\|on` | `off` | Save the robot camera's `eye_<k>_camera.png` and, under the GUI, `eye_<k>_gui.png` at the initial observation, after each place and stack, and at the end of the run (a look saves none); debugging only. `BOXEL_EYE_IMAGES=0` vetoes them |
| `--telemetry` / `--no-telemetry` | on headless, off under the GUI | The world telemetry recorder: every body pose, velocity, tilt and contact at frame resolution, plus physical events (fling, grip loss, topple, off-support, joint jump). Nothing it writes reaches the console |
| `--world-counts auto\|on\|off` | `auto` | Count drops and collisions for the run's record (`drops`, `collisions`, `clean_success` in `timing_summary.json`), also under `--no-telemetry`; nothing in the pipeline reads the counts |
| `--telemetry-period F` | `0.05` | Telemetry frame cadence in simulated seconds |
| `--telemetry-heartbeat F` | `0.5` | Cadence in simulated seconds of the where-is-everything dump in the run log |

### TAMPURA bridge

`tampura_bridge/` runs this pipeline inside TAMPURA's `find_dice` environment, seed for seed. TAMPURA's rollout, environment and reward run untouched, apart from the changes the gates declare (`DECLARED_THEIR_CHANGES` in `tools/bridge_gates.py`): the import fix that `scripts/setup.sh` applies, and a two-line crash fix in TAMPURA's belief counts that the script does not apply. The bridge's policy returns one action, `boxel_episode`, whose execution runs a whole episode of this pipeline in TAMPURA's executing world, and the terminal observation comes from physical readback. The bridge runs the octree arm by default and the full grid or voxbox when its discretization flags ask for them, and its environment reads the simulator's segmentation mask, while on our table the camera images are segmented by the method itself (`sensing/own_segmentation.py`, `world/own_eye.py`). `./run.sh tampura` (`run tampura` on Windows) starts the driver; the driver itself runs from TAMPURA's `tampura_environments` directory:

```bash
PYTHONHASHSEED=0 PYTHONPATH=<repo>:<pddlstream_lib>:<their tampura>:<their envs> \
  <python> <repo>/tampura_bridge/run_bridge_on_finddice.py --global-seed 0 --vis 0
```

`PYTHONHASHSEED=0` is part of the command: the gates fail an episode started without it (G19h), and its outcome is then `gate_failed`.

With no option this runs the paper's setup (the look from a boxel, the arm camera, interior regions on).

`--global-seed` is required, `--vis 1` opens the GUI (`--draw boxels,cameras` and `--gui-page on` add the drawings and the page beside the window), `--save-dir` names the episode directory (`bridge_episode.json`, with the pipeline's run directory under `ours/`) and `--max-plan-time` defaults to 900. The flags `--m7`, `--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose`, `--sense-over-region`, `--grip-squeeze-mm`, `--search-effort-weight`, `--search-initial-complexity`, `--slip-fixes`, `--save-screenshots`, `--look`, `--lw1`, `--eye` (only `arm`), `--interior-regions`, `--pick-blockers`, the pick fixes (`--grasp-width-outline`, `--grasp-aim-fitted`, `--grasp-fit-first`, `--fitted-size-uncapped`), `--corridor-test`, `--task-search` and `--world-counts` are passed through under the same names and defaults, and so are the discretization flags `--baseline` (`semantic`, `uniform`), `--grid-scope` (`free`, `cells`), `--grid-merge`, `--grid-cell-cm`, `--grid-hidden-rule` and `--grid-xy`; with `--grid-scope cells` the episode loads the cells domain. A headless run stops when TAMPURA loads a scene other than the one pinned for the seed (G19) unless `--allow-g19-mismatch 1` is given; a GUI run goes on and is never scored. The exit code is 0 exactly when the outcome field is success; the field combines TAMPURA's last reward, any error and the ledger gates.

`tools/bridge_gates.py` checks the runs against the gates that keep the comparison honest (no welds, no teleports, no ground-truth reads feeding a decision), and `tampura_bridge/gate_hooks.py` holds the runtime gates. `tools/_bridge_campaign.py` and `tools/_bridge_report.py` run and report a campaign of both arms, TAMPURA and ours, on seeds 0 to 19; `tools/cluster/` holds the Slurm scripts. `tampura_on_sb/` is the reverse: TAMPURA's planner and its `find_dice` task model on the scene `run boxels` builds (see its `README.md`).

### Wumpus and Doors

`wumpus/` is a 3-D Wumpus world on LW1's cell names (`p<i>-<j>`): a PyBullet scene with a mobile Panda and a head camera that sees only its own cell, and a world from LW1's hidden states or a seeded random generator (`wumpus/world.py`, `wumpus/env.py`). `run wumpus -Seed 3 -Size 10` (or `./run.sh wumpus --seed 3 --size 10`) starts `wumpus/run_wumpus.py --size N --seed S --vis V --save-dir DIR`, which writes `episode.json` with every step, the outcome, the wall times and the drops and collisions. `--controller explore` (the default) is a propositional test controller; `--controller lw1` is LW1 driving the robot (`wumpus/lw1_driver.py`) and needs LW1's patched binary, which is not part of the repository, so without it the run refuses. With `--continuous` the command goes to `wumpus/run_plane.py`, the continuous Wumpus: `--world classic` (one wumpus, one pit and one gold at real positions; the default) or `--world diagonal` (the default with `--walk` or `--demo`), and `--controller hand|ours|oursg|lw1|lw1a|lw1p`: `hand` is the key drive (the default), `ours` plans with PDDLStream over boxels and `oursg` over a fixed grid of places; the `lw1` controllers run LW1 itself (`lw1` over the same boxels, `lw1a` and `lw1p` LW1 alone on a fixed grid and on unit cells), so they need LW1's patched binary as well. On the diagonal world `--merge on`, the default, merges the quiet unit squares into larger boxels. `wumpus/plane_eval.py` runs the planner arms headless, one process per episode (`--arm ours`, `oursg`, `lw1`, `lw1a` or `lw1p` on the classic world; `ours` and `lw1` on the diagonal one).

Doors and the classic world of the continuous Wumpus read LW1's benchmark files (its Doors problems and hidden states, its Wumpus hidden states) from a checkout of LW1's repository at `/root/lw1-work/cp2fsc-and-replanner`, a path fixed in `doors/run_doors.py` and `wumpus/plane_classic.py`; the LW1 runs (`--controller lw1`, `lw1a`, `lw1p`, `--system lw1`) also need LW1's binaries under `/root/lw1-work`. Neither is part of the repository, and `scripts/setup.sh` does not fetch them. `run wumpus` without `--continuous`, and `--continuous --world diagonal`, need none of it.

`doors/` is LW1's Doors benchmark: `run doors -Size 13 -Seed 1` runs `doors/show_doors.py` (our arm step by step in the console and in a 3-D window; `-Args '--system lw1'` runs LW1 on the same hidden state and replays its moves in the window, `--show-truth` marks the real doors, `--view grid` draws the plain grid in the console).

### Tests

```bash
uv run pytest                          # tests/ and tampura_bridge/tests/ (see pyproject.toml)
uv run pytest tests/test_voxbox.py     # one file
```

The tests cover the console, the launchers (`run.ps1`, `run.sh`), the look action and its domains, the pick fixes, the grid arms (`test_grid_cells.py`, `test_grid_scope.py`, `test_voxbox.py`, `test_voxel_info.py`), the own segmentation, the Wumpus package, `tampura_on_sb/` and the bridge (gates, ledger, runtime hooks). `tests/readable/` holds replay pins of recorded episodes.

### Layout

| Folder or file | Content |
|----------------|---------|
| `test_full_pipeline.py`, `pipeline_args.py`, `episode_state.py` | The pipeline's entry point (setup, plan, act, sense loop), its command line and the state one episode shares |
| `run.ps1`, `run.sh`, `scripts/setup.sh` | Launchers and the one-step setup |
| `world/` | The scene and its environment, the boxel registry, shadows, free space (octree, cell merger), the uniform grid and voxbox, the interior regions, the world counts, the own eye |
| `sensing/` | Perception, the belief, the look action and its views, the arm camera, the own segmentation, pose beliefs |
| `planning/` | PDDLStream integration, streams, the generated domains (look, cells, pick blockers, LW1), the FF seam |
| `acting/` | Executing picks, places, stacks and sensing, the robot's motion, the slip fixes, LW1's deduction steps |
| `pddl/` | The PDDL domains, the stream file and the Wumpus domains |
| `console/` | The run logger and the ledger, the curated console, the GUI page, telemetry, the truth tripwire, the boxel drawing |
| `tampura_bridge/`, `tampura_on_sb/` | Our pipeline inside TAMPURA's `find_dice`; TAMPURA's planner on our table |
| `wumpus/`, `doors/` | The Wumpus world and LW1's Doors |
| `evaluation/`, `eval_results/` | The matrix sweep runner, the plotter, the seed corpus and sweep logs |
| `tools/` | Run inspection (`eye.py`), campaign and gate scripts, cluster job scripts (`tools/cluster/`), pruning, scene generators |
| `tests/` | The unit tests |

## Documentation

Open the **Wiki** tab in the repository; its Home page lists every page.

Detailed documentation lives there, including:

| Page | What it covers |
|------|---------------|
| Architecture Overview | Module dependencies, data flow diagrams, file structure |
| Scene Environment | PyBullet setup, camera model, scene presets, object detection |
| Spatial Reasoning | Shadow calculation, free-space octree, cell merging, the full grid and voxbox |
| Planning System | PDDLStream integration, problem construction, replanning |
| Look and Arm Camera | The look action, the arm and fixed cameras, interior regions |
| Robot Control and Streams | IK, RRT-Connect motion planning, grasp sampling |
| Execution Pipeline | End-to-end walkthrough, goal modes, action handlers, the full CLI reference, logging and reporting, a concrete scenario |
| Core Data Structures | All types, dataclasses, and enums |
| PDDL Domain Reference | Predicates, actions, streams, PDDL/Python alignment |
| Evaluation Framework | `evaluation/eval_runner.py` matrix sweeps, `evaluation/eval_plotter.py` figures and tables, the pre-vetted seed corpus, baselines, A/B evaluation between code states, the TAMPURA bridge campaigns, run data retention, a typical workflow |
| Design Decisions | Rationale for key choices and proposal deviations |
| Wumpus World | The `wumpus/` package: world, environment, controllers |
| Known Issues and Roadmap | Open issues, resolved items, future work |

## License

MIT
