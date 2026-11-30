"""Watch one Doors state in the console, step by step (display only: both arms decide as in the runs).

    python doors/show_doors.py --size 05 --state 1 --system sb  [--pace 0.4] [--view grid]
    python doors/show_doors.py --size 05 --state 1 --system lw1
    ... --vis 1               also a 3-D window (doors/view.py); run.ps1's doors word passes it
    ... --show-truth          the window marks the real doors, for the viewer only
    ... --paint-frames DIR    the window's content as pictures, off screen (DIR/frame_NNN.png, frames.json)

State k is LW1's hidden state k (h01.. at 5x5, h001.. at 7x7, h0001.. above), as in the runs.

sb, --view smart (the default; Hani, 20 Nov: our system run by hand shows the curated console):
the console of run boxels and run wumpus (console_ui with doors/console_words.py): the robot says
what it knows and what it will do, every move and check has its drawing and one line, the grid
below follows every check; the run log, ledger and raw output go to bf/gui_runs/doors_sb_*.
sb, --view grid: the plain grid view below.

sb: our arm (doors/sb_doors.py, unchanged) on DoorsEnv.  The grid is drawn at the start and after
every move: R the robot, G the goal, . a cell of a column without a door, D the door cell the robot
has found, x a door cell the robot has ruled out, ? a door cell still possible for the robot, and,
shown to you only (the robot never reads it), a lower-case d where the door really is while the
robot does not know it yet.  One line per planner call: its number, where it starts, the plan's
length and time.  The robot's knowledge on the grid is redrawn here from the bits the env gives,
with the same reading as the arm (a 'yes' finds the door to the right and closes the rest of that
column, a 'no' rules that one cell out, a refused move rules its cell out).
lw1: LW1 with FF on the same state (their binary, their simulator); its replans and its plan.

The window (--vis 1; off by default, so nothing that calls this script opens one): the grid in 3-D,
every wall cell as the ROBOT knows it (the `known` dict below: block blue-grey while the door is
possible, near black when ruled out, a green tile where the door was found), the goal, the robot's
cell, the cells walked and the plan's path after every planner call.  The real doors are marked only
with --show-truth; without it the view is not given the hidden state.  The arm never reaches the
view (sb_doors._Blind) and the view returns nothing: the moves, bits and planner calls are the same
with and without it (tests/test_doors_view.py).  The episode's wall time includes the drawing, as it
includes --pace, and the arm's 600 s limit (sb_doors.run_sb_doors, max_time) counts both.
lw1 in the window: with the options below its output holds the executed actions in order (the PLAN
list, printed when it ends) and the number of planner calls, but no percept and not where it
replanned.  So its path is replayed after its run, one move per --pace, and its knowledge is not
drawn.  (Its source has a print option for what it sensed, solver:print:sensed-literals in lw1.cc;
it is not used here.)

The pipeline lock is the launcher's, as for every run: `run doors` (run.ps1, run.sh) holds it
around this script; a call by hand goes under `flock /root/sb_pipeline.lock`.
The window stays --hold seconds at the end.
"""
import argparse
import contextlib
import io
import os
import re
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT in sys.path:          # first, ahead of doors/ (its world.py is not main's world package)
    sys.path.remove(ROOT)
sys.path.insert(0, ROOT)

from console import console_ui                                # noqa: E402


def _smart_wanted(argv):
    """--system sb (the default) with --view smart (the default), and not --help."""
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument('--system', default='sb')
    pre.add_argument('--view', default='smart')
    pre.add_argument('-h', '--help', action='store_true')
    try:
        ns = pre.parse_known_args(argv)[0]
    except SystemExit:
        return False
    return ns.system == 'sb' and ns.view == 'smart' and not ns.help


if __name__ == '__main__' and _smart_wanted(sys.argv[1:]):
    console_ui.install_early(__name__, argv=[])   # before pddlstream's imports, as the other entry points

from doors import sb_doors                                     # noqa: E402
from doors.gridenv import DoorsEnv                             # noqa: E402
from doors.run_doors import BENCH, hfile                       # noqa: E402
from doors.world import DoorsWorld, cell_cr, cell_name         # noqa: E402

W = '/root/lw1-work'


class ShownEnv(DoorsEnv):
    """DoorsEnv that draws the grid after every call; the arm sees the same answers."""

    def __init__(self, world, pace, view=None):
        super().__init__(world)
        self.pace = pace
        self.known = {}                  # door cell -> 'D' | 'x', as the arm reads the bits
        self.k = 0
        self.view = view                 # doors/view.py's DoorsView or None; display only

    def _learn(self, cell, bit):
        if bit is None:
            return
        col, row = cell_cr(cell)
        right = cell_name(col + 1, row)
        if bit:
            for r in range(1, self.world.n + 1):
                self.known[cell_name(col + 1, r)] = 'x'
            self.known[right] = 'D'
        elif self.known.get(right) != 'D':
            self.known[right] = 'x'

    def rows(self):
        """The text grid, one string per row."""
        n = self.world.n
        rows = []
        for row in range(1, n + 1):
            out = []
            for col in range(1, n + 1):
                c = cell_name(col, row)
                if c == self.pos:
                    ch = 'R'
                elif c == self.world.goal:
                    ch = 'G'
                elif col in self.world.doors:
                    ch = self.known.get(c) or ('d' if self.world.doors[col] == row else '?')
                else:
                    ch = '.'
                out.append(ch)
            rows.append(' '.join(out))
        return rows

    def draw(self, line, event='sense'):
        head = f'[{self.k:3d}] {line}'
        print('\n' + head)
        for row in self.rows():
            print('      ' + row)
        sys.stdout.flush()
        if self.view is not None:
            self.view.show(self.pos, self.known, head, event)
        if self.pace:
            time.sleep(self.pace)

    def perceive(self):
        r = super().perceive()
        self._learn(r['cell'], r['door_in_my_row'])
        bit = r['door_in_my_row']
        said = 'no door column to the right' if bit is None else (
            'the door to the right IS in my row' if bit else 'the door to the right is not in my row')
        self.draw(f'sense at {r["cell"]}: {said}', 'sense')
        return r

    def move(self, cell):
        res = super().move(cell)
        self.k += 1
        if res.get('blocked'):
            self.known[cell] = 'x'
            self.draw(f'move to {cell}: REFUSED, the cell is closed', 'refused')
        elif res.get('ok'):
            self.draw(f'move to {cell}', 'move')
        return res


def viewed_solve(view, solve):
    """The planner call as it is; afterwards the window gets the cells of its plan.  The call's
    result is returned as it came and its time was taken inside `solve`."""
    if view is None:
        return solve
    count = [0]

    def call(init, goal, max_time):
        out = solve(init, goal, max_time)
        count[0] += 1
        plan = out[0]
        here = next(f[1] for f in init if f[0] == 'at')
        view.show_plan(count[0], here, None if plan is None else [str(a[2]) for a in plan])
        return out
    return call


def make_view(a, p, h):
    """The 3-D view when --vis 1 or --paint-frames asks for one, else None (and doors/view.py is
    not imported, nor pybullet with it).  The hidden doors reach it only with --show-truth."""
    if not (a.vis or a.paint_frames):
        return None
    from doors.view import DoorsView
    w = DoorsWorld.from_files(p, h)
    sb = a.system == 'sb'
    who = 'our arm' if sb else 'LW1, its printed PLAN replayed after its run (no percepts in its output)'
    return DoorsView(w.n, w.start, w.goal, w.door_cols, truth=dict(w.doors) if a.show_truth else None,
                     gui=bool(a.vis), frames_dir=a.paint_frames, knows=sb,
                     title=f'Doors {w.n}x{w.n}, LW1 hidden state {a.state}, {who}')


def show_sb(p, h, pace, view=None):
    env = ShownEnv(DoorsWorld.from_files(p, h), pace, view)
    orig = sb_doors.solve
    calls = []

    def shown_solve(init, goal, max_time):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            plan, dt, summary = orig(init, goal, max_time)
        calls.append(dt)
        here = next(f[1] for f in init if f[0] == 'at')
        print(f'\n  planner call {len(calls)} from {here}: '
              f'{"no plan" if plan is None else str(len(plan)) + " moves"} ({dt:.2f} s)', flush=True)
        return plan, dt, summary

    sb_doors.solve = viewed_solve(view, shown_solve)
    try:
        res = sb_doors.run_sb_doors(env)
    finally:
        sb_doors.solve = orig
    sb = res['sb']
    print(f'\n{res["outcome"]}: {res["reason"]}; {sb["moves"]} moves, {sb["blocked"]} refused, '
          f'{sb["planner_calls"]} planner calls, planning {sb["planning_s"]:.2f} s, {sb["wall_s"]:.1f} s in all')


def show_sb_smart(size, state, p, h, pace, view=None):
    """Our arm under the curated console (doors/console_words.py); the arm is unchanged."""
    from console.run_logger import RunLogger
    from doors import console_words as cw
    log_dir = os.path.join(ROOT, 'archive', 'tampura_bridge_plan_2026-10-25', 'bf', 'gui_runs',
                           f'doors_sb_p{size}_h{state}')
    logger = RunLogger(verbosity='smart', log_dir=log_dir)
    res = {'outcome': 'error', 'reason': 'not run', 'sb': {}}
    try:
        console_ui.startup(f'Loading Doors {int(size)}x{int(size)}, LW1 hidden state {state}')
        env = ShownEnv(DoorsWorld.from_files(p, h), 0.0, view)   # its grid prints go to the run log only
        cw.begin(env, size, state, pace=pace)
        orig = sb_doors.solve
        sb_doors.solve = viewed_solve(view, cw.narrated_solve(env, orig))
        try:
            res = sb_doors.run_sb_doors(cw.NarratedDoorsEnv(env))
        finally:
            sb_doors.solve = orig
        sb = res['sb']
        print(f'{res["outcome"]}: {res["reason"]}; {sb["moves"]} moves, {sb["blocked"]} refused, '
              f'{sb["planner_calls"]} planner calls, planning {sb["planning_s"]:.2f} s, '
              f'{sb["wall_s"]:.1f} s in all ({cw.paced_s():.1f} s of it the console pace)')
        cw.outcome(res, size, state)
        cw.episode_files(logger.run_dir, size, state, res['outcome'])
    finally:
        logger.close()
    return 0 if res['outcome'] == 'success' else 1


_LW1_STEP = re.compile(r'^(?:PLAN:)?\s*(\d+) : (\S+)\s*$')
_LW1_MOVE = re.compile(r'^move_(p\d+-\d+)_(p\d+-\d+)$')


def lw1_actions(lines):
    """The actions of LW1's printed PLAN, in order: the lines 'PLAN:    0 : start_p1-3',
    '         1 : post-action-4', '         2 : move_p1-3_p1-2', ... up to its 'stats:' line.
    This is all of its run that its output holds: no percept, and not where it replanned."""
    acts, on = [], False
    for line in lines:
        if line.startswith('PLAN:'):
            acts, on = [], True
        elif line.startswith('stats:'):
            on = False
        m = _LW1_STEP.match(line) if on else None
        if m and int(m.group(1)) == len(acts):
            acts.append(m.group(2))
    return acts


def replay_lw1(view, acts, calls, pace):
    """LW1's moves in the view, one after another (after its run: the list is printed at its end).
    Its other actions (start_, post-action-N) are not drawn.  False when there is no move or a
    move does not start where the replay stands; the replay stops there and the view says so."""
    moves = [(i, m.group(1), m.group(2)) for i, m in ((i, _LW1_MOVE.match(a)) for i, a in enumerate(acts)) if m]
    if not moves:
        view.show(view.start, {}, "no move in LW1's output: nothing to replay", 'lw1')
        return False
    pos = view.start
    for k, (i, a, b) in enumerate(moves, 1):
        if a != pos:
            view.show(pos, {}, f'replay stopped: its action {i} leaves {a}, the replay is at {pos}', 'lw1')
            return False
        pos = b
        view.show(pos, {}, f'move {k} of {len(moves)}: to {b}  ({calls} planner calls in all)', 'lw1')
        if pace:
            time.sleep(pace)
    return True


def show_lw1(size, p, h, view=None, pace=0.0):
    if view is not None:
        view.show(view.start, {}, 'LW1 is running; its moves are replayed when it ends', 'lw1')
    cmd = [f'{W}/cp2fsc-and-replanner/src/lw1', '--max-time', '600', '--planner-path', f'{W}/ff/FF-v2.3',
           '--tmpfile-path', f'{W}/tmp', '--options=lw1:strict', os.path.join(BENCH, 'd.pddl'), p, h]
    os.makedirs(f'{W}/tmp', exist_ok=True)
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    show = False
    stats = ''
    said = []
    for line in proc.stdout:
        if line.startswith('solving problem'):
            show = True
        if line.startswith('stats:'):
            stats = line
        if show:
            print(line, end='', flush=True)
            said.append(line)
    proc.wait()
    m = re.search(r'(\d+) \(plan-size\) (\d+) \(as-calls\).*?(\S+) \(total-acc-time\)', stats)
    if m:
        print(f'\nLW1: {int(m.group(1)) - 1} moves (its plan size {m.group(1)} counts the start action), '
              f'{m.group(2)} planner calls, {float(m.group(3)):.2f} s')
    if view is not None:
        if not replay_lw1(view, lw1_actions(said), m.group(2) if m else '?', pace):
            print(f'the window: {view.status}', flush=True)
    return proc.returncode


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--size', default='05', help='05, 07, 09, ... 19')
    ap.add_argument('--state', type=int, default=1)
    ap.add_argument('--system', choices=['sb', 'lw1'], default='sb')
    ap.add_argument('--pace', type=float, default=0.4, help='seconds each drawing stays (sb)')
    ap.add_argument('--view', choices=['smart', 'grid'], default='smart',
                    help='sb: smart (default) is the curated console, grid the plain grid view')
    ap.add_argument('--vis', type=int, default=0, help='1: also the 3-D window (run.ps1 passes it)')
    ap.add_argument('--show-truth', action='store_true',
                    help='the window marks the real doors, for the viewer only')
    ap.add_argument('--paint-frames', metavar='DIR', default=None,
                    help="the window's content as pictures, off screen: DIR/frame_NNN.png, frames.json")
    ap.add_argument('--hold', type=float, default=10.0, help='seconds the window stays at the end')
    a = ap.parse_args()
    size = f'{int(a.size):02d}'
    p = os.path.join(BENCH, f'p{size}', 'p.pddl')
    h = os.path.join(BENCH, f'p{size}', 'broken-hidden', hfile(size, a.state))
    print(f'Doors {int(size)}x{int(size)}, LW1 hidden state {a.state} ({os.path.basename(h)}), '
          f'{"our arm" if a.system == "sb" else "LW1"}', flush=True)
    rc = 0
    view = make_view(a, p, h)
    if a.system == 'sb' and console_ui.installed():
        rc = show_sb_smart(size, a.state, p, h, a.pace, view)
    elif a.system == 'sb':
        show_sb(p, h, a.pace, view)
    else:
        rc = show_lw1(size, p, h, view, a.pace)
    if view is not None:
        if a.paint_frames:
            print(f'{len(view.frames)} pictures in {a.paint_frames} ({view.render_s:.1f} s of drawing)', flush=True)
        view.hold(a.hold)
        view.close()
        if view.gui and not console_ui.installed():
            # pybullet's GUI teardown segfaults at interpreter exit after a GUI run
            # (console_ui.finish); without the console the process is ended here the same way.
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(rc)
    return rc


if __name__ == '__main__':
    console_ui.finish(main())     # sys.exit(main()) without the console
