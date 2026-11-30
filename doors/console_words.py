"""The curated console (console_ui) for one Doors state of our arm (2026-11-20).

Hani (20 Nov): a run of our system launched by hand shows the curated console of run boxels,
run tampura and run wumpus, with a fitting drawing for every action.  doors/show_doors.py
--system sb uses it (its --log-level smart, the default); the counted runs (run_doors.py,
sb_batch.sh) never import this module and keep one line per state.

As wumpus/narrate.py and wumpus/console_words.py do for the Wumpus world: NarratedDoorsEnv and
narrated_solve write run_logger ledger rows around the env's calls and the planner call, and
DoorsTask phrases them.  The arm (doors/sb_doors.py) is unchanged and sees the same answers;
nothing here feeds a decision.  The grid under every percept is drawn from the bits the env
gives, with the arm's reading (show_doors.py's ShownEnv), plus, for the human only, where the
door really is (a lower-case d) while the robot does not know it.

Drawings (console_art): move -> drive, perceive -> look_down (the scan of the door column to the
right); a refused move turns the drawing to fall for a moment.  Thinking and start-up are the
shared ones.  Sounds: the shared effects; a door found is `found`, a refused move `warn`.
"""
import contextlib
import io
import time

from console import console_ui, run_logger
from console.console_ui import _mark, _plural, _secs, _short_path

from doors.world import cell_cr, cell_name

_S = {'plans': 0, 'plan_times': [], 'step': 0, 'task': None}


def _go(run):
    *via, last = run
    if not via:
        return f'go to `{last}`'
    if len(via) > 3:
        through = f'`{via[0]}`, `{via[1]}` and {len(via) - 2} more cells'
    elif len(via) == 1:
        through = f'`{via[0]}`'
    else:
        through = ', '.join(f'`{c}`' for c in via[:-1]) + f' and `{via[-1]}`'
    return f'go to `{last}` through {through}'


class DoorsTask:
    """console_ui.set_task's words for Doors (see console_ui.Console._tw)."""

    def __init__(self, env, pace=0.4):
        self.env = env                    # the shown env: the grid and the truth for the human only
        self.pace = max(0.0, float(pace))
        self.paced = 0.0
        self.know = {}
        self.result = None
        self.pending = []
        self.final = {}
        self._held = 0.0

    # ----- the pace (as wumpus/console_words.py) --------------------------------

    @staticmethod
    def _animated(console):
        live = console._live
        return live is not None and live.get('mode') == 'block'

    def _hold(self, console, seconds):
        if seconds > 0 and self.pace > 0 and self._animated(console):
            time.sleep(seconds)
            self.paced += seconds
            self._held += seconds

    @staticmethod
    def _show_now(console):
        live = console._live
        if live is not None:
            live['show_at'] = live['t0']

    def _hold_until_pace(self, console):
        live = console._live
        if live is not None:
            self._hold(console, live['t0'] + self.pace - time.perf_counter())

    # ----- the words ------------------------------------------------------------

    def describe_step(self, console, action, args):
        cells = [str(a) for a in (args or [])]
        if action == 'move':
            return f'Moving to `{cells[0]}`' if cells else 'Moving'
        if action == 'perceive':
            return 'Checking the door column to my right'
        return None

    def intention(self, console, actions):
        run = [str(a[1]) if len(a) > 1 else '?' for a in actions if str(a[0]) == 'move']
        return _go(run) + ' (the goal)' if run else None

    def sprite_for(self, console, action, args):
        return {'move': 'drive', 'perceive': 'look_down'}.get(action)

    def think_lines(self, console, plan_no):
        k = self.know
        head = ([(console.g('think') + ' ', 'magenta')]
                + _mark(f"Thinking{console.g('ell')} how to reach the goal `{k.get('goal', 'G')}`"))
        lines = []
        if k:
            lines.append(f"{_plural(k.get('door_columns', 0), 'door column')}, "
                         f"{k.get('found', 0)} of them found, "
                         f"{_plural(k.get('possible', 0), 'door cell')} still possible")
            lines.append(f"I am at `{k.get('here')}`")
        return head, lines

    def step_end(self, console, row, action, args, text, style, dt):
        res = self.result or {}
        if res.get('blocked'):
            console._set_sprite('fall')
            console._sfx('warn')
            self._hold(console, self.pace)
            text, style = 'refused: that cell is closed, replanning', 'yellow'
        elif not res.get('ok', True):
            self._hold_until_pace(console)
            text, style = f"failed: {res.get('why') or 'the move was not made'}", 'red'
        else:
            self._hold_until_pace(console)
        if dt is not None:
            dt = max(0.0, dt - self._held)
        return text, style, dt

    def summary_done(self, console, rows):
        goal = self.know.get('goal')
        return f'I am at the goal `{goal}`' if goal else 'I am at the goal'

    def summary_failed(self, console, exit_reason):
        f = self.final
        return {'stuck': 'I found no way to the goal', 'step_limit': 'I ran out of steps',
                'timeout': 'I ran out of time'}.get(f.get('outcome'), f.get('reason') or None)

    def summary_stats(self, console, rows):
        f = self.final
        if not f:
            return None
        return [f"{_plural(f.get('moves', 0), 'move')}, {f.get('blocked', 0)} refused"]

    def summary_found(self, console, rows):
        """No 'found in' line: the belief rows are door cells, not a target object."""
        return ''

    # ----- the rows -------------------------------------------------------------

    def on_ledger_event(self, console, kind, row):
        if kind == 'doors_mission':
            self._mission(console, row)
            return True
        if kind == 'doors_think':
            self.know = dict(row)
            console._start_thinking(row.get('plan_no'))
            if self.pace > 0:
                self._show_now(console)
            return True
        if kind == 'plan':
            live = console._live
            if live is not None and live['kind'] == 'think':
                self._hold(console, live['t0'] + self.pace - time.perf_counter())
            return False
        if kind == 'step':
            self.result, self.pending, self._held = None, [], 0.0
            if self.pace > 0:
                console._step_begin(row)
                self._show_now(console)
                return True
            return False
        if kind == 'doors_percept':
            self._percept(console, row)
            return True
        if kind == 'doors_action_result':
            self.result = dict(row)
            return True
        if kind == 'step_end':
            console._step_end(row)
            self._flush(console)
            return True
        if kind == 'doors_result':
            self.final = dict(row)
            return True
        if kind == 'doors_files':
            cols = console._cols()
            where = _short_path(row.get('where') or '', max(24, cols - 48) if cols else None)
            console.note(f"size {row.get('size')}, state {row.get('state')}, {row.get('outcome')} "
                         f"{console.g('dot')} episode files in {where}", style='dim')
            return True
        return False

    def _mission(self, console, row):
        if console._live is not None and console._live['kind'] == 'startup':
            console._end_live([('ready', 'green'),
                               (f"  ({_secs(time.perf_counter() - console._t0)})", 'dim')])
            console._sfx('ready')
        n = row.get('size')
        console.statement(f"Mission: reach the goal `{row.get('goal')}` through the door columns.")
        bits = [console.run_id or '', f"Doors {n}x{n}, LW1 hidden state {row.get('state')}",
                'our arm: SB belief class and replan loop']
        console.note(f' {console.g("dot")} '.join(b for b in bits if b), style='dim')
        console.statement(f"I am at `{row.get('start')}`. {_plural(row.get('door_columns'), 'column')} "
                          f"of the grid {'is' if row.get('door_columns') == 1 else 'are'} a wall with one "
                          f"door each; I do not know where the doors are.")
        for line in self.grid_lines():
            console.note(line, style='dim')

    def _percept(self, console, row):
        bit = row.get('bit')
        if bit is None:
            text, fx = 'There is no door column to my right', None
        elif bit:
            text, fx = 'The door to my right is in my row', 'found'
        else:
            text, fx = 'The door to my right is not in my row', None
        self._hold_until_pace(console)
        if fx:
            console._sfx(fx)
        self.pending.append(text)

    def _flush(self, console):
        notes, self.pending = self.pending, []
        for text in notes:
            console.note(text, style='dim')
            console._say(text, important=False)
        if notes:
            for line in self.grid_lines():
                console.note(line, style='dim')

    def grid_lines(self):
        env = self.env
        if env is None:
            return []
        n = env.world.n
        rows = []
        for r in range(1, n + 1):
            out = []
            for c in range(1, n + 1):
                cell = cell_name(c, r)
                if cell == env.pos:
                    ch = 'R'
                elif cell == env.world.goal:
                    ch = 'G'
                elif c in env.world.doors:
                    ch = env.known.get(cell) or ('d' if env.world.doors[c] == r else '?')
                else:
                    ch = '.'
                out.append(ch)
            rows.append('    ' + ' '.join(out))
        return rows


# ---------------------------------------------------------------------------
# the rows around the env and the planner (display only)
# ---------------------------------------------------------------------------

def begin(env, size, state, pace=0.4):
    """The run starts; registers the Doors words with the console.  `env` is show_doors.py's
    ShownEnv (its `known` is the arm's reading of the bits, for the grid)."""
    _S.update(plans=0, plan_times=[], step=0, task=None)
    task = DoorsTask(env, pace=pace)
    _S['task'] = task
    console_ui.set_task(task)
    run_logger.ledger_event('doors_mission', size=int(size), state=int(state), start=env.robot_cell(),
                            goal=env.goal_cell(), door_columns=len(env.world.doors))


def paced_s():
    task = _S.get('task')
    return float(getattr(task, 'paced', 0.0)) if task is not None else 0.0


def knowledge(env, here):
    known = env.known
    found = sum(1 for col in env.world.doors
                if any(known.get(cell_name(col, r)) == 'D' for r in range(1, env.world.n + 1)))
    possible = 0
    for col in env.world.doors:
        col_cells = [cell_name(col, r) for r in range(1, env.world.n + 1)]
        if any(known.get(c) == 'D' for c in col_cells):
            continue
        possible += sum(1 for c in col_cells if known.get(c) != 'x')
    return {'door_columns': len(env.world.doors), 'found': found, 'possible': possible,
            'here': here, 'goal': env.goal_cell()}


def narrated_solve(env, solve):
    """The arm's planner call, told: thinking (what the robot knows), then the plan."""
    def call(init, goal, max_time):
        here = next(f[1] for f in init if f[0] == 'at')
        _S['plans'] += 1
        pid = _S['plans']
        run_logger.ledger_event('doors_think', plan_no=pid, **knowledge(env, here))
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            plan, dt, summary = solve(init, goal, max_time)
        _S['plan_times'].append(float(dt or 0.0))
        _S['step'] = 0
        rows = None if plan is None else [['move', str(a[2])] for a in plan]
        run_logger.ledger_event('plan', plan_id=pid, call='mission', goal=f'at {goal[1]}',
                                actions=rows, plan_time_s=float(dt or 0.0))
        return plan, dt, summary
    return call


class NarratedDoorsEnv:
    """The env with every move and perceive told; everything else passes through."""

    def __init__(self, env):
        object.__setattr__(self, '_env', env)

    def __getattr__(self, name):
        return getattr(self._env, name)

    def _begin(self, action, *args):
        _S['step'] += 1
        run_logger.dispatch_begin(max(1, _S['plans']), _S['step'], action, [str(a) for a in args])

    def move(self, cell):
        self._begin('move', cell)
        res = self._env.move(cell)
        run_logger.ledger_event('doors_action_result', ok=bool(res.get('ok')),
                                blocked=bool(res.get('blocked')), why=str(res.get('why') or ''))
        run_logger.dispatch_end('ok' if res.get('ok') and not res.get('blocked') else 'action_failed')
        return res

    def perceive(self):
        here = self._env.robot_cell()
        self._begin('perceive', here)
        r = self._env.perceive()
        run_logger.ledger_event('doors_percept', cell=str(r.get('cell')), bit=r.get('door_in_my_row'))
        run_logger.ledger_event('doors_action_result', ok=True, blocked=False, why='')
        run_logger.dispatch_end('ok')
        return r


def outcome(res, size, state):
    sb = res['sb']
    run_logger.ledger_event('doors_result', outcome=res['outcome'], reason=res['reason'],
                            moves=sb.get('moves'), blocked=sb.get('blocked'),
                            planner_calls=sb.get('planner_calls'))
    console_ui.summary(success=res['outcome'] == 'success',
                       exit_reason=None if res['outcome'] == 'success' else res['outcome'],
                       plan_count=_S['plans'], plan_times=list(_S['plan_times']),
                       total_plan_time=float(sum(_S['plan_times'])))


def episode_files(where, size, state, outcome):
    run_logger.ledger_event('doors_files', where=str(where), size=int(size), state=int(state),
                            outcome=outcome)
