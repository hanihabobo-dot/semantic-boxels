"""The curated console for the continuous classic Wumpus: the robot says what
it knows, what it will do and what happened, so a viewer can follow why it
goes where it goes.

Output only.  Nothing here feeds a decision: Story listens (the env's calls,
the planner's call and its answer, the places offered) and writes ledger rows;
PlaneTask phrases them on console_ui's console.  The launcher
(wumpus/run_plane.py) opens the RunLogger and calls Story.install(); the eval
(wumpus/plane_eval.py) never does, so counted episodes run without it.

How it listens without a change to the arms: Story wraps, for the time of the
run, sb_driver.solve_plan (our planner's call), plane_classic_arms._lw1_once
(one LW1 run) and plane_classic.places_now (the places offered), and hands
the arm an env whose move_to / perceive / grab are told.  Every wrapper calls
the original with the same arguments and returns its answer unchanged.
"""
import time

import numpy as np

from console import console_ui
from console import run_logger
from console.console_ui import _mark, _secs
from wumpus import console_words, narrate
from wumpus import plane_classic as pc

# who drives, and what it is told about the hazards (one line each, said once)
CONTROLLERS = {
    'ours': ('our planner (PDDLStream + FF) over the boxels, with the percept rules',
             'My rule: a point is safe when one quiet reading lies within {keep:g} of it. My planner is '
             'hopeful: it plans as if the next reading finds the gold, and plans again when it does not.'),
    'oursg': ('our planner (PDDLStream + FF) on a fixed grid, with the percept rules',
              'My places are fixed grid points, the same as LW1 alone gets; I step between neighbour points. '
              'My rule: a point is safe when one quiet reading lies within {keep:g} of it. My planner is '
              'hopeful: it plans as if the next reading finds the gold, and plans again when it does not.'),
    'lw1': ('LW1 over the same boxels, told one wumpus and one pit',
            'LW1 reasons over all readings together, and it is told there is exactly one wumpus and one pit.'),
    'lw1a': ('LW1 alone, no boxels: fixed points',
             'LW1 gets the whole board as fixed points, once, and plans by itself. '
             'It thinks once and then steps from point to point.'),
    'lw1p': ('LW1 alone with its published Wumpus files: unit cells',
             'LW1 gets its own published Wumpus problem: the board as unit cells, smell in the four '
             'neighbour cells. It thinks once and then steps from cell to cell.'),
}


def at(xy):
    return f'({xy[0]:.2f}, {xy[1]:.2f})'


def _area(xs, ys, mask):
    return float((np.diff(xs)[:, None] * np.diff(ys)[None, :] * mask).sum())


def safe_area(know):
    """The area of the ground one quiet reading clears (the view's blue boxels):
    within keep of a reading quiet in stench and of one quiet in breeze."""
    if not know.readings:
        return 0.0
    k, lo, hi = know.keep, 0.0, float(know.n)
    cut = lambda key: np.array(sorted({lo, hi} | {float(min(max(r[key] + d, lo), hi))
                                                  for r in know.readings for d in (-k, k)}))
    xs, ys = cut('x'), cut('y')
    cx, cy = (xs[:-1] + xs[1:]) / 2, (ys[:-1] + ys[1:]) / 2
    safe = np.ones((len(cx), len(cy)), dtype=bool)
    for bit in ('stench', 'breeze'):
        m = np.zeros_like(safe)
        for r in know.readings:
            if r[bit] is False:
                m |= (np.abs(cx - r['x']) <= k)[:, None] & (np.abs(cy - r['y']) <= k)[None, :]
        safe &= m
    return _area(xs, ys, safe)


def hazard_line(know, bit, who, colour):
    """Where the hazard's centre can still be, from the readings alone."""
    xs, ys, F = know.feasible(bit)
    area = _area(np.asarray(xs, dtype=float), np.asarray(ys, dtype=float), np.asarray(F, dtype=bool))
    if any(r[bit] for r in know.readings):
        return f'I sensed the {who}: its centre is inside {area:.2f} cells of ground ({colour})'
    return f'no sign of the {who} yet: it can be in {area:.1f} cells of ground'


class PlaneTask(console_words.WumpusTask):
    """WumpusTask's drawings, pace and sounds, with the words of the continuous world."""

    def think_lines(self, console, plan_no):
        head = ([(console.g('think') + ' ', 'magenta')]
                + _mark(f"{self.know.get('head') or 'Thinking'}{console.g('ell')}"))
        return head, [t for t in (self.know.get('lines') or []) if t]

    def intention(self, console, actions):
        text = console_words.plan_sentence(actions)
        lead = self.world.get('plan_lead') or ''
        return f'{lead}{text}' if text else text

    def speech(self, console, text):
        return text

    def summary_stats(self, console, rows):
        f = self.final
        out = []
        if f.get('visited') is not None:
            out.append(f"{f['visited']} readings taken")
        if f.get('driven') is not None:
            out.append(f"{f['driven']:.1f} cells driven")
        return out or None

    def summary_failed(self, console, exit_reason):
        f = self.final
        if f.get('outcome') == 'time_limit':
            return f"I ran out of time ({f.get('reason')})"
        return super().summary_failed(console, exit_reason)

    def on_ledger_event(self, console, kind, row):
        if kind == 'plane_note':
            console.note(row.get('text') or '', style=row.get('style') or 'dim')
            return True
        return super().on_ledger_event(console, kind, row)

    def _mission(self, console, row):
        self.world = dict(row)
        if console._live is not None and console._live['kind'] == 'startup':
            console._end_live([('ready', 'green'),
                               (f"  ({_secs(time.perf_counter() - console._t0)})", 'dim')])
            console._sfx('ready')
        n = row.get('size')
        console.statement('Mission: find the gold and grab it.')
        bits = [console.run_id or '', f"{n}x{n} board, state {row.get('seed')}", row.get('controller')]
        console.note(f' {console.g("dot")} '.join(b for b in bits if b), style='dim')
        console.statement(f"I am at `{row.get('start')}` on a {n}x{n} board. I can stand anywhere on it. "
                          f"One wumpus, one pit and one bar of gold are hidden: each is a box of side "
                          f"{row.get('side'):g}. I sense only where I stand: I smell the wumpus inside a box "
                          f"reaching {row.get('half'):g} past its box, and feel the pit the same way. "
                          f"I was told only the board and that my start is safe.")
        if row.get('rule'):
            console.note(row['rule'], style='dim')


class _ToldEnv:
    """The env as the arm gets it, every drive, reading and grab told."""

    def __init__(self, env, story):
        self._env, self._story = env, story
        self.pose = env.pose

    def _run(self, action, where, call, show=None):
        self._story.first_action(action, where)
        narrate.action_begin(action, where)
        try:
            r = call()
        except BaseException as ex:
            narrate.action_end(ok=False, why=f'{type(ex).__name__}: {ex}')
            raise
        if show is not None:
            show(r)
        narrate.action_end(ok=bool(r.get('ok')), why=r.get('why', ''), dead=r.get('dead'))
        return r

    def move_to(self, x, y):
        return self._run('move', at((x, y)), lambda: self._env.move_to(x, y))

    def perceive(self):
        here = at(self._env.pose())

        def show(r):
            if r.get('ok'):
                narrate.percept(here, r.get('stench'), r.get('breeze'), r.get('gold_in_reach'))
        return self._run('perceive', here, self._env.perceive, show)

    def grab(self):
        return self._run('grab', at(self._env.pose()), self._env.grab)


class Story:
    """One run's listener.  env(): the told env for the arm; on_know: the arm's
    hook after every reading; install() / remove() around the arm's call."""

    def __init__(self, env, n, state, controller, half, gui=False, pace=None):
        self.raw, self.n, self.state, self.controller, self.half = env, int(n), int(state), controller, half
        self.know = None
        self.places = None
        self._waiting = None          # time the open thinking began, while no plan row closed it
        self._undo = []
        self.pace = (0.6 if gui else 0.0) if pace is None else float(pace)

    # ----- the run's first and last rows -------------------------------------------
    def begin(self):
        narrate.reset()
        task = PlaneTask(pace=self.pace)
        narrate._S['task'] = task
        console_ui.set_task(task)
        words, rule = CONTROLLERS[self.controller]
        run_logger.ledger_event(
            'wumpus_mission', size=self.n, seed=self.state, controller=words, start=at(self.raw.pose()),
            side=pc.HAZARD, half=self.half, cells=self.n * self.n, pace_s=self.pace,
            rule=rule.format(keep=pc.Knowledge(self.n, self.half).keep),
            plan_lead='')

    def end(self, outcome, reason, driven, readings, held):
        if self._waiting is not None:
            self._plan(None)
        run_logger.ledger_event('wumpus_result', outcome=str(outcome), reason=str(reason or ''),
                                cell=at(self.raw.pose()), visited=readings, cells=None, held=bool(held),
                                plans=narrate._S['plans'], driven=float(driven))
        times = list(narrate._S['plan_times'])
        console_ui.summary(success=(outcome == 'success'),
                           exit_reason=None if outcome == 'success' else str(outcome),
                           plan_count=narrate._S['plans'], plan_times=times,
                           total_plan_time=float(sum(times)))

    # ----- what the arm is given ---------------------------------------------------
    def env(self):
        return _ToldEnv(self.raw, self)

    def on_know(self, know, rec):
        self.know = know

    # ----- thinking and plans ------------------------------------------------------
    def think(self, head=None):
        if self._waiting is not None:
            self._plan(None)                  # the last call ended with no plan
        know, lines = self.know, []
        if know is not None:
            lines.append(f'What I know: {len(know.readings)} readings. Safe ground: {safe_area(know):.1f} of '
                         f'{self.n * self.n} cells (blue)')
            lines.append(hazard_line(know, 'stench', 'wumpus', 'yellow') + '; '
                         + (hazard_line(know, 'breeze', 'pit', 'cyan') if pc.BREEZE else
                            'the pit gives no breeze: I cannot tell where it is'))
        if self.places is not None:
            new = sum(1 for q in self.places.values() if q['kind'] == 'frontier')
            gold = ', and the gold' if 'gold' in self.places else ''
            lines.append(f'{new} new points are offered to sense at{gold}'
                         if new else 'no new point is offered: nothing more is safe to sense at')
        for line in lines:                    # kept on the console (a thinking block's own lines vanish)
            run_logger.ledger_event('plane_note', text=line, style='dim')
        pid = narrate._S['plans'] + 1
        narrate._S['cur'] = pid
        run_logger.ledger_event('wumpus_think', plan_no=pid, head=head or 'Thinking where to sense next',
                                lines=lines, gold_known=bool(know is not None and know.gold is not None))
        self._waiting = time.time()

    def _plan(self, actions, dt=None):
        dt = (time.time() - self._waiting) if dt is None and self._waiting is not None else (dt or 0.0)
        self._waiting = None
        narrate.plan(actions, dt)

    def first_action(self, action, where):
        """An LW1 run shows no plan: its first step closes the thinking."""
        if self._waiting is None:
            return
        steps = [(action, where)]
        if action == 'move' and self.controller != 'lw1a':
            steps.append(('perceive', where))
        self._plan(steps)

    def _name_plan(self, plan):
        out = []
        for a in plan:
            if a[0] == 'move':
                q = (self.places or {}).get(a[3])
                out.append(('move', at(q['xy']) if q else str(a[3])))
            elif a[0] == 'sense':
                out.append(('perceive',))
            elif a[0] == 'pick':
                out.append(('grab',))
            else:
                out.append((str(a[0]),))
        return out

    # ----- the wrappers ------------------------------------------------------------
    def install(self):
        from wumpus import plane_classic_arms as arms
        from wumpus import sb_driver
        story = self
        places_now, solve_plan, lw1_once = pc.places_now, sb_driver.solve_plan, arms._lw1_once
        grid_places = arms.grid_places

        def told_places(know, *args, **kw):
            out = places_now(know, *args, **kw)
            story.know, story.places = know, out[0]
            return out

        def told_grid(know, *args, **kw):
            out = grid_places(know, *args, **kw)
            story.know, story.places = know, out[0]
            return out

        def told_solve(*args, **kw):
            story.think()
            out = solve_plan(*args, **kw)
            story._plan(None if out[0] is None else story._name_plan(out[0]), out[1])
            return out

        def told_lw1(*args, **kw):
            story.think('LW1 is thinking' if story.controller != 'lw1a'
                        else 'LW1 is thinking, once, about the whole board')
            return lw1_once(*args, **kw)

        pc.places_now, sb_driver.solve_plan, arms._lw1_once = told_places, told_solve, told_lw1
        arms.grid_places = told_grid
        self._undo = [(pc, 'places_now', places_now), (sb_driver, 'solve_plan', solve_plan),
                      (arms, '_lw1_once', lw1_once), (arms, 'grid_places', grid_places)]

    def remove(self):
        for mod, name, fn in self._undo:
            setattr(mod, name, fn)
        self._undo = []
