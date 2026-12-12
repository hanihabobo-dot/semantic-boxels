"""The continuous diagonal Wumpus, watched: the world and its 3-D view, no planner.

  run wumpus -Args '--continuous'                    the GUI; drive with the arrows or W A S D,
                                                     G or the space bar grabs, Q ends
  run wumpus -Args '--continuous --demo'             the built-in walk on state 1 of the 5x5 board
  run wumpus -Args '--continuous --state 2 --show-truth'
  python wumpus/run_wumpus.py --continuous --vis 0 --walk "4.5,0.5 4.5,4.5 grab" --frames DIR

wumpus/run_wumpus.py hands the command line over when it holds --continuous
(run.ps1 is unchanged: it always passes --size, --seed, --vis and --save-dir).
The state is --state (1 .. 2^(n-2), LW1's order in p<NN>d/h.pddl); without it
run.ps1's -Seed picks it, and seed 0, run.ps1's default, means state 1.

The robot is driven by hand (the GUI's keys) or by a scripted walk (--walk,
--demo); what it senses fills its FogMap (wumpus/plane.py), and the view
(wumpus/plane_view.py) draws that map and nothing else, unless --show-truth
adds the viewer's truth.  One line per event goes to the terminal, plainly
(this entry never uses the curated console): the start, every way point,
every change of what is sensed, the grab, the death.  With --save-dir the
record goes to <save-dir>/episode.json.  Without a window (--vis 0) and
without --frames PyBullet is not even started.
"""
import argparse
import json
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# The root first, always: wumpus/world.py shares its name with the package
# world/, and a script started as a file has its own folder ahead of a root
# that came in through PYTHONPATH.
if ROOT in sys.path:
    sys.path.remove(ROOT)
sys.path.insert(0, ROOT)

from wumpus.plane import (BODY_RADIUS, DRIVE_STEP, SENSE_HALF, STENCH_RADIUS,   # noqa: E402
                          Episode, PlaneWorld, cell_name, display_tile, n_states)

# the built-in demo, for state 1 of the 5x5 board (wumpuses in p2-3, p3-4, p4-5): along the
# near edge, a look into p3-3 (a stench: it touches two wumpus squares), back, on along the
# edge and up the far side to the gold, whose square smells too
DEMO = {(5, 1): '2.5,0.5 2.5,2.2 2.5,0.5 4.5,0.5 4.5,4.5 grab'}


def wants_console(argv):
    """The curated console is for a planner run of the classic world at --log-level smart
    (the default): not for the hand drive, the scripted walks or the first (diagonal) world."""
    args = list(argv)

    def value(flag, default=None):
        for i, x in enumerate(args):
            if x == flag and i + 1 < len(args):
                return args[i + 1]
            if x.startswith(flag + '='):
                return x.split('=', 1)[1]
        return default
    if '--walk' in args or '--demo' in args or value('--world') == 'diagonal':
        return False
    return value('--controller', 'hand') != 'hand' and value('--log-level', 'smart') == 'smart'


def parse_walk(text):
    """'x,y x,y ... grab' -> [('to', x, y), ..., ('grab',)]; ValueError on anything else."""
    out = []
    for tok in text.replace(';', ' ').split():
        if tok.lower() == 'grab':
            out.append(('grab',))
            continue
        try:
            x, y = (float(v) for v in tok.split(','))
        except ValueError:
            raise ValueError(f'--walk: {tok!r} is neither x,y nor grab') from None
        out.append(('to', x, y))
    if not out:
        raise ValueError('--walk: no way point')
    return out


def yes(v):
    return '-  ' if v is None else 'yes' if v else 'no '


class Log:
    """The run's events: printed, kept for the record, shown in the view and
    saved as frames.  step() is the Episode's on_step."""

    def __init__(self, ep_title, view=None, frames_dir=None, frame_every=0, pace_s=0.0):
        self.title, self.view = ep_title, view
        self.frames_dir, self.frame_every, self.pace_s = frames_dir, int(frame_every), float(pace_s)
        self.events, self.frames = [], []
        self.fog = None
        self._last = None
        self._note = 'start'          # what the next percept is, when the caller knows
        self._at = None               # (drive step, words): the percept of that step is this
        self.render_s = 0.0

    def line(self, pc, what):
        return (f"[{pc['k']:5d}] at ({pc['x']:.3f}, {pc['y']:.3f})  "
                f"stench {yes(pc['stench'])}  alive {yes(pc['alive'])}  "
                f"gold seen {yes(self.fog.gold_xy is not None)}  gold held {yes(pc['gold_held'])}"
                + (f"  | {what}" if what else ''))

    def expect(self, what):
        self._note = what

    def expect_at(self, k, what):
        self._at = (k, what)

    def step(self, ep, pc):
        self.fog = ep.fog
        last, what = self._last, []
        if self._at is not None and pc['k'] >= self._at[0]:
            if pc['alive']:
                what.append(self._at[1])
            self._at = None
        if self._note:
            what.append(self._note)
        if not pc['alive']:
            what.append(f"death: touched the wumpus square {cell_name(pc['touched'])}")
        elif last is not None:
            if pc['stench'] and not last['stench']:
                what.append('stench begins')
            if last['stench'] and not pc['stench']:
                what.append('stench ends')
            if pc['gold_in_window'] and not last['gold_in_window']:
                what.append('gold in the window')
        self._note, self._last = None, pc
        event = bool(what)
        if event:
            text = self.line(pc, ', '.join(what))
            print('plane: ' + text, flush=True)
            self.events.append({'k': pc['k'], 'x': round(pc['x'], 4), 'y': round(pc['y'], 4),
                                'what': what, 'stench': pc['stench'], 'alive': pc['alive'],
                                'gold_seen': self.fog.gold_xy is not None,
                                'gold_held': pc['gold_held']})
        if self.view is not None:
            self.view.update(self.fog)
            if self.view.gui:
                self.view.hud(self.line(pc, ', '.join(what)).split('] ', 1)[1])
            if self.frames_dir and (event or (self.frame_every and pc['k'] % self.frame_every == 0)):
                t0 = time.time()
                name = f'frame_{len(self.frames):03d}.png'
                self.view.save_frame(os.path.join(self.frames_dir, name), self.title,
                                     self.line(pc, ', '.join(what)))
                self.frames.append({'file': name, 'k': pc['k'], 'x': round(pc['x'], 4),
                                    'y': round(pc['y'], 4), 'what': what})
                self.render_s += time.time() - t0
        if self.pace_s:
            time.sleep(self.pace_s)

    def say(self, text):
        print('plane: ' + text, flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(prog='run_wumpus.py --continuous', description=__doc__.split('\n')[0])
    ap.add_argument('--size', type=int, default=5)
    ap.add_argument('--state', type=int, default=None,
                    help='the hidden state, 1 .. 2^(size-2), in the order of LW1\'s h.pddl '
                         '(default: --seed, and seed 0 means state 1)')
    ap.add_argument('--seed', type=int, default=0, help='run.ps1 passes it; see --state')
    ap.add_argument('--vis', type=int, default=0)
    ap.add_argument('--save-dir')
    ap.add_argument('--sense-radius', type=float, default=None,
                    help='diagonal world: the window\'s half side (square) or radius (circle), in cells; classic '
                         'world: how far the stench (breeze) box reaches past the wumpus (pit) box (default '
                         f'{SENSE_HALF:g}; with --maze the maze\'s own)')
    ap.add_argument('--window', choices=['square', 'circle'], default='square')
    ap.add_argument('--hazard-side', type=float, default=None,
                    help='classic world: the side of the wumpus and the pit boxes (default 1, '
                         'the side of the robot and the gold)')
    ap.add_argument('--corner', action='store_true',
                    help='classic world: Hani\'s corner case instead of an LW1 state: start in the corner, the '
                         'wumpus diagonally next to it (centre 1.5, 1.5), the gold behind it (2.5, 2.5), the pit '
                         'in the far corner')
    ap.add_argument('--maze', default=None,
                    help='classic world: a walled world of wumpus/plane_classic.py MAZES instead of an LW1 state: '
                         "sketch (Hani's drawing of the supervisor's example in whole numbers: a corridor 4 wide "
                         'and 5 high, the wumpus in the middle, the gold top right); --size and the default '
                         '--sense-radius are the maze\'s own; not with --controller lw1a or lw1p (their problem '
                         'has no walls)')
    ap.add_argument('--lw1-inference', choices=['up', 'ac3'], default='up',
                    help="classic world, --controller lw1: LW1's own inference option, up = unit resolution "
                         '(its default) or ac3 = lw1:inference:ac3 with its own groups')
    ap.add_argument('--morph', type=float, default=0.35,
                    help='classic world, GUI: seconds the knowledge boxels take to change (new ones grow out of the '
                         'floor, old ones sink and fade); 0: at once')
    ap.add_argument('--breeze', choices=['on', 'off'], default='on',
                    help='classic world: the pit gives a breeze (on, the default) or nothing at all (off)')
    ap.add_argument('--show-truth', action='store_true',
                    help='also draw the wumpus squares and the gold for the viewer, in magenta '
                         'frames; the robot does not know them')
    ap.add_argument('--boxels', choices=['knowledge', 'readings'], default='knowledge',
                    help='classic world, what is drawn: knowledge = 3-D boxels that do not overlap (safe ground, '
                         'where the wumpus or the pit can still be); readings = one flat frame per reading')
    ap.add_argument('--gold', choices=['touch', 'box'], default='touch',
                    help='classic world: touch = glitter only when the robot box overlaps the gold box (the '
                         'robot senses only where it stands, so box is touch too and is refused)')
    ap.add_argument('--controller', choices=['hand', 'ours', 'oursg', 'lw1', 'lw1a', 'lw1p'], default='hand',
                    help='who drives: hand (keys, --walk or --demo), ours (our planner over the boxels; K1 in '
                         'the classic world, K1d in the diagonal one), oursg (the same planner on a fixed grid, the '
                         'points of lw1a), lw1 (LW1 over the same boxels, told one wumpus and one pit), lw1a (LW1 '
                         'alone on the fixed grid), lw1p (LW1 alone as published, unit cells; cells of 1 only)')
    ap.add_argument('--merge', choices=['on', 'off'], default='on',
                    help='with a planner: merge the quiet unit squares into larger boxels (on) or '
                         'keep every unit square as a boxel (off)')
    ap.add_argument('--walk', help='way points "x,y x,y ..." in cells, and the word grab')
    ap.add_argument('--demo', action='store_true', help='the built-in walk (5x5, state 1)')
    ap.add_argument('--frames', '--paint-frames', dest='frames', metavar='DIR',
                    help='save PNG frames there through the software renderer (no window needed); '
                         'DIR must be new or hold no frames')
    ap.add_argument('--frame-every', type=int, default=20,
                    help='with --frames: also a frame every this many drive steps (0: events only)')
    ap.add_argument('--stench-rule', choices=['edge', 'radius'], default='edge')
    ap.add_argument('--stench-radius', type=float, default=STENCH_RADIUS)
    ap.add_argument('--body-radius', type=float, default=BODY_RADIUS)
    ap.add_argument('--step', type=float, default=DRIVE_STEP, help='the drive step, in cells')
    ap.add_argument('--tile', type=float, default=None,
                    help='the display raster, in cells (a drawing detail, not the boxel model; '
                         'default 0.2 up to 8x8, 1/3 up to 13x13, then 1: at most 1600 tiles)')
    ap.add_argument('--speed', type=float, default=1.5, help='cells per second in the GUI')
    ap.add_argument('--hold', type=float, default=None,
                    help='seconds the GUI stays open after a walk, the death or the grab (default 10)')
    ap.add_argument('--log-level', default=None,
                    help='classic world with a planner: smart (the default) is the curated console, the '
                         'robot says what it knows, what it will do and what happened (the plain lines go to '
                         '<log-dir>/run_*/console_debug.log); normal, quiet or verbose: the plain lines')
    ap.add_argument('--log-dir', default='logs', help='with the curated console: where its run directory goes')
    ap.add_argument('--world', choices=['classic', 'diagonal'], default=None,
                    help='classic: one wumpus, one pit, one gold at real positions, the robot told only '
                         'that its start is safe (wumpus/plane_classic.py); diagonal: the first '
                         'version with pair squares on cells (the default with --walk or --demo, which '
                         'are its scripted walks)')
    a = ap.parse_args(argv)
    a.tile_auto = a.tile is None                  # the classic world sets it again from its board's side
    if a.tile is None:
        a.tile = display_tile(a.size)
    if a.world is None:
        a.world = 'diagonal' if (a.walk or a.demo) else 'classic'
    if a.sense_radius is None and not (a.world == 'classic' and a.maze):
        a.sense_radius = SENSE_HALF
    if a.world == 'classic':
        return _classic_main(a)

    state = a.state if a.state is not None else max(a.seed, 1)
    try:
        world = PlaneWorld(a.size, state, stench_rule=a.stench_rule, body_radius=a.body_radius,
                           stench_radius=a.stench_radius)
        if a.walk and a.demo:
            raise ValueError('--walk and --demo: one of the two')
        if a.demo and (a.size, state) not in DEMO:
            raise ValueError('--demo is the walk for state 1 of the 5x5 board; this is state '
                             f'{state} of {a.size}x{a.size} (use --walk)')
        walk = parse_walk(DEMO[(a.size, state)] if a.demo else a.walk) if (a.demo or a.walk) else None
        for w in walk or []:
            if w[0] == 'to' and not world.inside(w[1], w[2]):
                raise ValueError(f'--walk: ({w[1]:g}, {w[2]:g}) is not on the board for a body of '
                                 f'radius {world.body_radius:g}')
        if a.controller != 'hand' and (a.walk or a.demo):
            raise ValueError('--controller ours or lw1 drives by itself: no --walk, no --demo')
        if walk is None and not a.vis and a.controller == 'hand':
            raise ValueError('without the GUI (--vis 0) the robot needs --walk or --demo')
        if a.frames and os.path.isdir(a.frames) and any(
                f.startswith('frame_') or f == 'frames.json' for f in os.listdir(a.frames)):
            raise ValueError(f'--frames: {a.frames} holds frames already; name a new directory')
        # a trial episode, for its checks of the window, the step and the tile
        Episode(world, window=a.window, sense_half=a.sense_radius, step=a.step, tile=a.tile)
    except ValueError as ex:
        print(f'run_wumpus --continuous: {ex}', file=sys.stderr)
        return 2

    title = (f'continuous diagonal Wumpus {a.size}x{a.size}, state {state} of {n_states(a.size)}, '
             f'window {a.window} {a.sense_radius:g}, body {world.body_radius:g}, stench rule {a.stench_rule}')
    view = None
    t0 = time.time()
    if a.vis or a.frames:
        from wumpus.plane_view import PlaneView
        view = PlaneView(world.n, a.tile, world.body_radius, gui=bool(a.vis),
                         truth=world.to_dict() if a.show_truth else None)
    build_s = time.time() - t0
    log = Log(title, view=view, frames_dir=a.frames, frame_every=a.frame_every,
              pace_s=(a.step / a.speed if a.vis and (walk is not None or a.controller != 'hand')
                      and a.speed > 0 else 0.0))
    log.say(title)
    if a.show_truth:
        log.say('the truth (the robot does not know it): wumpus squares '
                + ', '.join(cell_name(c) for c in world.wumpus_cells)
                + f', the gold in {cell_name(world.gold_cell)}')
    if walk is None and a.controller == 'hand':
        log.say('keys: the arrows or W A S D drive, G or the space bar grabs, Q ends')
    code, reason, error, t1 = 1, '', None, time.time()
    ep = Episode(world, window=a.window, sense_half=a.sense_radius, step=a.step, tile=a.tile,
                 on_step=log.step)
    plan_result = None
    try:
        if a.controller != 'hand':
            plan_result = _plan(ep, a, log, view)
            reason = f"{plan_result['outcome']}: {plan_result['reason']}"
        elif walk is not None:
            reason = _walk(ep, walk, log)
        else:
            reason = _keys(ep, view, a, log)
    except KeyboardInterrupt:
        log.say('interrupted')
        code, reason = 130, 'interrupted'
    except Exception as ex:      # recorded, never hidden (as run_wumpus.py's episode)
        import traceback
        traceback.print_exc()
        error = f'{type(ex).__name__}: {ex}'
    run_s = time.time() - t1
    if error is not None:
        outcome = {'outcome': 'error', 'reason': error}
    elif ep.held:
        outcome = {'outcome': 'success', 'reason': f'gold held at ({ep.x:.3f}, {ep.y:.3f})'}
    elif not ep.alive:
        outcome = {'outcome': 'death', 'reason': f'touched the wumpus square {cell_name(ep.dead_at)} '
                                                 f'at ({ep.x:.3f}, {ep.y:.3f})'}
    else:
        outcome = {'outcome': 'ended', 'reason': reason or 'the gold is not held'}
    counts = ep.fog.counts()
    log.say(f"outcome {outcome['outcome']} ({outcome['reason']}), {ep.steps} drive steps, "
            f"{counts['seen']} of {counts['tiles']} tiles seen, stench on {counts['stood_stench']} "
            f"of the {counts['stood_stench'] + counts['stood_quiet']} tiles stood on")
    rec = {'kind': 'continuous diagonal Wumpus', 'instance': world.to_dict(), 'size': a.size,
           'state': state, 'seed': a.seed, 'controller': a.controller,
           'merge': a.merge if a.controller != 'hand' else None, 'plan_result': plan_result,
           'switches': {'window': a.window, 'sense_radius': a.sense_radius, 'step': a.step,
                        'tile': a.tile, 'show_truth': bool(a.show_truth), 'vis': a.vis},
           'walk': (DEMO[(a.size, state)] if a.demo else a.walk), 'events': log.events,
           'trace': ep.trace, 'outcome': outcome, 'drive_steps': ep.steps, 'fog': counts,
           'wall': {'build_s': build_s, 'run_s': run_s, 'render_s': log.render_s}}
    if a.frames and view is not None:
        os.makedirs(a.frames, exist_ok=True)
        with open(os.path.join(a.frames, 'frames.json'), 'w') as f:
            json.dump({'title': title, 'show_truth': bool(a.show_truth), 'frames': log.frames}, f, indent=1)
        rec['frames'] = {'dir': a.frames, 'frames': len(log.frames)}
        log.say(f'{len(log.frames)} frames in {a.frames}')
    if a.save_dir:
        os.makedirs(a.save_dir, exist_ok=True)
        with open(os.path.join(a.save_dir, 'episode.json'), 'w') as f:
            json.dump(rec, f, indent=1, default=float)
    if code != 130:
        code = 0 if outcome['outcome'] == 'success' else 1
    if view is not None:
        # the GUI stays open after a walk, and after a key drive that ended in the death
        # or the grab (not after Q or a closed window), so the end can be seen
        if (a.vis and code != 130 and (walk is not None or ep.over or a.controller != 'hand')
                and view.connected()):
            time.sleep(a.hold if a.hold is not None else 10.0)
        view.close()
    if a.vis:
        # as console_ui.finish: PyBullet's GUI teardown segfaults at interpreter exit after
        # a GUI run, so the process ends here, flushed
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)
    return code


def _classic_main(a):
    """The continuous classic Wumpus: a free robot that senses where it stands, one
    wumpus, one pit and one gold as boxes of the robot's size at real positions.
    --controller ours or lw1 plans; hand drives by the keys."""
    from wumpus import plane_classic as pcl
    state = a.state if a.state is not None else max(a.seed, 1)
    pcl.HAZARD = pcl.SIDE if a.hazard_side is None else float(a.hazard_side)
    pcl.BREEZE = a.breeze == 'on'
    try:
        if a.walk or a.demo:
            raise ValueError('the classic world is driven by a planner or by the keys: no --walk, no --demo')
        if a.controller == 'hand' and not a.vis:
            raise ValueError('without the GUI (--vis 0) name a planner (--controller ours or lw1); '
                             'the first world takes --walk or --demo')
        if a.corner and a.maze:
            raise ValueError('--corner and --maze: one of the two')
        if a.maze and a.controller in ('lw1a', 'lw1p'):
            raise ValueError('--maze and --controller lw1a or lw1p: LW1 alone\'s problem has no walls')
        if a.gold != 'touch':
            raise ValueError('the classic world finds the gold by touch only (the robot senses only where it stands)')
        if a.maze:
            if a.maze not in pcl.MAZES:
                raise ValueError(f'--maze is one of {sorted(pcl.MAZES)}, not {a.maze!r}')
            a.size = pcl.MAZES[a.maze]['n']
            if a.sense_radius is None:
                a.sense_radius = pcl.MAZES[a.maze]['half']
            state = 0
            world = pcl.maze_world(a.maze, half=a.sense_radius)
        elif a.corner:
            world = pcl.ClassicWorld(a.size, (1.5, 1.5), (a.size - 0.5, a.size - 0.5), (2.5, 2.5), a.sense_radius,
                                     label='corner case (wumpus diagonal to the start)')
        else:
            world = pcl.ClassicWorld.from_lw1_state(a.size, state, half=a.sense_radius)
    except ValueError as ex:
        print(f'run_wumpus --continuous: {ex}', file=sys.stderr)
        return 2
    if getattr(a, 'tile_auto', False):
        a.tile = display_tile(world.n)              # an LW1 state's board is pcl.CELL * size a side
    # short enough for the frame's width (the long form was cut after "every box of si")
    title = (f'Wumpus {world.n}x{world.n}, {world.label}, '
             + (f'boxes of {pcl.SIDE:g}' if pcl.HAZARD == pcl.SIDE else
                f'robot and gold {pcl.SIDE:g}, wumpus and pit {pcl.HAZARD:g}')
             + f', stench {a.sense_radius:g} past the wumpus box' + ('' if pcl.BREEZE else ', no breeze'))
    view = None
    if a.vis or a.frames:
        from wumpus.plane_view import PlaneView
        view = PlaneView(world.n, a.tile, world.body_radius, gui=bool(a.vis),
                         truth=world.to_dict() if a.show_truth else None, window_frame=False)
        view.show_legend(knowledge=a.boxels == 'knowledge')
        view.morph_s = max(0.0, a.morph)
        if pcl.WALLS:
            view.show_walls(pcl.WALLS)
    log = Log(title, view=view, frames_dir=a.frames, frame_every=a.frame_every,
              pace_s=(a.step / a.speed if a.vis and a.controller != 'hand' and a.speed > 0 else 0.0))
    from console import console_ui
    logger = story = None
    if console_ui.installed() and a.controller != 'hand':
        from console.run_logger import RunLogger
        logger = RunLogger(verbosity='smart', log_dir=a.log_dir)
        console_ui.startup(title)
    log.say(title)
    if a.show_truth:
        log.say(f'the truth (the robot does not know it): wumpus at ({world.wumpus[0]:.2f}, '
                f'{world.wumpus[1]:.2f}), pit at ({world.pit[0]:.2f}, {world.pit[1]:.2f}), gold at '
                f'({world.gold_xy[0]:.2f}, {world.gold_xy[1]:.2f})')
    ep = pcl.ClassicEpisode(world, window='square', sense_half=0.0, step=a.step,   # senses where it stands
                            tile=a.tile, on_step=log.step)
    env = pcl.ClassicEnv(ep, gold=a.gold)
    arm_env = env
    if logger is not None:
        from wumpus import plane_console
        story = plane_console.Story(env, world.n, state, a.controller, a.sense_radius, gui=bool(a.vis))
        story.begin()
        arm_env = story.env()

    def on_know(know, rec):
        if story is not None:
            story.on_know(know, rec)
        # the boxels of what is known now (--boxels knowledge, the default), or one frame per reading
        if view is not None and a.boxels == 'knowledge':
            view.show_knowledge(know)
        elif view is not None:
            kind = ('both' if rec['stench'] and rec['breeze'] else 'smell' if rec['stench']
                    else 'breeze' if rec['breeze'] else 'quiet')
            h, n = know.half, know.n
            view.show_boxels([((max(rec['x'] - h, 0), max(rec['y'] - h, 0), min(rec['x'] + h, n),
                                min(rec['y'] + h, n)), kind)])
    res, code, t1 = None, 1, time.time()
    try:
        if a.controller == 'hand':
            log.say('keys: the arrows or W A S D drive, G or the space bar grabs, Q ends')
            reason = _keys(ep, view, a, log)
            res = {'outcome': 'ended', 'reason': reason}
        else:
            from wumpus import plane_classic_arms as arms
            if story is not None:
                story.install()
            try:
                if a.controller in ('ours', 'oursg'):
                    res = arms.run_ours(arm_env, world.n, half=a.sense_radius, seed=state, say=log.say,
                                        on_know=on_know, grid=a.controller == 'oursg')
                elif a.controller in ('lw1a', 'lw1p'):  # LW1 alone: one LW1 process, no boxels
                    res = arms.run_lw1_alone(arm_env, world.n if a.controller == 'lw1a' else a.size, half=a.sense_radius, seed=state, say=log.say,
                                             on_know=on_know,
                                             model='points' if a.controller == 'lw1a' else 'published')
                else:                               # lw1: told one wumpus and one pit (Hani, 2 Dec)
                    res = arms.run_lw1(arm_env, world.n, half=a.sense_radius, seed=state, say=log.say,
                                       on_know=on_know, inference=a.lw1_inference)
            finally:
                if story is not None:
                    story.remove()
    except KeyboardInterrupt:
        log.say('interrupted')
        code = 130
    except Exception as ex:
        import traceback
        traceback.print_exc()
        res = {'outcome': 'error', 'reason': f'{type(ex).__name__}: {ex}'}
    if ep.held:
        outcome = 'success'
    elif not ep.alive:
        outcome = f'death ({world.dead_kind})'
    else:
        outcome = (res or {}).get('outcome', 'ended')
    if story is not None:
        story.end(outcome.split(' ')[0], (res or {}).get('reason', ''), env.driven,
                  (res or {}).get('senses'), ep.held)
    log.say(f"outcome {outcome} ({(res or {}).get('reason', '')}), driven {env.driven:.2f} cells, "
            f"{(res or {}).get('senses', '-')} readings, {(res or {}).get('planner_calls', '-')} planner calls")
    if a.frames and view is not None:
        os.makedirs(a.frames, exist_ok=True)
        with open(os.path.join(a.frames, 'frames.json'), 'w') as f:
            json.dump({'title': title, 'show_truth': bool(a.show_truth), 'frames': log.frames}, f, indent=1)
        log.say(f'{len(log.frames)} frames in {a.frames}')
    if a.save_dir:
        os.makedirs(a.save_dir, exist_ok=True)
        with open(os.path.join(a.save_dir, 'episode.json'), 'w') as f:
            json.dump({'kind': 'continuous classic Wumpus', 'instance': world.to_dict(), 'size': a.size,
                       'state': state, 'controller': a.controller, 'outcome': outcome, 'result': res,
                       'events': log.events, 'run_s': time.time() - t1}, f, indent=1, default=float)
    if code != 130:
        code = 0 if ep.held else 1
    if logger is not None:
        logger.close()
    if view is not None:
        if a.vis and code != 130 and view.connected():
            time.sleep(a.hold if a.hold is not None else 10.0)
        view.close()
    if a.vis and not console_ui.installed():    # with the console, console_ui.finish ends the process
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)
    return code


class _Told:
    """The boxel env as a controller gets it, every call said on the console."""

    def __init__(self, env, log):
        self._env, self._log = env, log
        self.registry, self.world_size = env.registry, env.world_size
        self.cells, self.adjacent, self.robot_cell = env.cells, env.adjacent, env.robot_cell
        self.show_knowledge = env.show_knowledge

    def move(self, target):
        self._log.say(f'move {self._env.robot_cell()} -> {target}')
        return self._env.move(target)

    def perceive(self):
        r = self._env.perceive()
        if r.get('ok'):
            self._log.say(f"perceive in {r['cell']}: stench {yes(r['stench'])} gold here {yes(r['glitter'])}")
        return r

    def grab(self):
        self._log.expect('grab')
        return self._env.grab()


def _plan(ep, a, log, view):
    """A planner drives: ours (K1d over the boxels) or LW1 over the same boxels
    (wumpus/plane_eval.py runs the same two calls for the counted episodes)."""
    from wumpus.plane_boxels import Partition, PlaneBoxelEnv
    merge = a.merge == 'on'
    part = Partition(a.size, merge=merge)
    d = part.to_dict()
    log.say(f"{d['boxels']} boxels for {d['cells']} cells: {d['candidate']} candidate squares, "
            f"{d['smell']} smell squares, {d['quiet']} quiet boxes; controller {a.controller}")
    if view is not None:
        view.show_boxels([(b.rect, b.kind) for b in part.boxels])
    env = _Told(PlaneBoxelEnv(ep, part), log)
    if a.controller == 'ours':
        from wumpus import sb_driver

        def observer(event, data):
            if event == 'plan_output':
                plan = data['plan']
                log.say(f"plan {data['plan_no']}: " + ('none' if plan is None else ', '.join(
                    f'{x[0]} {x[1]}' for x in sb_driver._console_actions(plan))))
        res = sb_driver.run_sb(env, log=lambda *_: None, arm='k1d', seed=ep.world.state,
                               source=f"plane-{'m' if merge else 'u'}", declared=part.declared(),
                               observer=observer)
        out = {'outcome': res['outcome'], 'reason': res['reason'], 'actions': res['sb']['actions'],
               'planner_calls': res['sb']['planner_calls'], 'trace': res['sb']['trace']}
    else:
        from wumpus import plane_lw1
        res = plane_lw1.run_lw1(env, part)
        out = {'outcome': res['outcome'], 'reason': res['reason'], 'actions': len(res['steps']),
               'planner_calls': (res['lw1']['stats'] or {}).get('calls'),
               'trace': [' '.join(s['action']) for s in res['steps']]}
    log.say(f"{a.controller}: {out['outcome']} ({out['reason']}), {out['actions']} actions, "
            f"{out['planner_calls']} planner calls")
    return out


def _walk(ep, walk, log):
    """The scripted walk; it stops at the death or when the gold is held."""
    i = 0
    for w in walk:
        if ep.over:
            break
        if w[0] == 'grab':
            log.expect('grab')
            res = ep.grab()
            if not res['ok']:
                log.expect(None)
                log.say(f"grab refused at ({ep.x:.3f}, {ep.y:.3f}): {res['why']}")
            continue
        i += 1
        n = ep.steps_to(w[1], w[2])
        if n:
            # the way point's words go on the line of the drive step that arrives there
            log.expect_at(ep.steps + n, f'way point {i}')
            ep.move_to(w[1], w[2])
    return 'the walk is over, the gold is not held'


def _keys(ep, view, a, log):
    """The GUI's key drive, until the gold is held, the robot is dead, Q, or the window is gone."""
    import pybullet as p
    last = time.time()
    while not ep.over:
        try:
            if not view.connected():
                return 'the window was closed'
            dx, dy, grab, quit_ = view.keys()
        except p.error:
            return 'the window was closed'
        if quit_:
            return 'ended with Q'
        now = time.time()
        dt, last = min(now - last, 0.1), now
        if dx or dy:
            d = a.speed * dt / math.hypot(dx, dy)
            ep.move_by(dx * d, dy * d)
        if grab and not ep.over:
            log.expect('grab')
            res = ep.grab()
            if not res['ok']:
                log.expect(None)
                log.say(f"grab refused at ({ep.x:.3f}, {ep.y:.3f}): {res['why']}")
        time.sleep(1 / 60)
    return ''


if __name__ == '__main__':
    sys.exit(main())
