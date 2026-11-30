"""A 3-D picture of one Doors state, in a window or off screen: display only (22 Nov 2026).

    view = DoorsView(n, start, goal, door_cols, truth=None, gui=False, frames_dir=None, title='')
    view.show(pos, known, note, event)       after a move or a percept
    view.show_plan(call_no, here, cells)     after a planner call (cells None: no plan)
    view.hold(seconds); view.close()

doors/show_doors.py calls it beside the console (--vis 1, --paint-frames DIR).  The scene is visual
bodies only (no collision shape, no mass, no simulation step): a tile per cell, a block on every
wall cell, a cylinder for the robot, small squares on the cells of the plan.  Cell p<col>-<row> is
at x = col - 0.5, y = n - row + 0.5, so a camera at yaw 0 shows column 1 on the left and row 1 at
the far edge, as the console's text grid.

Two cameras.  The pictures have the camera of wumpus/env.py (pitch -60, aimed at the grid centre,
distance 1.5 n + 2) behind a 50 degree lens of our own.  PyBullet's window has a 90 degree lens,
through which that camera shows the board as a small patch, so the window has its own
(gui_camera): pitch -75, as near as the board fits between the text lines at the top and the
window's edges, worked out from the size and the projection the window reports.

What the robot knows comes in as `known` (door cell -> 'D' found | 'x' ruled out), the dict
show_doors.py's ShownEnv keeps with the arm's reading of the bits; the view has no reading of its
own.  Wall cells: blue-grey block while the door is still possible, near-black block when ruled
out, no block and a green tile where the door was found.  The real doors are given to the view only
with --show-truth (truth: column -> row, else None) and are then marked for the human with a
magenta square until the robot finds them.  Nothing here is read by the arm, the env or the
planner, and no call returns anything to them.

Labels (D, x, d, G), the title and the status are debug text in the GUI.  Debug text has a fixed
size on the screen and its place is a world point, so the title and the status get the world
points that the window's camera shows at fixed pixels (gui_anchor): one line under the other from
the top left corner, the title in as many lines as the window's width asks for.  A camera the
viewer turns moves them with the scene.  Debug text is in no camera image, so the off-screen
picture (frames_dir: frame_NNN.png and frames.json, rendered with the tiny renderer, as
wumpus/paint_render.py) draws them with PIL, with a legend.  frames_dir must hold no frames of
another run.

Under `run doors` run.ps1 watches the window and ends the run when it is closed, as for the other
words (tools/run_procs.sh knows show_doors.py).  Started directly, a drawing call that fails with
pybullet.error switches the view off and the run goes on in the console.  The GUI path is the
same drawing calls as DIRECT plus the camera and the debug text.
"""
import functools
import json
import os
import textwrap
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import pybullet as p

from doors.world import cell_cr, cell_name

S = 1.0                      # a cell's side
WALL_H = 0.5                 # a wall block's height
PARK_Z = -(WALL_H / 2 + 0.1)  # a body that is not shown waits at this height under the board's middle
DOT_AT = (0.24, -0.24)       # a plan square sits in its cell's near right corner, clear of the label
HEAD = 84                    # the picture's top band: title, status, the robot's line
W, H = 1280, 960             # the rendered board, pixels
BAND = 100                   # the legend band below it
FOV = 50.0                   # vertical field of view, degrees: our lens, not the GUI's
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
GUI_PITCH = -75              # the window's camera: at the pictures' -60 its 90 degree lens sees the far rows
                             # so flat that a block hides most of a found door's tile behind it
TALL = 0.7                   # nothing on the board is higher (the robot's top is at 0.62)
EDGE = 12                    # pixels kept free at the window's edges
TEXT_SIZE = 1.6              # debug text size of the title and the status
CHAR_PX = 10.7               # a character's width at that size, pixels, the widest measured (the font is
                             # proportional: 38 characters of a title were 407 px wide, 55 of a status 543)
LINE_PX = 26                 # from one text line to the next, pixels (a line is about 20 high)
STATUS_LINES = 2             # lines kept free for the status under the title
# PyBullet's window as it opens (width, height, projection): used when the window reports none
GUI_LENS = (1024, 768, p.computeProjectionMatrixFOV(fov=90.0, aspect=1024 / 768, nearVal=0.01, farVal=1000.0))
RGBA = {'base': (0.35, 0.35, 0.35, 1.0),
        'open': (0.86, 0.86, 0.84, 1.0),
        'walked': (0.55, 0.78, 0.98, 1.0),
        'goal': (1.00, 0.80, 0.10, 1.0),
        'possible': (0.55, 0.60, 0.72, 1.0),
        'ruled_out': (0.16, 0.16, 0.18, 1.0),
        'door': (0.20, 0.78, 0.30, 1.0),
        'robot': (0.90, 0.22, 0.12, 1.0),
        'plan': (0.10, 0.30, 0.95, 1.0),
        'truth': (0.90, 0.10, 0.80, 1.0)}
LEGEND = (('possible', 'wall cell, door still possible (?)'), ('ruled_out', 'no door here (x)'),
          ('door', 'door found (D)'), ('open', 'open column'), ('walked', 'walked'),
          ('goal', 'goal (G)'), ('robot', 'robot'), ('plan', 'plan'))
NO_KNOWLEDGE = 'wall cell (what LW1 knew is not in its output)'
TRUTH_WORDS = 'real door, for the viewer only (d)'


def _font(size: int):
    from PIL import ImageFont
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default()


def camera_pose(n: int) -> Dict:
    """The camera of the off-screen pictures: wumpus/env.py's, from the grid size (the window has gui_camera)."""
    return {'distance': 1.5 * n * S + 2, 'yaw': 0, 'pitch': -60, 'target': [n * S / 2, n * S / 2, 0]}


def camera(n: int) -> Tuple[tuple, tuple]:
    """View and projection matrices of the pictures: camera_pose through our own lens."""
    proj = p.computeProjectionMatrixFOV(fov=FOV, aspect=W / H, nearVal=0.1, farVal=100.0)
    return view_of(camera_pose(n)), proj


def view_of(pose: Dict) -> tuple:
    """The view matrix of a camera pose (camera_pose's or gui_camera's)."""
    return p.computeViewMatrixFromYawPitchRoll(cameraTargetPosition=pose['target'], distance=pose['distance'],
                                               yaw=pose['yaw'], pitch=pose['pitch'], roll=0, upAxisIndex=2)


def project(view, proj, xyz, wide: float = W, high: float = H) -> Optional[Tuple[float, float]]:
    """A world point to pixels of a wide x high image, the picture's by default (x to the right, y
    down); None behind the camera."""
    v = np.array(view, dtype=float).reshape(4, 4).T          # pybullet's are column-major
    pr = np.array(proj, dtype=float).reshape(4, 4).T
    c = pr @ v @ np.array([xyz[0], xyz[1], xyz[2], 1.0])
    if c[3] <= 0:
        return None
    return ((c[0] / c[3] + 1) / 2 * wide, (1 - c[1] / c[3]) / 2 * high)


def gui_lens(cid: int) -> Tuple[int, int, tuple]:
    """The window's width, height and projection matrix as PyBullet reports them, the horizontal
    scale taken from the vertical one and the window's size; GUI_LENS when it reports none."""
    try:
        cam = p.getDebugVisualizerCamera(physicsClientId=cid)
    except p.error:
        return GUI_LENS
    wide, high, proj = int(cam[0]), int(cam[1]), list(cam[3])
    if wide < 200 or high < 200 or len(proj) != 16 or proj[5] <= 0:
        return GUI_LENS
    proj[0] = proj[5] * high / wide
    return wide, high, tuple(proj)


def text_band(lines: int) -> int:
    """The height of the window's text band, pixels: `lines` title lines and the status's."""
    return EDGE + LINE_PX * (lines + STATUS_LINES) + EDGE // 2


def gui_camera(n: int, lens, top: int) -> Dict:
    """The window's camera: yaw 0, pitch GUI_PITCH, aimed at the board's middle column, at the
    smallest distance from which the whole board (its plate up to TALL) lies inside the window
    under the top `top` pixels, EDGE pixels from the other edges, in the middle of that height."""
    wide, high, proj = lens
    box = [(x, y, z) for x in (-0.1, n * S + 0.1) for y in (-0.1, n * S + 0.1) for z in (0.0, TALL)]
    middle = (top + high - EDGE) / 2

    def seen(dist, ty):
        pose = {'distance': dist, 'yaw': 0, 'pitch': GUI_PITCH, 'target': [n * S / 2, ty, 0]}
        at = [project(view_of(pose), proj, c, wide, high) for c in box]
        return pose, (None if None in at else at)

    def centred(dist):
        """The aim along y that puts the board's top and bottom equally far from `middle`: a target
        further away moves the board down the window (a corner behind the camera: too far)."""
        lo, hi = -n * S, 2 * n * S
        for _ in range(24):
            ty = (lo + hi) / 2
            _pose, at = seen(dist, ty)
            if at is None or (min(a[1] for a in at) + max(a[1] for a in at)) / 2 > middle:
                hi = ty
            else:
                lo = ty
        return seen(dist, lo)

    def fits(dist):
        pose, at = centred(dist)
        return pose, at is not None and all(EDGE <= x <= wide - EDGE and top <= y <= high - EDGE for x, y in at)

    lo, hi = 0.2 * n * S, 4.0 * n * S + 10
    for _ in range(24):
        mid = (lo + hi) / 2
        if fits(mid)[1]:
            hi = mid
        else:
            lo = mid
    return fits(hi)[0]


def gui_anchor(pose: Dict, lens, px: float, py: float) -> List[float]:
    """The world point that the camera `pose` shows at pixel (px, py) of the window, on the plane
    through the camera's target that faces the camera (above the board, so nothing hides it)."""
    wide, high, proj = lens
    v = np.array(view_of(pose), dtype=float).reshape(4, 4).T
    right, up, d = v[0, :3], v[1, :3], pose['distance']
    at = (np.array(pose['target'], dtype=float) + right * ((2 * px / wide - 1) * d / proj[0])
          + up * ((1 - 2 * py / high) * d / proj[5]))
    return [float(c) for c in at]


def title_rows(title: str, chars: int) -> List[str]:
    """The title in lines of at most `chars` characters: broken after a comma where it can be, a
    part longer than a line between its words."""
    out: List[str] = []
    for part in title.split(', '):
        if out and len(out[-1]) + 2 + len(part) < chars:
            out[-1] += ', ' + part
        else:
            if out:
                out[-1] += ','
            out.extend(textwrap.wrap(part, chars - 1))
    return out


def old_frames(out_dir: str) -> List[str]:
    """What an earlier run left in out_dir: its frame_*.png and frames.json."""
    if not os.path.isdir(out_dir):
        return []
    return sorted(f for f in os.listdir(out_dir)
                  if f == 'frames.json' or (f.startswith('frame_') and f.endswith('.png')))


def _quiet(method):
    """A drawing call that fails (the window was closed) switches the view off; the run goes on."""
    @functools.wraps(method)
    def call(self, *a, **kw):
        if self.off:
            return None
        try:
            return method(self, *a, **kw)
        except p.error as e:
            self.off = True
            print(f'the Doors window is off ({e}); the run goes on in the console', flush=True)
            return None
    return call


class DoorsView:
    def __init__(self, n: int, start: str, goal: str, door_cols, truth: Optional[Dict[int, int]] = None,
                 gui: bool = False, frames_dir: Optional[str] = None, title: str = '',
                 knows: bool = True):
        old = old_frames(frames_dir) if frames_dir else []     # before the client exists
        if old:
            raise ValueError(f'{frames_dir} holds frames of another run ({", ".join(old[:3])}'
                             f'{", ..." if len(old) > 3 else ""}): give a new or empty folder')
        self.n, self.start, self.goal = int(n), start, goal
        self.door_cols = sorted(int(c) for c in door_cols)
        self.truth = None if truth is None else {int(c): int(r) for c, r in truth.items()}
        self.gui, self.frames_dir, self.title = bool(gui), frames_dir, title
        self.knows = bool(knows)         # False: the wall cells carry no knowledge (the LW1 replay)
        self.off = False
        self.park = (self.n * S / 2, self.n * S / 2, PARK_Z)   # hidden by the board from a camera above it
        self.pos = start
        self.known: Dict[str, str] = {}
        self.walked: List[str] = [start]
        self.plan: List[str] = []
        self.calls = 0
        self.status = 'at the start'
        self.render_s = 0.0
        self.frames: List[Dict] = []
        self._drawn: Dict[int, Tuple[tuple, tuple]] = {}     # body -> (position, colour) as last set
        self._texts: Dict[str, Tuple[tuple, int]] = {}       # GUI: key -> ((text, anchor), debug item)
        self.cid = p.connect(p.GUI if self.gui else p.DIRECT)
        self.lens = gui_lens(self.cid) if self.gui else GUI_LENS
        self.chars = int((self.lens[0] - 2 * EDGE) / CHAR_PX)   # characters a text line of the window holds
        self.title_lines = title_rows(title, self.chars)
        self.top = text_band(len(self.title_lines))
        if self.gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0, physicsClientId=self.cid)
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0, physicsClientId=self.cid)
        self._build()
        self._apply()        # the start's colours before the window draws: there each change waits for a frame
        if self.gui:
            cam = self.cam
            p.resetDebugVisualizerCamera(cameraDistance=cam['distance'], cameraYaw=cam['yaw'],
                                         cameraPitch=cam['pitch'], cameraTargetPosition=cam['target'],
                                         physicsClientId=self.cid)
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1, physicsClientId=self.cid)
        if frames_dir:
            os.makedirs(frames_dir, exist_ok=True)
            self._write()
        self._refresh('start')

    @functools.cached_property
    def cam(self) -> Dict:
        """The window's camera, worked out when first asked for (a view off screen never asks)."""
        return gui_camera(self.n, self.lens, self.top)

    # ------------------------------------------------------------ the scene
    def center(self, cell: str) -> Tuple[float, float]:
        col, row = cell_cr(cell)
        return (col - 0.5) * S, (self.n - row + 0.5) * S

    def dot_xy(self, cell: str) -> Tuple[float, float]:
        x, y = self.center(cell)
        return x + DOT_AT[0] * S, y + DOT_AT[1] * S

    def _body(self, shape, pos, rgba, **geom) -> int:
        vis = p.createVisualShape(shape, rgbaColor=list(rgba), physicsClientId=self.cid, **geom)
        bid = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=-1, baseVisualShapeIndex=vis,
                                basePosition=list(pos), physicsClientId=self.cid)
        self._drawn[bid] = (tuple(float(v) for v in pos), tuple(rgba))
        return bid

    def _build(self):
        n = self.n
        self._body(p.GEOM_BOX, [n * S / 2, n * S / 2, -0.03], RGBA['base'],
                   halfExtents=[n * S / 2 + 0.1, n * S / 2 + 0.1, 0.02])
        self.tile: Dict[str, int] = {}
        self.block: Dict[str, int] = {}
        self.mark: Dict[str, int] = {}
        for col in range(1, n + 1):
            for row in range(1, n + 1):
                cell = cell_name(col, row)
                x, y = self.center(cell)
                self.tile[cell] = self._body(p.GEOM_BOX, [x, y, 0.01], RGBA['open'],
                                             halfExtents=[0.46 * S, 0.46 * S, 0.01])
                if col in self.door_cols:
                    self.block[cell] = self._body(p.GEOM_BOX, [x, y, WALL_H / 2 + 0.02], RGBA['possible'],
                                                  halfExtents=[0.46 * S, 0.46 * S, WALL_H / 2])
        for col, row in (self.truth or {}).items():
            cell = cell_name(col, row)
            x, y = self.center(cell)
            self.mark[cell] = self._body(p.GEOM_BOX, [x, y, WALL_H + 0.05], RGBA['truth'],
                                         halfExtents=[0.22 * S, 0.22 * S, 0.02])
        x, y = self.center(self.start)
        self.robot = self._body(p.GEOM_CYLINDER, [x, y, 0.32], RGBA['robot'], radius=0.28 * S, length=0.6)
        self.dots: List[int] = []

    # ------------------------------------------------- what each cell shows
    def state(self, cell: str) -> str:
        col, _row = cell_cr(cell)
        if col in self.door_cols:
            return {'D': 'door', 'x': 'ruled_out'}.get(self.known.get(cell), 'possible')
        if cell == self.goal:
            return 'goal'
        return 'walked' if cell in self.walked else 'open'

    def raised(self, cell: str) -> bool:
        """A wall cell whose block stands: not the found door and not walked through."""
        return cell in self.block and self.state(cell) != 'door' and cell not in self.walked

    def wall_char(self, cell: str) -> str:
        """A wall cell's letter, the console's alphabet: D, x, d (the real door, only when the truth
        was given), ?.  A view without knowledge (the LW1 replay) has # in place of ?, and . on a
        wall cell the replay walked through."""
        col, row = cell_cr(cell)
        k = self.known.get(cell)
        if k:
            return k
        if not self.knows and cell in self.walked:
            return '.'
        if self.truth is not None and self.truth.get(col) == row:
            return 'd'
        return '?' if self.knows else '#'

    def char(self, cell: str) -> str:
        if cell == self.pos:
            return 'R'
        if cell == self.goal:
            return 'G'
        return self.wall_char(cell) if cell in self.block else '.'

    def rows(self) -> List[str]:
        """The board as the console's text grid prints it (show_doors.py's ShownEnv.rows)."""
        return [' '.join(self.char(cell_name(c, r)) for c in range(1, self.n + 1))
                for r in range(1, self.n + 1)]

    def labels(self) -> Dict[str, str]:
        """The cells with a label in the window: D, x, d on wall cells and G on the goal."""
        out = {c: self.wall_char(c) for c in self.block if self.wall_char(c) not in '?#.'}
        out[self.goal] = 'G'
        return out

    def label_anchor(self, cell: str) -> List[float]:
        x, y = self.center(cell)
        return [x - 0.12 * S, y, (WALL_H + 0.14) if self.raised(cell) else 0.08]

    def where(self) -> str:
        """The line under the status: the robot's cell and, for our arm, its planner calls so far
        (LW1's output does not say where it planned, so its replay has the cell alone)."""
        if not self.knows:
            return f'robot at {self.pos}'
        return f'robot at {self.pos}, {self.calls} planner calls, {len(self.plan)} cells of the plan ahead'

    # ------------------------------------------------------------ drawing
    def _set(self, bid: int, pos=None, rgba=None):
        was_pos, was_rgba = self._drawn[bid]
        pos = was_pos if pos is None else tuple(float(v) for v in pos)
        rgba = was_rgba if rgba is None else tuple(rgba)
        if pos != was_pos:
            p.resetBasePositionAndOrientation(bid, list(pos), [0, 0, 0, 1], physicsClientId=self.cid)
        if rgba != was_rgba:
            p.changeVisualShape(bid, -1, rgbaColor=list(rgba), physicsClientId=self.cid)
        self._drawn[bid] = (pos, rgba)

    def _apply(self):
        """Every body to the place and colour its cell's state asks for (only what changed is sent)."""
        for cell, tile in self.tile.items():
            st = self.state(cell)
            if cell in self.block:
                x, y = self.center(cell)
                up = self.raised(cell)
                self._set(self.block[cell], pos=(x, y, WALL_H / 2 + 0.02) if up else self.park, rgba=RGBA[st])
                if not up and st != 'door':
                    st = 'walked'            # walked through without a found door: the LW1 replay
            self._set(tile, rgba=RGBA[st])
        for cell, bid in self.mark.items():
            x, y = self.center(cell)
            self._set(bid, pos=(x, y, WALL_H + 0.05) if self.raised(cell) else self.park)
        x, y = self.center(self.pos)
        self._set(self.robot, pos=(x, y, 0.32))
        while len(self.dots) < len(self.plan):
            self.dots.append(self._body(p.GEOM_BOX, self.park, RGBA['plan'],
                                        halfExtents=[0.11 * S, 0.11 * S, 0.02]))
        for i, bid in enumerate(self.dots):
            if i < len(self.plan):
                x, y = self.dot_xy(self.plan[i])
                # in a wall column the square floats at the blocks' top, over a found door too: on
                # the door's tile the block of the row in front hides it
                self._set(bid, pos=(x, y, WALL_H + 0.10 if self.plan[i] in self.block else 0.05))
            else:
                self._set(bid, pos=self.park)

    def text_rows(self) -> List[Tuple[str, str]]:
        """The window's text lines from the top, (key, text): the title's, then the status's."""
        status = textwrap.wrap(self.status, self.chars, max_lines=STATUS_LINES, placeholder=' ...')
        return ([(f'title{i}', t) for i, t in enumerate(self.title_lines)]
                + [(f'status{i}', t) for i, t in enumerate(status)])

    def _texts_now(self):
        """GUI only: the labels on their cells, the title and the status line under line from the
        window's top left corner; a text is replaced when it changes (the title never does)."""
        want = {cell: (text, tuple(self.label_anchor(cell))) for cell, text in self.labels().items()}
        for k, (key, text) in enumerate(self.text_rows()):
            want[key] = (text, tuple(gui_anchor(self.cam, self.lens, EDGE, EDGE + LINE_PX * (k + 1))))
        for key in [k for k in self._texts if k not in want or self._texts[k][0] != want[k]]:
            p.removeUserDebugItem(self._texts.pop(key)[1], physicsClientId=self.cid)
        for key, (text, at) in want.items():
            if key not in self._texts:
                item = p.addUserDebugText(text, list(at), textColorRGB=[1, 1, 1] if text == 'x' else [0, 0, 0],
                                          textSize=TEXT_SIZE if key.startswith(('title', 'status')) else 1.3,
                                          physicsClientId=self.cid)
                self._texts[key] = ((text, at), item)

    def _refresh(self, event: str, frame: bool = True):
        self._apply()
        if self.gui:
            self._texts_now()
        if self.frames_dir and frame:
            self._frame(event)

    # ------------------------------------------------------------ the calls of show_doors.py
    @_quiet
    def show(self, pos: str, known: Dict[str, str], note: str, event: str):
        """After a move ('move': arrived, 'refused') or a percept ('sense'), or a step of the LW1
        replay ('lw1'): where the robot is and what it knows.  No picture after an arrived move: its
        percept follows at once."""
        self.pos = pos
        self.known = dict(known)
        if pos != self.walked[-1]:
            self.walked.append(pos)
        if pos in self.plan:
            self.plan = self.plan[self.plan.index(pos) + 1:]
        self.status = note
        self._refresh(event, frame=event != 'move')

    @_quiet
    def show_plan(self, call_no: int, here: str, cells: Optional[List[str]]):
        """After a planner call: the cells its plan enters, in order (None: no plan)."""
        self.calls = int(call_no)
        self.plan = list(cells or [])
        self.status = f'planner call {call_no} from {here}: ' + (
            'no plan' if cells is None else f'{len(cells)} moves')
        self._refresh('plan')

    def hold(self, seconds: float):
        """The window stays for a while at the end (nothing to hold off screen)."""
        if self.gui and not self.off and seconds > 0:
            time.sleep(seconds)

    def close(self):
        if self.gui:
            # p.disconnect on a GUI client segfaults in this WSLg setup (wumpus/env.py); the
            # process ends right after, which frees the client.
            return
        try:
            p.disconnect(physicsClientId=self.cid)
        except Exception:
            pass

    # ------------------------------------------------------------ off-screen pictures
    def board(self):
        """The scene through the pictures' camera, no labels (PIL image)."""
        from PIL import Image
        view, proj = camera(self.n)
        _, _, rgba, _, _ = p.getCameraImage(W, H, viewMatrix=view, projectionMatrix=proj, shadow=0,
                                            renderer=p.ER_TINY_RENDERER,
                                            flags=p.ER_NO_SEGMENTATION_MASK, physicsClientId=self.cid)
        return Image.fromarray(np.asarray(rgba, dtype=np.uint8).reshape(H, W, 4)[:, :, :3])

    def picture(self):
        """The board with the labels, the title, the status and the legend."""
        from PIL import Image, ImageDraw
        view, proj = camera(self.n)
        img = Image.new('RGB', (W, H + BAND), (255, 255, 255))
        img.paste(self.board(), (0, 0))
        d = ImageDraw.Draw(img)
        f = _font(max(11, min(28, int(150 / self.n))))
        for cell in self.block:
            ch = self.wall_char(cell)
            at = project(view, proj, self.label_anchor(cell))
            if at is not None and ch != '.':
                d.text(at, ch, fill=(255, 255, 255) if ch == 'x' else (0, 0, 0), font=f, anchor='lm')
        at = project(view, proj, self.label_anchor(self.goal))
        if at is not None:
            d.text(at, 'G', fill=(0, 0, 0), font=f, anchor='lm')
        for k in range(1, self.n + 1):               # column numbers in front, row numbers on the left
            at = project(view, proj, [(k - 0.5) * S, -0.35 * S, 0.0])
            if at is not None:
                d.text(at, str(k), fill=(0, 0, 0), font=f, anchor='mm')
            at = project(view, proj, [-0.35 * S, (self.n - k + 0.5) * S, 0.0])
            if at is not None:
                d.text(at, str(k), fill=(0, 0, 0), font=f, anchor='mm')
        ft, fs = _font(20), _font(17)
        d.rectangle([0, 0, W, HEAD], fill=(255, 255, 255))
        d.text((12, 16), self.title, fill=(0, 0, 0), font=ft, anchor='lm')
        d.text((12, 42), self.status, fill=(0, 0, 0), font=ft, anchor='lm')
        d.text((12, 68), self.where(), fill=(0, 0, 0), font=fs, anchor='lm')
        items = [(key, words if (self.knows or key != 'possible') else NO_KNOWLEDGE)
                 for key, words in LEGEND if self.knows or key not in ('ruled_out', 'door', 'plan')]
        if self.truth is not None:
            items.append(('truth', TRUTH_WORDS))
        x, y = 12, H + 10
        for key, words in items:
            wide = 30 + 8 + int(d.textlength(words, font=fs)) + 26
            if x + wide > W:
                x, y = 12, y + 44
            r, g, b, _ = RGBA[key]
            d.rectangle([x, y, x + 30, y + 30], fill=(int(r * 255), int(g * 255), int(b * 255)),
                        outline=(0, 0, 0))
            d.text((x + 38, y + 15), words, fill=(0, 0, 0), font=fs, anchor='lm')
            x += wide
        return img

    def _frame(self, event: str):
        t0 = time.time()
        k = len(self.frames)
        png = f'frame_{k:03d}.png'
        self.picture().save(os.path.join(self.frames_dir, png))
        dt = time.time() - t0
        self.render_s += dt
        self.frames.append({'frame': k, 'png': png, 'event': event, 'note': self.status,
                            'robot_cell': self.pos, 'rows': self.rows(), 'known': dict(self.known),
                            'plan': list(self.plan), 'walked': list(self.walked),
                            'planner_calls': self.calls, 'render_s': dt})
        self._write()

    def _write(self):
        """frames.json as it stands: every frame so far and the render time in all."""
        with open(os.path.join(self.frames_dir, 'frames.json'), 'w') as f:
            json.dump({'title': self.title, 'size': [W, H + BAND], 'show_truth': self.truth is not None,
                       'render_s': self.render_s, 'frames': self.frames}, f, indent=1)

    # ------------------------------------------------------------ for the tests
    def snapshot(self) -> Dict[str, Tuple[tuple, tuple]]:
        """Every body's position and colour, read back from PyBullet."""
        def read(bid):
            pos, _ = p.getBasePositionAndOrientation(bid, physicsClientId=self.cid)
            rgba = p.getVisualShapeData(bid, physicsClientId=self.cid)[0][7]
            return tuple(round(v, 3) for v in pos), tuple(round(v, 3) for v in rgba)
        out = {'robot': read(self.robot)}
        out.update({f'tile:{c}': read(b) for c, b in self.tile.items()})
        out.update({f'block:{c}': read(b) for c, b in self.block.items()})
        out.update({f'mark:{c}': read(b) for c, b in self.mark.items()})
        out.update({f'dot:{i}': read(b) for i, b in enumerate(self.dots)})
        return out
