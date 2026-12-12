"""The 3-D view of the continuous diagonal Wumpus (wumpus/plane.py) in PyBullet.

A sibling of wumpus/env.py's WumpusEnv, not a subclass: that env is built
round the Panda, the head camera's percept markers and the grid's cells, and
stays untouched.  Shared with it by convention: the axes (cell p<i>-<j> at
x in [i-1, i], y in [j-1, j], times the cell size), the GUI camera (yaw 0,
pitch -60, over the board's centre), the low wall round the board, the
software renderer for pictures without a window (as wumpus/paint_render.py)
and close() leaving a GUI client alone.

What is drawn is the robot's knowledge and nothing else: update() gets the
FogMap, which is filled from percepts only.  The hidden world reaches this
class only as `truth` (the launcher passes it with --show-truth and not
otherwise), and then it is drawn inside magenta frames, a colour used for
nothing else: the viewer's truth, not known to the robot.  Without `truth`
no wumpus body exists in the scene at all.

Cheap by construction: the floor is m x m tiles (FogMap's display raster,
a drawing detail and NOT the boxel model) that share one visual shape and
are made once; a step changes the colour (changeVisualShape) of the tiles
whose state changed, a few dozen at most, and moves a handful of bodies (the
robot, the window's outline, the gold).  No body is created or removed
after the build, and there is no physics: nothing is ever stepped.

Keys (GUI): the arrows or W A S D drive, G or the space bar grabs, Q ends.
PyBullet's own key shortcuts (W wireframe, S shadows, G the panels ...) are
switched off for this window.
"""
import math
import os
import time
from typing import List, Optional, Tuple

import numpy as np
import pybullet as p

from wumpus.plane import FogMap

BODY_H = 0.35                       # the robot's cylinder, metres
WALL_T, WALL_H = 0.03, 0.15         # as wumpus/env.py's outer wall
BAR_T, BAR_H = 0.035, 0.012         # the window outline's bars: width, half height
GOLD_PED = (0.12, 0.12, 0.05)       # half extents: larger than env.py's, to read from afar
GOLD_BAR = (0.15, 0.07, 0.05)
PARK = [0.0, 0.0, -50.0]            # where a body waits that is not shown
Q0 = [0, 0, 0, 1]
CIRCLE_SEGMENTS = 32

# tile colours by FogMap code, for the two shades of the cells' chequer
TILE_RGB = {
    FogMap.FOG: ((0.10, 0.11, 0.14), (0.08, 0.09, 0.12)),
    FogMap.SEEN: ((0.40, 0.40, 0.40), (0.33, 0.33, 0.35)),
    FogMap.LIT: ((0.82, 0.82, 0.82), (0.70, 0.70, 0.72)),
    FogMap.STENCH_SEEN: ((0.10, 0.42, 0.14), (0.09, 0.38, 0.13)),
    FogMap.STENCH_LIT: ((0.20, 0.85, 0.25), (0.17, 0.78, 0.22)),
}
ROBOT_RGBA, ROBOT_DEAD_RGBA = (0.10, 0.25, 0.60, 1), (0.12, 0.12, 0.12, 1)
WINDOW_RGBA = (1.0, 1.0, 1.0, 1)        # white: the sensing box now (yellow is the stench's colour)
GOLD_RGBA, PED_RGBA = (1.0, 0.85, 0.0, 1), (0.45, 0.30, 0.20, 1)
DEATH_RGBA = (0.85, 0.10, 0.10, 1)
TRUTH_RGBA = (1.0, 0.0, 1.0, 1)             # magenta: the viewer's truth only
TRUTH_WUMPUS_RGBA = (0.60, 0.05, 0.05, 1)
STENCH_BOX_RGBA = (1.0, 0.55, 0.0, 1)       # orange: the truth's stench box round the wumpus
SAFE_RGBA = (0.15, 0.40, 1.0, 0.30)           # the knowledge boxels: ground known safe
WUMPUS_CAN_RGBA = (1.0, 0.85, 0.05, 0.55)     # where the wumpus can still be
PIT_CAN_RGBA = (0.05, 0.85, 0.90, 0.55)       # where the pit can still be
LEGEND = ((FogMap.FOG, 'fog: never sensed'), (FogMap.SEEN, 'seen before'),
          (FogMap.LIT, 'in the window now'), (FogMap.STENCH_LIT, 'stench sensed here'))
TRUTH_WORDS = 'magenta frame: the truth, shown to the viewer only; the robot does not know it'

# pictures without a window
W, H, BAND = 960, 720, 96
FOV = 50.0
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'


class PlaneView:
    def __init__(self, n: int, tile: float, body_radius: float, gui: bool = False,
                 cell_size: float = 1.0, truth: Optional[dict] = None, window_frame: bool = True):
        self.n, self.s, self.gui = int(n), float(cell_size), bool(gui)
        self.window_frame = bool(window_frame)  # False: the robot senses only where it stands, no frame round it
        self.tile = float(tile)
        self.per_cell = int(round(1.0 / self.tile))
        self.m = self.n * self.per_cell
        self.body_radius = float(body_radius)
        self.truth = truth                      # None unless --show-truth
        self.cid = p.connect(p.GUI if gui else p.DIRECT)
        c = self.cid
        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0, physicsClientId=c)
            p.configureDebugVisualizer(p.COV_ENABLE_KEYBOARD_SHORTCUTS, 0, physicsClientId=c)
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0, physicsClientId=c)
        self._shown = np.full((self.m, self.m), -1, dtype=np.int8)     # the code each tile shows
        self._parity = np.add.outer(np.arange(self.m) // self.per_cell,
                                    np.arange(self.m) // self.per_cell) % 2
        self._build_tiles()
        self._build_wall()
        s = self.s
        cyl = p.createVisualShape(p.GEOM_CYLINDER, radius=self.body_radius * s, length=BODY_H,
                                  rgbaColor=ROBOT_RGBA, physicsClientId=c)
        self.robot = p.createMultiBody(0, -1, cyl, PARK, physicsClientId=c)
        self.pedestal = self._box(GOLD_PED, PARK, PED_RGBA)
        self.gold = self._box(GOLD_BAR, PARK, GOLD_RGBA)
        self.death_mark = self._box([s / 2, s / 2, 0.004], PARK, DEATH_RGBA)
        self.window_bars: List[Tuple[int, float, float, list]] = []    # body, dx, dy, quaternion
        self._window: Optional[Tuple[str, float]] = None
        self.truth_bodies: List[int] = []
        self.truth_gold: List[int] = []         # the truth's gold, parked once the robot sees the gold
        self._gold_shown = self._dead_shown = False
        self._hud_id = -1
        if truth is not None:
            self._build_truth(truth)
        if gui:
            half = self.n * s / 2
            p.resetDebugVisualizerCamera(cameraDistance=1.5 * self.n * s + 2, cameraYaw=0,
                                         cameraPitch=-60, cameraTargetPosition=[half, half, 0],
                                         physicsClientId=c)
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1, physicsClientId=c)

    # --------------------------------------------------------------- build
    def _box(self, half, pos, rgba, quat=Q0) -> int:
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=list(half), rgbaColor=list(rgba),
                                  physicsClientId=self.cid)
        return p.createMultiBody(0, -1, vis, list(pos), list(quat), physicsClientId=self.cid)

    def _build_tiles(self):
        c, t = self.cid, self.tile * self.s
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[t / 2, t / 2, 0.01],
                                  rgbaColor=list(TILE_RGB[FogMap.FOG][0]) + [1], physicsClientId=c)
        self.tiles = np.zeros((self.m, self.m), dtype=int)
        for a in range(self.m):
            for b in range(self.m):
                self.tiles[a, b] = p.createMultiBody(0, -1, vis, [(a + 0.5) * t, (b + 0.5) * t, -0.01],
                                                     physicsClientId=c)

    def _build_wall(self):
        L, t, h = self.n * self.s, WALL_T, WALL_H
        for pos, half in (([L / 2, -t, h], [L / 2 + t, t, h]), ([L / 2, L + t, h], [L / 2 + t, t, h]),
                          ([-t, L / 2, h], [t, L / 2, h]), ([L + t, L / 2, h], [t, L / 2, h])):
            self._box(half, pos, (0.3, 0.2, 0.15, 1))

    def show_walls(self, walls):
        """The walls of a walled world (plane_classic.MAZES) as solid blocks, the colour and height
        of the board's own wall: [(x0, y0, x1, y1)] in cells."""
        s, h = self.s, WALL_H
        for x0, y0, x1, y1 in walls:
            self._box([(x1 - x0) * s / 2, (y1 - y0) * s / 2, h], [(x0 + x1) * s / 2, (y0 + y1) * s / 2, h],
                      (0.3, 0.2, 0.15, 1))

    def _frame(self, x0, y0, x1, y1, rgba, z=0.03) -> List[int]:
        """Four bars round a rectangle on the floor."""
        t, cx, cy = BAR_T, (x0 + x1) / 2, (y0 + y1) / 2
        return [self._box([(x1 - x0) / 2, t / 2, BAR_H], [cx, y0 + t / 2, z], rgba),
                self._box([(x1 - x0) / 2, t / 2, BAR_H], [cx, y1 - t / 2, z], rgba),
                self._box([t / 2, (y1 - y0) / 2, BAR_H], [x0 + t / 2, cy, z], rgba),
                self._box([t / 2, (y1 - y0) / 2, BAR_H], [x1 - t / 2, cy, z], rgba)]

    def show_boxels(self, boxels):
        """The planner's boxels as outlines on the floor: [((x0, y0, x1, y1), kind)]
        in cells.  They come from the declared model (wumpus/plane_boxels.py), so
        they show nothing of the hidden state: a candidate square may hold a
        wumpus (orange), a smell square is beside one (yellow), a quiet box has
        no candidate beside it (blue)."""
        s, rgba = self.s, {'candidate': (1.0, 0.45, 0.0, 1), 'smell': (0.9, 0.85, 0.2, 1),
                           'quiet': (0.2, 0.5, 1.0, 1), 'breeze': (0.2, 0.85, 0.9, 1),
                           'both': (0.9, 0.3, 0.8, 1)}
        for (x0, y0, x1, y1), kind in boxels:
            g = 0.04 * s
            self._frame(x0 * s + g, y0 * s + g, x1 * s - g, y1 * s - g, rgba[kind], z=0.02)

    def show_knowledge(self, know):
        """The boxels of what the robot knows now (the continuous classic Wumpus),
        as 3-D boxes that do not overlap: blue = ground it knows is safe to stand
        on (a quiet reading within reach), yellow = where the wumpus' centre can
        still be, cyan = the same for the pit (each only once that smell was
        sensed; before that it can be anywhere unseen).  Made from the readings
        alone (plane_classic.Knowledge), rebuilt at every reading."""
        c, s = self.cid, self.s
        specs = []                                  # (key, half extents, position, rgba) of every boxel now
        if not know.readings:
            self._morph(specs)
            return
        pts = np.array([(r['x'], r['y']) for r in know.readings])
        lo, hi = 0.0, float(know.n)

        def rects(xs, ys, M):
            """Merge the true cells of M into rectangles: runs along x, then equal runs along y."""
            out, open_ = [], {}
            for b in range(M.shape[1]):
                runs, a = set(), 0
                while a < M.shape[0]:
                    if M[a, b]:
                        a0 = a
                        while a < M.shape[0] and M[a, b]:
                            a += 1
                        runs.add((a0, a))
                    else:
                        a += 1
                for run in list(open_):
                    if run not in runs:
                        out.append((xs[run[0]], ys[open_.pop(run)], xs[run[1]], ys[b]))
                for run in runs:
                    open_.setdefault(run, b)
            out += [(xs[r[0]], ys[b0], xs[r[1]], ys[-1]) for r, b0 in open_.items()]
            return out

        def draw(x0, y0, x1, y1, rgba, h):
            g = 0.015 * s
            if x1 - x0 > 3 * g / s and y1 - y0 > 3 * g / s:
                key = tuple(round(float(v), 5) for v in (x0, y0, x1, y1)) + (tuple(rgba),)
                specs.append((key, [(x1 - x0) * s / 2 - g, (y1 - y0) * s / 2 - g, h / 2],
                              [(x0 + x1) * s / 2, (y0 + y1) * s / 2, h / 2 + 0.002], rgba))

        # blue: safe ground = within keep of a reading quiet in stench AND of one quiet in breeze
        k = know.keep
        cut = sorted({lo, hi} | {float(min(max(v + d, lo), hi)) for v in pts[:, 0] for d in (-k, k)})
        cuy = sorted({lo, hi} | {float(min(max(v + d, lo), hi)) for v in pts[:, 1] for d in (-k, k)})
        xs, ys = np.array(cut), np.array(cuy)
        cx, cy = (xs[:-1] + xs[1:]) / 2, (ys[:-1] + ys[1:]) / 2
        safe = np.ones((len(cx), len(cy)), dtype=bool)
        for bit in ('stench', 'breeze'):
            m = np.zeros_like(safe)
            for r in know.readings:
                if r[bit] is False:
                    m |= (np.abs(cx - r['x']) <= k)[:, None] & (np.abs(cy - r['y']) <= k)[None, :]
            safe &= m
        for x0, y0, x1, y1 in rects(xs, ys, safe):
            draw(x0, y0, x1, y1, SAFE_RGBA, 0.10 * s)
        # yellow / cyan: where the one wumpus / pit can still be, once its smell was sensed
        for bit, rgba in (('stench', WUMPUS_CAN_RGBA), ('breeze', PIT_CAN_RGBA)):
            if any(r[bit] for r in know.readings):
                fx, fy, F = know.feasible(bit)
                for x0, y0, x1, y1 in rects(fx, fy, F):
                    draw(x0, y0, x1, y1, rgba, 0.40 * s)
        self._morph(specs)

    def _morph(self, specs):
        """Change the knowledge boxels to `specs`.  A boxel that stays the same is left alone.  In the
        GUI, with a transition time (self.morph_s), the new boxels grow up out of the floor, bright
        at first and settling into their colour, while the ones they replace sink and fade: when safe
        ground grows, its old pieces melt into the new merged piece.  Without the GUI the change is
        at once.  Drawing only: nothing here is read by the robot or the planner."""
        c = self.cid
        old = getattr(self, '_know', {})            # key -> (body, half, pos, rgba)
        want = {k: (h, pos, rgba) for k, h, pos, rgba in specs}
        gone = [k for k in old if k not in want]
        if self.gui:
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0, physicsClientId=c)
        T = float(getattr(self, 'morph_s', 0.35)) if self.gui else 0.0
        born = {}
        for k, (h, pos, rgba) in want.items():
            if k in old:
                continue
            start = [pos[0], pos[1], pos[2] - 2 * h[2]] if T > 0 else pos
            born[k] = (self._box(h, start, tuple(rgba[:3]) + ((0.05,) if T > 0 else (rgba[3],))), h, pos, rgba)
        if self.gui:
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1, physicsClientId=c)
        if T > 0 and (born or gone):
            # every GUI call waits for a drawn frame while rendering is on: each step of the
            # transition is changed with rendering off and then drawn once
            n = max(min(int(T / 0.05), 10), 2)
            for i in range(1, n + 1):
                t0 = time.time()
                p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0, physicsClientId=c)
                e = 1.0 - (1.0 - i / n) ** 3        # ease out
                for body, h, pos, rgba in born.values():
                    glow = 0.6 * (1.0 - e)          # bright at birth, its own colour at the end
                    col = [min(1.0, v + (1.0 - v) * glow) for v in rgba[:3]] + [rgba[3] * e]
                    p.resetBasePositionAndOrientation(body, [pos[0], pos[1], pos[2] - 2 * h[2] * (1 - e)], Q0,
                                                      physicsClientId=c)
                    p.changeVisualShape(body, -1, rgbaColor=col, physicsClientId=c)
                for k in gone:
                    body, h, pos, rgba = old[k]
                    p.resetBasePositionAndOrientation(body, [pos[0], pos[1], pos[2] - 2 * h[2] * e], Q0,
                                                      physicsClientId=c)
                    p.changeVisualShape(body, -1, rgbaColor=list(rgba[:3]) + [rgba[3] * (1 - e)],
                                        physicsClientId=c)
                p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1, physicsClientId=c)
                time.sleep(max(0.0, T / n - (time.time() - t0)))
        for k in gone:
            p.removeBody(old[k][0], physicsClientId=c)
        self._know = {k: v for k, v in old.items() if k in want}
        self._know.update(born)

    def _build_truth(self, truth: dict):
        """--show-truth only: every wumpus square (a magenta frame and a dark
        red block in it) and the gold (a magenta frame round its square, the
        gold on its pedestal), for the human.  Not known to the robot."""
        s = self.s
        for x0, y0, x1, y1 in truth['wumpus_squares']:
            self.truth_bodies += self._frame(x0 * s, y0 * s, x1 * s, y1 * s, TRUTH_RGBA)
            self.truth_bodies.append(self._box([0.2 * s, 0.2 * s, 0.3],
                                               [(x0 + x1) / 2 * s, (y0 + y1) / 2 * s, 0.3],
                                               TRUTH_WUMPUS_RGBA))
        for x0, y0, x1, y1 in truth.get('pit_squares', []):
            # a pit: a black hole in the floor with a magenta frame (the wumpus is the red block)
            self.truth_bodies += self._frame(x0 * s, y0 * s, x1 * s, y1 * s, TRUTH_RGBA)
            self.truth_bodies.append(self._box([(x1 - x0) / 2 * s, (y1 - y0) / 2 * s, 0.012],
                                               [(x0 + x1) / 2 * s, (y0 + y1) / 2 * s, 0.03],
                                               (0.0, 0.0, 0.0, 1)))
            if self.gui:
                p.addUserDebugText('truth: pit', [(x0 + 0.1) * s, (y0 + 0.1) * s, 0.25],
                                   textColorRGB=list(TRUTH_RGBA[:3]), textSize=1.0,
                                   physicsClientId=self.cid)
        if truth.get('reach') is not None:            # the stench box: where the robot smells the wumpus
            for x0, y0, x1, y1 in truth['wumpus_squares']:
                cx, cy, R, n = (x0 + x1) / 2, (y0 + y1) / 2, truth['reach'], self.n
                self.truth_bodies += self._frame(max(cx - R, 0) * s, max(cy - R, 0) * s, min(cx + R, n) * s,
                                                 min(cy + R, n) * s, STENCH_BOX_RGBA, z=0.035)
        gx, gy = truth['gold_xy']
        self.truth_gold = self._frame((gx - 0.5) * s, (gy - 0.5) * s, (gx + 0.5) * s, (gy + 0.5) * s,
                                      TRUTH_RGBA)
        self.truth_gold.append(self._box(GOLD_PED, [gx * s, gy * s, GOLD_PED[2]], PED_RGBA))
        self.truth_gold.append(self._box(GOLD_BAR, [gx * s, gy * s, 2 * GOLD_PED[2] + GOLD_BAR[2]],
                                         GOLD_RGBA))
        self.truth_bodies += self.truth_gold
        if self.gui:
            for x0, y0, x1, y1 in truth['wumpus_squares']:
                p.addUserDebugText('truth: wumpus', [(x0 + 0.1) * s, (y0 + 0.1) * s, 0.65],
                                   textColorRGB=list(TRUTH_RGBA[:3]), textSize=1.0,
                                   physicsClientId=self.cid)

    def legend_items(self, knowledge: bool = True):
        """(rgba, words) for every colour on the board, in the order the legend shows them."""
        items = [(ROBOT_RGBA, 'robot')] + ([(WINDOW_RGBA, 'white frame: what it senses now')] if self.window_frame else [])
        if knowledge:
            items += [(SAFE_RGBA, 'blue: ground known safe'),
                      (WUMPUS_CAN_RGBA, 'yellow: the wumpus can still be here'),
                      (PIT_CAN_RGBA, 'cyan: the pit can still be here')]
        items += [(TILE_RGB[FogMap.FOG][0] + (1,), 'floor dark: never sensed'),
                  (TILE_RGB[FogMap.SEEN][0] + (1,), 'floor grey: sensed before'),
                  (TILE_RGB[FogMap.STENCH_LIT][0] + (1,), 'floor green: it smelled here'),
                  (GOLD_RGBA, 'gold bar: the gold, once found'),
                  (DEATH_RGBA, 'red square, black robot: dead')]
        if self.truth is not None:
            items += [(TRUTH_RGBA, 'magenta frame: the truth, for you only (the robot does not know it)'),
                      (TRUTH_WUMPUS_RGBA, 'red block: the wumpus'), ((0.0, 0.0, 0.0, 1), 'black hole: the pit')]
            if self.truth.get('reach') is not None:
                items += [(STENCH_BOX_RGBA, 'orange frame: the stench box round the wumpus (truth)')]
        return items

    def show_legend(self, knowledge: bool = True):
        """GUI only: the legend under the board (Hani, 3 Dec: "legend to bottom"), in two columns,
        a coloured block and its words per line."""
        self._legend_knowledge = bool(knowledge)
        if not self.gui:
            return
        s, c = self.s, self.cid
        items = self.legend_items(knowledge)
        rows = (len(items) + 1) // 2
        gap = max(0.42, 0.06 * self.n) * s
        top = -0.45 * s                                 # just in front of the board's near edge
        cols = (0.0, max(0.5 * self.n, 2.6) * s)        # the second column from the board's middle on
        p.addUserDebugText('Legend', [cols[0], top, 0.05], textColorRGB=[0, 0, 0], textSize=1.4,
                           physicsClientId=c)
        for i, (rgba, words) in enumerate(items):
            x, y = cols[i // rows], top - (i % rows + 1) * gap
            self._box([0.12 * s, 0.12 * s, 0.05], [x + 0.12 * s, y, 0.05], tuple(rgba[:3]) + (1,))
            p.addUserDebugText(words, [x + 0.4 * s, y - 0.08 * s, 0.05], textColorRGB=[0, 0, 0],
                               textSize=1.2, physicsClientId=c)
        # the camera takes the legend in: aimed below the board's centre, a little further back
        half, depth = self.n * s / 2, (rows + 1) * gap + 0.45 * s
        p.resetDebugVisualizerCamera(cameraDistance=1.1 * self.n * s + 3 + 0.5 * depth, cameraYaw=0,
                                     cameraPitch=-60, cameraTargetPosition=[half + 0.6 * s, half - depth / 2, 0],
                                     physicsClientId=c)

    def _build_window(self, shape: str, half: float):
        """The window's outline, made once at the first update and moved with the robot."""
        h, t = half * self.s, BAR_T
        if shape == 'circle':
            seg = 2 * h * math.sin(math.pi / CIRCLE_SEGMENTS) + t / 2
            for k in range(CIRCLE_SEGMENTS):
                a = 2 * math.pi * (k + 0.5) / CIRCLE_SEGMENTS
                rr = h * math.cos(math.pi / CIRCLE_SEGMENTS)
                quat = list(p.getQuaternionFromEuler([0, 0, a + math.pi / 2]))
                self.window_bars.append((self._box([seg / 2, t / 2, BAR_H], PARK, WINDOW_RGBA, quat),
                                         rr * math.cos(a), rr * math.sin(a), quat))
        else:
            for half_ext, dx, dy in (([h + t / 2, t / 2, BAR_H], 0, -h), ([h + t / 2, t / 2, BAR_H], 0, h),
                                     ([t / 2, h + t / 2, BAR_H], -h, 0), ([t / 2, h + t / 2, BAR_H], h, 0)):
                self.window_bars.append((self._box(half_ext, PARK, WINDOW_RGBA), dx, dy, Q0))
        self._window = (shape, half)

    # -------------------------------------------------------------- update
    def update(self, fog: FogMap) -> int:
        """Show the robot's knowledge as it is now.  Returns how many tiles
        changed colour (the cost of this update)."""
        c, s = self.cid, self.s
        codes = fog.codes()
        changed = np.argwhere(codes != self._shown)
        for a, b in changed:
            rgb = TILE_RGB[int(codes[a, b])][int(self._parity[a, b])]
            p.changeVisualShape(int(self.tiles[a, b]), -1, rgbaColor=[rgb[0], rgb[1], rgb[2], 1],
                                physicsClientId=c)
        self._shown = codes.copy()
        rx, ry = fog.robot
        p.resetBasePositionAndOrientation(self.robot, [rx * s, ry * s, BODY_H / 2 + 0.01], Q0,
                                          physicsClientId=c)
        if self._window is None and fog.window is not None and self.window_frame and fog.window[1] > 0:
            self._build_window(*fog.window)
        for body, dx, dy, quat in self.window_bars:
            pos = [rx * s + dx, ry * s + dy, 0.03] if fog.alive else PARK
            p.resetBasePositionAndOrientation(body, pos, quat, physicsClientId=c)
        if not fog.alive and not self._dead_shown:
            # the robot learned this square by touching it
            self._dead_shown = True
            p.changeVisualShape(self.robot, -1, rgbaColor=list(ROBOT_DEAD_RGBA), physicsClientId=c)
            if fog.death_square is not None:
                i, j = fog.death_square
                p.resetBasePositionAndOrientation(self.death_mark, [(i - 0.5) * s, (j - 0.5) * s, 0.006],
                                                  Q0, physicsClientId=c)
        if fog.gold_xy is not None and not self._gold_shown:
            self._gold_shown = True
            gx, gy = fog.gold_xy
            p.resetBasePositionAndOrientation(self.pedestal, [gx * s, gy * s, GOLD_PED[2]], Q0,
                                              physicsClientId=c)
            p.resetBasePositionAndOrientation(self.gold, [gx * s, gy * s, 2 * GOLD_PED[2] + GOLD_BAR[2]],
                                              Q0, physicsClientId=c)
            for body in self.truth_gold:        # the robot sees the gold itself now
                p.resetBasePositionAndOrientation(body, PARK, Q0, physicsClientId=c)
        if fog.gold_held:
            p.resetBasePositionAndOrientation(self.gold, [rx * s, ry * s, BODY_H + 0.01 + GOLD_BAR[2]],
                                              Q0, physicsClientId=c)
        return int(len(changed))

    def hud(self, text: str):
        """GUI only: one line of debug text in front of the board."""
        if not self.gui:
            return
        self._hud_id = p.addUserDebugText(text, [0.0, -1.3 * self.s, 0.05], textColorRGB=[0, 0, 0],
                                          textSize=1.3, replaceItemUniqueId=self._hud_id,
                                          physicsClientId=self.cid)

    # ---------------------------------------------------------------- keys
    def connected(self) -> bool:
        return bool(p.isConnected(physicsClientId=self.cid))

    def keys(self) -> Tuple[int, int, bool, bool]:
        """(dx, dy, grab, quit) from the GUI's keyboard: the arrows or W A S D
        held down give the direction on the board as the camera shows it
        (right +x, away +y); G or the space bar grabs; Q ends."""
        ev = p.getKeyboardEvents(physicsClientId=self.cid)

        def down(*codes):
            return int(any(ev.get(k, 0) & p.KEY_IS_DOWN for k in codes))

        def hit(*codes):
            return any(ev.get(k, 0) & p.KEY_WAS_TRIGGERED for k in codes)

        dx = down(p.B3G_RIGHT_ARROW, ord('d')) - down(p.B3G_LEFT_ARROW, ord('a'))
        dy = down(p.B3G_UP_ARROW, ord('w')) - down(p.B3G_DOWN_ARROW, ord('s'))
        return dx, dy, hit(ord('g'), ord(' ')), hit(ord('q'))

    # ------------------------------------------------------------ pictures
    def camera(self):
        """The GUI camera's direction through our own lens, close enough that
        the board fills the picture."""
        half = self.n * self.s / 2
        view = p.computeViewMatrixFromYawPitchRoll(cameraTargetPosition=[half, half * 0.9, 0],
                                                   distance=1.15 * self.n * self.s + 1.5, yaw=0,
                                                   pitch=-60, roll=0, upAxisIndex=2)
        proj = p.computeProjectionMatrixFOV(fov=FOV, aspect=W / H, nearVal=0.1, farVal=100.0)
        return view, proj

    def render(self):
        """(rgb, segmentation) of the scene as it is, by the software renderer: no window."""
        view, proj = self.camera()
        _, _, rgba, _, seg = p.getCameraImage(W, H, viewMatrix=view, projectionMatrix=proj,
                                              renderer=p.ER_TINY_RENDERER, physicsClientId=self.cid)
        rgb = np.asarray(rgba, dtype=np.uint8).reshape(H, W, 4)[:, :, :3]
        return rgb, np.asarray(seg).reshape(H, W)

    def save_frame(self, path: str, title: str, line: str):
        """The scene with a title, the step's line and the legend, as a PNG."""
        from PIL import Image, ImageDraw, ImageFont
        try:
            font = ImageFont.truetype(FONT, 18)
        except OSError:
            font = ImageFont.load_default()
        rgb, _ = self.render()
        # the legend: every colour on the board, wrapped into rows under the step's line
        probe = ImageDraw.Draw(Image.new('RGB', (1, 1)))
        rows, row, x = [], [], 10
        for rgba, words in self.legend_items(getattr(self, '_legend_knowledge', True)):
            wide = 32 + int(probe.textlength(words, font=font)) + 24
            if row and x + wide > W:
                rows.append(row)
                row, x = [], 10
            row.append((x, rgba, words))
            x += wide
        rows.append(row)
        band = 38 + 30 * len(rows)
        img = Image.new('RGB', (W, H + band), (255, 255, 255))
        img.paste(Image.fromarray(rgb), (0, 0))
        d = ImageDraw.Draw(img)
        d.rectangle([0, 0, W, 30], fill=(255, 255, 255))
        d.text((10, 15), title, fill=(0, 0, 0), font=font, anchor='lm')
        d.text((10, H + 18), line, fill=(0, 0, 0), font=font, anchor='lm')
        for k, row in enumerate(rows):
            y = H + 50 + 30 * k
            for x, rgba, words in row:
                d.rectangle([x, y - 12, x + 24, y + 12], outline=(0, 0, 0),
                            fill=tuple(int(v * 255) for v in rgba[:3]))
                d.text((x + 32, y), words, fill=(0, 0, 0), font=font, anchor='lm')
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        img.save(path)

    def close(self):
        if self.gui:
            # p.disconnect on a GUI client segfaults in this WSLg setup (wumpus/env.py);
            # the process ends right after, which frees the client.
            return
        try:
            p.disconnect(physicsClientId=self.cid)
        except p.error:
            pass
