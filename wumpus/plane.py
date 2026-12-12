"""The continuous diagonal Wumpus as data: the plane, its rules, one episode,
and what the robot has sensed.  No PyBullet here (the view is
wumpus/plane_view.py, the launcher wumpus/run_plane.py), and no planner: the
robot is driven by hand or by a scripted walk.

Layout (WUMPUS_DIAGONAL.md section 3): an n x n board, cells p<row>-<col>,
1-based.  Lengths are in cells.  Axes as in wumpus/env.py: cell p<i>-<j> is
the unit square x in [i-1, i], y in [j-1, j] (x grows with the row, y with
the column).  The robot starts at the centre of p1-1, the gold lies at the
centre of p<n>-<n>.  n-2 pairs beside the diagonal, pair k = {A_k, B_k} =
{p<k+1>-<k+2>, p<k+2>-<k+1>}, exactly one wumpus per pair, no pits.  State
s (1 .. 2^(n-2)) is the s-th hidden block of LW1's p<NN>d/h.pddl: the bits
of s-1 choose the side per pair, pair 1 the highest bit, 0 = A, 1 = B.

Continuous: the robot is a disc that moves in straight lines and may stop
anywhere.  Three rules are DEFAULTS still open with Hani, each one switch:
  the stench   a point smells if it lies in a unit square (closed) that
               shares an edge with a wumpus square: LW1's rule carried to
               the plane (stench_rule='edge'); the other rules on offer are
               'radius': within stench_radius of a wumpus square, and
               'box': a wumpus square reaches into the square box of half
               side stench_radius around the robot (Hani, 30 Nov 2026: a
               box around the robot, as agreed on 13 Nov)
  the body     a disc of radius 0.2 cell; touching a wumpus square kills
               (body_radius)
  the window   what the robot senses around itself: a square of half side
               1.0 cell, or a circle of that radius (Episode: window,
               sense_half; 0 senses only the ground under the robot)
The robot never sees a wumpus square: it only smells.  It sees the gold when
the gold lies in the window, and can grab it when its centre is inside the
gold's square (LW1's "grab in the gold's cell" carried to the plane).

FogMap is the robot's side: it is filled from percepts only and never holds
the world, so nothing of the hidden state can reach the view through it.
Its raster (tiles of 0.2 cell, coarser on large boards: display_tile) is a
drawing detail, NOT the boxel model: how
sensed regions become boxels, and how LW1 gets them, is not built here.
"""
import math
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from wumpus import world as grid

BODY_RADIUS = 0.2        # DEFAULT, cells
SENSE_HALF = 1.0         # DEFAULT, cells: the window's half side, or its radius (0: only the
                         # ground under the robot)
STENCH_RADIUS = 1.0      # cells, for stench_rule='radius' only
DRIVE_STEP = 0.025       # cells per drive step (wumpus/env.py drives in 2.5 cm steps too)
TILE = 0.2               # the display raster: five tiles per cell, so a cell's centre line
                         # runs through the middle of a tile (a drawing detail, see above)
MAX_TILES_SIDE = 40      # display_tile(): at most 40 x 40 = 1600 tiles on any board
EPS = 1e-9

Cell = Tuple[int, int]


def cell_name(cell: Cell) -> str:
    return grid.cell_name(*cell)


def display_tile(n: int) -> float:
    """The default display tile for an n x n board: five, three or one tile per
    cell (an odd count, so a cell's centre line runs through a tile's middle),
    the finest that keeps the board within MAX_TILES_SIDE tiles a side, so the
    view's tile bodies stay at 1600 or fewer (5x5 to 8x8: 0.2; 10x10: 1/3)."""
    for per in (5, 3):
        if n * per <= MAX_TILES_SIDE:
            return 1.0 / per
    return 1.0


def pair_cells(k: int) -> Tuple[Cell, Cell]:
    """Pair k's two cells (A_k, B_k), k = 1 .. n-2."""
    return (k + 1, k + 2), (k + 2, k + 1)


def n_states(n: int) -> int:
    return 2 ** (n - 2)


def dist_to_square(x: float, y: float, cell: Cell) -> float:
    """From a point to a cell's closed unit square (0 inside it)."""
    i, j = cell
    return math.hypot(max(i - 1 - x, 0.0, x - i), max(j - 1 - y, 0.0, y - j))


def box_dist_to_square(x: float, y: float, cell: Cell) -> float:
    """From a point to a cell's closed unit square in the box metric (the larger
    of the two axis distances; 0 inside it): a square box of half side h around
    the point reaches the cell exactly when this is h or less."""
    i, j = cell
    return max(i - 1 - x, x - i, j - 1 - y, y - j, 0.0)


def in_window(px: float, py: float, x: float, y: float, shape: str, half: float) -> bool:
    """Is the point (px, py) inside the window centred on (x, y)?"""
    if shape == 'circle':
        return math.hypot(px - x, py - y) <= half + EPS
    return abs(px - x) <= half + EPS and abs(py - y) <= half + EPS


class PlaneWorld:
    """The hidden world and its rules.  Only Episode asks it anything."""

    def __init__(self, n: int, state: int, stench_rule: str = 'edge',
                 body_radius: float = BODY_RADIUS, stench_radius: float = STENCH_RADIUS):
        n, state = int(n), int(state)
        if n < 3:
            raise ValueError(f'the diagonal Wumpus needs a board of 3x3 or more, got {n}')
        if not 1 <= state <= n_states(n):
            raise ValueError(f'the {n}x{n} board has the states 1 to {n_states(n)}, no state {state}')
        if stench_rule not in ('edge', 'radius', 'box'):
            raise ValueError(f'the stench rule is edge, radius or box, not {stench_rule!r}')
        if not 0 < body_radius < 0.5:
            raise ValueError('the body radius must lie between 0 and 0.5 cell')
        self.n, self.state = n, state
        self.stench_rule, self.stench_radius = stench_rule, float(stench_radius)
        self.body_radius = float(body_radius)
        m = n - 2
        self.wumpus_cells: List[Cell] = [pair_cells(k)[((state - 1) >> (m - k)) & 1]
                                         for k in range(1, m + 1)]
        self.start: Tuple[float, float] = (0.5, 0.5)
        self.gold_cell: Cell = (n, n)
        self.gold_xy: Tuple[float, float] = (n - 0.5, n - 0.5)
        # the unit squares that share an edge with a wumpus square (the 'edge' rule)
        self._stench_cells = sorted({(i + di, j + dj) for i, j in self.wumpus_cells
                                     for di, dj in ((-1, 0), (1, 0), (0, -1), (0, 1))
                                     if 1 <= i + di <= n and 1 <= j + dj <= n})

    def inside(self, x: float, y: float) -> bool:
        """May the body's centre be here?  The whole disc stays on the board."""
        r = self.body_radius
        return r - EPS <= x <= self.n - r + EPS and r - EPS <= y <= self.n - r + EPS

    def touches_wumpus(self, x: float, y: float) -> Optional[Cell]:
        """The wumpus square a body centred on (x, y) touches, or None (EPS: a
        touch at exactly the body's radius counts, whatever the rounding)."""
        for c in self.wumpus_cells:
            if dist_to_square(x, y, c) <= self.body_radius + EPS:
                return c
        return None

    def stench(self, x: float, y: float) -> bool:
        if self.stench_rule == 'box':
            return any(box_dist_to_square(x, y, c) <= self.stench_radius + EPS
                       for c in self.wumpus_cells)
        if self.stench_rule == 'radius':
            return any(dist_to_square(x, y, c) <= self.stench_radius for c in self.wumpus_cells)
        return any(dist_to_square(x, y, c) == 0.0 for c in self._stench_cells)

    def gold_in_reach(self, x: float, y: float) -> bool:
        return dist_to_square(x, y, self.gold_cell) == 0.0

    def to_dict(self) -> dict:
        return {'kind': 'continuous diagonal Wumpus', 'n': self.n, 'state': self.state,
                'states': n_states(self.n), 'start': list(self.start),
                'wumpus_cells': [cell_name(c) for c in self.wumpus_cells],
                'wumpus_squares': [[i - 1, j - 1, i, j] for i, j in self.wumpus_cells],
                'gold_cell': cell_name(self.gold_cell), 'gold_xy': list(self.gold_xy),
                'stench_rule': self.stench_rule, 'stench_radius': self.stench_radius,
                'body_radius': self.body_radius}


class FogMap:
    """What the robot has sensed so far, on the display raster.  Filled by
    note() from percepts alone; it has no reference to the world.

    seen   tiles the windows so far have covered in full (revealed)
    lit    tiles wholly inside the window now
    smell  per tile the latest reading taken while the robot's centre stood
           on it: UNSENSED (never stood there), QUIET, STENCH
    A tile counts only when it was sensed in full, so nothing is shown as
    seen that the robot did not sense.  "Covered so far" is kept on a finer
    raster (SUB x SUB parts per tile), so that two windows which each cover
    half of a tile reveal it together; a part counts when it lies wholly
    inside a window.
    """
    SUB = 4
    UNSENSED, QUIET, STENCH = 0, 1, 2
    # codes(): what a tile shows
    FOG, SEEN, LIT, STENCH_SEEN, STENCH_LIT = 0, 1, 2, 3, 4

    def __init__(self, n: int, tile: float = TILE):
        per = 1.0 / tile
        if abs(per - round(per)) > 1e-6 or round(per) < 1:
            raise ValueError(f'a tile must divide the cell: 1/{tile} is no whole number')
        self.n, self.tile, self.per_cell = int(n), float(tile), int(round(per))
        self.m = self.n * self.per_cell
        lo = np.arange(self.m) * self.tile
        self._x0, self._y0 = np.meshgrid(lo, lo, indexing='ij')     # tile [a, b]: its low corner
        self.seen = np.zeros((self.m, self.m), dtype=bool)
        fine = np.arange(self.m * self.SUB) * (self.tile / self.SUB)
        self._fx0, self._fy0 = np.meshgrid(fine, fine, indexing='ij')    # the parts' low corners
        self._covered = np.zeros((self.m * self.SUB, self.m * self.SUB), dtype=bool)
        self.lit = np.zeros((self.m, self.m), dtype=bool)
        self.smell = np.zeros((self.m, self.m), dtype=np.int8)
        self.robot: Optional[Tuple[float, float]] = None
        self.window: Optional[Tuple[str, float]] = None
        self.alive = True
        self.gold_xy: Optional[Tuple[float, float]] = None    # where the gold was seen
        self.gold_held = False
        self.death_square: Optional[Cell] = None              # the square whose touch killed

    def tile_of(self, x: float, y: float) -> Tuple[int, int]:
        a = min(max(int(math.floor(x / self.tile)), 0), self.m - 1)
        b = min(max(int(math.floor(y / self.tile)), 0), self.m - 1)
        return a, b

    def window_tiles(self, x: float, y: float, shape: str, half: float) -> np.ndarray:
        """The tiles wholly inside the window centred on (x, y)."""
        return self._inside(self._x0, self._y0, self.tile, x, y, shape, half)

    @staticmethod
    def _inside(x0, y0, t, x, y, shape, half) -> np.ndarray:
        """Which squares of side t (low corners x0, y0) lie wholly inside the window."""
        if shape == 'circle':
            fx = np.maximum(np.abs(x0 - x), np.abs(x0 + t - x))     # the farthest corner
            fy = np.maximum(np.abs(y0 - y), np.abs(y0 + t - y))
            return fx * fx + fy * fy <= (half + EPS) ** 2
        return ((x0 >= x - half - EPS) & (x0 + t <= x + half + EPS)
                & (y0 >= y - half - EPS) & (y0 + t <= y + half + EPS))

    def note(self, pc: dict) -> None:
        """Take one percept in (Episode._sense makes them)."""
        self.robot = (pc['x'], pc['y'])
        self.window = (pc['window'], pc['sense_half'])
        self.gold_held = bool(pc['gold_held'])
        if not pc['alive']:
            self.alive = False
            self.death_square = pc['touched']
            return
        self.lit = self.window_tiles(pc['x'], pc['y'], pc['window'], pc['sense_half'])
        a, b = self.tile_of(pc['x'], pc['y'])
        self.lit[a, b] = True                    # the ground under the robot, whatever the window
        self._covered |= self._inside(self._fx0, self._fy0, self.tile / self.SUB, pc['x'], pc['y'],
                                      pc['window'], pc['sense_half'])
        s = self.SUB
        self.seen |= self.lit | self._covered.reshape(self.m, s, self.m, s).all(axis=(1, 3))
        self.smell[a, b] = self.STENCH if pc['stench'] else self.QUIET
        if pc['gold_xy'] is not None:
            self.gold_xy = tuple(pc['gold_xy'])

    def codes(self) -> np.ndarray:
        """Per tile what the view shows: FOG, SEEN (before, dimmer), LIT (in
        the window now), and the two with a stench mark."""
        base = self.seen.astype(np.int8) + (self.seen & self.lit).astype(np.int8)
        marked = (self.smell == self.STENCH) & self.seen
        return np.where(marked, base + 2, base).astype(np.int8)

    def counts(self) -> dict:
        return {'tiles': int(self.m * self.m), 'seen': int(self.seen.sum()),
                'lit': int(self.lit.sum()),
                'stood_quiet': int((self.smell == self.QUIET).sum()),
                'stood_stench': int((self.smell == self.STENCH).sum())}


class Episode:
    """One robot on one world: it moves in straight lines, senses after every
    drive step and writes what it sensed into its FogMap.  on_step(episode,
    percept) is called after every percept, the first one included (the
    launcher logs and draws there)."""

    def __init__(self, world: PlaneWorld, window: str = 'square', sense_half: float = SENSE_HALF,
                 step: float = DRIVE_STEP, tile: float = TILE,
                 on_step: Optional[Callable[['Episode', dict], None]] = None):
        if window not in ('square', 'circle'):
            raise ValueError(f'the window is square or circle, not {window!r}')
        if sense_half < 0:
            raise ValueError('the sensing radius must be 0 or more')
        if not 0 < step <= world.body_radius:
            # death and stench are checked at the drive steps only: a longer step could
            # carry the body past a corner of a wumpus square between two checks
            raise ValueError(f'the drive step must lie in (0, {world.body_radius:g}], the body radius')
        self.world, self.window, self.sense_half, self.step = world, window, float(sense_half), float(step)
        self.x, self.y = world.start
        self.alive, self.held = True, False
        self.dead_at: Optional[Cell] = None
        self.steps = 0                              # drive steps so far
        self.trace: List[list] = []                 # per percept [x, y, stench 0/1, or None when dead]
        self.fog = FogMap(world.n, tile)
        self.on_step = on_step
        self.percept: Optional[dict] = None
        self._sense()

    @property
    def over(self) -> bool:
        return self.held or not self.alive

    def _sense(self, touched: Optional[Cell] = None) -> dict:
        w = self.world
        pc = {'k': self.steps, 'x': self.x, 'y': self.y, 'alive': self.alive, 'touched': touched,
              'window': self.window, 'sense_half': self.sense_half, 'gold_held': self.held,
              'stench': None, 'gold_in_window': False, 'gold_xy': None}
        if self.alive:
            pc['stench'] = w.stench(self.x, self.y)
            if not self.held and in_window(w.gold_xy[0], w.gold_xy[1], self.x, self.y,
                                           self.window, self.sense_half):
                pc['gold_in_window'], pc['gold_xy'] = True, w.gold_xy
        self.fog.note(pc)
        self.percept = pc
        self.trace.append([round(self.x, 4), round(self.y, 4),
                           None if pc['stench'] is None else int(pc['stench'])])
        if self.on_step is not None:
            self.on_step(self, pc)
        return pc

    def steps_to(self, x: float, y: float) -> int:
        """The drive steps a straight move from here to (x, y) takes."""
        d = math.hypot(x - self.x, y - self.y)
        return int(math.ceil(d / self.step - EPS)) if d > EPS else 0

    def move_to(self, x: float, y: float) -> dict:
        """Drive straight to (x, y) in drive steps, sensing after each one;
        the first step at which the body touches a wumpus square kills and
        ends the episode there."""
        if self.over:
            return {'ok': False, 'why': 'the episode is over', 'x': self.x, 'y': self.y}
        if not self.world.inside(x, y):
            return {'ok': False, 'why': f'({x:g}, {y:g}) is not on the board for this body',
                    'x': self.x, 'y': self.y}
        x0, y0, n = self.x, self.y, self.steps_to(x, y)
        for k in range(1, n + 1):
            self.x, self.y = x0 + (x - x0) * k / n, y0 + (y - y0) * k / n
            self.steps += 1
            touched = self.world.touches_wumpus(self.x, self.y)
            if touched is not None:
                self.alive, self.dead_at = False, touched
                self._sense(touched)
                return {'ok': False, 'dead': True, 'why': f'touched the wumpus square {cell_name(touched)}',
                        'x': self.x, 'y': self.y}
            self._sense()
        return {'ok': True, 'x': self.x, 'y': self.y}

    def move_by(self, dx: float, dy: float) -> dict:
        """The key drive: a small displacement, stopped at the board's edge."""
        r, n = self.world.body_radius, self.world.n
        return self.move_to(min(max(self.x + dx, r), n - r), min(max(self.y + dy, r), n - r))

    def grab(self) -> dict:
        if self.over:
            return {'ok': False, 'why': 'the episode is over'}
        if not self.world.gold_in_reach(self.x, self.y):
            return {'ok': False, 'why': 'the gold is not in reach'}
        self.held = True
        self._sense()
        return {'ok': True, 'held': True}
