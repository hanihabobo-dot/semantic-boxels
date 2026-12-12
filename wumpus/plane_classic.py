"""The classic Wumpus world made continuous (Hani, 30 Nov 2026: "we dont
change the clasicla setup in any way excepz for the 3d part"; no cells, a box
around the robot; wumpus, pit and gold are boxes as big as the robot).

World: an n x n board of real coordinates.  One wumpus, one pit, one gold
(as every state of LW1's classic set p<NN>-1f), each a square box of side
SIDE standing still at a real position.  The robot is a box of the same size
with a real pose; it drives straight to any point.  It dies when its box
overlaps the wumpus box or the pit box, and can grab the gold when its box
overlaps the gold's box.  The robot senses only where it stands (its centre):
round the wumpus lies a square stench box reaching `half` past the wumpus
box's edge, round the pit a breeze box the same way, and the robot smells or
feels when its centre is inside one (meeting of 1 Dec: one radius, round the
wumpus, none round the robot; Hani 3 Dec: whole numbers, every box 1 wide and
the stench 1 past the edge).  It never sees the wumpus or the pit.

With centres only (the box metric d(a, b) = max(|ax-bx|, |ay-by|)):
    stench at p   <=>  d(p, wumpus) <= REACH = half + SIDE/2
    death at p    <=>  d(p, wumpus) <  SIDE   (the same with the pit)
    grab at p     <=>  d(p, gold)   <  SIDE

What the robot knows at the start: the board, and that it stands safely.
Knowledge (below) holds only what it sensed: the readings, each a real point
with its stench and breeze bits, and where it saw the gold.  Two rules say
which ground is safe to stand on:

  one-step   (ours, the K1 rule carried to the plane) a point q is clear of the
             wumpus when a reading without stench lies within REACH - SIDE of
             it (then the wumpus box cannot overlap a robot box at q), or the
             robot stood there; the same with breeze and the pit
  exact      (one wumpus, one pit: what a planner with a position variable can
             conclude) the wumpus' centre lies in every stench reading's reach
             box and in no quiet reading's; q is clear when no such centre is
             within SIDE of q

States: LW1's hidden state k of p<NN>-1f (wumpus, pit and gold cells) carried
to the plane: cells CELL wide (the board is CELL * NN a side), each box at its
cell's centre plus a seeded real offset of up to JITTER = (CELL - SIDE) / 2,
so it never leaves its cell; or drawn freely with a seed (ClassicWorld.random).
"""
import math
import os
import random
import re
from typing import Dict, List, Optional, Tuple

import numpy as np

from wumpus import plane

SIDE = 1.0                        # the box side of robot, wumpus, pit and gold (Hani 3 Dec: whole numbers)
HALF = 1.0                        # how far the stench (breeze) box reaches past the wumpus (pit) box's edge
CELL = 2                          # an LW1 state's cell, so a box can sit off its cell centre (PENDING Hani)
# Switches a launcher may set before it builds a world (Hani 1 Dec: optional flags); the defaults are
# the classic setup.  HAZARD: the side of the wumpus and the pit boxes (the robot and the gold keep
# SIDE).  BREEZE: the pit gives a breeze; off, a reading says nothing about the pit (breeze None).
HAZARD = SIDE
BREEZE = True
# Walls (the supervisor's example, 1 Dec): rectangles (x0, y0, x1, y1) no box may overlap.  They are
# part of the board the robot is told: the arms know them, the hazards are never inside them.
WALLS: List[Tuple[float, float, float, float]] = []


def wall_hit(x: float, y: float, r: float, walls=None) -> bool:
    """Does a box of half side r centred at (x, y) overlap a wall?"""
    for a, b, c, d in (WALLS if walls is None else walls):
        if x + r > a + EPS and x - r < c - EPS and y + r > b + EPS and y - r < d - EPS:
            return True
    return False


def wall_free_line(p: 'Point', q: 'Point', r: float, walls=None, step: float = 0.02) -> bool:
    """Does a box of half side r stay clear of every wall along the straight drive p -> q?"""
    walls = WALLS if walls is None else walls
    if not walls:
        return True
    k = max(int(math.ceil(max(abs(q[0] - p[0]), abs(q[1] - p[1])) / step)), 1)
    return not any(wall_hit(p[0] + (q[0] - p[0]) * i / k, p[1] + (q[1] - p[1]) * i / k, r, walls)
                   for i in range(k + 1))


def wall_mask(xs, ys, r: float, walls=None):
    """For the grid boxes [xs[a], xs[a+1]] x [ys[b], ys[b+1]]: True where a box of half side r centred
    at the box's middle overlaps a wall (the caller cuts the grid at every wall edge +- r)."""
    return wall_mask_at((np.asarray(xs)[:-1] + np.asarray(xs)[1:]) / 2, (np.asarray(ys)[:-1] + np.asarray(ys)[1:]) / 2, r, walls)


def wall_mask_at(cx, cy, r: float, walls=None):
    """wall_mask for given piece middles cx (along x) and cy (along y)."""
    walls = WALLS if walls is None else walls
    M = np.zeros((len(cx), len(cy)), dtype=bool)
    for a, b, c, d in walls:
        M |= (((cx + r > a + EPS) & (cx - r < c - EPS))[:, None] & ((cy + r > b + EPS) & (cy - r < d - EPS))[None, :])
    return M


def wall_cuts(r: float, walls=None):
    """(x cuts, y cuts): every wall edge +- r."""
    walls = WALLS if walls is None else walls
    return ({v for a, _, c, _ in walls for v in (a - r, c + r)}, {v for _, b, _, d in walls for v in (b - r, d + r)})


def contact(hazard: float = None) -> float:
    """Box distance below which the robot's box overlaps a hazard box."""
    return (SIDE + (HAZARD if hazard is None else hazard)) / 2


def samples(cuts):
    """Along one axis: every cut as a line of width 0 and every piece between two cuts, in order,
    as (lows, highs, is_line); cuts closer than EPS count as one.  A line matters where closed bounds
    meet on it (the edge of a stench box, of a box the robot stood in alive, of the board, of a wall):
    the hazard's centre can lie on the line while both pieces beside it are ruled out (review of 3 Dec)."""
    xs = np.array(sorted(cuts), dtype=float)
    xs = xs[np.concatenate(([True], np.diff(xs) > EPS))]
    k = len(xs)
    lo, hi, line = np.empty(2 * k - 1), np.empty(2 * k - 1), np.zeros(2 * k - 1, dtype=bool)
    lo[0::2], hi[0::2], line[0::2] = xs, xs, True
    lo[1::2], hi[1::2] = xs[:-1], xs[1:]
    return lo, hi, line


def quiet(r: dict, bit: str) -> bool:
    """The reading r says the hazard of it is not in reach (False, not None: no breeze sensed)."""
    return r[bit] is False
EPS = 1e-9


def jitter() -> float:
    """How far an LW1 state's box may leave its cell centre and stay inside its cell."""
    return (CELL - SIDE) / 2
RULES = ('one-step', 'cover', 'exact')
HOP = 0.05                        # cells: a drive joins two places no farther apart than keep + HOP
GOLD_HOP = 1.3                    # cells: gold mode box: the seen gold's place is joined to places this near
RIM_LO = 0.6                      # cells: a rim point lies between this and keep - 0.02 from its reading
BENCH ='/root/lw1-work/cp2fsc-and-replanner/benchmarks/lw1/wumpus'
Point = Tuple[float, float]


def bdist(a: Point, b: Point) -> float:
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


def _points(p) -> tuple:
    """One centre point, or a list of centre points, as a tuple of points."""
    p = tuple(p)
    if p and not isinstance(p[0], (tuple, list)):
        return (p,)
    return tuple(tuple(q) for q in p)


class ClassicWorld:
    """The hidden world.  It has PlaneWorld's interface, so plane.Episode and
    the view drive it unchanged.  `wumpus` and `pit` are one centre point each
    (the classic world: one wumpus, one pit) or lists of centre points (the
    wall maps copied from the 2D thread, 4 Dec: several wumpuses and pits).
    No two hazard boxes overlap; edge to edge is allowed."""

    def __init__(self, n: int, wumpus, pit, gold: Point, half: float = HALF,
                 label: str = ''):
        self.n, self.half, self.label = int(n), float(half), label
        self.body_radius = SIDE / 2
        self.hazard, self.breeze_on = float(HAZARD), bool(BREEZE)
        self.walls = list(WALLS)
        self.contact = contact(self.hazard)
        self.reach = self.half + self.hazard / 2
        self.wumpuses, self.pits, self.gold_xy = _points(wumpus), _points(pit), tuple(gold)
        self.start: Point = (0.5, 0.5)
        self.stench_rule, self.stench_radius = 'box', self.half
        self.state = 0
        self.dead_kind: Optional[str] = None
        hazards = [('wumpus', c) for c in self.wumpuses] + [('pit', c) for c in self.pits]
        for name, p in hazards + [('gold', self.gold_xy)]:
            if not self.inside(*p):
                raise ValueError(f'the {name} box at {p} is not on the board')
        if any(bdist(self.start, c) < self.contact for _, c in hazards):
            raise ValueError('the start is not safe in this world')
        for i, (a, p) in enumerate(hazards):
            for b, q in hazards[i + 1:]:
                if bdist(p, q) < self.hazard - EPS:
                    raise ValueError(f'the {a} box at {p} and the {b} box at {q} overlap')

    @property
    def wumpus(self) -> Point:
        """The one wumpus; a world with several has no such thing (ask for .wumpuses)."""
        if len(self.wumpuses) != 1:
            raise ValueError(f'this world has {len(self.wumpuses)} wumpuses, not one')
        return self.wumpuses[0]

    @property
    def pit(self) -> Point:
        """The one pit; a world with several (or none) has no such thing (ask for .pits)."""
        if len(self.pits) != 1:
            raise ValueError(f'this world has {len(self.pits)} pits, not one')
        return self.pits[0]

    # ---- makers
    @classmethod
    def from_lw1_state(cls, n: int, k: int, half: float = HALF, bench: str = BENCH) -> 'ClassicWorld':
        d = os.path.join(bench, f'p{n:02d}-1f', 'broken-hidden')
        name = next((f for f in sorted(os.listdir(d)) if re.fullmatch(rf'h0*{k}\.pddl', f)), None)
        if name is None:
            raise ValueError(f'no hidden state {k} in {d}')
        with open(os.path.join(d, name)) as f:
            text = f.read()
        cells = {m.group(1): (int(m.group(2)), int(m.group(3)))
                 for m in re.finditer(r'\((wumpus|pit|gold)-at p(\d+)-(\d+)\)', text)}
        if set(cells) != {'wumpus', 'pit', 'gold'}:
            raise ValueError(f'state {k} of p{n:02d}-1f has not one wumpus, one pit and one gold: {text!r}')
        rng = random.Random(f'classic:{n}:{k}')
        pos, J = {}, jitter()
        for what in ('wumpus', 'pit', 'gold'):
            i, j = cells[what]
            pos[what] = ((i - 0.5) * CELL + rng.uniform(-J, J), (j - 0.5) * CELL + rng.uniform(-J, J))
        w = cls(n * CELL, pos['wumpus'], pos['pit'], pos['gold'], half, label=f'p{n:02d}-1f state {k}')
        w.state, w.cells = k, {a: plane.cell_name(c) for a, c in cells.items()}
        return w

    @classmethod
    def random(cls, n: int, seed: int, half: float = HALF) -> 'ClassicWorld':
        rng = random.Random(f'classic-random:{n}:{seed}')
        lo, hi = SIDE / 2, n - SIDE / 2
        while True:
            w, p, g = ((rng.uniform(lo, hi), rng.uniform(lo, hi)) for _ in range(3))
            if (min(bdist((0.5, 0.5), w), bdist((0.5, 0.5), p)) >= 2 * SIDE and bdist(w, p) >= SIDE
                    and min(bdist(g, w), bdist(g, p)) >= 2 * SIDE):
                out = cls(n, w, p, g, half, label=f'random {n}x{n} seed {seed}')
                out.state = seed
                return out

    # ---- the rules (plane.Episode's calls)
    def inside(self, x: float, y: float) -> bool:
        r = self.body_radius
        return (r - EPS <= x <= self.n - r + EPS and r - EPS <= y <= self.n - r + EPS
                and not (self.walls and wall_hit(x, y, r, self.walls)))

    def touches_wumpus(self, x: float, y: float):
        """The hazard box the robot's box overlaps here (its cell, for the log), or None."""
        for kind, cs in (('wumpus', self.wumpuses), ('pit', self.pits)):
            for c in cs:
                if bdist((x, y), c) < self.contact - EPS:
                    self.dead_kind = kind
                    return (int(math.floor(c[0])) + 1, int(math.floor(c[1])) + 1)
        return None

    def stench(self, x: float, y: float) -> bool:
        return any(bdist((x, y), c) <= self.reach + EPS for c in self.wumpuses)

    def breeze(self, x: float, y: float):
        if not self.breeze_on:
            return None                     # the pit gives no breeze: nothing is sensed of it
        return any(bdist((x, y), c) <= self.reach + EPS for c in self.pits)

    def gold_in_reach(self, x: float, y: float) -> bool:
        return bdist((x, y), self.gold_xy) < SIDE - EPS

    def to_dict(self) -> dict:
        """With one wumpus and one pit the keys 'wumpus' and 'pit' hold the two points, as ever; a world with
        another number has 'wumpuses' and 'pits' (lists of points) in their place."""
        s = self.hazard / 2
        one = len(self.wumpuses) == 1 and len(self.pits) == 1
        who = ({'wumpus': list(self.wumpus), 'pit': list(self.pit)} if one else
               {'wumpuses': [list(c) for c in self.wumpuses], 'pits': [list(c) for c in self.pits]})
        return {'kind': 'continuous classic Wumpus', 'n': self.n, 'label': self.label, 'state': self.state,
                'start': list(self.start), **who,
                'gold_xy': list(self.gold_xy), 'side': SIDE, 'half': self.half, 'hazard_side': self.hazard,
                'breeze': self.breeze_on, 'walls': [list(w) for w in self.walls],
                'wumpus_squares': [[c[0] - s, c[1] - s, c[0] + s, c[1] + s] for c in self.wumpuses],
                'pit_squares': [[c[0] - s, c[1] - s, c[0] + s, c[1] + s] for c in self.pits],
                'wumpus_cells': [], 'body_radius': self.body_radius, 'stench_rule': 'box', 'reach': self.reach}


class ClassicEpisode(plane.Episode):
    """plane.Episode with the breeze bit and the gold-touch bit in every percept.  Made with a window of
    half side 0: the robot senses only where it stands (meeting of 1 Dec)."""

    def _sense(self, touched=None):
        pc = super()._sense(touched)
        w = self.world
        pc['breeze'] = w.breeze(self.x, self.y) if self.alive else None
        pc['gold_touch'] = bool(self.alive and not self.held and w.gold_in_reach(self.x, self.y))
        return pc

    def move_to(self, x: float, y: float) -> dict:
        """plane.Episode's drive; a drive whose straight line meets a wall is refused before it starts."""
        w = self.world
        if not self.over and w.walls and not wall_free_line((self.x, self.y), (x, y), w.body_radius, w.walls):
            return {'ok': False, 'why': f'the drive to ({x:g}, {y:g}) meets a wall', 'x': self.x, 'y': self.y}
        return super().move_to(x, y)


# --------------------------------------------------------------- knowledge
class Knowledge:
    """What the robot has sensed, and which ground follows to be safe.  No
    reference to the world: it is filled by add() with percepts alone."""

    def __init__(self, n: int, half: float = HALF, rule: str = 'one-step'):
        if rule not in RULES + ('none',):       # none: no hazard rule (LW1 alone keeps its readings in it), every point counts as safe
            raise ValueError(f'the rule is one of {RULES} or none, not {rule!r}')
        self.n, self.half, self.rule = int(n), float(half), rule
        self.hazard, self.contact = float(HAZARD), contact()
        self.walls = list(WALLS)               # the known walls: no box stands in them
        self.reach = self.half + self.hazard / 2
        self.keep = self.reach - self.contact  # a quiet reading clears robot poses this near it
        self.lo = min(SIDE, self.hazard) / 2   # a hazard centre lies at least this far inside the board
        if self.keep <= 0:
            raise ValueError(f'the stench reach past the edge ({self.half:g}) is too small for hazard boxes of side '
                             f'{self.hazard:g}: no step is ever known safe')
        # readings worth taking lie this far apart: SIDE, unless one safe step (keep) is shorter;
        # with boxes of 1 and the stench 1 past the edge keep is 0.5, so 0.375
        self.space = min(SIDE, 0.75 * self.keep)
        self.readings: List[dict] = []         # name, x, y, stench, breeze
        self.gold: Optional[Point] = None
        self._grid = None
        self._pts = np.zeros((0, 2))
        self._gap: Dict[int, tuple] = {}

    def add(self, x: float, y: float, stench: bool, breeze: bool, gold: Optional[Point]) -> dict:
        r = {'name': f'v{len(self.readings)}', 'x': float(x), 'y': float(y),
             'stench': bool(stench), 'breeze': None if breeze is None else bool(breeze)}
        self.readings.append(r)
        if gold is not None:
            self.gold = (float(gold[0]), float(gold[1]))
        self._grid = None
        self._pts = np.array([(q['x'], q['y']) for q in self.readings])
        return r

    # ---- one-step
    def _cleared_by(self, q: Point, bit: str) -> Optional[str]:
        for r in self.readings:
            d = bdist(q, (r['x'], r['y']))
            if d <= EPS or (quiet(r, bit) and d <= self.keep + EPS):
                return r['name']
        return None

    # ---- exact: where the one wumpus (pit) can still be
    def feasible(self, bit: str):
        """(xs, ys, F): the hazard's centre can be in the box [xs[a], xs[a+1]] x
        [ys[b], ys[b+1]] exactly when F[a, b]."""
        if self._grid is None:
            self._grid = {}
        if bit in self._grid:
            return self._grid[bit]
        lo, hi = self.lo, self.n - self.lo
        cuts_x, cuts_y = {lo, hi}, {lo, hi}
        for r in self.readings:
            for rad in (self.reach, self.contact):
                cuts_x |= {min(max(r['x'] - rad, lo), hi), min(max(r['x'] + rad, lo), hi)}
                cuts_y |= {min(max(r['y'] - rad, lo), hi), min(max(r['y'] + rad, lo), hi)}
        if self.walls:
            wx, wy = wall_cuts(self.hazard / 2, self.walls)
            cuts_x |= {min(max(v, lo), hi) for v in wx}
            cuts_y |= {min(max(v, lo), hi) for v in wy}
        xs, ys = np.array(sorted(cuts_x)), np.array(sorted(cuts_y))
        cx, cy = (xs[:-1] + xs[1:]) / 2, (ys[:-1] + ys[1:]) / 2
        F = np.ones((len(cx), len(cy)), dtype=bool)
        if self.walls:
            F &= ~wall_mask(xs, ys, self.hazard / 2, self.walls)   # no hazard stands in a wall
        for r in self.readings:
            d = np.maximum(np.abs(cx - r['x'])[:, None], np.abs(cy - r['y'])[None, :])
            if r[bit] is not None:
                F &= (d <= self.reach) if r[bit] else (d > self.reach)
            F &= d >= self.contact              # the robot stood there alive
        self._grid[bit] = (xs, ys, F)
        return self._grid[bit]

    def _excluded(self, q: Point, bit: str) -> bool:
        """No hazard centre that the readings allow lies within SIDE of q.
        Rule cover (no count told): a centre is allowed outside every quiet
        reading's reach box and outside the robot's own past boxes.  Rule exact
        (one hazard told): it also lies in every positive reading's reach box.
        Worked out on the ground near q only, on the pieces between the cuts and
        on the cuts themselves (samples): the hazard can sit on a line where
        closed bounds meet, e.g. two stench boxes edge to edge, or a box the
        robot stood in edge to edge with the board's edge."""
        lo, hi, C = self.lo, self.n - self.lo, self.contact
        x0, x1 = max(q[0] - C, lo), min(q[0] + C, hi)
        y0, y1 = max(q[1] - C, lo), min(q[1] + C, hi)
        pts = self._pts
        pos = np.array([bool(r[bit]) for r in self.readings], dtype=bool)
        silent = np.array([quiet(r, bit) for r in self.readings], dtype=bool)
        if self.rule == 'exact' and pos.any():
            p = pts[pos]
            x0, x1 = max(x0, float((p[:, 0] - self.reach).max())), min(x1, float((p[:, 0] + self.reach).min()))
            y0, y1 = max(y0, float((p[:, 1] - self.reach).max())), min(y1, float((p[:, 1] + self.reach).min()))
        if x1 - x0 < -EPS or y1 - y0 < -EPS:
            return True
        d = np.abs(pts - np.array(q)).max(axis=1)
        calm = pts[silent & (d < self.reach + C)]
        stood = pts[d < 2 * C]
        cx_, cy_ = {x0, x1}, {y0, y1}
        for group, rad in ((calm, self.reach), (stood, C)):
            for x, y in group:
                cx_ |= {min(max(x - rad, x0), x1), min(max(x + rad, x0), x1)}
                cy_ |= {min(max(y - rad, y0), y1), min(max(y + rad, y0), y1)}
        if self.walls:
            wx, wy = wall_cuts(self.hazard / 2, self.walls)
            cx_ |= {min(max(v, x0), x1) for v in wx}
            cy_ |= {min(max(v, y0), y1) for v in wy}
        # every cut is also a line of width 0 (samples): the hazard can sit where closed bounds meet; a
        # window of width 0 (the positive reach boxes edge to edge) is then just that line
        lox, hix, _ = samples(cx_)
        loy, hiy, _ = samples(cy_)
        cx, cy = (lox + hix) / 2, (loy + hiy) / 2
        # only a centre less than C from q kills there (the window's own edges q +- C do not)
        F = (np.abs(cx - q[0]) < C - EPS)[:, None] & (np.abs(cy - q[1]) < C - EPS)[None, :]
        if self.walls:
            F &= ~wall_mask_at(cx, cy, self.hazard / 2, self.walls)
        for x, y in calm:                        # a quiet reading: the centre lies beyond its reach
            F &= np.maximum(np.abs(cx - x)[:, None], np.abs(cy - y)[None, :]) > self.reach
        for x, y in stood:                       # the robot stood there alive: the centre is at least C away
            F &= np.maximum(np.abs(cx - x)[:, None], np.abs(cy - y)[None, :]) >= C - EPS
        return not F.any()

    # ---- both
    def clear(self, q: Point, bit: str) -> bool:
        if self.rule == 'none' or self._cleared_by(q, bit) is not None:
            return True
        return self.rule != 'one-step' and self._excluded(q, bit)

    def safe(self, q: Point) -> bool:
        r = SIDE / 2
        if not (r - EPS <= q[0] <= self.n - r + EPS and r - EPS <= q[1] <= self.n - r + EPS):
            return False
        if self.walls and wall_hit(q[0], q[1], r, self.walls):
            return False
        return self.clear(q, 'stench') and self.clear(q, 'breeze')

    def _covered(self, a: Point, b: Point, bit: str) -> bool:
        """One-step, exactly: is every point of the segment a -> b within keep
        of a reading quiet in `bit`?  Each such reading's box cuts an interval
        out of the segment; the intervals must cover it.  (The robot's own past
        points clear only themselves: a line never leans on them.)"""
        dx, dy = b[0] - a[0], b[1] - a[1]
        spans = []
        for r in self.readings:
            if not quiet(r, bit):
                continue
            t0, t1 = 0.0, 1.0
            for p0, d, c in ((a[0], dx, r['x']), (a[1], dy, r['y'])):
                lo, hi = c - self.keep - EPS, c + self.keep + EPS
                if abs(d) < 1e-12:
                    if not lo <= p0 <= hi:
                        t0, t1 = 1.0, 0.0
                    continue
                u, v = (lo - p0) / d, (hi - p0) / d
                t0, t1 = max(t0, min(u, v)), min(t1, max(u, v))
            if t0 <= t1:
                spans.append((t0, t1))
        reach = 0.0
        for t0, t1 in sorted(spans):
            if t0 > reach + 1e-9:
                break
            reach = max(reach, t1)
        return reach >= 1.0 - 1e-9

    def safe_line(self, a: Point, b: Point, step: float = 0.05) -> bool:
        """Is every point of the straight drive a -> b safe?  Rule one-step:
        exact (interval cover, no sampling).  The other rules: checked every
        `step` (they only choose which places are offered; the planner of that
        arm decides the drives itself)."""
        r = SIDE / 2
        for q in (a, b):
            if not (r - EPS <= q[0] <= self.n - r + EPS and r - EPS <= q[1] <= self.n - r + EPS):
                return False
        if self.walls and not wall_free_line(a, b, r, self.walls):
            return False
        if self.rule == 'none':
            return True
        if self.rule == 'one-step':
            return self._covered(a, b, 'stench') and self._covered(a, b, 'breeze')
        k = max(int(math.ceil(bdist(a, b) / step)), 1)
        return all(self.safe((a[0] + (b[0] - a[0]) * t / k, a[1] + (b[1] - a[1]) * t / k))
                   for t in range(k + 1))

    # ---- where a next reading is worth it
    def rim_points(self) -> List[Point]:
        """Eight real points around every reading, the same for every arm: a
        seeded real angle per reading (the eight directions are that angle plus
        steps of 45 degrees) and a seeded real distance per point between RIM_LO
        and keep - 0.02 (box metric).  Nothing lies on a lattice."""
        lo, hi = SIDE / 2, self.n - SIDE / 2
        out = []
        for r in self.readings:
            rng = random.Random(f"rim:{r['x']:.9f}:{r['y']:.9f}")
            t0 = rng.uniform(0.0, math.pi / 4)
            for k in range(8):
                c, s = math.cos(t0 + k * math.pi / 4), math.sin(t0 + k * math.pi / 4)
                # min(): a short safe step (keep < 0.8) keeps its rim inside keep (boxes of 1: 0.375..0.48)
                rho = rng.uniform(min(RIM_LO, 0.75 * self.keep), self.keep - 0.02) / max(abs(c), abs(s))
                out.append((min(max(r['x'] + rho * c, lo), hi), min(max(r['y'] + rho * s, lo), hi)))
        return out

    def gap_points(self) -> List[Point]:
        """Centres of the pieces of ground that no reading covers yet (no reading
        within SIDE of them), looked for within keep + HOP of every reading.
        This makes the search complete: while such a piece is safe and can be
        driven to, it is offered.  Pieces thinner than 0.001 are left out."""
        lo, hi = SIDE / 2, self.n - SIDE / 2
        R = self.keep + HOP
        pts, out = self._pts, []
        for i, (x, y) in enumerate(pts):
            S = self.space
            near = pts[np.abs(pts - pts[i]).max(axis=1) <= R + S + EPS]
            got = self._gap.get(i)
            if got is not None and got[0] == len(near):
                out += got[1]
                continue
            x0, x1, y0, y1 = max(x - R, lo), min(x + R, hi), max(y - R, lo), min(y + R, hi)
            cx_, cy_ = {x0, x1}, {y0, y1}
            for px, py in near:
                cx_ |= {min(max(px - S, x0), x1), min(max(px + S, x0), x1)}
                cy_ |= {min(max(py - S, y0), y1), min(max(py + S, y0), y1)}
            xs, ys = np.array(sorted(cx_)), np.array(sorted(cy_))
            cx, cy = (xs[:-1] + xs[1:]) / 2, (ys[:-1] + ys[1:]) / 2
            U = ((xs[1:] - xs[:-1]) > 1e-3)[:, None] & ((ys[1:] - ys[:-1]) > 1e-3)[None, :]
            for px, py in near:
                U &= np.maximum(np.abs(cx - px)[:, None], np.abs(cy - py)[None, :]) >= S
            mine = [(float(cx[a]), float(cy[b])) for a, b in np.argwhere(U)]
            self._gap[i] = (len(near), mine)
            out += mine
        return out

    def frontier(self, near: Point, cap: Optional[int] = 16, drive_checked: Optional[bool] = None) -> List[Point]:
        """Real points worth a reading, the nearest to `near` first, at most
        `cap`: safe by this knowledge's rule, not within SIDE of a reading or of
        each other, and within keep + HOP of a reading point (with drive_checked,
        the default under rule one-step: and the straight drive from that point
        is safe).  The rim points first, the nearest first; then the gap points,
        so that nothing safe stays unvisited: with drive_checked (every offered
        point can be driven to) only when no rim point is left, without it
        always, behind the rim points (a planner may be unable to drive to a
        rim point, and that must not hide the gap points from it)."""
        if drive_checked is None:
            drive_checked = self.rule == 'one-step'
        hop, pts = self.keep + HOP, self._pts
        got: List[Point] = []
        for source in (self.rim_points, self.gap_points):
            cand = source()
            if not cand:
                continue
            c = np.array(cand)
            d = np.abs(c[:, None, :] - pts[None, :, :]).max(axis=2)
            keep = (d.min(axis=1) >= self.space - 1e-6) & ((d <= hop).any(axis=1))
            order = sorted((bdist(cand[i], near), i) for i in np.flatnonzero(keep))
            out: List[Point] = []
            for _, i in order:
                q = cand[i]
                if any(bdist(q, s) < self.space for s in got + out) or not self.safe(q):
                    continue
                if drive_checked and not any(self.safe_line((float(pts[j][0]), float(pts[j][1])), q)
                                             for j in np.flatnonzero(d[i] <= hop)):
                    continue
                if self.walls and not any(wall_free_line((float(pts[j][0]), float(pts[j][1])), q, SIDE / 2,
                                                         self.walls) for j in np.flatnonzero(d[i] <= hop)):
                    continue                    # behind a wall from every reading near it
                out.append(q)
                if cap is not None and len(got) + len(out) >= cap:
                    break
            got += out
            if got and (drive_checked or (cap is not None and len(got) >= cap)):
                return got
        return got
    def boxes(self) -> List[dict]:
        """The boxels of the moment, for the view: per reading its sensing box
        with the smell kept on it, and (rule exact) where the wumpus and the pit
        can still be."""
        out = [{'kind': 'reading', 'name': r['name'], 'stench': r['stench'], 'breeze': r['breeze'],
                'rect': [r['x'] - self.half, r['y'] - self.half, r['x'] + self.half, r['y'] + self.half]}
               for r in self.readings]
        return out


# --------------------------------------------------------------- the env
class ClassicEnv:
    """The robot as a controller drives it: straight lines to real points,
    a reading where it stands, the grab.  Everything it returns is a percept."""

    def __init__(self, episode: ClassicEpisode, gold: str = 'touch'):
        if gold not in ('touch', 'box'):
            raise ValueError(f'gold is touch or box, not {gold!r}')
        self.ep = episode
        self.gold_mode = gold                 # touch: the classic glitter, only when the robot's box
                                              # overlaps the gold's; box: the gold is seen in the sensing box
        self.driven = 0.0
        self.moves: List[list] = []
        self.on_reading = None                # a view's hook, output only

    def pose(self) -> Point:
        return (self.ep.x, self.ep.y)

    def perceive(self) -> dict:
        pc = self.ep.percept
        if self.ep.over or pc is None or pc['stench'] is None:
            return {'ok': False, 'why': 'the episode is over'}
        g = pc['gold_xy']                     # box mode only: the gold's centre inside the episode's window
        near = bool(pc.get('gold_touch'))     # touch: the robot's box overlaps the gold's
        out = {'ok': True, 'x': self.ep.x, 'y': self.ep.y, 'stench': bool(pc['stench']),
               'breeze': None if pc['breeze'] is None else bool(pc['breeze']),
               'gold': (g[0], g[1]) if g is not None and self.gold_mode == 'box' else None,
               'gold_in_reach': near}
        if self.on_reading is not None:
            self.on_reading(out)
        return out

    def move_to(self, x: float, y: float) -> dict:
        x0, y0 = self.ep.x, self.ep.y
        r = self.ep.move_to(x, y)
        self.driven += math.hypot(self.ep.x - x0, self.ep.y - y0)
        self.moves.append([round(x0, 4), round(y0, 4), round(self.ep.x, 4), round(self.ep.y, 4)])
        if r.get('dead'):
            return {'ok': False, 'dead': self.ep.world.dead_kind or 'wumpus', 'why': r['why']}
        return {'ok': bool(r['ok']), 'dead': None, 'why': r.get('why', '')}

    def grab(self) -> dict:
        r = self.ep.grab()
        return {'ok': bool(r.get('ok')), 'held': bool(r.get('held')), 'why': r.get('why', '')}


class Blind:
    """What an arm gets of the env: the pose, a reading, a drive, the grab.
    Nothing of the hidden world can be reached through it."""
    __slots__ = ('pose', 'perceive', 'move_to', 'grab')

    def __init__(self, env: ClassicEnv):
        self.pose, self.perceive, self.move_to, self.grab = env.pose, env.perceive, env.move_to, env.grab


# --------------------------------------------------------------- places per replan
def places_now(know: Knowledge, here: Point, cap: Optional[int] = 16,
               drive_checked: Optional[bool] = None) -> Tuple[Dict[str, dict], List[Tuple[str, str]]]:
    """The places a planner may name at this moment, and the drives between
    them.  The same maker for every arm; the knowledge's rule is the arm's.

    places: name -> {'xy', 'kind'}: 'visited' (a reading was taken there),
    'frontier' (a point worth a reading, Knowledge.frontier), 'gold' (gold mode
    box: where the gold was seen, once it is safe by the rule to stand there).
    Drives: every pair of places no farther apart than keep + HOP (the gold's
    place: GOLD_HOP); with drive_checked (the default under rule one-step) only
    those whose straight line is safe.  Without it the arm's planner decides
    from its own belief which drives it may make.
    """
    if drive_checked is None:
        drive_checked = know.rule == 'one-step'
    places: Dict[str, dict] = {r['name']: {'xy': (r['x'], r['y']), 'kind': 'visited'} for r in know.readings}
    for k, q in enumerate(know.frontier(here, cap=cap, drive_checked=drive_checked)):
        places[f'f{k}'] = {'xy': q, 'kind': 'frontier'}
    if know.gold is not None and know.safe(know.gold):
        places['gold'] = {'xy': know.gold, 'kind': 'gold'}
    names = list(places)
    xy = np.array([places[x]['xy'] for x in names])
    d = np.abs(xy[:, None, :] - xy[None, :, :]).max(axis=2)
    moves = []
    for i, a in enumerate(names):
        for j in np.flatnonzero(d[i] <= GOLD_HOP):
            b = names[j]
            if j <= i or d[i, j] > (GOLD_HOP if 'gold' in (a, b) else know.keep + HOP):
                continue
            if drive_checked:
                ok = know.safe_line(places[a]['xy'], places[b]['xy'])
            else:                               # the arm's planner judges the hazards; the walls are known
                ok = not know.walls or wall_free_line(places[a]['xy'], places[b]['xy'], SIDE / 2, know.walls)
            if ok:
                moves += [(a, b), (b, a)]
    return places, moves


# --------------------------------------------------------------- walled worlds
# The supervisor's example (meeting of 1 Dec): a world where two stench readings, taken from two
# sides, pin the one wumpus down, and only that makes the way to the gold safe.  name -> the board
# size, the walls, the wumpus, the pit, the gold (centres) and the sensing half side it is made for.
MAZES = {
    # Hani's sketch of the supervisor's example (2 Dec): a 3 wide, 4 high board, start bottom left,
    # the wumpus in the middle column second row from the top, the gold top right, no pit.  In whole
    # numbers (Hani 3 Dec: every box 1 wide, the stench 1 past the wumpus box's edge): on cells of 1
    # the robot could pass the wumpus only edge to edge on one exact line, so the corridor is 4 wide
    # and 5 high.  Then the robot smells the wumpus at every spot above the bottom band (y >= 1.5),
    # wall to wall, and nowhere in the band, as in his rows 2-4 and row 1; beside the wumpus a safe
    # strip 0.5 wide is left on each side (x 0.5..1 and 3..3.5), like p1-3 and p3-3.  Our worlds need
    # one pit: it sits in a pocket walled off to the right (x 5..6), 2 or more from any spot the robot
    # can stand, so no breeze is ever felt.  (The 'pinch' world of 2 Dec is gone: its niche, 0.6
    # wide, holds no box of 1.)
    'sketch': {
        'n': 6, 'half': 1.0,
        'walls': [(4.0, 0.0, 5.0, 6.0), (0.0, 5.0, 4.0, 6.0)],
        'wumpus': (2.0, 3.0), 'pit': (5.5, 0.5), 'gold': (3.0, 4.0),
        'about': 'the board of the sketch in whole numbers: a corridor 4 wide and 5 high, start bottom '
                 'left, wumpus in the middle, gold top right; smell everywhere above the bottom band; '
                 'the pit is in a closed pocket and never felt',
    },
    # Two candidates in the style of the 2D thread's wall and corner maps (4 Dec), drawn for Hani in
    # maps/wall_corner_candidates_areas_2026-12-04.png; his word on that picture, 4 Dec 12:54: "okay run lw1
    # quickly on it and tell me if it works".  They are NOT standard Wumpus: the wall is real wall inside
    # the board (he asked "is it normal in wumpus to have walls?": only the outer ones are).  One wumpus in
    # the only gap, the sketch's gap: 4 wide, the wumpus box in its middle, a strip 0.5 wide for the
    # robot's centre on each side, every spot of the gap inside the stench box.
    'wall10': {
        'n': 10, 'half': 1.0,
        'walls': [(0.0, 5.0, 3.0, 6.0), (7.0, 5.0, 10.0, 6.0)],
        'wumpus': (5.0, 5.5), 'pit': (1.5, 8.5), 'gold': (9.5, 9.5),
        'about': 'candidate: a row of real wall across a board of 10 (y 5..6) with one gap 4 wide, the '
                 'wumpus in the gap, the pit and the gold behind the wall',
    },
    'corner10': {
        'n': 10, 'half': 1.0,
        'walls': [(4.0, 4.0, 5.0, 10.0), (9.0, 4.0, 10.0, 5.0)],
        'wumpus': (7.0, 4.5), 'pit': (2.0, 8.0), 'gold': (9.5, 9.5),
        'about': 'candidate: an L of real wall round the gold corner of a board of 10 with one gap 4 wide, '
                 'the wumpus in the gap, the pit outside the L',
    },
}

def maze_world(name: str, half: Optional[float] = None) -> 'ClassicWorld':
    """Build a walled world (sets WALLS, which every Knowledge made after it knows)."""
    global WALLS
    m = MAZES[name]
    WALLS = [tuple(w) for w in m['walls']]
    w = ClassicWorld(m['n'], m['wumpuses'] if 'wumpuses' in m else m['wumpus'],
                     m['pits'] if 'pits' in m else m['pit'], m['gold'], m['half'] if half is None else half,
                     label=f'walled world {name}')
    w.state = 0
    return w


# --------------------------------------------------------------- the ceiling, no planner
def predict(world: ClassicWorld, rule: str, gold: str = 'touch', max_readings: int = 2000,
            drive_checked: Optional[bool] = None) -> dict:
    """A walk with no planner: read, go to the nearest point Knowledge.frontier
    offers, read again, until the gold can be grabbed or nothing is offered.
    An indication of what a rule can reach, not a bound: under rule one-step
    every offered point has a checked drive; under cover and exact the walk
    jumps (no drive is tested) and its result depends on the visiting order.
    Also a point audit of the rule: a point it calls safe must never kill."""
    know = Knowledge(world.n, world.half, rule=rule)
    here = world.start
    while True:
        if world.touches_wumpus(*here) is not None:
            return {'solved': False, 'why': f'UNSOUND: rule {rule} called {here} safe', 'readings': len(know.readings)}
        g = world.gold_xy if (gold == 'box' and bdist(here, world.gold_xy) <= world.half) else None
        know.add(here[0], here[1], world.stench(*here), world.breeze(*here), g)
        if world.gold_in_reach(*here):
            return {'solved': True, 'why': 'the gold is in reach', 'readings': len(know.readings)}
        if len(know.readings) >= max_readings:
            return {'solved': False, 'why': 'reading limit', 'readings': len(know.readings)}
        if know.gold is not None and know.safe(know.gold) and any(
                bdist(know.gold, (r['x'], r['y'])) <= GOLD_HOP for r in know.readings):
            here = know.gold
            continue
        nxt = know.frontier(here, cap=1, drive_checked=drive_checked)
        if not nxt:
            return {'solved': False, 'why': 'nothing more is safe', 'readings': len(know.readings)}
        here = nxt[0]