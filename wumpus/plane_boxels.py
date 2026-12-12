"""The boxels of the continuous diagonal Wumpus, and the robot driven boxel by
boxel (tracks/wumpus3d/PLANNERS_DESIGN.md, D1 and D2).

The partition is made from what the problem declares and never from the hidden
state: the board's size, the two candidate squares of every pair
(plane.pair_cells), "every other square holds no wumpus", and the stench rule
'edge' (a point smells when its unit square shares an edge with a wumpus
square).  A boxel is a box in which the percept model is the same at every
inner point:

  candidate   one of a pair's two unit squares (it may hold the wumpus)
  smell       another unit square with a non-empty smell signature (the
              candidate squares that share an edge with it)
  quiet       a rectangle of unit squares with an empty signature (no
              candidate beside any of them: no stench there in any state),
              merged greedily in row-major order into maximal rectangles

A unit boxel keeps its cell's name p<i>-<j>; a merged one is named
f<i>-<j>x<i2>-<j2> after its two corner cells.  merge=False keeps every unit
square as its own boxel: the boxels are then the grid's cells.

PlaneBoxelEnv gives a controller the interface of the grid env (cells,
adjacent, robot_cell, perceive, move, grab, registry) over a plane.Episode.
A move from boxel A to the adjacent boxel B drives stand_A -> the point 0.5
cell inside A in front of the middle of the shared segment -> straight through
that middle to the point 0.5 inside B, which becomes the robot's stand point
in B.  Every point of that path keeps 0.5 cell or more from everything outside
A and B: both ends of the first leg lie 0.5 or more inside the convex A, and
the second leg crosses the middle of a segment one cell or longer at a right
angle.  What the env reports comes from the episode's percepts only.
"""
import math
from typing import Dict, List, Optional, Sequence, Tuple

from wumpus import plane

Cell = Tuple[int, int]
INSET = 0.5        # cells: how far inside a boxel its entry point lies


class Boxel:
    """Cells i0..i1 by j0..j1 (inclusive): x in [i0-1, i1], y in [j0-1, j1]."""

    def __init__(self, i0: int, j0: int, i1: int, j1: int, kind: str):
        self.i0, self.j0, self.i1, self.j1, self.kind = i0, j0, i1, j1, kind
        unit = (i0, j0) == (i1, j1)
        self.name = plane.cell_name((i0, j0)) if unit else f'f{i0}-{j0}x{i1}-{j1}'

    @property
    def rect(self) -> Tuple[float, float, float, float]:
        return (self.i0 - 1.0, self.j0 - 1.0, float(self.i1), float(self.j1))

    @property
    def cells(self) -> List[Cell]:
        return [(i, j) for i in range(self.i0, self.i1 + 1) for j in range(self.j0, self.j1 + 1)]

    def holds(self, x: float, y: float) -> bool:
        x0, y0, x1, y1 = self.rect
        return x0 <= x <= x1 and y0 <= y <= y1

    def to_dict(self) -> dict:
        return {'name': self.name, 'kind': self.kind, 'rect': list(self.rect)}


class Partition:
    """The boxels of an n x n diagonal board, their adjacency and the portals."""

    def __init__(self, n: int, merge: bool = True):
        self.n, self.merge = int(n), bool(merge)
        n = self.n
        self.pairs: List[Tuple[Cell, Cell]] = [plane.pair_cells(k) for k in range(1, n - 1)]
        cand = {c for pair in self.pairs for c in pair}
        self.signature: Dict[Cell, frozenset] = {}
        for i in range(1, n + 1):
            for j in range(1, n + 1):
                self.signature[(i, j)] = frozenset(
                    c for c in ((i - 1, j), (i + 1, j), (i, j - 1), (i, j + 1)) if c in cand)
        self.boxels: List[Boxel] = []
        self.of_cell: Dict[Cell, Boxel] = {}
        for i in range(1, n + 1):
            for j in range(1, n + 1):
                if (i, j) in self.of_cell:
                    continue
                if (i, j) in cand:
                    b = Boxel(i, j, i, j, 'candidate')
                elif self.signature[(i, j)]:
                    b = Boxel(i, j, i, j, 'smell')
                elif not self.merge:
                    b = Boxel(i, j, i, j, 'quiet')
                else:
                    b = self._grow(i, j, cand)
                self.boxels.append(b)
                for c in b.cells:
                    self.of_cell[c] = b
        self.by_name: Dict[str, Boxel] = {b.name: b for b in self.boxels}
        self.candidates: List[str] = sorted(self.of_cell[c].name for c in cand)
        self.pair_names: List[Tuple[str, str]] = [(self.of_cell[a].name, self.of_cell[b].name)
                                                  for a, b in self.pairs]
        self.start: str = self.of_cell[(1, 1)].name
        self.gold: str = self.of_cell[(n, n)].name
        # portals: for each ordered pair of adjacent boxels the shared segment's middle and
        # the unit normal from the first to the second
        self.portal: Dict[Tuple[str, str], Tuple[float, float, float, float]] = {}
        seg: Dict[Tuple[str, str], List[Tuple[Cell, Cell]]] = {}
        for (i, j), a in self.of_cell.items():
            for di, dj in ((1, 0), (0, 1)):
                c2 = (i + di, j + dj)
                b = self.of_cell.get(c2)
                if b is None or b is a:
                    continue
                seg.setdefault((a.name, b.name), []).append(((i, j), c2))
        for (an, bn), cs in seg.items():
            (i, j), (i2, j2) = cs[0]
            if i2 != i:                       # the shared segment lies on the line x = i
                lo = min(c[0][1] for c in cs) - 1.0
                hi = float(max(c[0][1] for c in cs))
                mx, my, nx, ny = float(i), (lo + hi) / 2.0, 1.0, 0.0
            else:                             # on the line y = j
                lo = min(c[0][0] for c in cs) - 1.0
                hi = float(max(c[0][0] for c in cs))
                mx, my, nx, ny = (lo + hi) / 2.0, float(j), 0.0, 1.0
            if hi - lo < 1.0 - 1e-9 or len(cs) != int(round(hi - lo)):
                raise AssertionError(f'the boxels {an} and {bn} share no single segment')
            self.portal[(an, bn)] = (mx, my, nx, ny)
            self.portal[(bn, an)] = (mx, my, -nx, -ny)
        self.adjacent: List[Tuple[str, str]] = sorted(self.portal)
        self.neighbours: Dict[str, List[str]] = {b.name: [] for b in self.boxels}
        for a, b in self.adjacent:
            self.neighbours[a].append(b)

    def _grow(self, i: int, j: int, cand) -> Boxel:
        def free(a, b):
            return (1 <= a <= self.n and 1 <= b <= self.n and (a, b) not in self.of_cell
                    and (a, b) not in cand and not self.signature[(a, b)])
        j1 = j
        while free(i, j1 + 1):
            j1 += 1
        i1 = i
        while all(free(i1 + 1, b) for b in range(j, j1 + 1)):
            i1 += 1
        return Boxel(i, j, i1, j1, 'quiet')

    def names(self) -> List[str]:
        return [b.name for b in self.boxels]

    def declared(self) -> dict:
        """What the problem rules out, per boxel: no pit anywhere (the domain has
        none), no wumpus in any boxel that is no candidate."""
        cand = set(self.candidates)
        return {'no_pit': self.names(), 'no_wumpus': [x for x in self.names() if x not in cand]}

    def to_dict(self) -> dict:
        kinds = [b.kind for b in self.boxels]
        return {'n': self.n, 'merge': self.merge, 'boxels': len(self.boxels), 'cells': self.n * self.n,
                'candidate': kinds.count('candidate'), 'smell': kinds.count('smell'),
                'quiet': kinds.count('quiet'), 'list': [b.to_dict() for b in self.boxels]}


class _Type:
    def __init__(self, value: str):
        self.value = value


class _Entry:
    def __init__(self, value: str):
        self.boxel_type = _Type(value)


class _Registry:
    """The boxel types a controller reads: 'shadow' until the robot perceived
    in the boxel, then 'free_space' (as the grid env's registry)."""

    def __init__(self, env: 'PlaneBoxelEnv'):
        self._env = env
        self.boxels = list(env.part.names())

    def get_boxel(self, name: str) -> _Entry:
        return _Entry('free_space' if name in self._env.perceived else 'shadow')


class PlaneBoxelEnv:
    """A plane.Episode driven boxel by boxel."""

    def __init__(self, episode: plane.Episode, part: Partition):
        if episode.world.stench_rule != 'edge':
            raise ValueError("the boxels are made for the stench rule 'edge' only")
        if episode.world.n != part.n:
            raise ValueError('the partition and the world differ in size')
        self.ep, self.part = episode, part
        self.here: str = part.start
        self.perceived: set = set()
        self.registry = _Registry(self)
        self.world_size = part.n
        self.legs: List[list] = []            # [from boxel, to boxel, way points]
        self.driven = 0.0                     # cells
        self.knowledge = None                 # the controller's last show_knowledge (output only)
        self.on_knowledge = None              # a view's hook, output only
        if not part.by_name[self.here].holds(self.ep.x, self.ep.y):
            raise ValueError('the robot does not start in the start boxel')

    # ---- the grid env's interface
    def cells(self) -> List[str]:
        return self.part.names()

    def adjacent(self) -> List[Tuple[str, str]]:
        return list(self.part.adjacent)

    def robot_cell(self) -> str:
        return self.here

    def show_knowledge(self, k) -> None:
        self.knowledge = k
        if self.on_knowledge is not None:
            self.on_knowledge(k)

    def perceive(self) -> dict:
        pc = self.ep.percept
        if self.ep.over or pc is None or pc['stench'] is None:
            return {'ok': False, 'why': 'the episode is over', 'cell': self.here}
        g = pc['gold_xy']
        glitter = g is not None and self.part.by_name[self.here].holds(g[0], g[1])
        self.perceived.add(self.here)
        return {'ok': True, 'why': '', 'cell': self.here, 'stench': bool(pc['stench']),
                'breeze': False, 'glitter': bool(glitter), 'x': self.ep.x, 'y': self.ep.y}

    def way(self, a: str, b: str) -> List[Tuple[float, float]]:
        """The way points of a move from the boxel a to the adjacent boxel b."""
        mx, my, nx, ny = self.part.portal[(a, b)]
        return [(mx - INSET * nx, my - INSET * ny), (mx + INSET * nx, my + INSET * ny)]

    def move(self, target: str) -> dict:
        if self.ep.over:
            return {'ok': False, 'dead': None, 'why': 'the episode is over'}
        if (self.here, target) not in self.part.portal:
            return {'ok': False, 'dead': None, 'why': f'{target} is not adjacent to {self.here}'}
        pts = self.way(self.here, target)
        self.legs.append([self.here, target, [list(p) for p in pts]])
        for x, y in pts:
            x0, y0 = self.ep.x, self.ep.y
            r = self.ep.move_to(x, y)
            self.driven += math.hypot(self.ep.x - x0, self.ep.y - y0)
            if r.get('dead'):
                return {'ok': False, 'dead': 'wumpus', 'why': r['why']}
            if not r['ok']:
                return {'ok': False, 'dead': None, 'why': r['why']}
        self.here = target
        return {'ok': True, 'dead': None, 'why': ''}

    def grab(self) -> dict:
        r = self.ep.grab()
        return {'ok': bool(r.get('ok')), 'held': bool(r.get('held')), 'why': r.get('why', '')}


def clearance(part: Partition, a: str, b: str, pts: Sequence[Tuple[float, float]],
              start: Tuple[float, float], step: float = 0.01) -> float:
    """The smallest distance from the path start -> pts to any unit square
    outside the boxels a and b (for the tests of the 0.5-cell claim)."""
    inside = set(part.by_name[a].cells) | set(part.by_name[b].cells)
    others = [c for c in part.of_cell if c not in inside]
    best, (x0, y0) = math.inf, start
    for x1, y1 in pts:
        k = max(int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)), 1)
        for t in range(k + 1):
            x, y = x0 + (x1 - x0) * t / k, y0 + (y1 - y0) * t / k
            for c in others:
                best = min(best, plane.dist_to_square(x, y, c))
        x0, y0 = x1, y1
    return best
