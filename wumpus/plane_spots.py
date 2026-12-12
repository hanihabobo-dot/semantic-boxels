"""The continuous diagonal Wumpus with a free robot and a smell box around it
(Hani, 30 Nov 2026: "It is still discreet and walks into cells. What I want
instead is a radius around the robot"; the box instead of a circle as agreed
on 13 Nov: "a box that I can see").

The world's rule (plane.PlaneWorld, stench_rule='box'): the robot smells a
stench exactly when a wumpus square reaches into the square box of half side
`half` around it.  The robot drives straight lines of any length to any point
of the ground it knows to be safe; there are no cells and no cell steps.

What the robot is told at the start is what LW1's grid problem declares: the
board, and for every wumpus the two squares it can be in (exactly one of the
pair holds it).  All other ground is free.  From that model, and never from the
hidden state, this module makes the places a planner can name:

  candidate   a pair's square: may hold the wumpus; enterable once proven free
  sense       a box of ground in which the smell box reaches the same set of
              candidate squares at every point (its `reach`); a reading taken
              anywhere in it says the same about those candidates.  Found by
              cutting the ground along the lines where a candidate enters or
              leaves the smell box, then merging neighbours with equal reach.
              Ground whose smell box reaches no candidate is no place at all:
              the robot just drives across it.
  start       where the robot stands at the beginning (a sense box, or a place
              of its own when nothing is in reach there)
  gold        the gold's square

Moves: between two places on declared-free ground a shortest path of straight
lines round the candidate squares (each kept at the body's radius plus a
margin; a visibility graph); into or out of a candidate square a straight line
from or to a place that sees its centre freely.  A move is one planner action
whatever its length.

PlaneSpotEnv gives a controller the grid env's interface (cells, adjacent,
robot_cell, perceive, move, grab, registry) over a plane.Episode, plus what it
has sensed so far as boxes (`sensed`) for the view: the boxes "quiet here" and
"stench here" appear as the robot drives, each with its smell kept.
"""
import heapq
import math
from typing import Dict, List, Optional, Tuple

from wumpus import plane

Cell = Tuple[int, int]
Rect = Tuple[float, float, float, float]
MARGIN = 0.05      # cells: kept beyond the body's radius from every candidate square
EPS = 1e-9


def _seg_hits_rect(p, q, r: Rect) -> bool:
    """Does the segment p-q pass through the open rectangle r?  (Liang-Barsky.)"""
    (x0, y0), (x1, y1) = p, q
    dx, dy = x1 - x0, y1 - y0
    t0, t1 = 0.0, 1.0
    for d, lo, hi, s in ((dx, r[0], r[2], x0), (dy, r[1], r[3], y0)):
        if abs(d) < EPS:
            if not lo + EPS < s < hi - EPS:
                return False
        else:
            a, b = (lo - s) / d, (hi - s) / d
            if a > b:
                a, b = b, a
            t0, t1 = max(t0, a), min(t1, b)
            if t0 >= t1 - EPS:
                return False
    return t1 - t0 > EPS


class Spot:
    def __init__(self, name: str, kind: str, rect: Rect, stand: Tuple[float, float], reach):
        self.name, self.kind, self.rect, self.stand = name, kind, rect, stand
        self.reach: Tuple[str, ...] = tuple(reach)

    def holds(self, x: float, y: float) -> bool:
        x0, y0, x1, y1 = self.rect
        return x0 - EPS <= x <= x1 + EPS and y0 - EPS <= y <= y1 + EPS

    def to_dict(self) -> dict:
        return {'name': self.name, 'kind': self.kind, 'rect': list(self.rect),
                'stand': list(self.stand), 'reach': list(self.reach)}


class Spots:
    """The places of an n x n diagonal board for a smell box of half side `half`."""

    def __init__(self, n: int, half: float = 1.0, body: float = plane.BODY_RADIUS):
        self.n, self.half, self.body = int(n), float(half), float(body)
        n = self.n
        self.pairs: List[Tuple[Cell, Cell]] = [plane.pair_cells(k) for k in range(1, n - 1)]
        self.cand_cells: List[Cell] = [c for pair in self.pairs for c in pair]
        cname = {c: plane.cell_name(c) for c in self.cand_cells}
        self.gold_cell: Cell = (n, n)
        self._keep = self.body + MARGIN
        self._blocks: Dict[str, Rect] = {
            cname[c]: (c[0] - 1 - self._keep, c[1] - 1 - self._keep, c[0] + self._keep, c[1] + self._keep)
            for c in self.cand_cells}

        def reach_at(x, y):
            return tuple(sorted(cname[c] for c in self.cand_cells
                                if plane.box_dist_to_square(x, y, c) <= self.half + EPS))

        # ---- the ground cut along the lines where a candidate enters or leaves the smell box
        xs, ys = {0.0, float(n)}, {0.0, float(n)}
        for i, j in self.cand_cells + [self.gold_cell]:
            xs |= {i - 1.0, float(i), i - 1 - self.half, i + self.half}
            ys |= {j - 1.0, float(j), j - 1 - self.half, j + self.half}
        xs = sorted(v for v in xs if -EPS <= v <= n + EPS)
        ys = sorted(v for v in ys if -EPS <= v <= n + EPS)
        nx, ny = len(xs) - 1, len(ys) - 1
        tag = {}
        for a in range(nx):
            for b in range(ny):
                cx, cy = (xs[a] + xs[a + 1]) / 2, (ys[b] + ys[b + 1]) / 2
                cell = (int(math.floor(cx)) + 1, int(math.floor(cy)) + 1)
                if cell in cname:
                    tag[(a, b)] = ('candidate', cname[cell])
                elif cell == self.gold_cell:
                    tag[(a, b)] = ('gold',)
                else:
                    tag[(a, b)] = ('ground', reach_at(cx, cy))
        boxes, used = [], set()
        for a in range(nx):
            for b in range(ny):
                if (a, b) in used or tag[(a, b)][0] != 'ground' or not tag[(a, b)][1]:
                    continue
                t = tag[(a, b)]

                def free(u, v):
                    return 0 <= u < nx and 0 <= v < ny and (u, v) not in used and tag[(u, v)] == t
                b1 = b
                while free(a, b1 + 1):
                    b1 += 1
                a1 = a
                while all(free(a1 + 1, v) for v in range(b, b1 + 1)):
                    a1 += 1
                used |= {(u, v) for u in range(a, a1 + 1) for v in range(b, b1 + 1)}
                boxes.append(((xs[a], ys[b], xs[a1 + 1], ys[b1 + 1]), t[1]))

        self.spots: List[Spot] = []
        taken = set()

        def name_of(rect, prefix):
            x0, y0, x1, y1 = rect
            unit = (abs(x1 - x0 - 1) < EPS and abs(y1 - y0 - 1) < EPS
                    and abs(x0 - round(x0)) < EPS and abs(y0 - round(y0)) < EPS)
            name = plane.cell_name((int(round(x0)) + 1, int(round(y0)) + 1)) if unit else None
            if name is None or name in taken:
                k = 1
                while f'{prefix}{k}' in taken:
                    k += 1
                name = f'{prefix}{k}'
            taken.add(name)
            return name

        for c in self.cand_cells:
            taken.add(cname[c])
            self.spots.append(Spot(cname[c], 'candidate', (c[0] - 1.0, c[1] - 1.0, float(c[0]), float(c[1])),
                                   (c[0] - 0.5, c[1] - 0.5), reach_at(c[0] - 0.5, c[1] - 0.5)))
        sx, sy = 0.5, 0.5
        start = None
        for rect, reach in boxes:
            stand = self._stand(rect)
            if stand is None:
                continue                              # no room for the body in it
            sp = Spot(name_of(rect, 's'), 'sense', rect, stand, reach)
            if start is None and sp.holds(sx, sy):
                sp.kind, sp.stand, start = 'start', (sx, sy), sp
            self.spots.append(sp)
        if start is None:
            start = Spot(name_of((0.0, 0.0, 1.0, 1.0), 'o'), 'start', (0.0, 0.0, 1.0, 1.0), (sx, sy),
                         reach_at(sx, sy))
            self.spots.append(start)
        g = self.gold_cell
        gold = Spot(name_of((g[0] - 1.0, g[1] - 1.0, float(g[0]), float(g[1])), 'g'), 'gold',
                    (g[0] - 1.0, g[1] - 1.0, float(g[0]), float(g[1])), (g[0] - 0.5, g[1] - 0.5),
                    reach_at(g[0] - 0.5, g[1] - 0.5))
        self.spots.append(gold)
        self.by_name: Dict[str, Spot] = {s.name: s for s in self.spots}
        self.candidates: List[str] = sorted(cname.values())
        self.pair_names: List[Tuple[str, str]] = [(cname[a], cname[b]) for a, b in self.pairs]
        self.start, self.gold = start.name, gold.name
        self.near: List[Tuple[str, str]] = [(s.name, c) for s in self.spots for c in s.reach]
        self._build_moves()

    # ---- geometry
    def _clear(self, p, q, but=()) -> bool:
        r, n = self.body, self.n
        for x, y in (p, q):
            if not (r - EPS <= x <= n - r + EPS and r - EPS <= y <= n - r + EPS):
                return False
        return not any(_seg_hits_rect(p, q, rect) for name, rect in self._blocks.items() if name not in but)

    def _stand(self, rect: Rect) -> Optional[Tuple[float, float]]:
        """A point of the box where the body stands clear of every candidate
        square and of the board's edge: the centre, else the clearest point of
        a 7 x 7 raster strictly inside the box."""
        x0, y0, x1, y1 = rect
        pts = [((x0 + x1) / 2, (y0 + y1) / 2)]
        pts += [(x0 + (x1 - x0) * (a + 0.5) / 7, y0 + (y1 - y0) * (b + 0.5) / 7)
                for a in range(7) for b in range(7)]
        best, best_d = None, -1.0
        for k, (x, y) in enumerate(pts):
            d = min([plane.dist_to_square(x, y, c) for c in self.cand_cells]
                    + [x, y, self.n - x, self.n - y])
            if d >= self._keep + 1e-6 and (k == 0 or d > best_d):
                if k == 0:
                    return (x, y)
                best, best_d = (x, y), d
        return best

    def _build_moves(self):
        """self.path[(a, b)]: the way points of the move from a to b (b's stand point last)."""
        self.path: Dict[Tuple[str, str], List[Tuple[float, float]]] = {}
        ground = [s for s in self.spots if s.kind != 'candidate']
        e = 1e-3
        corners = []
        for x0, y0, x1, y1 in self._blocks.values():
            for x, y in ((x0 - e, y0 - e), (x0 - e, y1 + e), (x1 + e, y0 - e), (x1 + e, y1 + e)):
                if self._clear((x, y), (x, y)):
                    corners.append((x, y))
        nodes = [s.stand for s in ground] + corners
        m = len(nodes)
        edges: List[List[Tuple[int, float]]] = [[] for _ in range(m)]
        for a in range(m):
            for b in range(a + 1, m):
                if self._clear(nodes[a], nodes[b]):
                    d = math.hypot(nodes[a][0] - nodes[b][0], nodes[a][1] - nodes[b][1])
                    edges[a].append((b, d))
                    edges[b].append((a, d))
        for a, sa in enumerate(ground):
            dist, prev = {a: 0.0}, {}
            heap = [(0.0, a)]
            while heap:
                d, u = heapq.heappop(heap)
                if d > dist.get(u, math.inf):
                    continue
                for v, w in edges[u]:
                    if d + w < dist.get(v, math.inf) - EPS:
                        dist[v], prev[v] = d + w, u
                        heapq.heappush(heap, (d + w, v))
            for b, sb in enumerate(ground):
                if b == a or b not in dist:
                    continue
                pts, u = [], b
                while u != a:
                    pts.append(nodes[u])
                    u = prev[u]
                self.path[(sa.name, sb.name)] = pts[::-1]
        for c in (s for s in self.spots if s.kind == 'candidate'):
            for s in self.spots:
                if s is c:
                    continue
                but = (c.name, s.name) if s.kind == 'candidate' else (c.name,)
                if self._clear(s.stand, c.stand, but=but):
                    self.path[(s.name, c.name)] = [c.stand]
                    self.path[(c.name, s.name)] = [s.stand]
        self.adjacent: List[Tuple[str, str]] = sorted(self.path)

    # ---- what the arms read
    def names(self) -> List[str]:
        return [s.name for s in self.spots]

    def declared(self) -> dict:
        cand = set(self.candidates)
        return {'no_pit': self.names(), 'no_wumpus': [x for x in self.names() if x not in cand]}

    def to_dict(self) -> dict:
        kinds = [s.kind for s in self.spots]
        return {'n': self.n, 'half': self.half, 'places': len(self.spots), 'cells': self.n * self.n,
                'candidate': kinds.count('candidate'), 'sense': kinds.count('sense'),
                'moves': len(self.adjacent), 'list': [s.to_dict() for s in self.spots]}


class _Type:
    def __init__(self, value: str):
        self.value = value


class _Entry:
    def __init__(self, value: str):
        self.boxel_type = _Type(value)


class _Registry:
    def __init__(self, env: 'PlaneSpotEnv'):
        self._env = env
        self.boxels = list(env.spots.names())

    def get_boxel(self, name: str) -> _Entry:
        return _Entry('free_space' if name in self._env.perceived else 'shadow')


class PlaneSpotEnv:
    """A plane.Episode driven from place to place along free lines."""

    def __init__(self, episode: plane.Episode, spots: Spots):
        w = episode.world
        if w.stench_rule != 'box' or abs(w.stench_radius - spots.half) > EPS:
            raise ValueError("the places are made for the stench rule 'box' with the same half side")
        if w.n != spots.n or abs(w.body_radius - spots.body) > EPS:
            raise ValueError('the places and the world differ in size or body')
        self.ep, self.spots = episode, spots
        self.here: str = spots.start
        self.perceived: set = set()
        self.registry = _Registry(self)
        self.world_size = spots.n
        self.legs: List[list] = []
        self.driven = 0.0
        self.sensed: List[dict] = []          # the boxes sensed so far: name, rect, stench
        self.on_sensed = None                 # a view's hook, output only
        self.knowledge = None
        self.on_knowledge = None

    def cells(self) -> List[str]:
        return self.spots.names()

    def adjacent(self) -> List[Tuple[str, str]]:
        return list(self.spots.adjacent)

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
        sp = self.spots.by_name[self.here]
        g = pc['gold_xy']
        glitter = sp.kind == 'gold' and g is not None and sp.holds(g[0], g[1])
        if self.here not in self.perceived:
            self.perceived.add(self.here)
            rec = {'name': sp.name, 'kind': sp.kind, 'rect': list(sp.rect), 'stench': bool(pc['stench']),
                   'reach': list(sp.reach)}
            self.sensed.append(rec)
            if self.on_sensed is not None:
                self.on_sensed(rec)
        return {'ok': True, 'why': '', 'cell': self.here, 'stench': bool(pc['stench']),
                'breeze': False, 'glitter': bool(glitter), 'x': self.ep.x, 'y': self.ep.y}

    def move(self, target: str) -> dict:
        if self.ep.over:
            return {'ok': False, 'dead': None, 'why': 'the episode is over'}
        pts = self.spots.path.get((self.here, target))
        if pts is None:
            return {'ok': False, 'dead': None, 'why': f'no free line from {self.here} to {target}'}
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
