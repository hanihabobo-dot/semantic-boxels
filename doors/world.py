"""The Doors world of Bonet and Geffner's LW1 benchmarks, read from their files.

    DoorsWorld.from_files(p_pddl, h_pddl)

An N x N grid of cells ``p<col>-<row>`` (N odd).  The agent starts in column 1
(``(at ...)`` in p.pddl) and must reach the goal cell in column N (the problem's
``(:goal (at ...))``).  Odd columns are open everywhere (static ``(opened ...)``
in p.pddl); each even column has exactly one open cell, the door, given by the
hidden-state file (``(:hidden (opened p2-1) (opened p4-3) ...)``).  Moves go to
a vertical neighbour or to the right neighbour (their ``adj`` facts, read from
p.pddl), and only into an open cell.  After every arrival (and once at the
start) the agent senses one bit about the column directly to its right when
that column has a door: true iff the door is in the agent's row (their
``obs-open``).  Nothing here is changed from their files; this module only
parses them.
"""
import re
from typing import Dict, List, Optional, Set, Tuple

_CELL = re.compile(r'p(\d+)-(\d+)$')


def cell_name(col: int, row: int) -> str:
    return f'p{col}-{row}'


def cell_cr(cell: str) -> Tuple[int, int]:
    m = _CELL.match(cell)
    if not m:
        raise ValueError(f'not a Doors cell: {cell!r}')
    return int(m.group(1)), int(m.group(2))


def _strip_comments(text: str) -> str:
    return '\n'.join(line.split(';', 1)[0] for line in text.splitlines())


def _facts(text: str, pred: str) -> List[Tuple[str, ...]]:
    return [tuple(m.group(1).split()) for m in re.finditer(r'\(\s*' + pred + r'\s+([^()]*)\)', text)]


class DoorsWorld:
    def __init__(self, n: int, start: str, goal: str, adj: List[Tuple[str, str]],
                 static_open: Set[str], doors: Dict[int, int], name: str = ''):
        self.n = n
        self.start = start
        self.goal = goal
        self.adj_pairs = list(adj)
        self.static_open = set(static_open)
        self.doors = dict(doors)          # even column -> the row of its open cell
        self.name = name
        self._nbrs: Dict[str, List[str]] = {}
        for a, b in self.adj_pairs:
            self._nbrs.setdefault(a, []).append(b)
        self.door_cols = sorted(c for c in range(2, n + 1, 2))
        missing = [c for c in self.door_cols if c not in self.doors]
        if missing:
            raise ValueError(f'the hidden state gives no door for columns {missing}')

    @classmethod
    def from_files(cls, p_pddl: str, h_pddl: str) -> 'DoorsWorld':
        p = _strip_comments(open(p_pddl, encoding='utf-8').read())
        h = _strip_comments(open(h_pddl, encoding='utf-8').read())
        init = p[p.index('(:init'):p.index('(:goal')]
        goal_txt = p[p.index('(:goal'):]
        cells = {a[0] for a in _facts(init, 'adj')} | {a[1] for a in _facts(init, 'adj')}
        n = max(cell_cr(c)[0] for c in cells)
        start = _facts(init, 'at')[0][0]
        goal = _facts(goal_txt, 'at')[0][0]
        adj = [(a, b) for a, b in _facts(init, 'adj')]
        static_open = {a[0] for a in _facts(init, 'opened')}
        doors = {}
        for (c,) in _facts(h, 'opened'):
            col, row = cell_cr(c)
            if col in doors:
                raise ValueError(f'two doors in column {col}')
            doors[col] = row
        return cls(n, start, goal, adj, static_open, doors, name=h_pddl)

    def cells(self) -> List[str]:
        return [cell_name(c, r) for c in range(1, self.n + 1) for r in range(1, self.n + 1)]

    def neighbors(self, cell: str) -> List[str]:
        return list(self._nbrs.get(cell, ()))

    def is_open(self, cell: str) -> bool:
        col, row = cell_cr(cell)
        if col in self.doors:
            return self.doors[col] == row
        return cell in self.static_open

    def sense(self, cell: str) -> Optional[bool]:
        """Their obs-open at ``cell``: whether the door of the column to the
        right is in this row; None when that column has no door."""
        col, row = cell_cr(cell)
        if col + 1 not in self.doors:
            return None
        return self.doors[col + 1] == row
