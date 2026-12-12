"""The init writer of the SB arm in the Wumpus world (path 10).

It writes the facts SB's m8 domain reads (pddl/domain_pddlstream_m8.pddl), in
the style of ``PDDLStreamPlanner._build_init``, for a grid of cells:

  per cell        Boxel, a configuration q_<cell> with config_for_boxel and
                  sense_view (the eye senses a cell only from its own
                  configuration, which is the head camera's locality),
                  boxel_fits and kin_solution for the gold (the pick
                  configuration over the cell), is_shadow or is_free_space from
                  the registry's boxel type
  per ordered     a trajectory and the motion fact between the two cells'
  adjacent pair   configurations (what a motion stream would certify; static
                  here, as SB's own fold makes the pick configurations over
                  shadow regions static)
  the target      Obj gold, Grasp g0, valid_grasp, clear, on_table; the Know-If
                  fact obj_at_boxel_KIF gold <cell> for every cell known empty
                  of the gold (a perceived cell, or one the belief marks
                  not_here), as _build_init does for FREE_SPACE boxels and
                  known-empty shadows
  the robot       at_config of its own cell's configuration, handempty
  K1, K1d         adj for every ordered adjacent pair, no_breeze and no_stench
                  for the perceived cells that felt none (the percept store's
                  facts)
  K1d only        declared_no_pit and declared_no_wumpus for the cells where
                  the problem rules out a pit or a wumpus (on the diagonal
                  Wumpus: every cell for pits, since its domain has none, and
                  the cells p.pddl declares free of a wumpus; LW1 knows the
                  same from its problem)

The inputs are the cell names, the adjacency, the registry's boxel types, the
belief's known-empty cells, the robot's cell, the percepts it has stored and,
for K1d, the problem's declared cells.
There is no world, no hazard and no ground truth anywhere in this module, and
a test builds the init for two worlds that differ only in their hazards.
The caller shuffles the list with its own seeded RNG (``_build_init`` shuffles
with the global one), because the order of the facts changes the planner's
tie-breaks.
"""
from typing import Dict, Iterable, List, Sequence, Tuple

OBJ = 'gold'
GRASP = 'g0'
GOAL = ('holding', OBJ)


def q_of(cell: str) -> str:
    return 'q_' + cell


def t_of(a: str, b: str) -> str:
    return f't_{a}_{b}'


class InitWriter:
    """Builds the static facts once for a grid, the dynamic ones before each plan."""

    def __init__(self, cells: Sequence[str], adj_pairs: Sequence[Tuple[str, str]], arm: str,
                 near_pairs: Sequence[Tuple[str, str]] = None):
        # near_pairs (the continuous Wumpus): the ordered pairs (c, b) where a percept taken in c
        # tells about b.  Given, the adj facts the percept rules read come from them and the
        # motions alone from adj_pairs; on the grid both are the cell adjacency (None).
        if arm not in ('k0', 'k0c', 'k1', 'k1d'):
            raise ValueError(f'unknown arm {arm!r}')
        self.cells = list(cells)
        self.adj_pairs = list(adj_pairs)
        self.arm = arm
        s: List[tuple] = [('Obj', OBJ), ('Grasp', GRASP), ('valid_grasp', OBJ, GRASP),
                          ('clear', OBJ), ('on_table', OBJ)]
        for c in self.cells:
            s += [('Boxel', c), ('Config', q_of(c)), ('config_for_boxel', q_of(c), c),
                  ('sense_view', q_of(c), c), ('boxel_fits', OBJ, c),
                  ('kin_solution', OBJ, c, GRASP, q_of(c))]
        for a, b in self.adj_pairs:
            s += [('Trajectory', t_of(a, b)), ('motion', q_of(a), q_of(b), t_of(a, b))]
            if arm in ('k1', 'k1d') and near_pairs is None:
                s.append(('adj', a, b))
        if arm in ('k1', 'k1d') and near_pairs is not None:
            s += [('adj', a, b) for a, b in near_pairs]
        self.static = s

    def init(self, types: Dict[str, str], known_empty: Iterable[str], robot_cell: str,
             no_breeze: Iterable[str] = (), no_stench: Iterable[str] = (),
             declared_no_pit: Iterable[str] = (), declared_no_wumpus: Iterable[str] = ()) -> List[tuple]:
        """types: cell -> 'shadow' | 'free_space' (the registry's boxel type).  The declared
        cells are written for K1d only."""
        out: List[tuple] = list(self.static)
        for c in self.cells:
            t = types[c]
            if t == 'shadow':
                out.append(('is_shadow', c))
            elif t == 'free_space':
                out.append(('is_free_space', c))
            else:
                raise ValueError(f'boxel {c} has type {t!r}')
        for c in sorted(set(known_empty)):
            out.append(('obj_at_boxel_KIF', OBJ, c))
        out += [('at_config', q_of(robot_cell)), ('handempty',)]
        if self.arm in ('k1', 'k1d'):
            out += [('no_breeze', c) for c in sorted(set(no_breeze))]
            out += [('no_stench', c) for c in sorted(set(no_stench))]
        if self.arm == 'k1d':
            out += [('declared_no_pit', c) for c in sorted(set(declared_no_pit))]
            out += [('declared_no_wumpus', c) for c in sorted(set(declared_no_wumpus))]
        return out
