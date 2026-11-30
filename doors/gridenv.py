"""The Doors env without physics: what a controller may call.

    env = DoorsEnv(world)
    env.cells(), env.adjacent(), env.robot_cell(), env.goal_cell()
    env.perceive()     -> {'ok', 'cell', 'door_in_my_row': True | False | None}
    env.move(cell)     -> {'ok', 'why', 'arrived', 'blocked'}

The world's ground truth answers each call and nothing else is exposed (no truth() reaches a
controller; the runner wraps the env).  ``perceive`` is LW1's sensing of a
move's arrival: one bit about the column to the right.  ``move`` into a closed
cell does not happen in LW1 (its precondition); here it is refused, the agent
stays where it is and the step is still counted (``blocked`` True): a
controller that tries it pays one action and learns the cell is closed.
"""
from typing import Dict, List, Tuple

from doors.world import DoorsWorld


class DoorsEnv:
    def __init__(self, world: DoorsWorld):
        self.world = world
        self.pos = world.start
        self.n_moves = 0
        self.n_blocked = 0
        self.n_perceives = 0

    def cells(self) -> List[str]:
        return self.world.cells()

    def adjacent(self) -> List[Tuple[str, str]]:
        return list(self.world.adj_pairs)

    def robot_cell(self) -> str:
        return self.pos

    def goal_cell(self) -> str:
        return self.world.goal

    def open_columns(self) -> List[int]:
        """The columns without a door (open everywhere): part of the problem, as
        in their p.pddl's static (opened ...) facts."""
        return [c for c in range(1, self.world.n + 1) if c not in self.world.doors]

    def perceive(self) -> Dict:
        self.n_perceives += 1
        return {'ok': True, 'cell': self.pos, 'door_in_my_row': self.world.sense(self.pos)}

    def move(self, cell: str) -> Dict:
        res = {'ok': False, 'why': '', 'arrived': False, 'blocked': False}
        if cell not in self.world.neighbors(self.pos):
            res['why'] = f'{cell} is not adjacent to {self.pos}'
            return res
        self.n_moves += 1
        if not self.world.is_open(cell):
            self.n_blocked += 1
            res.update(ok=True, why=f'{cell} is closed', blocked=True)
            return res
        self.pos = cell
        res.update(ok=True, arrived=True)
        return res
