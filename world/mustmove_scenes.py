"""The challenging family: instances only fine cells solve, every one with a block to move before the cube can be
seen (SB_BLOCK_LAYOUT=mustmove_arm for the robot camera, mustmove_fixed for the table's fixed camera).

Hani, 12 Dec 2026: "increase the pool of instances that are only solvable in high res"; at least half of the robot
camera's instances need an occluder moved, all of the fixed camera's.  Built 13 Dec 2026 by the far occluder thread
(archive/tampura_bridge_plan_2026-12-12_farocc: PLAN_JOB2.md, the proofs; scripts/challenge_gen.py, the draws).

Each instance is one row of mustmove_instances.json: the blocks (x, y, side along x, side along y, height, colour;
table frame), the cube (x, y, side; blue), the block to move, and what geometry outside the pipeline proved for it
(numpy line of sight against the blocks' bodies, the hidden rule as it stands: a voxel partly hidden is unknown, else
holding depth points occupied, else free):
  - the first picture shows no point of the cube; with the robot camera also no camera position the look allows
    (the 1 cm grid of positions in reach, at least 12 cm over the table and over blocks within 10 cm);
  - no free 20 cm table cell in place reach, so at 20 cm no block can be set down, and a stacked block keeps hiding
    what it hid: no plan at 20 cm gets the cube;
  - at 5 cm, for the full grid and voxbox and for both hidden rules (any hidden point, more than 5 %), a place for
    the block exists, and with the block set down there one look sees the cube's cell (full grid) and the cube's
    boxel (voxbox) whole.
The robot camera's front block is 4 x 6 cm, so the planner pinches it along x, on its free front face and its back
face high over the cube (a square footprint is pinched along y only, and the wall's 5 mm gaps leave the fingers no
room there).  The seed names the row; a seed the table lacks is refused.  Nothing is drawn at random here, and the
robot camera's start view must be the default one (30 degrees down) for its proofs to hold.
"""
import json
import os
from typing import Dict, List

from world.world_scenes import OBJECT_COLORS, ObjectShape, ObjectSpec, SceneConfig

LAYOUTS = ('mustmove_arm', 'mustmove_fixed')
TABLE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mustmove_instances.json')
# As scalability_scene declares them for random-pairs: the largest side a target may have (C-09) and the least side
# of any object (the seen rule).  The cube here is 3 cm.
TARGET_EXTENT_M = 0.04
LEAST_EXTENT_M = 0.03
_TABLE: Dict = {}


def _table() -> Dict:
    if not _TABLE:
        with open(TABLE_FILE, encoding='utf-8') as f:
            _TABLE.update(json.load(f))
    return _TABLE


def instance_seeds(layout: str) -> List[int]:
    """The seeds the layout has, in order."""
    return sorted(int(s) for s in _table()[layout]['instances'])


def mustmove_scene(layout: str, seed) -> SceneConfig:
    """Instance ``seed`` of ``layout``: its blocks and its cube at their places (occluder_positions,
    target_positions), the cube the one hidden target.  Raises ValueError for another layout or a seed the
    table lacks."""
    if layout not in LAYOUTS:
        raise ValueError(f"mustmove_scene: the layouts are {', '.join(LAYOUTS)}, not {layout!r}")
    rows = _table()[layout]['instances']
    row = rows.get(str(int(seed))) if seed is not None else None
    if row is None:
        seeds = instance_seeds(layout)
        raise ValueError(f"SB_BLOCK_LAYOUT={layout} has no instance {seed}: its seeds are "
                         f"{seeds[0]} to {seeds[-1]}")
    blocks, xys = [], []
    for x, y, dx, dy, h, colour in row['blocks']:
        blocks.append(ObjectSpec(ObjectShape.BOX, [dx / 2.0, dy / 2.0, h / 2.0], color=list(OBJECT_COLORS[colour]),
                                 mass=0.5, name=f"{colour}_object"))
        xys.append([float(x), float(y)])
    cx, cy, side = row['cube']
    cube = ObjectSpec(ObjectShape.BOX, [side / 2.0] * 3, color=list(OBJECT_COLORS['blue']), mass=0.1,
                      name='blue_object')
    return SceneConfig(
        occluders=blocks, targets=[cube],
        occluder_positions=xys, target_positions=[[float(cx), float(cy)]],
        seed=int(seed),
        n_hidden_targets=1,
        # The cube stands up to 0.74 m from the base, past the placement's 0.65 m disk
        # (BoxelTestEnv._PANDA_REACH_RADIUS); every place here was checked against the arm's pick reach instead.
        constrain_to_reach=False,
        target_extent=TARGET_EXTENT_M,
        least_extent=LEAST_EXTENT_M)
