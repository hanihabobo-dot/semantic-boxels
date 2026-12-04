"""Our box objects as find_dice wants its objects: a mesh body whose mesh folder
holds a library of saved grasps.

find_dice reads grasps with GRASP_MODE = "saved" (find_dice/env.py:39):
get_grasp_candidates (panda_env_utils.py:265-285) takes the visual shape's mesh
file name, looks into <its folder>/grasps/*.json and loads every file's
["grasp"].  For their YCB objects that library was recorded by hand.  For our
boxes the glue writes it: an OBJ of the box and, beside it, the grasps TAMPURA's
own top-grasp generator (pb_utils.get_top_and_bottom_grasps, the one their
"top" mode calls with grasp_length 0.01, panda_env_utils.py:313-318) returns
for that box, in their JSON format.  No TAMPURA code changes: only the data of
our objects.  `under=True` adds the hand rotated by pi about the approach axis
to each pinch axis (four grasps instead of two).
"""
import json
import os
from typing import Sequence

import numpy as np

import tampura_environments.panda_utils.pb_utils as pbu
from tampura_environments.panda_utils.panda_env_utils import TOOL_POSE

GRASP_LENGTH = 0.01     # their "top" mode value (panda_env_utils.py:318)


def _tag(extents: Sequence[float]) -> str:
    return 'box_' + '_'.join(f'{e:.5f}' for e in extents)


def _obj_text(extents: Sequence[float]) -> str:
    hx, hy, hz = (e / 2.0 for e in extents)
    verts = [(-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
             (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)]
    # counter-clockwise seen from outside
    faces = [(1, 4, 3), (1, 3, 2),      # bottom
             (5, 6, 7), (5, 7, 8),      # top
             (1, 2, 6), (1, 6, 5),      # y-
             (4, 8, 7), (4, 7, 3),      # y+
             (1, 5, 8), (1, 8, 4),      # x-
             (2, 3, 7), (2, 7, 6)]      # x+
    lines = [f'v {x:.6f} {y:.6f} {z:.6f}' for x, y, z in verts]
    lines += [f'f {a} {b} {c}' for a, b, c in faces]
    return '\n'.join(lines) + '\n'


def box_grasps(extents: Sequence[float]):
    """TAMPURA's top grasps for an upright box, as (point, quaternion)."""
    half = np.asarray(extents, dtype=float) / 2.0
    aabb = pbu.AABB(lower=-half, upper=half)
    return pbu.get_top_and_bottom_grasps(
        None, aabb, pbu.unit_pose(), tool_pose=TOOL_POSE,
        grasp_length=GRASP_LENGTH, under=True)


def write_box_model(cache_dir: str, extents: Sequence[float]) -> str:
    """The model folder of a box of these full extents (idempotent)."""
    folder = os.path.join(cache_dir, _tag(extents))
    obj = os.path.join(folder, 'box.obj')
    gdir = os.path.join(folder, 'grasps')
    if os.path.isfile(obj) and os.path.isdir(gdir) and os.listdir(gdir):
        return folder
    os.makedirs(gdir, exist_ok=True)
    with open(obj, 'w', newline='\n') as f:
        f.write(_obj_text(extents))
    for i, (point, quat) in enumerate(box_grasps(extents)):
        with open(os.path.join(gdir, f'grasp_{i:02d}.json'), 'w', newline='\n') as f:
            json.dump({'grasp': [[float(v) for v in point],
                                 [float(v) for v in quat]]}, f)
    return folder


def create_box_body(client, folder: str, color: Sequence[float]) -> int:
    """A static mesh body of the folder's box.obj, built the way create_ycb
    builds a YCB body (panda_env_utils.py:676-706): a mesh collision shape and a
    mesh visual shape, base frame at the box's centre."""
    obj = os.path.join(folder, 'box.obj')
    geometry = pbu.get_mesh_geometry(obj)
    collision_id = pbu.create_collision_shape(geometry, client=client)
    visual_id = pbu.create_visual_shape(geometry, color=pbu.RGBA(*color), client=client)
    return client.createMultiBody(baseMass=-1,
                                  baseCollisionShapeIndex=collision_id,
                                  baseVisualShapeIndex=visual_id)
