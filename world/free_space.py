"""
Free Space Discretization using Octree and Post-Placement Splitting.

This module handles the discretization of free space above the table surface
using an octree-based breadth-first subdivision algorithm, and provides
AABB-subtraction splitting for free-space boxels after object placement.
"""

import collections
import itertools

import numpy as np
import pybullet as p
import time
from typing import List, Optional
from world.boxel_types import OctreeNode
from world.boxel_data import BoxelData, BoxelType
from console.visualization import wireframe_corners_and_edges


class FreeSpaceGenerator:
    """
    Generates free space boxels using octree subdivision.
    
    The algorithm starts with a large bounding box covering the workspace
    and recursively subdivides regions that intersect with known objects
    until reaching a minimum resolution.
    """
    
    def __init__(self, table_surface_height: float, min_resolution: float = 0.035,
                 table_x_range: tuple = (0.0, 1.0),
                 table_y_range: tuple = (-0.5, 0.5)):
        """
        Initialize the free space generator.
        
        Args:
            table_surface_height: Z height of the table surface
            min_resolution: The octree's floor in metres: a node whose longest
                side is at most this is not split again, so a leaf can be
                shorter than it (default 3.5 cm).  A parameter each caller
                sets for its own use, tied to no target size (targets differ
                from task to task): the table's free space takes the scene's
                automatic cell or --min-boxel-size (world_setup.build_world).
            table_x_range: (min, max) X bounds of the table surface
            table_y_range: (min, max) Y bounds of the table surface
        """
        self.table_surface_height = table_surface_height
        self.min_resolution = min_resolution
        
        # Workspace volume above table.  0.5 m height covers the tallest
        # objects (occluders at 0.15 m) with ample margin for the arm to
        # manoeuvre above them.
        self.ws_min = np.array([table_x_range[0], table_y_range[0], table_surface_height])
        self.ws_max = np.array([table_x_range[1], table_y_range[1], table_surface_height + 0.5])
        
        # Debug drawing state
        self.debug_items = []
        self.candidate_debug_items = []
    
    def generate(self, known_boxels: List[BoxelData],
                 visualize: bool = False) -> List[BoxelData]:
        """
        Discretize the free space using an Octree (Breadth-First Search).

        Args:
            known_boxels: List of OBJECT + SHADOW BoxelData (the obstacles
                that carve free space).
            visualize: If True, animates the generation process (1s per depth layer)

        Returns:
            List of FREE_SPACE BoxelData fragments with empty IDs (the
            consumer registers them via ``BoxelRegistry.add_boxel``, which
            assigns sequential IDs).
        """
        root_center = (self.ws_min + self.ws_max) / 2.0
        root_extent = (self.ws_max - self.ws_min) / 2.0
        
        root = OctreeNode(root_center, root_extent)
        free_boxels: List[BoxelData] = []

        # Pre-compute bounds for known boxels.  BoxelData stores corners
        # directly, so no center/extent arithmetic is needed here.
        known_bounds = [(b.min_corner, b.max_corner) for b in known_boxels]
        
        # BFS Queue
        current_layer = [root]
        drawn_free_boxels = set()
        
        while current_layer:
            next_layer = []
            
            for node in current_layer:
                node_min = node.min_bound
                node_max = node.max_bound
                
                is_mixed = False
                for b_min, b_max in known_bounds:
                    if (np.all(node_max >= b_min) and np.all(node_min <= b_max)):
                        is_mixed = True
                        break
                
                if not is_mixed:
                    # FREE
                    node.state = 'FREE'
                    free_boxels.append(BoxelData.from_center_extent(
                        node.center, node.extent,
                        boxel_type=BoxelType.FREE_SPACE,
                    ))
                    
                    # Visualization
                    boxel_key = (tuple(node.center), tuple(node.extent))
                    if visualize and boxel_key not in drawn_free_boxels:
                        drawn_free_boxels.add(boxel_key)
                        self._draw_boxel_wireframe(node.center, node.extent, [0, 1, 1])
                    
                    continue
                
                # Check size
                max_dim = np.max(node.extent * 2)
                if max_dim <= self.min_resolution:
                    node.state = 'OCCUPIED'
                    continue
                
                # Split
                node.is_leaf = False
                node.state = 'MIXED'
                
                offsets = [
                    [-1, -1, -1], [-1, -1, 1], [-1, 1, -1], [-1, 1, 1],
                    [1, -1, -1], [1, -1, 1], [1, 1, -1], [1, 1, 1]
                ]
                child_extent = node.extent / 2.0
                
                for off in offsets:
                    child_center = node.center + np.array(off) * child_extent
                    child = OctreeNode(child_center, child_extent)
                    node.children.append(child)
                    next_layer.append(child)
            
            # Visualization Step
            if visualize:
                # Clear previous yellow candidates
                for item_id in self.candidate_debug_items:
                    p.removeUserDebugItem(item_id)
                self.candidate_debug_items = []
                
                # Draw current candidates (yellow)
                for node in next_layer:
                    self._draw_boxel_wireframe(node.center, node.extent, [1, 1, 0], 
                                               track_as_candidate=True)
                
                time.sleep(1.0)
            
            current_layer = next_layer

        return free_boxels
    
    def _draw_boxel_wireframe(self, center, extent, color, track_as_candidate=False):
        """Draw a wireframe box using PyBullet debug lines."""
        corners, edges = wireframe_corners_and_edges(center, extent)
        for start_idx, end_idx in edges:
            line_id = p.addUserDebugLine(
                lineFromXYZ=corners[start_idx],
                lineToXYZ=corners[end_idx],
                lineColorRGB=color,
                lineWidth=1.0,
                lifeTime=0
            )
            if track_as_candidate:
                self.candidate_debug_items.append(line_id)
            else:
                self.debug_items.append(line_id)
    
    def clear_debug_items(self):
        """Clear all debug visualization items."""
        for item_id in self.debug_items:
            p.removeUserDebugItem(item_id)
        self.debug_items = []
        
        for item_id in self.candidate_debug_items:
            p.removeUserDebugItem(item_id)
        self.candidate_debug_items = []


def split_free_boxel(free_boxel: BoxelData, object_boxel: BoxelData,
                     min_extent: float = 0.005) -> List[BoxelData]:
    """
    Split a free-space boxel around a placed object using 6-axis AABB subtraction.

    Reuses the slab-cut pattern from ShadowCalculator._subtract_aabb but keeps
    ALL surrounding fragments (no directional filtering).

    Args:
        free_boxel: The free-space BoxelData being consumed by placement.
        object_boxel: The placed object's BoxelData (corners at its new position).
        min_extent: Minimum half-extent on any axis (metres) to keep a fragment.
            Fragments thinner than this are degenerate slivers and are discarded.

    Returns:
        List of FREE_SPACE BoxelData fragments surrounding the placed object
        (with empty IDs — caller registers them).  Empty list if the object
        fully covers the free boxel.
    """
    f_min = free_boxel.min_corner.copy()
    f_max = free_boxel.max_corner.copy()

    # Clip the object AABB to the free-boxel bounds so slight physics
    # drift after settling doesn't produce fragments outside the original
    # free region.
    o_min = np.maximum(object_boxel.min_corner, f_min)
    o_max = np.minimum(object_boxel.max_corner, f_max)

    if np.any(o_min >= o_max):
        return []

    fragments: List[BoxelData] = []

    # --- 6-axis slab cuts (same order as shadow_calculator._subtract_aabb) ---
    # After each cut the "remaining" region (f_min/f_max) is narrowed on
    # that axis so subsequent cuts only carve the residual volume.

    # 1. Left of object (−X slab)
    if f_min[0] < o_min[0]:
        slab_max = f_max.copy()
        slab_max[0] = o_min[0]
        _append_if_valid(fragments, f_min, slab_max, min_extent)
        f_min[0] = o_min[0]

    # 2. Right of object (+X slab)
    if f_max[0] > o_max[0]:
        slab_min = f_min.copy()
        slab_min[0] = o_max[0]
        _append_if_valid(fragments, slab_min, f_max, min_extent)
        f_max[0] = o_max[0]

    # 3. Front of object (−Y slab)
    if f_min[1] < o_min[1]:
        slab_max = f_max.copy()
        slab_max[1] = o_min[1]
        _append_if_valid(fragments, f_min, slab_max, min_extent)
        f_min[1] = o_min[1]

    # 4. Back of object (+Y slab)
    if f_max[1] > o_max[1]:
        slab_min = f_min.copy()
        slab_min[1] = o_max[1]
        _append_if_valid(fragments, slab_min, f_max, min_extent)
        f_max[1] = o_max[1]

    # 5. Bottom of object (−Z slab)
    if f_min[2] < o_min[2]:
        slab_max = f_max.copy()
        slab_max[2] = o_min[2]
        _append_if_valid(fragments, f_min, slab_max, min_extent)
        f_min[2] = o_min[2]

    # 6. Top of object (+Z slab)
    if f_max[2] > o_max[2]:
        slab_min = f_min.copy()
        slab_min[2] = o_max[2]
        _append_if_valid(fragments, slab_min, f_max, min_extent)

    return fragments


def _append_if_valid(fragments: List[BoxelData],
                     slab_min: np.ndarray, slab_max: np.ndarray,
                     min_extent: float) -> None:
    """Create a FREE_SPACE BoxelData from bounds and append if non-degenerate."""
    extent = (slab_max - slab_min) / 2.0
    if np.any(extent < min_extent):
        return
    fragments.append(BoxelData(
        boxel_type=BoxelType.FREE_SPACE,
        min_corner=slab_min.copy(),
        max_corner=slab_max.copy(),
    ))


# The six faces of an axis-aligned box as half-spaces a @ p + b >= 0 (their
# b's are -lo and hi): the first six planes of clip_box.
_BOX_FACES = np.vstack([np.eye(3), -np.eye(3)])


def clip_box(lo, hi, planes):
    """The box around the part of the box [lo, hi] that lies in every
    half-space a @ p + b >= 0 of ``planes`` (a: k x 3, b: k), or None when
    that part is empty.  Exact: the part is a convex polytope, so its box is
    the box of its corners, and each corner is where three of the planes
    (the box's six faces and the k) meet."""
    lo = np.asarray(lo, dtype=float)
    hi = np.asarray(hi, dtype=float)
    a = np.vstack([_BOX_FACES, planes[0]])
    b = np.concatenate([-lo, hi, planes[1]])
    trip = np.array(list(itertools.combinations(range(len(a)), 3)))
    m = a[trip]
    ok = np.abs(np.linalg.det(m)) > 1e-12
    pts = np.linalg.solve(m[ok], -b[trip[ok]][..., None])[..., 0]
    pts = pts[np.all(pts @ a.T + b >= -1e-9, axis=1)]
    if not len(pts):
        return None
    return np.maximum(pts.min(axis=0), lo), np.minimum(pts.max(axis=0), hi)


def split_mixed(lo, hi, empty, full, min_side, max_side=None, seen_whole=None):
    """The box [lo, hi] split by halving, breadth first, only where it is
    mixed (Hani, 10 Dec 2026: "we only split if it is unhomogenoius") and
    never below the minimum boxel size ("split just lik boxles but not smaler
    than minimum"): a side is halved only when both halves stay at least
    ``min_side`` long, each side on its own.  A node that ``empty(lo, hi)``
    says holds none of the set is dropped.  A node that ``full(lo, hi)`` says
    lies wholly in the set is kept whole, after its x and y sides longer than
    ``max_side`` (None: any length) are halved where the minimum allows.  Any
    other node is halved on every side the minimum allows, and one that no
    side of can be halved is kept whole, uncut, unless ``seen_whole(lo, hi)``
    (None: never) says it counts as seen: then it is dropped whole (the seen
    rule, seen_when_no_room).  FreeSpaceGenerator's octree halves all three
    sides while the longest is over its floor, so its leaves can be shorter
    than the floor; here no halving makes a side shorter than ``min_side``.
    Returns (lo, hi) pairs in a fixed order, so a seed replays."""
    if min_side <= 0.0:
        raise ValueError(f"split_mixed needs a minimum side over 0, got {min_side!r}")
    queue = collections.deque([(np.asarray(lo, dtype=float), np.asarray(hi, dtype=float))])
    out = []
    while queue:
        n_lo, n_hi = queue.popleft()
        if empty(n_lo, n_hi):
            continue
        side = n_hi - n_lo
        halve = side / 2.0 >= min_side - 1e-9
        whole = full(n_lo, n_hi)
        if whole:
            halve[2] = False
            if max_side is None:
                halve[:2] = False
            else:
                halve[:2] &= side[:2] > max_side + 1e-9
        if not np.any(halve):
            if not whole and seen_whole is not None and seen_whole(n_lo, n_hi):
                continue
            out.append((n_lo, n_hi))
            continue
        mid = (n_lo + n_hi) / 2.0
        for pick in itertools.product(*[(0, 1) if h else (0,) for h in halve]):
            c_lo, c_hi = n_lo.copy(), n_hi.copy()
            for ax in np.flatnonzero(halve):
                if pick[ax]:
                    c_lo[ax] = mid[ax]
                else:
                    c_hi[ax] = mid[ax]
            queue.append((c_lo, c_hi))
    return out


# The seen rule (Hani, 10 Dec 2026, "ok" about 23:05): at the first picture a
# voxel the minimum boxel size keeps whole while the picture shows part of it
# "counts as seen if the part out of sight is too small to hide the scene's
# smallest object.  Nothing is cut, so nothing goes under the minimum."  The
# object is a cube of the scene's declared least side, standing on the table
# and square to the table's axes, as every scene of ours stands its objects.
# Out of sight is out of the picture's frame or behind a block the picture
# shows; the cube may touch a block, never share volume with one.  The rule
# judges the cube wholly inside the voxel (Hani, 11 Dec 2026: "does a whole
# cube fit inside A's strip?"): room_to_hide without a domain.  With a domain
# (the window the cube stays in) room_to_hide also counts a cube that only
# reaches into the voxel; the rule does not use that.  The switch and the size:
# sensing/arm_eye.py SEEN_WHEN_NO_ROOM and hide_side.

# The dense step of room_to_hide puts a cube's low corner every HIDE_STEP_M
# and judges a cube HIDE_STEP_M smaller than the object, so that every place
# where the object's cube fits holds one of the cubes judged; it judges each
# cube on points at most HIDE_FACE_STEP_M apart over its faces.
HIDE_STEP_M = 0.002
HIDE_FACE_STEP_M = 0.0025
# A cube that reaches into a box shares at least this length with it on x
# and on y; one that only touches the box's face is not in the box.
HIDE_SHARE_M = 1e-6


def _places(lo, hi, side, z0, domain):
    """The closed ranges (x0, x1) and (y0, y1) of the low corner of a cube of
    ``side`` standing at z0 that lies in the box [lo, hi] (``domain`` None),
    or that shares volume with the box and lies in ``domain`` ((x0, x1),
    (y0, y1)), widened to hold the box; None when there is no such place."""
    if domain is None:
        if lo[2] > z0 + 1e-6 or z0 + side > hi[2] + 1e-9:
            return None
        px, py = (lo[0], hi[0] - side), (lo[1], hi[1] - side)
    else:
        if lo[2] >= z0 + side - HIDE_SHARE_M or hi[2] <= z0 + HIDE_SHARE_M:
            return None
        (dx0, dx1), (dy0, dy1) = domain
        px = (max(lo[0] - side + HIDE_SHARE_M, min(dx0, lo[0])),
              min(hi[0] - HIDE_SHARE_M, max(dx1, hi[0]) - side))
        py = (max(lo[1] - side + HIDE_SHARE_M, min(dy0, lo[1])),
              min(hi[1] - HIDE_SHARE_M, max(dy1, hi[1]) - side))
    if px[1] < px[0] - 1e-9 or py[1] < py[0] - 1e-9:
        return None
    return (px[0], max(px)), (py[0], max(py))


def _cube_rects(px, py, side, blocks, z0):
    """The places (px, py: _places) of a cube of ``side`` standing at height
    z0, as closed rectangles (x0, x1, y0, y1) of the cube's low corner, the
    places where it shares volume with a block taken out (those form an open
    rectangle per block, so a cube may touch a block)."""
    rects = [(px[0], px[1], py[0], py[1])]
    for b_lo, b_hi in blocks:
        if not (b_lo[2] < z0 + side and b_hi[2] > z0):
            continue
        fx0, fx1, fy0, fy1 = b_lo[0] - side, b_hi[0], b_lo[1] - side, b_hi[1]
        rest = []
        for x0, x1, y0, y1 in rects:
            if not (x0 < fx1 and x1 > fx0 and y0 < fy1 and y1 > fy0):
                rest.append((x0, x1, y0, y1))
                continue
            if x0 <= fx0:
                rest.append((x0, fx0, y0, y1))
            if fx1 <= x1:
                rest.append((fx1, x1, y0, y1))
            mx0, mx1 = max(x0, fx0), min(x1, fx1)
            if y0 <= fy0:
                rest.append((mx0, mx1, y0, fy0))
            if fy1 <= y1:
                rest.append((mx0, mx1, fy1, y1))
        rects = rest
    return rects


def _behind_rows(planes, side, z0):
    """The half-planes ax x + ay y + c >= 0, as rows (ax, ay, c), that hold
    the low corners (x, y) of the cubes of ``side`` standing at z0 that lie
    wholly in the convex space a @ p + b >= 0 of ``planes``: one per corner of
    the cube and plane (the space is convex, so a cube lies in it when its
    eight corners do)."""
    a, b = planes
    rows = []
    for ox in (0.0, side):
        for oy in (0.0, side):
            for oz in (0.0, side):
                c = a[:, 0] * ox + a[:, 1] * oy + a[:, 2] * (z0 + oz) + b + 1e-9
                rows.append(np.column_stack([a[:, 0], a[:, 1], c]))
    return np.vstack(rows)


def _clip_polygon(poly, rows):
    """The convex polygon ``poly`` (its corners in order) cut by every
    half-plane ax x + ay y + c >= 0 of ``rows`` (Sutherland and Hodgman); an
    empty array when nothing is left."""
    for ax, ay, c in rows:
        if not len(poly):
            break
        f = poly[:, 0] * ax + poly[:, 1] * ay + c
        keep = []
        for i in range(len(poly)):
            j = (i + 1) % len(poly)
            if f[i] >= 0.0:
                keep.append(poly[i])
            if (f[i] >= 0.0) != (f[j] >= 0.0):
                keep.append(poly[i] + f[i] / (f[i] - f[j]) * (poly[j] - poly[i]))
        poly = np.array(keep, dtype=float).reshape(-1, 2)
    return poly


def _face_points(side):
    """Points at most HIDE_FACE_STEP_M apart over the six faces of the cube
    [0, side] on every axis, its edges and corners included."""
    t = np.linspace(0.0, side, max(2, int(np.ceil(side / HIDE_FACE_STEP_M - 1e-9)) + 1))
    u, v = (g.ravel() for g in np.meshgrid(t, t, indexing='ij'))
    faces = []
    for ax in range(3):
        o1, o2 = [i for i in range(3) if i != ax]
        for w in (0.0, side):
            f = np.empty((len(u), 3))
            f[:, ax], f[:, o1], f[:, o2] = w, u, v
            faces.append(f)
    return np.unique(np.vstack(faces), axis=0)


def _dense_room(rects, side, frame, behind, z0):
    """room_to_hide's dense step: a cube HIDE_STEP_M smaller than the object,
    its low corner every HIDE_STEP_M over the rectangles and one step past
    their far ends, is out of sight when every one of its face points is out
    of the frame or behind one of the blocks.  Each place where the object's
    cube fits holds one of these cubes, so a hiding place is never missed.
    The faces stand for the whole cube: the segment from a seen point to the
    camera is seen, so a seen part of a cube reaches a face toward the
    camera.  A seen part thinner than the points' spacing can be missed, so
    this step errs only toward room.  The eight corners, face points too,
    are judged first: a cube with a corner in sight is passed over."""
    step = HIDE_STEP_M
    offs = _face_points(side - step)
    corners = np.array([[x, y, z] for x in (0.0, side - step) for y in (0.0, side - step)
                        for z in (0.0, side - step)])
    a_f, b_f = frame

    def hidden(pts):
        out = np.any(pts @ a_f.T + b_f < 0.0, axis=1)
        for a_b, b_b in behind:
            out |= np.all(pts @ a_b.T + b_b >= -1e-9, axis=1)
        return out

    for x0, x1, y0, y1 in rects:
        xs = x0 + step * np.arange(int(np.ceil((x1 - x0) / step - 1e-9)) + 1)
        ys = y0 + step * np.arange(int(np.ceil((y1 - y0) / step - 1e-9)) + 1)
        gx, gy = np.meshgrid(xs, ys, indexing='ij')
        low = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, z0)])
        low = low[hidden((low[:, None, :] + corners[None]).reshape(-1, 3)).reshape(-1, 8).all(axis=1)]
        for i in range(0, len(low), 256):
            pts = (low[i:i + 256, None, :] + offs[None]).reshape(-1, 3)
            if np.any(hidden(pts).reshape(-1, len(offs)).all(axis=1)):
                return True
    return False


def room_to_hide(lo, hi, side, frame, behind=(), blocks=(), floor_z=None, domain=None):
    """Whether a cube of ``side`` (over HIDE_STEP_M), standing on the floor
    ``floor_z`` (None: the box's own floor) and square to the axes, fits
    wholly out of sight without sharing volume with a block, and lies wholly
    inside the box [lo, hi] (``domain`` None) or, with ``domain`` ((x0, x1),
    (y0, y1): the window the cube stays in, widened to hold the box), shares
    volume with the box: it may reach past the box's border.  Out of sight is
    out of the frame (``frame``: the half-spaces a @ p + b >= 0 that hold it)
    or behind a block (``behind``: per block the planes of the convex space
    it hides, shadow_calculator.behind_planes; None for a block the camera is
    inside).  ``blocks``: the blocks' boxes (lo, hi).  Without a domain, a box
    whose floor lies above the floor holds no standing cube.

    1. Wholly out of the frame, exact: the places where the cube meets the
       frame form a convex set (the frame and the cube are convex), so a
       rectangle of places holds one where the cube is wholly out of the
       frame exactly when one of its four corners is such a place.
    2. Wholly behind one block, exact: that block hides a convex space, so
       the places where the cube lies in it form a convex polygon, the
       rectangle cut by one half-plane per corner of the cube and plane.
    3. Out of sight in parts of two kinds (out of the frame and behind a
       block, or behind two blocks): dense (_dense_room), and only when two
       or more kinds reach the space the cubes can fill; it errs only toward
       room."""
    if side <= HIDE_STEP_M:
        raise ValueError(f"room_to_hide needs a side over {HIDE_STEP_M} m, got {side!r}")
    lo = np.asarray(lo, dtype=float)
    hi = np.asarray(hi, dtype=float)
    z0 = float(lo[2]) if floor_z is None else float(floor_z)
    places = _places(lo, hi, side, z0, domain)
    if places is None:
        return False
    (px0, px1), (py0, py1) = places
    boxes = [(np.asarray(b_lo, dtype=float), np.asarray(b_hi, dtype=float))
             for b_lo, b_hi in blocks]
    rects = _cube_rects((px0, px1), (py0, py1), side, boxes, z0)
    for x0, x1, y0, y1 in rects:
        for x in (x0, x1):
            for y in (y0, y1):
                if clip_box((x, y, z0), (x + side, y + side, z0 + side), frame) is None:
                    return True
    # The space the cubes can fill, and the kinds of out of sight that reach it.
    u_lo = np.array([px0, py0, z0])
    u_hi = np.array([px1 + side, py1 + side, z0 + side])
    a_f, b_f = frame
    corners = np.array([[x, y, z] for x in (u_lo[0], u_hi[0]) for y in (u_lo[1], u_hi[1])
                        for z in (u_lo[2], u_hi[2])])
    out_of_frame = not np.all(corners @ a_f.T + b_f >= 0.0)
    reach = [pl for pl in behind
             if pl is not None and clip_box(u_lo, u_hi, (pl[0], pl[1] - 1e-6)) is not None]
    for pl in reach:
        rows = _behind_rows(pl, side, z0)
        for x0, x1, y0, y1 in rects:
            square = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=float)
            if len(_clip_polygon(square, rows)):
                return True
    if int(out_of_frame) + len(reach) < 2:
        return False
    return _dense_room(rects, side, frame, reach, z0)


def seen_when_no_room(side, frame, behind=(), blocks=(), floor_z=None, domain=None):
    """The seen rule as split_mixed's seen_whole: a test (lo, hi) -> True when
    a node the minimum keeps whole while it is partly seen counts as seen and
    is dropped whole: it stands on the floor, and no cube of ``side`` out of
    sight fits in it (room_to_hide, with the same frame, behind, blocks,
    floor_z and domain; the rule passes no domain).  A node whose floor is
    above ``floor_z`` (an upper voxel of a shadow under a small minimum) is
    never counted as seen: an object taller than the cube, standing in the
    node below, can reach into it.  Without a domain (the cube wholly inside
    the node) a node shorter than the cube on some side is never counted as
    seen either.  A node never counted as seen is kept whole, as before."""
    behind = [pl for pl in behind if pl is not None]
    boxes = [(np.asarray(b_lo, dtype=float), np.asarray(b_hi, dtype=float))
             for b_lo, b_hi in blocks]

    def seen(lo, hi):
        lo = np.asarray(lo, dtype=float)
        hi = np.asarray(hi, dtype=float)
        if floor_z is not None and lo[2] > float(floor_z) + 1e-6:
            return False
        if domain is None and np.any(hi - lo < side - 1e-9):
            return False
        return not room_to_hide(lo, hi, side, frame, behind, boxes, floor_z, domain)

    return seen
