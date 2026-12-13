"""Where a scene's occluders and targets are put on the table.

``WorldPlacement`` holds the three placement methods of the environment:
``_random_xy_positions`` (rejection sampling inside the placement window),
``_assert_xys_in_reach`` (the reach check after a spawn) and
``_hidden_xy_positions`` (positions behind occluders, out of the camera's
sight).  ``BoxelTestEnv`` in ``boxel_env`` inherits the class.
"""

import os

import numpy as np
import pybullet as p
from typing import List, Tuple, Optional

from world.world_scenes import ObjectSpec, SCENE_SCALE
from world import hide_from

# Hani 8 Dec 2026, crowded scenes: the centre-to-centre spacing of spawned
# objects (_random_xy_positions' margin, 0.15 m since 21 Aug 2026).  The
# environment variable SB_OBJECT_SPACING (metres) sets it for every arm,
# TAMPURA's too (its scene is built by this code); unset, it is 0.15.
OBJECT_SPACING_M = float(os.environ.get('SB_OBJECT_SPACING') or 0.15) * SCENE_SCALE
# The least distance between two hidden targets (0.10 m), times the same
# factor (world_scenes.SCENE_SCALE, Hani 8 Dec: everything scales).
HIDDEN_SPACING_M = 0.10 * SCENE_SCALE
# Hani 11 Dec 2026, crowded scenes spread over the whole reachable table ("all
# objects were crowded in the middle so the grid planner still found free
# space"): the edge margin of the window spawned objects are drawn in
# (_random_xy_positions' edge_margin).  At 0.10 the blocks stand in x 0.0 to
# 0.6 m, y -0.3 to 0.3 m of the workspace (BoxelTestEnv._SAFE_TABLE_*: x -0.1
# to 0.7, y -0.4 to 0.4), which within the arm's reach is about 55 % of the
# table where a block can be set down; 0.03, half the widest block, lets a
# block stand anywhere inside the workspace.  The environment variable
# SB_EDGE_MARGIN (metres) sets it for every arm, TAMPURA's too (its scene is
# built by this code); unset, it is 0.10.  Hidden targets keep their own
# window (_hidden_xy_positions' hidden_margin).
EDGE_MARGIN_M = float(os.environ.get('SB_EDGE_MARGIN') or 0.10)
# Hani 11 Dec 2026, crowded scenes laid out to do the most damage to free
# space ("try to place them in a places that do maximum damage to the
# avaiabitly of free spaces ... force the need for higher res to find a plan
# at all"): SB_BLOCK_LAYOUT=damage puts the blocks, one at a time, where each
# takes away the most places to set a block down at the coarse sizes
# (_damage_xy_positions) instead of drawing them uniformly
# (_random_xy_positions).  The same value widens the hidden cubes' window to
# HIDDEN_WINDOW_DAMAGE_M from the workspace's edge, so that blocks near the
# edges can hide a cube as well; the cubes' spacing (HIDDEN_SPACING_M) stays.
# Unset or 'uniform': every scene is drawn as before.  Every arm reads it
# (TAMPURA's scene is built by this code too).  The reasoning and the numbers
# are in archive/tampura_bridge_plan_2026-12-11_placement/DECISIONS_damage.md.
# SB_BLOCK_LAYOUT=middle (the coordinator for Hani, 11 Dec 2026 23:0x, after
# the review's D3): one block near the middle of each 20 cm cell whose place to
# set a block down is in reach, the tallest blocks first, the rest by the damage
# rule (_middle_xy_positions); the hidden cubes' window as under damage.
# SB_BLOCK_LAYOUT=mustmove_arm and mustmove_fixed (the far occluder thread, 13 Dec
# 2026; Hani 12 Dec: "instances that are only solvable in high res"): random-pairs
# builds the proven instance its seed names, every block and the cube at a fixed
# place (world/mustmove_scenes.py), so nothing here draws a place for them.
BLOCK_LAYOUT = (os.environ.get('SB_BLOCK_LAYOUT') or 'uniform').strip().lower()
if BLOCK_LAYOUT not in ('uniform', 'damage', 'middle', 'mustmove_arm', 'mustmove_fixed'):
    raise ValueError(f"SB_BLOCK_LAYOUT must be 'uniform', 'damage', 'middle', 'mustmove_arm' or "
                     f"'mustmove_fixed', got {BLOCK_LAYOUT!r}")
# The damage layout's sizes, coarsest first: the size series' sizes at which
# the cells of both arms lie on one lattice, the workspace halved from its
# corner (ours' free boxels and the full grid's cells alike), so a place to set
# a block down at such a size is a table cell of that lattice.
DAMAGE_SIZES_M = (0.20, 0.10, 0.05)
# A place counts when its cell's centre lies within this distance of the
# robot base, the planner's set-down reach for a 15 cm block (REACH_LIMIT_M from
# the reach sphere's centre with the grasp offset, planning/pddlstream_planner.py
# :1103-1109 and :1147-1150; 0.705 m for a 10 cm block), and a block of
# DAMAGE_BLOCK_HALF_M centred there stays inside the workspace.
DAMAGE_SET_DOWN_REACH_M = 0.69
# Half the widest block (world_scenes: 5 to 6 cm wide): the block a place must
# hold, the half width the score gives every block, and the damage layout's
# edge margin (a block may stand anywhere inside the workspace).
DAMAGE_BLOCK_HALF_M = 0.03
# Candidate places drawn for each block; the block takes the one that takes
# away the most places.
DAMAGE_CANDIDATES = 300
# Under SB_BLOCK_LAYOUT=damage, the hidden cubes' window margin: half the
# widest cube, so a cube may stand anywhere inside the workspace.
HIDDEN_WINDOW_DAMAGE_M = 0.02
# SB_BLOCK_LAYOUT=middle: the cells whose middles get a block are those of this
# size (the size series' 20 cm, on the lattice both arms share).  By the full
# grid's look rule (the reviews' replica of look_views) one block keeps every look
# from seeing such a cell whole only when it is at least MIDDLE_MIN_HEIGHT_M tall
# and MIDDLE_MIN_WIDTH_M wide and stands on one of the cell's two centre lines;
# off both lines the cell is seen whole at 8 % to 73 % of the points of a 1 cm
# square, by the block's size, and a shorter or narrower block, or one on a
# corner or a wall, hides nothing of it (the review of the damage diff, part A;
# the review of the middle layout, M2).  So a block stands within
# MIDDLE_JITTER_M of its aim along one axis, drawn per block, and on the aim
# along the other.
MIDDLE_SIZE_M = 0.20
MIDDLE_JITTER_M = 0.01
MIDDLE_MIN_HEIGHT_M = 0.125
MIDDLE_MIN_WIDTH_M = 0.055


def hidden_window_margin(hidden_margin: float) -> float:
    """The margin of the hidden cubes' window (_hidden_xy_positions):
    ``hidden_margin``, their spacing, as always; HIDDEN_WINDOW_DAMAGE_M under
    SB_BLOCK_LAYOUT=damage or middle, where the spacing stays ``hidden_margin``."""
    return HIDDEN_WINDOW_DAMAGE_M if BLOCK_LAYOUT in ('damage', 'middle') else float(hidden_margin)

# A body's distance from the tray's footprint, beyond the tray's half side:
# the largest half width of a scene's cubes and blocks (about 0.035 m) and
# a buffer (WorldPlacement._clear_of_tray).
TRAY_CLEARANCE = 0.05


class WorldPlacement:
    """Mixin of ``BoxelTestEnv``: the placement methods, no state of its own.

    The methods read, through ``self``, the class constants
    ``_SAFE_TABLE_X_RANGE``, ``_SAFE_TABLE_Y_RANGE``,
    ``_TABLE_PLACE_X_RANGE``, ``_TABLE_PLACE_Y_RANGE``, ``_ROBOT_BASE_XY``
    and ``_PANDA_REACH_RADIUS`` (the class body of ``BoxelTestEnv`` in
    ``boxel_env.py``) and the instance attributes ``camera_position``,
    ``objects`` and ``table_surface_height``.  The class has no
    ``__init__``.
    """

    def _clear_of_tray(self, x: float, y: float) -> bool:
        """True when a body centred at (x, y) stands clear of the tray's
        footprint: outside the tray's square (BoxelTestEnv._TRAY_HALF_SIDE
        from its centre) grown by TRAY_CLEARANCE, a cube's or block's half
        width and a buffer.  The tray is reserved as the box it is; the
        point spacing of the reserved places is shorter than its half
        diagonal, so a body could stand on its wall or in it.  True when
        the scene has no tray."""
        txy = getattr(self, '_tray_xy', None)
        if txy is None:
            return True
        reach = float(self._TRAY_HALF_SIDE) + TRAY_CLEARANCE
        return abs(x - txy[0]) >= reach or abs(y - txy[1]) >= reach

    def _random_xy_positions(self, n: int, rng: np.random.RandomState,
                             margin: float = OBJECT_SPACING_M,
                             edge_margin: float = EDGE_MARGIN_M,
                             constrain_to_reach: bool = False,
                             reach_radius: Optional[float] = None,
                             reserved_xys: Optional[List[List[float]]] = None,
                             ) -> List[List[float]]:
        """
        Sample *n* non-overlapping XY positions inside the on-table
        placement window (``_TABLE_PLACE_*_RANGE``; or
        ``_SAFE_TABLE_*_RANGE`` plus a reach-disk filter when
        ``constrain_to_reach`` is True).

        Uses rejection sampling with a minimum centre-to-centre
        separation of ``margin`` metres between spawned objects.
        Raised 0.10 -> 0.15 (2026-08-21, user request): at 0.10 the
        <= 6 cm occluders regularly spawned inside each other's shadow
        corridors, producing heavy F3 overlap carves (body-in-shadow
        fragment slivers like the 4 mm shadow_of_red_object__02 cap on
        seed 0) and blockers standing in front of half the fragments;
        0.15 leaves >= 9 cm clear gap and makes scenes noticeably more
        spacious without exhausting the placement window.
        ``edge_margin`` (0.10 unless SB_EDGE_MARGIN sets it, EDGE_MARGIN_M) insets the window bounds so
        objects keep clear of the table edge — kept separate so the
        wider object spacing does not also shrink the usable window.

        When ``constrain_to_reach`` is True, samples must ALSO lie inside
        a disk of radius ``reach_radius`` around the robot base.  Used by
        scenes like ``stack`` where every object must be both pickable
        and a viable stack destination (audit #30).

        When ``reserved_xys`` is provided, samples must also stay at
        least ``margin`` away from those pre-existing positions.  Used
        by ``_create_targets`` to keep visible-target placements clear
        of occluders and pre-placed hidden targets (audit #29).
        """
        if constrain_to_reach:
            x_lo, x_hi = self._SAFE_TABLE_X_RANGE
            y_lo, y_hi = self._SAFE_TABLE_Y_RANGE
        else:
            x_lo, x_hi = self._TABLE_PLACE_X_RANGE
            y_lo, y_hi = self._TABLE_PLACE_Y_RANGE
        x_lo += edge_margin
        x_hi -= edge_margin
        y_lo += edge_margin
        y_hi -= edge_margin
        bx, by = self._ROBOT_BASE_XY
        r_max = (reach_radius if reach_radius is not None
                 else self._PANDA_REACH_RADIUS)
        reserved = list(reserved_xys) if reserved_xys else []
        positions = []
        # 400 rejection-sampling attempts per object — empirical budget
        # that succeeds for typical 2-8 object scenes within the safe
        # placement window.  Exhaustion is hard-raised below (no silent
        # fallback) so over-constrained configurations surface as
        # actionable errors.
        for _ in range(n * 400):
            if len(positions) >= n:
                break
            x = rng.uniform(x_lo, x_hi)
            y = rng.uniform(y_lo, y_hi)
            if constrain_to_reach and np.hypot(x - bx, y - by) > r_max:
                continue
            if any(np.hypot(x - px, y - py) < margin
                   for px, py in reserved):
                continue
            if not self._clear_of_tray(x, y):
                continue
            if all(np.hypot(x - px, y - py) >= margin
                   for px, py in positions):
                positions.append([x, y])
        if len(positions) < n:
            bounds_msg = (f"placement window x=({x_lo}, {x_hi}) "
                          f"y=({y_lo}, {y_hi})")
            if constrain_to_reach:
                bounds_msg += f" within reach={r_max}"
            raise RuntimeError(
                f"Could not place {n} objects with margin={margin} m in "
                f"{bounds_msg}"
            )
        return positions

    def _block_xy_positions(self, n: int, rng: np.random.RandomState,
                            constrain_to_reach: bool = False,
                            reserved_xys: Optional[List[List[float]]] = None,
                            extents: Optional[List[Tuple[float, float, float]]] = None,
                            ) -> List[List[float]]:
        """The blocks' places, first draw and redraws alike: with
        SB_BLOCK_LAYOUT=damage the damage layout on the reachable table
        (_damage_xy_positions, whatever ``constrain_to_reach`` says), with
        SB_BLOCK_LAYOUT=middle the middle layout (_middle_xy_positions; the
        blocks' full ``extents``, in their order, choose which stand in the
        middles), otherwise today's uniform draw (_random_xy_positions)."""
        if BLOCK_LAYOUT == 'middle':
            return self._middle_xy_positions(n, rng, reserved_xys=reserved_xys, extents=extents)
        if BLOCK_LAYOUT == 'damage':
            return self._damage_xy_positions(n, rng, reserved_xys=reserved_xys)
        return self._random_xy_positions(n, rng, constrain_to_reach=constrain_to_reach,
                                         reserved_xys=reserved_xys)

    def _damage_places(self) -> List[Tuple[np.ndarray, float]]:
        """The places to set a block down at each of DAMAGE_SIZES_M: per size
        the centres of the lattice's table cells (the workspace halved from
        its corner, _SAFE_TABLE_*) that lie within DAMAGE_SET_DOWN_REACH_M of
        the robot base and hold a block of DAMAGE_BLOCK_HALF_M inside the
        workspace, and the half width of what stands on such a place (the
        cell, or the block when the block is the wider)."""
        x_lo, x_hi = self._SAFE_TABLE_X_RANGE
        y_lo, y_hi = self._SAFE_TABLE_Y_RANGE
        bx, by = self._ROBOT_BASE_XY
        h = DAMAGE_BLOCK_HALF_M
        out = []
        for c in DAMAGE_SIZES_M:
            cx = x_lo + c * (np.arange(int(round((x_hi - x_lo) / c))) + 0.5)
            cy = y_lo + c * (np.arange(int(round((y_hi - y_lo) / c))) + 0.5)
            cen = np.array([[x, y] for x in cx for y in cy
                            if np.hypot(x - bx, y - by) <= DAMAGE_SET_DOWN_REACH_M
                            and x_lo + h - 1e-9 <= x <= x_hi - h + 1e-9
                            and y_lo + h - 1e-9 <= y <= y_hi - h + 1e-9], dtype=float).reshape(-1, 2)
            out.append((cen, max(c, 2.0 * h) / 2.0))
        return out

    def _damage_xy_positions(self, n: int, rng: np.random.RandomState,
                             margin: float = OBJECT_SPACING_M,
                             edge_margin: float = DAMAGE_BLOCK_HALF_M,
                             reserved_xys: Optional[List[List[float]]] = None,
                             placed: Optional[List[List[float]]] = None,
                             label: str = 'damage layout',
                             ) -> List[List[float]]:
        """The blocks' places under SB_BLOCK_LAYOUT=damage, one block at a
        time: of DAMAGE_CANDIDATES places drawn as today's draw draws them
        (uniform in the reachable window: _SAFE_TABLE_* inset by
        ``edge_margin``, within _PANDA_REACH_RADIUS of the base, clear of the
        tray, at least ``margin`` from the blocks placed and from
        ``reserved_xys``), the block takes the one that takes away the most
        places to set a block down (_damage_places) that are still free:
        the most at 20 cm, of those the most at 10 cm, then at 5 cm; a tie
        goes to the first drawn.  A block of DAMAGE_BLOCK_HALF_M takes a place
        when the two overlap by more than a millimetre.  Deterministic in
        ``rng``.  Raises like _random_xy_positions when no candidate keeps
        the spacing.  ``placed``: blocks already standing (the middle layout's
        middles), whose places are taken and from which the spacing is kept;
        only the ``n`` new places are returned.  None, as under damage, draws
        exactly as before.  ``label`` names the layout in the error."""
        x_lo, x_hi = self._SAFE_TABLE_X_RANGE
        y_lo, y_hi = self._SAFE_TABLE_Y_RANGE
        x_lo += edge_margin
        x_hi -= edge_margin
        y_lo += edge_margin
        y_hi -= edge_margin
        bx, by = self._ROBOT_BASE_XY
        reserved = list(reserved_xys) if reserved_xys else []
        h = DAMAGE_BLOCK_HALF_M
        places = self._damage_places()
        free = [np.ones(len(cen), dtype=bool) for cen, _ in places]

        def takes(x, y):
            return [(np.abs(cen[:, 0] - x) < hp + h - 1e-3) & (np.abs(cen[:, 1] - y) < hp + h - 1e-3)
                    for cen, hp in places]

        standing = [list(map(float, xy)) for xy in (placed or [])]
        for x, y in standing:
            free = [f & ~t for f, t in zip(free, takes(x, y))]
        positions: List[List[float]] = []
        for _ in range(n):
            cands = []
            for _ in range(DAMAGE_CANDIDATES * 50):
                if len(cands) >= DAMAGE_CANDIDATES:
                    break
                x = rng.uniform(x_lo, x_hi)
                y = rng.uniform(y_lo, y_hi)
                if np.hypot(x - bx, y - by) > self._PANDA_REACH_RADIUS:
                    continue
                if not self._clear_of_tray(x, y):
                    continue
                if any(np.hypot(x - px, y - py) < margin for px, py in reserved + standing + positions):
                    continue
                cands.append((x, y))
            if not cands:
                beside = f", beside {len(standing)} standing" if standing else ""
                raise RuntimeError(f"Could not place {n} objects with margin={margin} m "
                                   f"on the reachable table ({label}{beside})")
            best, best_key = None, None
            for x, y in cands:
                key = tuple(int((f & t).sum()) for f, t in zip(free, takes(x, y)))
                if best_key is None or key > best_key:
                    best, best_key = (x, y), key
            positions.append([float(best[0]), float(best[1])])
            free = [f & ~t for f, t in zip(free, takes(*best))]
        return positions

    def _middle_xy_positions(self, n: int, rng: np.random.RandomState,
                             margin: float = OBJECT_SPACING_M,
                             edge_margin: float = DAMAGE_BLOCK_HALF_M,
                             reserved_xys: Optional[List[List[float]]] = None,
                             extents: Optional[List[Tuple[float, float, float]]] = None,
                             ) -> List[List[float]]:
        """The blocks' places under SB_BLOCK_LAYOUT=middle.  The cells: the
        MIDDLE_SIZE_M cells whose place to set a block down is in reach
        (_damage_places at that size: 8 cells, x from -0.1 to 0.3 m).  Each
        gets one block near an aim point: the cell's middle, or, when the
        middle lies past the blocks' reach (_PANDA_REACH_RADIUS), the point on
        the cell's centre line along x (y the middle's) 5 mm inside the reach.
        The block stands within MIDDLE_JITTER_M of the aim along one axis and
        on the aim along the other, so on one of the cell's centre lines: the
        axis is drawn per cell, x for an aim pulled in.  The draw is uniform; a
        draw outside the window (_SAFE_TABLE_* inset by ``edge_margin``) or the
        reach, on the tray, or nearer than ``margin`` to ``reserved_xys`` or
        another block is drawn again (200 times; then the cell gets no block).
        With fewer blocks than cells, ``rng`` picks the cells.  The blocks
        (full ``extents`` x, y, z, in the blocks' order; None: the order
        itself) go to the aims nearest the base first: first the blocks at
        least MIDDLE_MIN_HEIGHT_M tall and MIDDLE_MIN_WIDTH_M wide, then the
        taller, then the wider, then the earlier; the others go by the damage
        rule (_damage_xy_positions, the middles standing).  Deterministic in
        ``rng``; no blocks, no draw."""
        if n <= 0:
            return []
        x_lo, x_hi = self._SAFE_TABLE_X_RANGE
        y_lo, y_hi = self._SAFE_TABLE_Y_RANGE
        x_lo += edge_margin
        x_hi -= edge_margin
        y_lo += edge_margin
        y_hi -= edge_margin
        bx, by = self._ROBOT_BASE_XY
        r_max = float(self._PANDA_REACH_RADIUS)
        reserved = list(reserved_xys) if reserved_xys else []
        sizes = list(DAMAGE_SIZES_M)
        cells = self._damage_places()[sizes.index(MIDDLE_SIZE_M)][0]
        cells = sorted((float(x), float(y)) for x, y in cells)
        if n < len(cells):
            cells = [cells[i] for i in sorted(rng.permutation(len(cells))[:n])]
        r_aim = r_max - 0.005
        aims = []
        for mx, my in cells:
            if np.hypot(mx - bx, my - by) <= r_aim:
                aims.append((mx, my, False))
            elif abs(my - by) < r_aim:
                # pulled in along x only: the block stays on the cell's centre line y = my
                ax = bx + np.sign(mx - bx) * np.sqrt(r_aim ** 2 - (my - by) ** 2)
                aims.append((float(ax), my, True))
            # else: the centre line y = my lies past the reach itself; the cell gets no aim and no
            # block (never in today's workspace: 8 aims in every layout)
        # the aims nearest the base first (they get the blocks that hide the most)
        aims.sort(key=lambda a: (round(float(np.hypot(a[0] - bx, a[1] - by)), 9), a[0], a[1]))
        middles: List[List[float]] = []
        for ax, ay, pulled in aims:
            axis = 0 if pulled else int(rng.randint(2))
            for _ in range(200):
                off = rng.uniform(-MIDDLE_JITTER_M, MIDDLE_JITTER_M)
                x = ax + off if axis == 0 else ax
                y = ay + off if axis == 1 else ay
                if not (x_lo <= x <= x_hi and y_lo <= y <= y_hi):
                    continue
                if np.hypot(x - bx, y - by) > r_max:
                    continue
                if not self._clear_of_tray(x, y):
                    continue
                if any(np.hypot(x - px, y - py) < margin for px, py in reserved + middles):
                    continue
                middles.append([float(x), float(y)])
                break
        order = list(range(n))
        if extents is not None:
            def rank(i):
                w, h = float(min(extents[i][0], extents[i][1])), float(extents[i][2])
                return (not (h >= MIDDLE_MIN_HEIGHT_M and w >= MIDDLE_MIN_WIDTH_M), -h, -w, i)
            order.sort(key=rank)
        rest = self._damage_xy_positions(n - len(middles), rng, margin=margin,
                                         edge_margin=edge_margin, reserved_xys=reserved_xys,
                                         placed=middles, label='middle layout')
        positions: List[Optional[List[float]]] = [None] * n
        for k, i in enumerate(order[:len(middles)]):
            positions[i] = middles[k]
        others = iter(rest)
        for i in range(n):
            if positions[i] is None:
                positions[i] = next(others)
        return positions

    def _assert_xys_in_reach(self, xys, label: str) -> None:
        """audit #70 (reopened 2026-05-12) hardening.

        Raise RuntimeError if any (x, y) lies outside the Panda's
        _PANDA_REACH_RADIUS disk around _ROBOT_BASE_XY.  Callers gate
        this on cfg.constrain_to_reach so non-reach-bound scenes
        (default scalability matrix) are unaffected.

        Catches _hidden_xy_positions placements that escape the reach
        disk despite the parent occluder being inside it (the helper
        samples behind occluders without filtering), and defends any
        future caller-supplied cfg.{occluder,target}_positions that
        sidesteps _random_xy_positions' filter.  RuntimeError surfaces
        to the pre-flight in test_full_pipeline.main(), which fails loud
        (seed retry removed 2026-08-23; mirrors audit #29's
        hidden-target post-spawn check).
        """
        bx, by = self._ROBOT_BASE_XY
        r_max = self._PANDA_REACH_RADIUS
        for i, xy in enumerate(xys):
            d = float(np.hypot(float(xy[0]) - bx, float(xy[1]) - by))
            if d > r_max:
                raise RuntimeError(
                    f"audit #70: {label}[{i}] spawned at "
                    f"({float(xy[0]):.3f}, {float(xy[1]):.3f}) is "
                    f"{d:.3f} m from robot base — outside reach disk "
                    f"(r_max={r_max} m). Use a different --seed "
                    f"or widen --n-occluders."
                )

    def _hidden_xy_positions(
        self,
        target_specs: List[ObjectSpec],
        occluder_info: List[Tuple[Tuple[float, float], float]],
        rng: np.random.RandomState,
        hidden_margin: float = HIDDEN_SPACING_M,
        reserved_xys: Optional[List[List[float]]] = None,
        constrain_to_reach: bool = False,
        reach_radius: Optional[float] = None,
    ) -> Optional[List[List[float]]]:
        """
        Sample XY positions that are GUARANTEED hidden from the camera
        (audit #29).

        For each target spec:
          1. Pick a random occluder; compute a shadow-axis unit vector
             pointing from the camera XY toward the occluder and
             continuing away.
          2. Sample a candidate XY slightly BEHIND the occluder along
             that axis (distance = target_half + occluder_half + buffer
             + small random radial + lateral jitter bounded by the
             occluder's own width).  This places the target in the
             occluder's shadow cone without physically overlapping it.
          3. Verify with PyBullet raycasts: 8 rays from camera to the 8
             shrunk AABB corners of the prospective target.  Accept
             only if every corner ray is intercepted by a non-background
             body (an occluder).  Same 8-corner criterion as
             ``oracle_detect_objects`` → the scene is self-consistent
             with the downstream visibility check.
          4. Physical-overlap margin against ``reserved_xys`` is
             computed per-occluder (occ_half + target_half + small
             buffer); the ``hidden_margin`` only applies to spacing
             between placed hidden targets, not to occluder clearance.

        Occluders are already spawned in PyBullet when this runs
        (``_create_occluders`` before ``_create_targets`` in
        ``_setup_scene``), so the raycast has live geometry to test
        against.

        Returns ``None`` if the per-slot 400-candidate budget is
        exhausted.  ``_create_targets`` then raises with an actionable
        error — no silent fallback, no retry loop.

        Args:
            target_specs: ObjectSpec for each target slot to hide
                (list length = N-hidden).  Needed to know each
                prospective AABB's half-extents.
            occluder_info: ``((x, y), horizontal_half_extent)`` tuples
                for every already-placed occluder.
            rng: Numpy RandomState for all sampling decisions.
            hidden_margin: Minimum XY separation between two hidden
                target centres, in metres.  Does NOT apply to
                occluders — those use physical-overlap margins only.
            reserved_xys: Pre-existing XY positions that the samples
                must stay clear of.  Must match ``occluder_info`` in
                order; entries beyond ``len(occluder_info)`` are
                treated as additional reserved points kept at the
                ``hidden_margin`` distance.
        """
        if not occluder_info or not target_specs:
            return None
        cam = [float(v) for v in hide_from.viewpoint(self)]
        cam_x, cam_y = cam[0], cam[1]
        box_clearance = hide_from.box_clearance(self.scene_config)
        # Match _random_xy_positions: bound spawns to the actual table
        # mesh, not the wider voxelization workspace.  Otherwise a
        # candidate placed at x < ~-0.25 would tip off the table edge
        # when physics steps and the scene would silently lose objects.
        # audit #70 hardening (iii) — when constrain_to_reach, bound
        # candidates to _SAFE_TABLE_* (matches _random_xy_positions'
        # behaviour for visible-target placement) AND apply the
        # Panda reach-disk filter at sample time inside the candidate
        # loop below.  Without this the post-spawn _assert_xys_in_-
        # reach catches out-of-reach hidden targets and aborts (all
        # seeds are strictly pinned; seed retry removed).  Defended on
        # 2026-05-12 (later) repro: --seed 505998003 placed target[0]
        # at (0.225, 0.190), 3 mm beyond the reach disk, after the
        # original (i)+(ii) fix.
        if constrain_to_reach:
            x_lo, x_hi = self._SAFE_TABLE_X_RANGE
            y_lo, y_hi = self._SAFE_TABLE_Y_RANGE
        else:
            x_lo, x_hi = self._TABLE_PLACE_X_RANGE
            y_lo, y_hi = self._TABLE_PLACE_Y_RANGE
        # The window's margin is hidden_margin, the cubes' spacing; under
        # SB_BLOCK_LAYOUT=damage or middle it is HIDDEN_WINDOW_DAMAGE_M instead,
        # and the spacing stays hidden_margin (Hani 11 Dec 2026, crowded scenes).
        window_margin = hidden_window_margin(hidden_margin)
        x_lo += window_margin
        x_hi -= window_margin
        y_lo += window_margin
        y_hi -= window_margin
        bx, by = self._ROBOT_BASE_XY
        r_max = (reach_radius if reach_radius is not None
                 else self._PANDA_REACH_RADIUS)

        background_ids = set()
        for k in ("plane", "table", "robot"):
            if k in self.objects:
                background_ids.add(self.objects[k].object_id)

        # Shrink corners inward by EPS so rayTest does not touch the
        # AABB surface exactly (PyBullet returns ambiguous fractions
        # at grazing / coincident surfaces).
        EPS = 1e-3
        # Physical-overlap buffer between target and occluder bodies.
        OVERLAP_BUFFER = 0.005

        # Reserved entries BEYOND the known occluder list (hidden
        # targets generated earlier in the same call, other reserved
        # points the caller passed).  Those use hidden_margin.
        non_occluder_reserved: List[List[float]] = []
        if reserved_xys:
            non_occluder_reserved = [
                list(xy) for xy in reserved_xys[len(occluder_info):]
            ]

        positions: List[List[float]] = []
        for spec in target_specs:
            he = spec.aabb_half_extents
            hx, hy, hz = float(he[0]), float(he[1]), float(he[2])
            target_half = max(hx, hy)
            cz = self.table_surface_height + hz
            placed = False
            # 800 candidate attempts per hidden target — bumped from
            # 400 on 2026-05-12 (later) when audit #70 hardening (iii)
            # added the reach-disk filter inside the candidate loop.
            # The added filter rejects ~10-20% more candidates near the
            # back of the reach disk; the per-attempt success rate goes
            # down accordingly, so the budget doubles to keep the
            # exhaustion-rate-per-seed roughly constant for eval sweeps.
            # Bumped 800 -> 4000 on 2026-05-15 for audit #77: the
            # n_occluders=2 + n_hidden=2 and n_occluders=3 + n_hidden=3
            # corners of random_pairs_scene have the tightest feasibility
            # window (small placer disk behind small occluders intersected
            # with reach disk, table window, and 0.10 m spacing).
            # Empirical pass rate on the audit-77 600-candidate corpus
            # build (commit 1a4ca47): 33.7% — only a marginal gain over
            # 800 (~30%).  The remaining rejections are structural for
            # those seeds (some occluder layouts leave no feasible
            # shadow region behind ANY occluder under the reach +
            # table + spacing constraints), not budget-bound — further
            # bumps offer diminishing returns.  4000 is the cheapest
            # value that empirically helps; geometric tests are
            # ~25 us/iter so worst-case wall-clock per failing seed is
            # ~100 ms.
            # On exhaustion we return None and _create_targets raises
            # 'Could not place ...' — the test_full_pipeline.main()
            # pre-flight fails loud on it (seed retry removed
            # 2026-08-23; audit #68's re-roll is history).
            for _ in range(4000):
                idx = int(rng.randint(len(occluder_info)))
                (ox, oy), occ_half = occluder_info[idx]
                dx = ox - cam_x
                dy = oy - cam_y
                norm = float(np.hypot(dx, dy))
                if norm < 1e-6:
                    continue
                ux = dx / norm
                uy = dy / norm
                # Perpendicular for lateral jitter within the occluder
                # silhouette width.
                px_u = -uy
                py_u = ux
                # Distance BEHIND the occluder center: at least enough
                # to clear physical overlap; add a small random bump so
                # multiple hidden targets don't stack on one line.
                base_d = occ_half + target_half + OVERLAP_BUFFER
                d = base_d + float(rng.uniform(0.0, max(occ_half, 1e-3)))
                lat_range = max(occ_half - target_half - OVERLAP_BUFFER,
                                0.0)
                lat = float(rng.uniform(-lat_range, lat_range))
                tx = ox + ux * d + px_u * lat
                ty = oy + uy * d + py_u * lat
                if not (x_lo <= tx <= x_hi and y_lo <= ty <= y_hi):
                    continue
                # audit #70 hardening (iii) — reach-disk filter at
                # sample time.  The post-spawn _assert_xys_in_reach
                # remains as a safety net for caller-supplied
                # cfg.target_positions that bypass this helper.
                if constrain_to_reach and np.hypot(tx - bx, ty - by) > r_max:
                    continue
                # Physical-overlap check against EVERY occluder (not
                # just the one we biased toward — the candidate may
                # collide with a neighbouring occluder).
                too_close_occ = False
                for (ox2, oy2), occ_half2 in occluder_info:
                    min_d = occ_half2 + target_half + OVERLAP_BUFFER
                    if np.hypot(tx - ox2, ty - oy2) < min_d:
                        too_close_occ = True
                        break
                if too_close_occ:
                    continue
                if box_clearance and not hide_from.boxes_apart(
                        tx, ty, hx, hy, occluder_info, OVERLAP_BUFFER):
                    continue
                # Spacing margin against non-occluder reserved points
                # and already-accepted hidden targets.
                if any(np.hypot(tx - rx, ty - ry) < hidden_margin
                       for rx, ry in non_occluder_reserved):
                    continue
                if not self._clear_of_tray(tx, ty):
                    continue
                if any(np.hypot(tx - px, ty - py) < hidden_margin
                       for px, py in positions):
                    continue
                corners = []
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        for sz in (-1, 1):
                            corners.append([
                                tx + sx * (hx - EPS),
                                ty + sy * (hy - EPS),
                                cz + sz * (hz - EPS),
                            ])
                # rayTestBatch numThreads=0: let Bullet pick max threads
                # (audit #69). Safe — no concurrent stepSimulation on this
                # client during target placement.
                hits = p.rayTestBatch([cam] * 8, corners, numThreads=0)
                all_occluded = True
                for h in hits:
                    hit_uid = h[0]
                    if hit_uid < 0 or hit_uid in background_ids:
                        all_occluded = False
                        break
                if not all_occluded:
                    continue
                positions.append([float(tx), float(ty)])
                placed = True
                break
            if not placed:
                return None
        return positions
