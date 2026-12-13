"""
Uniform-grid free-space discretization (audit #10 baseline).

Drop-in replacement for ``FreeSpaceGenerator`` (free_space.py) that produces
a strict, static, uniform 3D lattice of FREE_SPACE BoxelData over the
workspace volume.  Cell positions are precomputed once at construction and
never change; ``generate()`` only filters the lattice against the current
OBJECT + SHADOW set.

This is the thesis baseline against which the semantic (octree + merge)
free-space pipeline is compared.  TAMPURA-style: voxel labels live in
Python (registry mutation + ``_build_init`` re-emit per planner.plan()
call); no PDDL domain changes are required.

The cell-size hyperparameter (default 0.05 m = 5 cm) is sized to roughly
one cube footprint per cell — fine enough that ``boxel_fits`` admits
single-cube placements, coarse enough that the cell count stays bounded.
"""

import numpy as np
from typing import Dict, List, Optional, Tuple

from sensing.perception import (SENSE_MARGINAL_BLOCKED_FRACTION, TOP_FACE_BAND,
                                YAW_MIN_TOP_PIXELS, canonical_yaw,
                                first_surface_interceptors, min_area_rect,
                                sense_ray_slices)
from world.boxel_data import BoxelData, BoxelType

# Hani 8 Dec 2026 (after the meeting): with --grid-scope all the grid covers
# the WHOLE workspace, not only free space.  Every cell of the one lattice is
# free, unknown (unseen: a shadow or the part the first image misses), or
# occupied by named objects; a cell can be unknown and occupied at once.  An
# unknown cell is ONE hidden region, the whole cell, named cell_<ix>_<iy>_<iz>
# (fixed: the same cell always has the same name); a look clears it only when
# it sees the whole cell.  Objects keep their own boxel (the domain's pick
# takes an object by its name; no domain change), and the cells they stand in
# are never free.  'free' (the default) is the thesis grid: free space only.
#
# Hani 9 Dec 2026: --grid-scope cells is the grid of cells only.  'all' above
# is "grid + bounding boxels": its objects still have their own boxel.  With
# 'cells' the planner knows the cells of the lattice and nothing else:
#   * the lattice starts at the workspace's low corner and every cell is
#     exactly the cell size; what is left over at the far edges belongs to no
#     cell, and there is no cell outside the workspace;
#   * a cell is free, occupied (seen, with a block or part of one in it) or
#     unknown (partly unseen); an occupied and an unknown cell both name the
#     seen blocks that stand in them (BoxelData.occupied_by, label_cells);
#   * a block has no place of its own: where it is, is the set of cells it
#     stands in (each names it; the planner is told one of them,
#     obj_at_boxel block cell, and the table cells it stands over from
#     there, place_covers; see CELL_M below).  Its record
#     (BoxelType.OBJECT: pose, size, what it hides) stays in the registry for
#     the streams and the executor, which read a block's pose from it as in
#     every other run; the planner is told no place of that name.
# THE NAME "Boxel" (Hani, 9 Dec: "name can stay boxel if you leave a comment
# explaining this on code"): in a --grid-scope cells run there are no boxels,
# only grid cells.  The PDDL type (Boxel ?b), the predicates obj_at_boxel /
# config_for_boxel / boxel_fits and the Python names BoxelData, BoxelType and
# BoxelRegistry are the code's names for "a place the planner knows" and are
# kept so that this run goes through the same code as the others; in this
# run every one of them names a grid cell.
SCOPE = 'free'
CELL_PREFIX = 'cell_'
# A region counts in a cell when they share more than this on every axis
# (ShadowCalculator's AABB_OVERLAP_EPS: touching faces and FP slivers do not).
CELL_OVERLAP_EPS = 1e-3
# Unknown cells go in this much smaller on every side, so the free cells next
# to them (which only touch them) stay free under generate()'s inclusive test
# (the same 1e-6 m as sensing/arm_eye._TOUCH_M).
CELL_INSET = 1e-6
# generate() tests a block of cells against every obstacle at once; a block is
# this many cell-obstacle pairs at most (memory: 6 bytes a pair).
GENERATE_PAIRS = 2_000_000
# Hani 10 Dec 2026: --grid-cell-cm, the cell size of the grid of cells only
# as a parameter.  None (the default): the automatic size, the biggest object
# plus 1 cm (world/world_setup.py), so a block put down on a cell stays inside
# it.  A number: the cell is exactly that size, never bumped up, and a block
# can be bigger than a cell ("the pick and place action and stack and
# everything should be able to deal with objects being across multiple
# voxels").  One set of rules holds at every size, the automatic one too:
#   * a standing block is in every cell its box meets (label_cells);
#   * a block is put down ON one free cell of the table layer, its anchor:
#     its box stands on the table, centred on the anchor in x and y
#     (place_box), and covers every cell that box meets (meets(): label_cells'
#     own test, so the cells of the plan are the cells the registry names
#     after the place);
#   * it may be put down there only when that box stays inside the lattice
#     and every cell it meets is seen: free or occupied, not unknown
#     (place_cells; the static fact boxel_fits), and, in the plan, while no
#     block stands over a table cell under it (planning/cells_domain.py:
#     place_covers, cell_taken, place_blocked);
#   * a picked block leaves its cell, and the table cells under it are not
#     taken from then on in the same plan.
CELL_M = None


def configure_cell(cm) -> None:
    """--grid-cell-cm: the cell size in cm, or None for the automatic size."""
    global CELL_M
    if cm is None:
        CELL_M = None
        return
    v = float(cm)
    if not 0.5 <= v <= 80.0:
        raise ValueError(f"--grid-cell-cm must be between 0.5 and 80, got {cm!r}")
    CELL_M = v / 100.0


# Hani 11 Dec 2026 (--grid-hidden-rule, "5% and any for the grid"): when a
# cell of the grid of cells only is unknown.  None (the default, 'any'): when it
# shares volume with a hidden region (CELL_OVERLAP_EPS).  A share ('5pct'):
# only when more than that share of its volume lies in hidden regions; a cell
# hidden by no more counts as seen, so it can be free.  The share is the look's
# own tolerance (sensing/perception.py SENSE_MARGINAL_BLOCKED_FRACTION: a look
# counts a region seen when at most that share of each slice's points is
# hidden), here of the cell's volume.  Hani 13 Dec 2026 ("and also a 51% percent
# rule"): '51pct', the same test with more than half (0.51).
HIDDEN_SHARE = None
HIDDEN_SHARES = {'5pct': SENSE_MARGINAL_BLOCKED_FRACTION, '51pct': 0.51}


def configure_hidden_rule(rule) -> None:
    """--grid-hidden-rule: 'any' (default), '5pct' or '51pct'."""
    global HIDDEN_SHARE
    r = str(rule if rule is not None else 'any').strip().lower()
    if r != 'any' and r not in HIDDEN_SHARES:
        raise ValueError(f"--grid-hidden-rule must be any, 5pct or 51pct, got {rule!r}")
    HIDDEN_SHARE = None if r == 'any' else HIDDEN_SHARES[r]


# Hani 13 Dec 2026, the height limit ("Both arms": the full grid and voxbox): the
# grid of cells only reaches 1 cm above the tallest of the objects the first image
# shows (their measured tops) and the target's known model, never a hidden object's
# declared size (BoxelTestEnv.grid_band).  --grid-height names the value; on our
# table only tallest.  The Find Die bridge has two (tampura_bridge/task_spec.py
# GRID_BANDS, TampuraWorldEnv.grid_band).
GRID_TOP_CLEARANCE_M = 0.01
GRID_HEIGHT = 'tallest'


def configure_height(value) -> None:
    """--grid-height: 'tallest' (default) or 'tampura' (Find Die only)."""
    global GRID_HEIGHT
    v = str(value if value is not None else 'tallest').strip().lower()
    if v not in ('tallest', 'tampura'):
        raise ValueError(f"--grid-height must be tallest or tampura, got {value!r}")
    GRID_HEIGHT = v


def configure(scope) -> None:
    """--grid-scope: 'free' (default), 'all' or 'cells'."""
    global SCOPE
    s = str(scope if scope is not None else 'free').strip().lower()
    if s not in ('free', 'all', 'cells'):
        raise ValueError(f"--grid-scope must be free, all or cells, got {scope!r}")
    SCOPE = s


def whole(env) -> bool:
    """True when this run's grid covers the whole workspace."""
    return SCOPE in ('all', 'cells') and bool(getattr(env, 'use_uniform_grid', False))


def cells_only(env) -> bool:
    """True when this run is the grid of cells only (--grid-scope cells)."""
    return SCOPE == 'cells' and bool(getattr(env, 'use_uniform_grid', False))


def keeps_whole(bd) -> bool:
    """True for an unknown cell of the whole-workspace grid: a look that sees
    only part of it does not cut it (the grid has no part cells); it stays
    the whole cell, unknown, until one look sees all of it."""
    return (SCOPE in ('all', 'cells')
            and str(getattr(bd, 'id', '')).startswith(CELL_PREFIX))


def flat_reach_ranges(x_range, y_range, base_xy, flat_m) -> Tuple[tuple, tuple]:
    """(x range, y range): the table window cut at the arm's flat reach, the
    smallest box around the part of the window within ``flat_m`` of the
    robot base in x and y.  Hani 13 Dec 2026: the working space "seems to be
    extend too far back", "reduce it bya resonable amount".  The flat reach
    is the planner's own limit (planning/streams.py REACH_LIMIT_M, 0.80 m):
    no pick, place or camera spot lies beyond it.  On our table (base at
    -0.4, 0) the far edge moves from 0.70 to 0.40.  If no part of the window
    is within reach, the window as it is."""
    def gap(v, lo, hi):
        return 0.0 if lo <= v <= hi else min(abs(v - lo), abs(v - hi))
    bx, by = float(base_xy[0]), float(base_xy[1])
    wx = float(np.sqrt(max(flat_m ** 2 - gap(by, *y_range) ** 2, 0.0)))
    wy = float(np.sqrt(max(flat_m ** 2 - gap(bx, *x_range) ** 2, 0.0)))
    x = (max(x_range[0], bx - wx), min(x_range[1], bx + wx))
    y = (max(y_range[0], by - wy), min(y_range[1], by + wy))
    if x[0] >= x[1] or y[0] >= y[1]:
        return tuple(x_range), tuple(y_range)
    return x, y


class UniformGridGenerator:
    """
    Produce FREE_SPACE BoxelData on a strict static uniform 3D lattice.

    The lattice is computed once in ``__init__`` from the workspace bounds
    and cell size.  Subsequent ``generate()`` calls walk the same lattice
    and emit only those cells that don't overlap any known OBJECT/SHADOW
    AABB — i.e., the topology is fixed and only the per-cell label flips
    as the world is sensed and manipulated.
    """

    def __init__(self, table_surface_height: float, cell_size: float = 0.05,
                 table_x_range: tuple = (0.0, 1.0),
                 table_y_range: tuple = (-0.5, 0.5),
                 bottom: float = 0.0, top: float = 0.5):
        """
        Initialize the uniform grid.

        Args:
            table_surface_height: Z height of the table surface (lattice z-min).
            cell_size: Edge length of each cubic cell, in metres.
                Default 0.05 m matches roughly one cube footprint per cell.
            table_x_range: (min, max) X bounds of the lattice.
            table_y_range: (min, max) Y bounds of the lattice.
            bottom, top: the lattice's z bounds above the table (the height
                limit, Hani 13 Dec 2026: BoxelTestEnv.set_grid_band).

        Workspace volume matches FreeSpaceGenerator (free_space.py:47-48):
        ``[x_range × y_range × (table_z, table_z + 0.5)]`` so the two
        generators cover the same physical region — only the cell shape
        and count differ.  The height limit lowers the top (and on Find
        Die's tampura band lifts the bottom 2 cm off the table).
        """
        self.table_surface_height = table_surface_height
        self.cell_size = float(cell_size)
        self.ws_min = np.array(
            [table_x_range[0], table_y_range[0], table_surface_height + bottom]
        )
        self.ws_max = np.array(
            [table_x_range[1], table_y_range[1], table_surface_height + top]
        )
        self._cell_extent = np.array(
            [self.cell_size / 2.0,
             self.cell_size / 2.0,
             self.cell_size / 2.0]
        )
        # The static lattice — N×3 array of cell centres covering the
        # workspace.  Built once and reused by every generate() call;
        # this is the "strict static" property of the uniform baseline.
        self._cell_centres = self._build_lattice()

    def _build_lattice(self) -> np.ndarray:
        """Return an N×3 array of cell centres covering the workspace.

        Hani 13 Dec 2026: "so if a voxel goes outside of the worspace that
        just cut the part out that s outside. otherwise the grid in
        bothbasline should represent the workspace full. not bigger or
        smaller".  So an axis gets as many cells as it takes to cover the
        workspace (``ceil``, with a 1e-6 epsilon so FP imprecision in the
        division, e.g. 0.8 / 0.05 == 16.000000000000004, adds no sliver
        cell), and its last cell is cut at the workspace's edge when the
        cell size does not divide the workspace (``_cut``): the cells cover
        the workspace exactly, and none reaches past it.  Before, ``floor``
        left a sliver at the upper edges unmodelled (at 20 cm the top
        10 cm), and ``max(.., 1)`` made a cell taller than the workspace (at
        80 cm one layer 80 cm high on a workspace 50 cm high).  Where the
        cell size divides the workspace (10, 5 and 2 cm on our table) the
        lattice is the one it was.  cell_box gives every cell's box, the cut
        ones included; ``_cell_half`` holds every cell's half extent.
        """
        cs = self.cell_size
        eps = 1e-6
        shape, cut, centres, halves = [], [], [], []
        for a in range(3):
            n = max(int(np.ceil((self.ws_max[a] - self.ws_min[a]) / cs - eps)), 1)
            c = self.ws_min[a] + cs / 2.0 + np.arange(n) * cs
            h = np.full(n, cs / 2.0)
            last_lo = self.ws_min[a] + float(n - 1) * cs      # cell_box's own arithmetic
            if last_lo + cs > self.ws_max[a] + 1e-9:         # the last cell reaches past the edge: cut it
                c[-1] = (last_lo + self.ws_max[a]) / 2.0
                h[-1] = (self.ws_max[a] - last_lo) / 2.0
                cut.append(float(self.ws_max[a]))
            else:
                cut.append(None)
            shape.append(n)
            centres.append(c)
            halves.append(h)
        self._shape = tuple(shape)
        self._cut = tuple(cut)
        hx, hy, hz = np.meshgrid(*halves, indexing='ij')
        self._cell_half = np.stack([hx.ravel(), hy.ravel(), hz.ravel()], axis=1)
        cx, cy, cz = np.meshgrid(
            *centres, indexing='ij'
        )
        return np.stack([cx.ravel(), cy.ravel(), cz.ravel()], axis=1)

    def generate(self, known_boxels: List[BoxelData],
                 visualize: bool = False) -> List[BoxelData]:
        """
        Emit FREE_SPACE BoxelData for lattice cells that don't overlap any
        known OBJECT/SHADOW AABB.

        Args:
            known_boxels: List of OBJECT + SHADOW BoxelData (the obstacles
                that mask cells out of the free set).
            visualize: Accepted for API parity with FreeSpaceGenerator.
                Uniform-grid visualisation would emit thousands of
                wireframes (~5k cells at 0.05 m on a 1×1×0.5 m workspace);
                no-op here.  The grid is still drawn via BoxelVisualizer
                from the registry side after the cells are added.

        Returns:
            List of FREE_SPACE BoxelData with empty IDs (the consumer
            registers them via ``BoxelRegistry.add_boxel``).  Same return
            shape as ``FreeSpaceGenerator.generate`` so the call sites in
            ``BoxelTestEnv.generate_free_space`` and
            ``reboxelize_free_space`` are interchangeable.
        """
        del visualize  # see docstring

        free_boxels: List[BoxelData] = []
        centres = self._cell_centres
        occupied = np.zeros(len(centres), dtype=bool)
        if len(known_boxels) and len(centres):
            # Same AABB-AABB overlap test as the octree generator
            # (free_space.py:91-94): inclusive boundaries.  Cells that
            # exactly touch a known_boxel face are rejected — that
            # matches the octree's "is_mixed" branch and keeps free
            # cells strictly outside obstacles.
            # Hani 10 Dec (--grid-cell-cm): the test is done on arrays, a
            # block of cells against every obstacle at once; the same
            # comparisons as one cell and one obstacle at a time, so the
            # same cells in the same order (2 cm is 40 000 cells: one at a
            # time took minutes per call).
            b_min = np.array([b.min_corner for b in known_boxels], dtype=float)
            b_max = np.array([b.max_corner for b in known_boxels], dtype=float)
            cell_min = centres - self._cell_half     # a cut cell's own size (Hani 13 Dec, _build_lattice)
            cell_max = centres + self._cell_half
            step = max(1, GENERATE_PAIRS // len(known_boxels))
            for i in range(0, len(centres), step):
                hi = cell_max[i:i + step, None, :]
                lo = cell_min[i:i + step, None, :]
                occupied[i:i + step] = (np.all(hi >= b_min[None], axis=2)
                                        & np.all(lo <= b_max[None], axis=2)).any(axis=1)

        for centre, half in zip(centres[~occupied], self._cell_half[~occupied]):
            free_boxels.append(BoxelData.from_center_extent(
                centre, half,
                boxel_type=BoxelType.FREE_SPACE,
            ))

        return free_boxels

    # ------------------------------------------------------------------
    # --grid-scope all: the same lattice over the whole workspace.
    # ------------------------------------------------------------------
    def n_cells(self) -> int:
        """Cells of the lattice (the static count of the whole grid)."""
        return int(len(self._cell_centres))

    def _index_span(self, lo, hi) -> List[Tuple[int, int]]:
        """Per axis, the cell indices [i0, i1) a box shares more than
        CELL_OVERLAP_EPS with.  Not clipped to the lattice: a hidden region
        past the window's edge still gets cells of the same lattice."""
        cs = self.cell_size
        out = []
        for a in range(3):
            l = (float(lo[a]) - self.ws_min[a] + CELL_OVERLAP_EPS) / cs
            h = (float(hi[a]) - self.ws_min[a] - CELL_OVERLAP_EPS) / cs
            out.append((int(np.floor(l)), int(np.ceil(h))))
        return out

    def cell_box(self, idx) -> Tuple[np.ndarray, np.ndarray]:
        lo = self.ws_min + np.asarray(idx, dtype=float) * self.cell_size
        hi = lo + self.cell_size
        for a, top in enumerate(self._cut):    # Hani 13 Dec: the last cell of an axis is cut
            if top is not None and int(idx[a]) == self._shape[a] - 1:    # at the workspace's edge
                hi[a] = top
        return lo, hi

    def _is_cut(self, idx) -> bool:
        """Whether a cell is cut at the workspace's edge (_build_lattice)."""
        return any(top is not None and int(idx[a]) == self._shape[a] - 1
                   for a, top in enumerate(self._cut))

    @staticmethod
    def cell_name(idx) -> str:
        return CELL_PREFIX + '_'.join(
            (f'm{-i}' if i < 0 else str(i)) for i in idx)

    @staticmethod
    def index_of_name(name) -> Optional[Tuple[int, int, int]]:
        s = str(name or '')
        if not s.startswith(CELL_PREFIX):
            return None
        try:
            return tuple(-int(p[1:]) if p.startswith('m') else int(p)
                         for p in s[len(CELL_PREFIX):].split('_'))
        except ValueError:
            return None

    def cells_of(self, lo, hi) -> List[Tuple[int, int, int]]:
        """Indices of the cells a box shares volume with (above the table).
        --grid-scope cells: only cells of the lattice; there is none past the
        workspace's edges, and what a box has out there is in no cell."""
        (x0, x1), (y0, y1), (z0, z1) = self._index_span(lo, hi)
        z0 = max(z0, 0)
        if SCOPE == 'cells':
            nx, ny, nz = self._shape
            x0, y0 = max(x0, 0), max(y0, 0)
            x1, y1, z1 = min(x1, nx), min(y1, ny), min(z1, nz)
        return [(ix, iy, iz) for ix in range(x0, x1)
                for iy in range(y0, y1) for iz in range(z0, z1)]

    def unknown_cells(self, regions: List[BoxelData]) -> List[BoxelData]:
        """The hidden regions as whole lattice cells: one SHADOW boxel per
        cell that shares volume with any region, the whole cell (CELL_INSET
        smaller), named cell_name.  Its caster is the region's that shares
        the most volume with it (none for a region nothing casts: the part
        the first image misses).  In lattice order.  With --grid-hidden-rule
        5pct (HIDDEN_SHARE) a cell is unknown only when the regions hold more
        than that share of its volume.  Their volumes in a cell add up: the
        regions are carved against each other (audit #68: a shadow against
        the earlier casters' fragments, world/shadow_calculator.py
        _subtract_aabb; the unseen part against every shadow and block,
        sensing/arm_eye.py minus_known), so each part of the hidden space
        counts once, but for slivers of at most the carve's 1 mm, which make
        a cell count as more hidden, never less."""
        best: Dict[Tuple[int, int, int], Tuple[float, BoxelData]] = {}
        hidden: Dict[Tuple[int, int, int], float] = {}
        for r in regions:
            rlo = np.asarray(r.min_corner, dtype=float)
            rhi = np.asarray(r.max_corner, dtype=float)
            for idx in self.cells_of(rlo, rhi):
                clo, chi = self.cell_box(idx)
                vol = float(np.prod(np.clip(np.minimum(rhi, chi)
                                            - np.maximum(rlo, clo), 0.0, None)))
                hidden[idx] = hidden.get(idx, 0.0) + vol
                if idx not in best or vol > best[idx][0]:
                    best[idx] = (vol, r)
        if HIDDEN_SHARE is not None:
            def cell_vol(idx):                 # a cut cell's own volume (Hani 13 Dec)
                if not self._is_cut(idx):
                    return float(self.cell_size) ** 3
                clo, chi = self.cell_box(idx)
                return float(np.prod(chi - clo))
            best = {idx: v for idx, v in best.items()
                    if hidden[idx] > HIDDEN_SHARE * cell_vol(idx)}
        table_z = float(self.table_surface_height)   # the table, also under a lifted band
        out: List[BoxelData] = []
        for idx in sorted(best):
            clo, chi = self.cell_box(idx)
            src = best[idx][1]
            out.append(BoxelData(
                id=self.cell_name(idx), boxel_type=BoxelType.SHADOW,
                min_corner=clo + CELL_INSET, max_corner=chi - CELL_INSET,
                created_by_boxel_id=src.created_by_boxel_id,
                created_by_object=src.created_by_object,
                on_surface='table' if idx[2] == 0 else None,
                surface_z=table_z))
        return out

    def occupied(self, objects: List[BoxelData]) -> Dict[str, List[str]]:
        """cell name -> the objects standing in it (their boxes share
        volume with it), for the record."""
        out: Dict[str, List[str]] = {}
        for b in objects:
            for idx in self.cells_of(b.min_corner, b.max_corner):
                out.setdefault(self.cell_name(idx), []).append(str(b.id))
        return out


    # ------------------------------------------------------------------
    # --grid-scope cells: the labels of the grid of cells only.
    # ------------------------------------------------------------------
    def indices(self) -> List[Tuple[int, int, int]]:
        """Every cell of the lattice, in lattice order."""
        nx, ny, nz = self._shape
        return [(ix, iy, iz) for ix in range(nx)
                for iy in range(ny) for iz in range(nz)]

    def index_at(self, point) -> Tuple[int, int, int]:
        """The index of the cell a point lies in."""
        return tuple(int(np.floor((float(point[a]) - self.ws_min[a])
                                  / self.cell_size)) for a in range(3))

    def meets(self, lo, hi) -> Tuple[List[Tuple[int, int, int]], bool]:
        """The cells of the lattice whose box meets the box [lo, hi] under the
        test label_cells and generate() use (closed boxes: a shared face
        counts), in lattice order, and whether the box stays inside the
        lattice (there is no cell past its edges)."""
        lo = np.asarray(lo, dtype=float)
        hi = np.asarray(hi, dtype=float)
        cs = self.cell_size
        top = self.ws_min + np.asarray(self._shape, dtype=float) * cs
        for a, t in enumerate(self._cut):      # Hani 13 Dec: a cut axis ends at the workspace's edge
            if t is not None:
                top[a] = t
        inside = bool(np.all(lo >= self.ws_min - 1e-9) and np.all(hi <= top + 1e-9))
        spans = []
        for a in range(3):
            n = self._shape[a]
            i0 = max(int(np.floor((lo[a] - self.ws_min[a]) / cs)) - 1, 0)
            i1 = min(int(np.floor((hi[a] - self.ws_min[a]) / cs)) + 1, n - 1)
            keep = []
            for i in range(i0, i1 + 1):
                c_lo = self.ws_min[a] + float(i) * cs     # cell_box's own arithmetic
                c_hi = (self._cut[a] if self._cut[a] is not None and i == n - 1
                        else c_lo + cs)
                if c_hi >= lo[a] and c_lo <= hi[a]:
                    keep.append(i)
            spans.append(keep)
        return ([(ix, iy, iz) for ix in spans[0] for iy in spans[1]
                 for iz in spans[2]], inside)


def label_cells(env, registry, viz=None) -> None:
    """--grid-scope cells: bring the cells' labels in line with the registry.
    A cell of the lattice that has no free record and no unknown record is
    occupied: it gets a record of its own (BoxelType.OCCUPIED, the whole
    cell, named cell_name), so the planner knows it.  Every occupied and
    every unknown cell names the seen blocks that stand in it (occupied_by):
    the blocks with depth points in the cell (point_cells; Hani 12 Dec:
    occupied is "the voxels that hold the block's depth points", and a box
    around them "shouldnt even exist").  The free records are not touched
    (they are cut when the other runs cut them, world/reboxelize.py).
    Without the grid of cells only, nothing."""
    if not cells_only(env):
        return
    grid = env.uniform_grid_generator
    registry.cell_grid = grid          # the lattice, for the planner's place facts
    blocks = registry.get_boxels_by_type(BoxelType.OBJECT)
    holders: Dict[Tuple[int, int, int], List[str]] = {}
    for b in blocks:
        for c in point_cells(env, b):
            holders.setdefault(c, []).append(str(b.id))
    free = {grid.index_at(b.center)
            for b in registry.get_boxels_by_type(BoxelType.FREE_SPACE)}
    unknown = {}
    for b in registry.get_boxels_by_type(BoxelType.SHADOW):
        idx = grid.index_of_name(b.id)
        if idx is not None:
            unknown[idx] = b
    old = {b.id: b for b in registry.get_boxels_by_type(BoxelType.OCCUPIED)}
    table_z = float(grid.table_surface_height)   # the table, also under a lifted band
    kept = set()
    for idx in grid.indices():
        if idx in free and idx not in unknown:
            continue
        lo, hi = grid.cell_box(idx)
        by = holders.get(idx, [])
        if idx in unknown:
            # Hani 13 Dec 2026, the TAMPURA env: a hidden cell is no cell of a hollow body
            # ("at low res this would lead to the entire voxel being considered hidden which
            # would include the cup itself. sense you cant reason about putting up a cup ...
            # as the res increase the more representalble the space becomes and you can assiin
            # voxels to object then"): it names only the solid blocks in it, so a hollow body
            # is picked from an occupied cell only (handle_cell).  Our blocks declare no cavity.
            by = [o for o in by if not _hollow(env, o)]
            changed = unknown[idx].occupied_by != by
            unknown[idx].occupied_by = by
            if viz is not None and changed:        # the window's label names the blocks
                viz.draw_boxel_data(unknown[idx])
            continue
        name = grid.cell_name(idx)
        bd = old.get(name)
        if bd is None:
            bd = BoxelData(
                id=name, boxel_type=BoxelType.OCCUPIED,
                min_corner=lo, max_corner=hi,
                on_surface='table' if idx[2] == 0 else None,
                surface_z=table_z)
            registry.add_boxel(bd)
        changed = bd.occupied_by != by
        bd.occupied_by = by
        kept.add(name)
        if viz is not None and (name not in old or changed):
            viz.draw_boxel_data(bd)
    for name in old:
        if name not in kept:
            registry.remove_boxel(name)
            if viz is not None:
                viz.remove_boxel_viz(name)


def point_cells(env, bd) -> List[Tuple[int, int, int]]:
    """Voxel info (sensing/perception.py VOXEL_INFO): the cells of the
    lattice that hold some of the depth points of ``bd``'s object, where the
    belief has the object now (env.points_of), and the cells with a sample
    point inside its known model (model_cells: the object is there, though
    no ray reached that part of it), in lattice order."""
    pts = env.points_of(bd)
    if pts is None or not len(pts):
        return []
    grid = env.uniform_grid_generator
    idx = np.floor((np.asarray(pts, dtype=float) - grid.ws_min)
                   / grid.cell_size).astype(int)
    ok = np.all((idx >= 0) & (idx < np.asarray(grid._shape)), axis=1)
    for a, top in enumerate(grid._cut):        # Hani 13 Dec: past a cut edge is outside the workspace
        if top is not None:
            ok &= np.asarray(pts, dtype=float)[:, a] <= top
    return sorted({tuple(int(v) for v in r) for r in idx[ok]} | set(model_cells(env, bd)))


# Hani 13 Dec 2026 (14:2x, 14:3x): "when we hit an object. we dont somehow try to asl
# test points inside it if they are blocked or not", "okay but not inlcuding the
# block. so based on that model of the pbejct".  A sample point inside a solid
# object's known model, placed at the pose estimated from the object's depth points
# (solid_model), is not tested at all; every other point is tested as before, so a
# point behind the block is hidden even in the block's own cell, and a cell holding
# a block and its shadow is hidden (by any, or by 5pct / 51pct when the shadow is
# more than that share).  Hani 13 Dec 2026 (15:0x): the 5 % and 51 % shares are
# taken over the whole cell, not per slice, and the points inside an object's known
# model are left out of the count; "any" stays any hidden point.  Each is one switch:
#   INSIDE_LEAVES_SHARE  True: the points inside a model leave the share's
#                        denominator (5pct, 51pct); False: they count as not hidden.
#   SHARE_PER_SLICE      True: the share of the worst slice (as before 13 Dec);
#                        False: of all the cell's points.
INSIDE_LEAVES_SHARE = True
SHARE_PER_SLICE = False
# The model is placed only where the object's top face is seen whole: the rectangle
# fitted to it (M9) is within this of the model's footprint on both sides.  Else the
# pose is not trusted and every point is tested, as before.
MODEL_FIT_TOL = 0.01


def solid_model(env, bd):
    """The known model of the solid object ``bd`` at the pose estimated from its
    depth points (env.points_of: where the belief has it now), as (centre, yaw,
    half sizes); None for a hollow object (a tray, or a class that declares a
    cavity: the Find Die cups keep the cavity rule, with_cavity_cells), an object
    of no known size or with too few points, or one whose top face is not seen
    whole (MODEL_FIT_TOL).  The pose is M9's fit (sensing/perception.py): the
    minimum-area rectangle of the points within TOP_FACE_BAND of the highest one
    gives the centre in x and y and the yaw; the model's top is the highest point
    (the objects stand upright).  The model is the object's declared size
    (ObjectInfo.size; known models, Hani 11 Dec 2026)."""
    name = getattr(bd, 'object_name', None) or getattr(bd, 'id', None)
    info = env.objects.get(name) if hasattr(env, 'objects') else None
    if (info is None or getattr(info, 'size', None) is None
            or getattr(info, 'is_tray', False) or getattr(info, 'cavity', None) is not None):
        return None
    pts = env.points_of(bd)
    if pts is None or len(pts) < YAW_MIN_TOP_PIXELS:
        return None
    pts = np.asarray(pts, dtype=float)
    z_top = float(pts[:, 2].max())
    top = pts[pts[:, 2] >= z_top - TOP_FACE_BAND, :2]
    fit = min_area_rect(top) if len(top) >= YAW_MIN_TOP_PIXELS else None
    if fit is None:
        return None
    centre, ext, ang = fit
    yaw, ext = canonical_yaw(ang, ext)
    size = np.asarray(info.size, dtype=float)
    foot = size[:2].copy()
    if abs(foot[0] - ext[0]) + abs(foot[1] - ext[1]) > abs(foot[1] - ext[0]) + abs(foot[0] - ext[1]):
        foot = foot[::-1].copy()                  # the model's side along the fitted yaw
    if np.any(np.abs(foot - ext) > MODEL_FIT_TOL):
        return None
    return (np.array([centre[0], centre[1], z_top - size[2] / 2.0]), float(yaw),
            np.array([foot[0] / 2.0, foot[1] / 2.0, size[2] / 2.0]))


def inside_models(models, pts) -> np.ndarray:
    """Per point: does it lie strictly inside one of ``models`` (solid_model)?"""
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    out = np.zeros(len(pts), dtype=bool)
    for centre, yaw, half in models:
        d = pts - centre
        c, s = np.cos(yaw), np.sin(yaw)
        out |= ((np.abs(c * d[:, 0] + s * d[:, 1]) < half[0])
                & (np.abs(-s * d[:, 0] + c * d[:, 1]) < half[1])
                & (np.abs(d[:, 2]) < half[2]))
    return out


def _sample_size(grid, lo, hi) -> Tuple[float, float, float]:
    """A cell's size as its samples are laid out: the cell size, or a cut side."""
    cs = float(grid.cell_size)
    return tuple(cs if abs(float(hi[a] - lo[a]) - cs) < 1e-9 else float(hi[a] - lo[a])
                 for a in range(3))


def _sample_offsets(size) -> list:
    """The sample points of a cell of ``size`` at the origin, slice by slice:
    strictly inside, CELL_INSET in from its faces in x and y (Hani 13 Dec 2026:
    "touching never leads to any cell swithcing type"; the z slices are inside
    already), so no point lies on the face it shares with its neighbour; a look
    samples an unknown cell the same way (its record is CELL_INSET smaller)."""
    size = np.asarray(size, dtype=float)
    slices, _ = sense_ray_slices(np.array([CELL_INSET, CELL_INSET, 0.0]),
                                 size - np.array([CELL_INSET, CELL_INSET, 0.0]))
    return [np.asarray(sl.points, dtype=float) for sl in slices]


def model_cells(env, bd) -> List[Tuple[int, int, int]]:
    """The cells with a sample point (ray_unknown_cells' own) inside the known
    model of ``bd`` (solid_model), in lattice order; none without a model."""
    model = solid_model(env, bd)
    if model is None:
        return []
    centre, yaw, half = model
    c, s = abs(np.cos(yaw)), abs(np.sin(yaw))
    reach = np.array([c * half[0] + s * half[1], s * half[0] + c * half[1], half[2]])
    grid = env.uniform_grid_generator
    out = []
    for idx in grid.meets(centre - reach, centre + reach)[0]:
        lo, hi = grid.cell_box(idx)
        pts = lo + np.vstack(_sample_offsets(_sample_size(grid, lo, hi)))
        if inside_models([model], pts).any():
            out.append(idx)
    return out


def point_cell_boxes(env, objects) -> List[BoxelData]:
    """Voxel info: one box per cell that holds depth points of one of
    ``objects`` (point_cells), the whole cell CELL_INSET smaller, so the free
    cells (generate) leave out exactly those cells."""
    grid = env.uniform_grid_generator
    out = []
    for idx in sorted({c for b in objects for c in point_cells(env, b)}):
        lo, hi = grid.cell_box(idx)
        out.append(BoxelData(boxel_type=BoxelType.OCCUPIED,
                             min_corner=lo + CELL_INSET, max_corner=hi - CELL_INSET))
    return out


def ray_unknown_cells(env, depth_m, seg, view, proj, objects=()) -> List[BoxelData]:
    """Voxel info: the unknown cells of the lattice by the camera's rays on one
    image (Hani 12 Dec: "if the voxel is partial hidden, i.e. some ray got
    blocked before it reached it that that boxel is hidden. that is the only
    defintion of hiden. which object blocked that ray is the object that is
    the occluder. if we dont know that object we dont know the occluder").

    Every cell is sampled as a look samples a region (sense_ray_slices),
    strictly inside the cell (_sample_offsets).  A point inside the known
    model of one of the seen ``objects`` (solid_model) is not tested.  Every
    other point is hidden when it lies outside the image or the depth image
    has a surface in front of it (first_surface_interceptors): where a ray stops
    comes from the depth image and which object stopped it from our own
    segmentation, so nothing is traced in the simulated scene (Daniel, 13
    Dec; Hani: "he is correct").  A cell is unknown when any of its points is
    hidden (--grid-hidden-rule any, the default) or, with 5pct
    (HIDDEN_SHARE), when more than that share of one slice's points is
    (INSIDE_LEAVES_SHARE, SHARE_PER_SLICE).  Its
    occluder is the named object that stopped most of its rays, none when no
    named object stopped one.  One SHADOW record per unknown cell, as
    unknown_cells makes them, in lattice order."""
    grid = env.uniform_grid_generator
    cells = grid.indices()
    if not cells:
        return []
    names = {info.object_id: n for n, info in env.objects.items()
             if n not in ('plane', 'table', 'robot')}
    ids = list(names)
    models = [mo for mo in (solid_model(env, b) for b in objects) if mo is not None]
    boxes = [grid.cell_box(i) for i in cells]
    los = np.array([b[0] for b in boxes], dtype=float)
    n = len(cells)
    any_hidden = np.zeros(n, dtype=bool)
    worst = np.zeros(n)
    n_hidden = np.zeros(n)                 # SHARE_PER_SLICE False: over all the cell's points
    n_counted = np.zeros(n)
    behind = np.zeros(n, dtype=bool)       # the console: a point behind a surface, not only out of view
    n_inside = 0
    votes = np.zeros((n, len(ids)), dtype=int)
    # Hani 13 Dec: the last cell of an axis is cut at the workspace's edge (_build_lattice), so
    # every cell is sampled at its own size: the whole cells as before, each cut size on its own.
    sizes = {}
    for ci, (lo, hi) in enumerate(boxes):
        sizes.setdefault(_sample_size(grid, lo, hi), []).append(ci)
    for size, members in sizes.items():
        m = np.asarray(members, dtype=int)
        for off in _sample_offsets(size):                  # a cell at the origin
            k = len(off)
            pts = (los[m][:, None, :] + off[None, :, :]).reshape(-1, 3)
            icp, hids, in_view = first_surface_interceptors(pts, depth_m, seg, view, proj)
            tested = (~inside_models(models, pts) if models
                      else np.ones(len(pts), dtype=bool)).reshape(len(m), k)
            icp = np.asarray(icp, dtype=bool).reshape(len(m), k) & tested
            hidden = (~np.asarray(in_view, dtype=bool).reshape(len(m), k) | icp) & tested
            any_hidden[m] |= hidden.any(axis=1)
            behind[m] |= icp.any(axis=1)
            n_inside += int(np.count_nonzero(~tested))
            counted = tested.sum(axis=1) if INSIDE_LEAVES_SHARE else np.full(len(m), k)
            worst[m] = np.maximum(worst[m], hidden.sum(axis=1) / np.maximum(counted, 1))
            n_hidden[m] += hidden.sum(axis=1)
            n_counted[m] += counted
            hids = np.asarray(hids).reshape(len(m), k)
            for j, bid in enumerate(ids):
                votes[m, j] += np.count_nonzero(icp & (hids == bid), axis=1)
    if not SHARE_PER_SLICE:
        worst = n_hidden / np.maximum(n_counted, 1)
    unknown = (worst > HIDDEN_SHARE) if HIDDEN_SHARE is not None else any_hidden
    print(f"  [grid {SCOPE}] {int(unknown.sum())} unknown cells: {int((unknown & behind).sum())} "
          f"with a point behind a surface, {int((unknown & ~behind).sum())} only by points "
          f"outside the image; {n_inside} sample points inside the models of "
          f"{len(models)} seen blocks, not tested")
    table_z = float(grid.table_surface_height)   # the table, also under a lifted band
    out: List[BoxelData] = []
    for ci in np.nonzero(unknown)[0]:
        idx = cells[ci]
        lo, hi = grid.cell_box(idx)
        occ = (names[ids[int(np.argmax(votes[ci]))]]
               if ids and votes[ci].max() > 0 else None)
        out.append(BoxelData(
            id=grid.cell_name(idx), boxel_type=BoxelType.SHADOW,
            min_corner=lo + CELL_INSET, max_corner=hi - CELL_INSET,
            created_by_boxel_id=occ, created_by_object=occ,
            on_surface='table' if idx[2] == 0 else None,
            surface_z=table_z))
    return out


def _hollow(env, name) -> bool:
    """Does the body's class declare a cavity (interior_regions.cavity_of: the
    TAMPURA env's upside-down cups; none of our own blocks)?"""
    from world import interior_regions
    return interior_regions.cavity_of(env, str(name)) is not None


def with_cavity_cells(env, cells: List[BoxelData], objects: List[BoxelData]) -> List[BoxelData]:
    """Hani 13 Dec 2026, the TAMPURA env: "if we know that a cup is holow from its
    3d model, then we skip the ray test for that region. at low res this would
    lead to the entire voxel being considered hidden which would include the cup
    itself."  `cells` (the rays' unknown cells, ray_unknown_cells) plus every
    cell that shares volume with the cavity of a seen hollow body, whatever the
    rays said there.  The cavity is the class's declared inner footprint and
    height (interior_regions.cavity_of, from the collision meshes), centred on
    the body's estimated box from the table up (interior_regions.region_bounds);
    a cell that only touches it is not in it.  Such a cell's occluder is that
    body: moving it is what shows the cell.  A body whose class declares no
    cavity (every block of our own table) adds nothing.  In lattice order."""
    from world import interior_regions
    grid = env.uniform_grid_generator
    table_z = float(grid.table_surface_height)   # the cavity starts on the table
    out = {grid.index_of_name(c.id): c for c in cells}
    n_bodies = n_new = 0
    for b in objects:
        cav = interior_regions.cavity_of(env, str(b.id))
        if cav is None:
            continue
        n_bodies += 1
        lo, hi = interior_regions.region_bounds(b, cav, table_z)
        for idx in grid.cells_of(lo, hi):
            clo, chi = grid.cell_box(idx)
            if np.any(np.minimum(hi, chi) - np.maximum(lo, clo) <= 0.0):
                continue                          # a face or an edge only
            n_new += idx not in out
            out[idx] = BoxelData(
                id=grid.cell_name(idx), boxel_type=BoxelType.SHADOW,
                min_corner=clo + CELL_INSET, max_corner=chi - CELL_INSET,
                created_by_boxel_id=str(b.id), created_by_object=str(b.id),
                on_surface='table' if idx[2] == 0 else None,
                surface_z=table_z)
    if n_bodies:
        print(f"  [grid {SCOPE}] the cavities of {n_bodies} hollow bodies: {n_new} more "
              f"unknown cells, the ray test skipped there")
    return [out[i] for i in sorted(out)]

def cells_with(registry, obj_id) -> List[BoxelData]:
    """--grid-scope cells: the cells (occupied or unknown) a block stands in,
    by the labels label_cells wrote, in the registry's order."""
    o = str(obj_id)
    return [b for b in registry.boxels.values() if o in b.occupied_by]


# ----------------------------------------------------------------------
# --grid-scope cells: a block covers several cells (Hani 10 Dec; the rules
# are at CELL_M above).
# ----------------------------------------------------------------------
def handle_cell(registry, obj_id) -> Optional[BoxelData]:
    """The one cell the plan picks a standing block from: the cell under the
    centre of its box when that cell names it, else the first cell that names
    it (a block whose centre is past the lattice's edge); None when no cell
    names it.  Every cell that names it stays on the labels and in the
    window; the planner needs one handle, not one pick per cell."""
    cells = cells_with(registry, obj_id)
    if not cells:
        return None
    own = registry.get_boxel(str(obj_id))
    grid = getattr(registry, 'cell_grid', None)
    if own is not None and grid is not None:
        at = grid.index_at(own.center)
        name = grid.cell_name(at)
        for b in cells:
            # --grid-merge on (world/voxbox.py): the boxel that holds that cell.
            if b.id == name or at in getattr(b, 'cell_idx', ()):
                return b
    return cells[0]


def cell_records(registry, grid) -> Dict[Tuple[int, int, int], BoxelData]:
    """index -> the record of every cell the registry holds: an unknown or an
    occupied cell by its name, a free cell by its centre."""
    out: Dict[Tuple[int, int, int], BoxelData] = {}
    for b in registry.boxels.values():
        if getattr(b, 'cell_idx', None):
            # --grid-merge on (world/voxbox.py): a boxel under every cell it holds.
            for idx in b.cell_idx:
                out[idx] = b
        elif b.boxel_type == BoxelType.FREE_SPACE:
            out[grid.index_at(b.center)] = b
        elif b.boxel_type in (BoxelType.SHADOW, BoxelType.OCCUPIED):
            idx = grid.index_of_name(b.id)
            if idx is not None:
                out[idx] = b
    return out


def place_box(anchor, size) -> Tuple[np.ndarray, np.ndarray]:
    """The box of a body with full sides ``size`` put down on the cell
    ``anchor``: centred on the cell in x and y, standing on the cell's floor
    (where streams.place_centre aims and the executor lets go)."""
    c_lo = np.asarray(anchor.min_corner, dtype=float)
    c_hi = np.asarray(anchor.max_corner, dtype=float)
    s = np.asarray(size, dtype=float)
    lo = np.array([(c_lo[0] + c_hi[0]) / 2.0 - s[0] / 2.0,
                   (c_lo[1] + c_hi[1]) / 2.0 - s[1] / 2.0,
                   c_lo[2]])
    return lo, lo + s


def place_cells(grid, records, anchor, size) -> Tuple[List[Tuple[int, int, int]], bool]:
    """(cells, ok) for a body with full sides ``size`` put down on the cell
    ``anchor``: the cells its box meets, and whether it may stand there as far
    as the labels say: the box stays inside the lattice and every cell it
    meets is seen (a free or an occupied cell, not an unknown one).  Whether
    an occupied one is still taken is the plan's question (cells_domain.py)."""
    lo, hi = place_box(anchor, size)
    cells, inside = grid.meets(lo, hi)
    seen = (BoxelType.FREE_SPACE, BoxelType.OCCUPIED)
    ok = inside and bool(cells) and all(
        idx in records and records[idx].boxel_type in seen for idx in cells)
    return cells, ok


def table_cells(cells) -> List[Tuple[int, int, int]]:
    """The table-layer cells under a set of cells, each once, in order."""
    return list(dict.fromkeys((ix, iy, 0) for ix, iy, _ in cells))


def covered_table_cells(registry, obj_id, records=None) -> List[str]:
    """The names of the table-layer cells a standing block stands over: the
    cells under every cell that names it (label_cells), each once.  A block on
    top of another stands over the table cells under it.  ``records``:
    cell_records of this registry, when the caller has it already."""
    grid = getattr(registry, 'cell_grid', None)
    if grid is None:
        return []
    if records is None:
        records = cell_records(registry, grid)
    mine = []
    for b in cells_with(registry, obj_id):
        idx = grid.index_of_name(b.id)
        if idx is not None:
            mine.append(idx)
        mine.extend(getattr(b, 'cell_idx', None) or ())   # --grid-merge on: a boxel's cells
    # Each name once: a boxel can lie under several of these table cells.
    return list(dict.fromkeys(records[idx].id for idx in table_cells(mine) if idx in records))


def to_unknown_cells(env, boxels: List[BoxelData]) -> List[BoxelData]:
    """--grid-scope all: ``boxels`` with every hidden region (SHADOW of the
    lateral kind: the shadows and the part the first image misses) replaced
    by the unknown cells it shares volume with; each object's
    shadow_boxel_ids then names the cells it casts.  Interior regions (under
    a cover) stay as they are.  Without the whole grid, the list itself."""
    if not whole(env):
        return boxels
    hidden = [b for b in boxels if b.boxel_type == BoxelType.SHADOW
              and getattr(b, 'region_kind', 'lateral') == 'lateral']
    keep = [b for b in boxels if not any(b is h for h in hidden)]
    cells = env.uniform_grid_generator.unknown_cells(hidden)
    for b in keep:
        if b.boxel_type == BoxelType.OBJECT:
            b.shadow_boxel_ids = [c.id for c in cells
                                  if c.created_by_boxel_id == b.id]
    return keep + cells


def new_unknown_cells(env, registry, parts: List[BoxelData]) -> List[BoxelData]:
    """--grid-scope all: the shadow fragments just cast for one body, as the
    unknown cells they share volume with that are not unknown already (the
    fragments are carved against every existing region, so a cell they share
    with one is a sliver at most).  Without the whole grid, ``parts``."""
    if not whole(env):
        return parts
    cells = env.uniform_grid_generator.unknown_cells(parts)
    return [c for c in cells
            if registry.get_boxel(c.id) is None
            or registry.get_boxel(c.id).boxel_type != BoxelType.SHADOW]
