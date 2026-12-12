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

from sensing.perception import SENSE_MARGINAL_BLOCKED_FRACTION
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
# hidden), here of the cell's volume.
HIDDEN_SHARE = None


def configure_hidden_rule(rule) -> None:
    """--grid-hidden-rule: 'any' (default) or '5pct'."""
    global HIDDEN_SHARE
    r = str(rule if rule is not None else 'any').strip().lower()
    if r not in ('any', '5pct'):
        raise ValueError(f"--grid-hidden-rule must be any or 5pct, got {rule!r}")
    HIDDEN_SHARE = None if r == 'any' else SENSE_MARGINAL_BLOCKED_FRACTION


def configure(scope) -> None:
    """--grid-scope: 'free' (default), 'all' or 'cells'."""
    global SCOPE
    s = str(scope if scope is not None else 'free').strip().lower()
    if s not in ('free', 'all', 'cells'):
        raise ValueError(f"--grid-scope must be free, all or cells, got {scope!r}")
    SCOPE = s


# Hani 11 Dec 2026: --grid-merge on, the arm "voxels boxelized": the grid of
# cells only (SCOPE 'cells') with its cells merged and split the boxel way
# into boxels of whole cells, one unit everywhere ("whe cells are mergeed
# they become one cell. that is it"; world/cell_boxels.py).  Off (the
# default): nothing of the arm runs.
MERGE = False


def configure_merge(value) -> None:
    """--grid-merge: 'on' or 'off' (None: off)."""
    global MERGE
    v = str(value if value is not None else 'off').strip().lower()
    if v not in ('on', 'off'):
        raise ValueError(f"--grid-merge must be on or off, got {value!r}")
    MERGE = v == 'on'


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
    # Hani 11 Dec 2026: a boxel of the arm "voxels boxelized" is no grid
    # cell; a look cuts it as ours' look cuts a region ("also no no cell by
    # cell underneath the system").
    return (SCOPE in ('all', 'cells') and not MERGE
            and str(getattr(bd, 'id', '')).startswith(CELL_PREFIX))


def starts_unknown(bd) -> bool:
    """True for a hidden record that starts unknown when it is added again
    under a name it had before (the belief keeps the status of a name it
    knows, sensing/belief.py add_shadow): an unknown cell of the
    whole-workspace grid, and with --grid-merge on a hidden boxel, whose
    name the same cells always give."""
    return keeps_whole(bd) or (MERGE and str(getattr(bd, 'id', '')).startswith(CELL_PREFIX))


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
                 table_y_range: tuple = (-0.5, 0.5)):
        """
        Initialize the uniform grid.

        Args:
            table_surface_height: Z height of the table surface (lattice z-min).
            cell_size: Edge length of each cubic cell, in metres.
                Default 0.05 m matches roughly one cube footprint per cell.
            table_x_range: (min, max) X bounds of the lattice.
            table_y_range: (min, max) Y bounds of the lattice.

        Workspace volume matches FreeSpaceGenerator (free_space.py:47-48):
        ``[x_range × y_range × (table_z, table_z + 0.5)]`` so the two
        generators cover the same physical region — only the cell shape
        and count differ.
        """
        self.table_surface_height = table_surface_height
        self.cell_size = float(cell_size)
        self.ws_min = np.array(
            [table_x_range[0], table_y_range[0], table_surface_height]
        )
        self.ws_max = np.array(
            [table_x_range[1], table_y_range[1], table_surface_height + 0.5]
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

        Uses ``floor`` with a 1e-9 epsilon so FP imprecision in the
        division (e.g. 0.6 / 0.05 == 11.9999... which floors to 11
        instead of the intended 12) does not silently drop a full row
        of cells; a thin sliver at the upper edges may still go
        unmodelled when cell_size doesn't divide the workspace evenly,
        same as the octree generator's leaf-depth boundary.
        """
        cs = self.cell_size
        eps = 1e-9
        nx = max(int(np.floor((self.ws_max[0] - self.ws_min[0]) / cs + eps)), 1)
        ny = max(int(np.floor((self.ws_max[1] - self.ws_min[1]) / cs + eps)), 1)
        nz = max(int(np.floor((self.ws_max[2] - self.ws_min[2]) / cs + eps)), 1)
        self._shape = (nx, ny, nz)
        x_centres = self.ws_min[0] + cs / 2.0 + np.arange(nx) * cs
        y_centres = self.ws_min[1] + cs / 2.0 + np.arange(ny) * cs
        z_centres = self.ws_min[2] + cs / 2.0 + np.arange(nz) * cs
        cx, cy, cz = np.meshgrid(
            x_centres, y_centres, z_centres, indexing='ij'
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
            cell_min = centres - self._cell_extent
            cell_max = centres + self._cell_extent
            step = max(1, GENERATE_PAIRS // len(known_boxels))
            for i in range(0, len(centres), step):
                hi = cell_max[i:i + step, None, :]
                lo = cell_min[i:i + step, None, :]
                occupied[i:i + step] = (np.all(hi >= b_min[None], axis=2)
                                        & np.all(lo <= b_max[None], axis=2)).any(axis=1)

        for centre in centres[~occupied]:
            free_boxels.append(BoxelData.from_center_extent(
                centre, self._cell_extent,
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
        return lo, lo + self.cell_size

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
            cell_vol = float(self.cell_size) ** 3
            best = {idx: v for idx, v in best.items()
                    if hidden[idx] > HIDDEN_SHARE * cell_vol}
        table_z = float(self.ws_min[2])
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
        inside = bool(np.all(lo >= self.ws_min - 1e-9) and np.all(hi <= top + 1e-9))
        spans = []
        for a in range(3):
            n = self._shape[a]
            i0 = max(int(np.floor((lo[a] - self.ws_min[a]) / cs)) - 1, 0)
            i1 = min(int(np.floor((hi[a] - self.ws_min[a]) / cs)) + 1, n - 1)
            keep = []
            for i in range(i0, i1 + 1):
                c_lo = self.ws_min[a] + float(i) * cs     # cell_box's own arithmetic
                if c_lo + cs >= lo[a] and c_lo <= hi[a]:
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
    the blocks whose box meets the cell under generate()'s own test, the one
    that decides a cell is not free.  The free records are not touched (they
    are cut when the other runs cut them, world/reboxelize.py).  Without the
    grid of cells only, nothing."""
    if not cells_only(env):
        return
    if MERGE:
        # Hani 11 Dec 2026, --grid-merge on: the arm makes its free and
        # occupied boxels from the cells' labels (world/cell_boxels.py).
        from world import cell_boxels
        cell_boxels.label_boxels(env, registry, viz)
        return
    grid = env.uniform_grid_generator
    registry.cell_grid = grid          # the lattice, for the planner's place facts
    blocks = registry.get_boxels_by_type(BoxelType.OBJECT)
    free = {grid.index_at(b.center)
            for b in registry.get_boxels_by_type(BoxelType.FREE_SPACE)}
    unknown = {}
    for b in registry.get_boxels_by_type(BoxelType.SHADOW):
        idx = grid.index_of_name(b.id)
        if idx is not None:
            unknown[idx] = b
    old = {b.id: b for b in registry.get_boxels_by_type(BoxelType.OCCUPIED)}
    table_z = float(grid.ws_min[2])
    kept = set()
    for idx in grid.indices():
        if idx in free and idx not in unknown:
            continue
        lo, hi = grid.cell_box(idx)
        by = [str(b.id) for b in blocks
              if np.all(hi >= b.min_corner) and np.all(lo <= b.max_corner)]
        if idx in unknown:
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
            # --grid-merge on: the boxel that holds the cell under the centre.
            if b.id == name or (MERGE and at in record_cells(grid, b)):
                return b
    return cells[0]


def cell_records(registry, grid) -> Dict[Tuple[int, int, int], BoxelData]:
    """index -> the record of every cell the registry holds: an unknown or an
    occupied cell by its name, a free cell by its centre."""
    out: Dict[Tuple[int, int, int], BoxelData] = {}
    for b in registry.boxels.values():
        if MERGE:
            # --grid-merge on: a boxel under every cell it covers.
            for idx in record_cells(grid, b):
                out[idx] = b
            continue
        if b.boxel_type == BoxelType.FREE_SPACE:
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
    if MERGE:
        # --grid-merge on: a boxel that names the block can hold cells the
        # block does not stand in, so the cells are the ones its box meets
        # (label_cells' test; the full grid counts these only where the cell
        # names it, so not in a cell a free record holds).  A boxel can lie
        # under several of them: each name once.
        own = registry.get_boxel(str(obj_id))
        mine = grid.meets(own.min_corner, own.max_corner)[0] if own is not None else []
        return list(dict.fromkeys(records[idx].id for idx in table_cells(mine)
                                  if idx in records))
    mine = []
    for b in cells_with(registry, obj_id):
        idx = grid.index_of_name(b.id)
        if idx is not None:
            mine.append(idx)
    return [records[idx].id for idx in table_cells(mine) if idx in records]


# The facts that say what a cell is, that a body is known not to be there, or
# what putting a body there would hide.  None of them lets an action use the
# cell: a free cell that no other fact names is a cell no action can use.
CELL_OWN_FACTS = ('Boxel', 'is_free_space', 'on_surface', 'obj_at_boxel_KIF',
                  'placement_hides')


def without_unused_free_cells(init, free_ids) -> Tuple[list, int]:
    """(facts, cells left out): ``init`` without the facts of the free cells
    no action can use, for the grid of cells only.

    A free cell is used when a block may be put down on it (boxel_fits, and
    with it the placement facts) or a look is made from inside it
    (config_for_boxel of a look's configuration); to be safe, also when any
    fact that is not one of CELL_OWN_FACTS names it.  The last argument of
    place_covers does not count: it is a table cell a block would stand over,
    and the rule that reads it (cell_taken) needs no other fact of that cell.
    Every other free cell, most of them cells in the air, can be in no pick
    (nothing is at it), no place (nothing fits) and no look (no view from
    it), so the planner is not told it.  The grid, its labels and the window
    keep every cell.  What it saves: the kinematics stream is asked for every
    (block, cell) pair the planner knows, and at 5 cm nine cells in ten are
    of this kind.  What it takes away: a move to such a cell's configuration,
    which could only be a detour between two other moves."""
    free = set(free_ids)
    used = set()
    for fact in init:
        if fact[0] in CELL_OWN_FACTS:
            continue
        args = fact[1:-1] if fact[0] == 'place_covers' else fact[1:]
        for x in args:
            if isinstance(x, str) and x in free:
                used.add(x)
    unused = free - used
    kept, gone = [], set()
    for fact in init:
        if fact[0] in CELL_OWN_FACTS:
            hit = [x for x in fact[1:] if isinstance(x, str) and x in unused]
            if hit:
                gone.update(hit)
                continue
        kept.append(fact)
    if not gone:
        return init, 0
    return kept, len(gone)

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
    if MERGE and cells_only(env):
        # Hani 11 Dec 2026, --grid-merge on: the unknown cells grouped into
        # the arm's hidden boxels (world/cell_boxels.py).
        from world import cell_boxels
        cells = cell_boxels.hidden_boxels(env.uniform_grid_generator, hidden)
    else:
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
    if MERGE and cells_only(env):
        # Hani 11 Dec 2026, --grid-merge on: the new hidden boxels, of the
        # cells no hidden boxel holds yet; the ones there are never merged
        # again.
        from world import cell_boxels
        grid = env.uniform_grid_generator
        held = {idx for b in registry.get_boxels_by_type(BoxelType.SHADOW)
                for idx in record_cells(grid, b)}
        return cell_boxels.hidden_boxels(grid, parts, exclude=held)
    cells = env.uniform_grid_generator.unknown_cells(parts)
    return [c for c in cells
            if registry.get_boxel(c.id) is None
            or registry.get_boxel(c.id).boxel_type != BoxelType.SHADOW]


# ----------------------------------------------------------------------
# --grid-merge on (Hani 11 Dec 2026): the names and the cells of the arm's
# boxels (world/cell_boxels.py makes them).
# ----------------------------------------------------------------------
BOXEL_RANGE = '_to_'
FREE_PREFIX = 'free_'


def boxel_name(prefix, first, last) -> str:
    """The name of the boxel of the cells first..last, both included: one
    cell is named as the cell (cell_name); several after their index range,
    prefix + '<ix0>_<iy0>_<iz0>_to_<ix1>_<iy1>_<iz1>' (negative indices as
    cell_name writes them), CELL_PREFIX for an unknown or an occupied boxel,
    FREE_PREFIX for a free one, so the same cells always give the same name."""
    first, last = tuple(first), tuple(last)
    if first == last and prefix == CELL_PREFIX:
        return UniformGridGenerator.cell_name(first)
    n = len(CELL_PREFIX)
    return (prefix + UniformGridGenerator.cell_name(first)[n:] + BOXEL_RANGE
            + UniformGridGenerator.cell_name(last)[n:])


def boxel_range(name) -> Optional[Tuple[Tuple[int, int, int], Tuple[int, int, int]]]:
    """(first, last) of a name boxel_name gave after an index range; None for
    any other name, a cell's own name included (and index_of_name gives
    None for a range name)."""
    s = str(name or '')
    for prefix in (CELL_PREFIX, FREE_PREFIX):
        if s.startswith(prefix) and BOXEL_RANGE in s:
            a, b = s[len(prefix):].split(BOXEL_RANGE, 1)
            first = UniformGridGenerator.index_of_name(CELL_PREFIX + a)
            last = UniformGridGenerator.index_of_name(CELL_PREFIX + b)
            if first is not None and last is not None and len(first) == len(last) == 3:
                return first, last
    return None


def record_cells(grid, b) -> List[Tuple[int, int, int]]:
    """The lattice cells a record of a cell or a boxel covers: a free cell by
    its centre, an unknown or occupied cell by its name, and with
    --grid-merge on a boxel named after a range by its box (grid.cells_of:
    the cells it shares volume with, so a boxel a look has cut holds only
    the cells it still covers).  A block or a region that is no cell: none."""
    if b.boxel_type not in (BoxelType.FREE_SPACE, BoxelType.SHADOW, BoxelType.OCCUPIED):
        return []
    if MERGE and boxel_range(b.id) is not None:
        return grid.cells_of(np.asarray(b.min_corner, dtype=float),
                             np.asarray(b.max_corner, dtype=float))
    if b.boxel_type == BoxelType.FREE_SPACE:
        return [grid.index_at(b.center)]
    idx = grid.index_of_name(b.id)
    return [idx] if idx is not None else []


def boxel_counts(registry, grid) -> Dict[str, object]:
    """--grid-merge on: per kind, [boxels, cells they hold] (a plan call's
    console line and the run's record), and 'other': the hidden records
    that hold no cell of the lattice (a region under a cover)."""
    out: Dict[str, object] = {'free': [0, 0], 'unknown': [0, 0],
                              'occupied': [0, 0], 'other': 0}
    kind = {BoxelType.FREE_SPACE: 'free', BoxelType.SHADOW: 'unknown',
            BoxelType.OCCUPIED: 'occupied'}
    for b in registry.boxels.values():
        k = kind.get(b.boxel_type)
        if k is None:
            continue
        n = len(record_cells(grid, b))
        if n == 0:
            out['other'] += 1
            continue
        out[k][0] += 1
        out[k][1] += n
    return out
