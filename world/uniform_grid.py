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
SCOPE = 'free'
CELL_PREFIX = 'cell_'
# A region counts in a cell when they share more than this on every axis
# (ShadowCalculator's AABB_OVERLAP_EPS: touching faces and FP slivers do not).
CELL_OVERLAP_EPS = 1e-3
# Unknown cells go in this much smaller on every side, so the free cells next
# to them (which only touch them) stay free under generate()'s inclusive test
# (the same 1e-6 m as sensing/arm_eye.merge_cells).
CELL_INSET = 1e-6


def configure(scope) -> None:
    """--grid-scope: 'free' (default) or 'all'."""
    global SCOPE
    s = str(scope if scope is not None else 'free').strip().lower()
    if s not in ('free', 'all'):
        raise ValueError(f"--grid-scope must be free or all, got {scope!r}")
    SCOPE = s


def whole(env) -> bool:
    """True when this run's grid covers the whole workspace."""
    return SCOPE == 'all' and bool(getattr(env, 'use_uniform_grid', False))


def keeps_whole(bd) -> bool:
    """True for an unknown cell of the whole-workspace grid: a look that sees
    only part of it does not cut it (the grid has no part cells); it stays
    the whole cell, unknown, until one look sees all of it."""
    return SCOPE == 'all' and str(getattr(bd, 'id', '')).startswith(CELL_PREFIX)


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
        known_bounds = [(b.min_corner, b.max_corner) for b in known_boxels]

        for centre in self._cell_centres:
            cell_min = centre - self._cell_extent
            cell_max = centre + self._cell_extent

            # Same AABB-AABB overlap test as the octree generator
            # (free_space.py:91-94): inclusive boundaries.  Cells that
            # exactly touch a known_boxel face are rejected — that
            # matches the octree's "is_mixed" branch and keeps free
            # cells strictly outside obstacles.
            occupied = False
            for b_min, b_max in known_bounds:
                if (np.all(cell_max >= b_min)
                        and np.all(cell_min <= b_max)):
                    occupied = True
                    break

            if not occupied:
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
        """Indices of the cells a box shares volume with (above the table)."""
        (x0, x1), (y0, y1), (z0, z1) = self._index_span(lo, hi)
        z0 = max(z0, 0)
        return [(ix, iy, iz) for ix in range(x0, x1)
                for iy in range(y0, y1) for iz in range(z0, z1)]

    def unknown_cells(self, regions: List[BoxelData]) -> List[BoxelData]:
        """The hidden regions as whole lattice cells: one SHADOW boxel per
        cell that shares volume with any region, the whole cell (CELL_INSET
        smaller), named cell_name.  Its caster is the region's that shares
        the most volume with it (none for a region nothing casts: the part
        the first image misses).  In lattice order."""
        best: Dict[Tuple[int, int, int], Tuple[float, BoxelData]] = {}
        for r in regions:
            rlo = np.asarray(r.min_corner, dtype=float)
            rhi = np.asarray(r.max_corner, dtype=float)
            for idx in self.cells_of(rlo, rhi):
                clo, chi = self.cell_box(idx)
                vol = float(np.prod(np.clip(np.minimum(rhi, chi)
                                            - np.maximum(rlo, clo), 0.0, None)))
                if idx not in best or vol > best[idx][0]:
                    best[idx] = (vol, r)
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
