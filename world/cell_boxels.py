"""
--grid-merge on (Hani, 11 Dec 2026): the arm "voxels boxelized".

The grid of cells only (--grid-scope cells, world/uniform_grid.py) labels
every cell of its lattice; this module groups the cells the boxel way into
boxels of whole cells, and the registry holds the boxels with no cell under
them ("whe cells are mergeed they become one cell. that is it").  A boxel is
one unit everywhere: the belief, the planner's facts (the full grid's domain
and fact builders), the look, the strikes, the window and the page, as a
boxel of ours.

The key of a cell, what two cells must share to be in one boxel:
  * a free cell: free;
  * an occupied cell (seen, a block or part of one in it): the set of blocks
    in it ("just occupied but we group based on which object they belong
    to"; there is no bounding boxel);
  * an unknown cell: the set of blocks whose shadow it lies in, empty for a
    cell only the first image's edge leaves unseen ("or blocks"; "if just
    unseen but not shaodw can also merge on convextix"), and nothing else
    ("if it is hidden that it is hidden, we wouldnt know that an object is
    in it").

The grouping is ours' boxelization on the lattice (boxelize): the whole
lattice is one node ("we do still start from the whole workspace and slit by
8 if not boxel homo enough"); a node whose cells do not all have one key is
halved on every axis of two cells or more, at a cell boundary, so a cell is
never split; a node of one unknown key whose x or y side is longer than
ours' hidden merge limit is halved there too (as world/free_space.split_mixed
does with max_side); then the nodes of one key are merged by the table's
merger (world/cell_merger.merge_free_space_cells), the unknown ones up to the
limit (sensing/arm_eye.HIDDEN_MAX_SIDE_M, read at every making: "whatevr its
value is it need be the same for all boxel baslines during eval").  The
octrees of free_space.py halve lengths; this one halves cell counts, so that
every boxel is made of whole cells.

Where boxels are made, where ours makes them: the hidden ones at the first
image (uniform_grid.to_unknown_cells) and from the fragments a newly
registered block casts (uniform_grid.new_unknown_cells), never merged again
after that; the free and the occupied ones wherever the cells are labelled
(uniform_grid.label_cells: the first image, every cut of the free space and
every plan call).  The hidden cells are grouped apart from the others, which
gives the same boxels as grouping all cells at once: a node that holds a
cell of one kind is mixed either way exactly when it holds a cell of another
key.

Names (uniform_grid.boxel_name): a boxel of one cell is the cell's own
record (an unknown or occupied cell: cell_name; a free cell: its free_NNN);
a boxel of several cells is named after its index range, so that the same
cells always give the same name.
"""

import contextlib
import io
from collections import deque
from itertools import product
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from sensing import arm_eye
from world import uniform_grid
from world.boxel_data import BoxelData, BoxelType
from world.cell_merger import merge_free_space_cells

Index = Tuple[int, int, int]
FREE = ('free',)


def _cells(lo: Index, hi: Index) -> Iterable[Index]:
    """The cells of the index box [lo, hi), in lattice order."""
    return product(range(lo[0], hi[0]), range(lo[1], hi[1]), range(lo[2], hi[2]))


def _one_key(keys, lo: Index, hi: Index) -> Tuple[bool, Optional[tuple]]:
    """(True, key) when every cell of [lo, hi) has one key, else (False,
    None).  A cell with no key (not one of this making) counts as a key of
    its own, None."""
    cells = iter(_cells(lo, hi))
    key = keys.get(next(cells))
    for idx in cells:
        if keys.get(idx) != key:
            return False, None
    return True, key


def _corners(grid, lo: Index, hi: Index):
    """(last cell, low corner, high corner) of the index box [lo, hi)."""
    last = tuple(h - 1 for h in hi)
    return last, grid.cell_box(lo)[0], grid.cell_box(last)[1]


def boxelize(shape: Sequence[int], keys: Dict[Index, tuple], cell_size: float,
             limit: Optional[float] = None) -> List[Tuple[tuple, Index, Index]]:
    """The boxels of a lattice of ``shape`` cells whose cells carry ``keys``
    (index -> key; a cell with no key is in no boxel), as (key, lo, hi) index
    boxes, hi not included.  ``limit``: the longest x and y side of an
    unknown boxel (key[0] == 'unknown') in metres, or None.  Breadth first
    from the whole lattice; then the merger, the leaves of one key with each
    other, the keys in the order their first leaf was reached."""
    cs = float(cell_size)
    leaves: List[Tuple[tuple, Index, Index]] = []
    todo = deque([((0, 0, 0), tuple(int(n) for n in shape))])
    while todo:
        lo, hi = todo.popleft()
        n = [hi[a] - lo[a] for a in range(3)]
        same, key = _one_key(keys, lo, hi)
        if same and key is None:
            continue                                    # no cell of this making
        if not same:
            halve = [n[a] >= 2 for a in range(3)]       # split by 8, never a cell
        elif limit is not None and key[0] == 'unknown':
            # ours' hidden regions: no x or y side over the limit
            halve = [n[a] >= 2 and n[a] * cs > limit + 1e-9 for a in (0, 1)] + [False]
        else:
            halve = [False, False, False]
        if not any(halve):
            leaves.append((key, lo, hi))
            continue
        spans = [((lo[a], lo[a] + n[a] // 2), (lo[a] + n[a] // 2, hi[a])) if halve[a]
                 else ((lo[a], hi[a]),) for a in range(3)]
        for (x0, x1), (y0, y1), (z0, z1) in product(*spans):
            todo.append(((x0, y0, z0), (x1, y1, z1)))
    groups: Dict[tuple, List[Tuple[Index, Index]]] = {}
    for key, lo, hi in leaves:
        groups.setdefault(key, []).append((lo, hi))
    out: List[Tuple[tuple, Index, Index]] = []
    for key, boxes in groups.items():                  # the keys in the order they came
        parts = [BoxelData(boxel_type=BoxelType.FREE_SPACE,
                           min_corner=np.asarray(lo, dtype=float) * cs,
                           max_corner=np.asarray(hi, dtype=float) * cs)
                 for lo, hi in boxes]
        side = limit if key[0] == 'unknown' else None
        with contextlib.redirect_stdout(io.StringIO()):   # the merger's pass lines
            merged = merge_free_space_cells(parts, max_side=side)
        for m in merged:
            out.append((key,
                        tuple(int(round(float(v) / cs)) for v in m.min_corner),
                        tuple(int(round(float(v) / cs)) for v in m.max_corner)))
    return out


def _most_volume(regions, lo, hi):
    """The region that shares the most volume with the box [lo, hi], the
    first of the given order on a tie (unknown_cells' rule for a cell)."""
    best, best_vol = None, -1.0
    for r in regions:
        rlo = np.asarray(r.min_corner, dtype=float)
        rhi = np.asarray(r.max_corner, dtype=float)
        vol = float(np.prod(np.clip(np.minimum(rhi, hi) - np.maximum(rlo, lo), 0.0, None)))
        if vol > best_vol:
            best, best_vol = r, vol
    return best


def hidden_boxels(grid, regions: List[BoxelData],
                  exclude: Iterable[Index] = ()) -> List[BoxelData]:
    """``regions`` (the shadows and the part the first image misses, or the
    fragments a block casts) as the arm's unknown boxels.  A cell of the
    lattice that shares volume with a region (grid.cells_of, the test of the
    full grid's unknown_cells) is unknown, keyed by the blocks whose shadow
    it lies in; a cell in ``exclude`` (one a hidden boxel holds already) is
    left out.  Each boxel is a SHADOW record CELL_INSET smaller than its
    cells (so the free cells beside it stay free, as beside the full grid's
    unknown cells), named by uniform_grid.boxel_name, with the caster of the
    region that shares the most volume with it, on the table when it holds
    a cell of the table layer."""
    skip = set(exclude)
    casters: Dict[Index, set] = {}
    for r in regions:
        by = r.created_by_boxel_id or r.created_by_object
        for idx in grid.cells_of(np.asarray(r.min_corner, dtype=float),
                                 np.asarray(r.max_corner, dtype=float)):
            if idx in skip:
                continue
            mine = casters.setdefault(idx, set())
            if by:
                mine.add(str(by))
    keys = {idx: ('unknown', frozenset(s)) for idx, s in casters.items()}
    table_z = float(grid.ws_min[2])
    out: List[BoxelData] = []
    for _key, lo, hi in boxelize(grid._shape, keys, grid.cell_size,
                                 limit=arm_eye.HIDDEN_MAX_SIDE_M):
        last, blo, bhi = _corners(grid, lo, hi)
        src = _most_volume(regions, blo, bhi)
        out.append(BoxelData(
            id=uniform_grid.boxel_name(uniform_grid.CELL_PREFIX, lo, last),
            boxel_type=BoxelType.SHADOW,
            min_corner=blo + uniform_grid.CELL_INSET,
            max_corner=bhi - uniform_grid.CELL_INSET,
            created_by_boxel_id=src.created_by_boxel_id,
            created_by_object=src.created_by_object,
            on_surface='table' if lo[2] == 0 else None,
            surface_z=table_z))
    return out


def label_boxels(env, registry, viz=None) -> None:
    """uniform_grid.label_cells with --grid-merge on: the free and the
    occupied boxels made again from the cells' labels.  A cell a hidden
    boxel holds is unknown; a cell a free record holds is free (the free
    records are cut when the other runs cut them, world/reboxelize.py);
    every other cell of the lattice is occupied, keyed by the blocks whose
    box meets it (label_cells' own test, generate()'s), but a seen cell with
    no block in it is free without a free record too: a cell that only
    touches a hidden boxel a look has cut (generate() counts the touch) and
    that no hidden region that is no boxel lies in.  The hidden boxels stay
    as they are (never merged again) and name the blocks that stand in
    their cells (occupied_by: the window's label, cells_with, handle_cell),
    as an unknown cell of the full grid does.  A boxel the registry holds
    under its name keeps its record (a free boxel of one cell: the cell's
    own record); a free or occupied record no boxel keeps leaves the
    registry; the new ones are added and drawn."""
    grid = env.uniform_grid_generator
    registry.cell_grid = grid          # the lattice, for the planner's place facts
    blocks = registry.get_boxels_by_type(BoxelType.OBJECT)
    rank = {str(b.id): i for i, b in enumerate(blocks)}

    def blocks_in(idx):
        lo, hi = grid.cell_box(idx)
        return [str(b.id) for b in blocks
                if np.all(hi >= b.min_corner) and np.all(lo <= b.max_corner)]

    hidden = set()
    other_hidden = set()               # the cells a hidden region that is no boxel lies in
    for b in registry.get_boxels_by_type(BoxelType.SHADOW):
        cells = uniform_grid.record_cells(grid, b)
        if not cells:
            other_hidden.update(grid.cells_of(b.min_corner, b.max_corner))
            continue                   # a region that is no boxel (under a cover)
        hidden.update(cells)
        by = sorted({x for idx in cells for x in blocks_in(idx)}, key=rank.get)
        if b.occupied_by != by:
            b.occupied_by = by
            if viz is not None:        # the window's label names the blocks
                viz.draw_boxel_data(b)
    old_free = {b.id: b for b in registry.get_boxels_by_type(BoxelType.FREE_SPACE)}
    old_occ = {b.id: b for b in registry.get_boxels_by_type(BoxelType.OCCUPIED)}
    free_of: Dict[Index, BoxelData] = {}
    for b in old_free.values():
        for idx in uniform_grid.record_cells(grid, b):
            free_of[idx] = b
    keys: Dict[Index, tuple] = {}
    for idx in grid.indices():
        if idx in hidden:
            continue
        if idx in free_of:
            keys[idx] = FREE
            continue
        # A seen cell with no block in it is free without a free record too:
        # one that only touches a hidden boxel a look has cut.  A cell a
        # hidden region that is no boxel lies in is not seen.
        by = blocks_in(idx)
        keys[idx] = (('occupied', frozenset(by)) if by or idx in other_hidden
                     else FREE)
    table_z = float(grid.ws_min[2])
    kept = set()
    new_free: List[BoxelData] = []
    new: List[BoxelData] = []
    for key, lo, hi in boxelize(grid._shape, keys, grid.cell_size):
        last, blo, bhi = _corners(grid, lo, hi)
        if key == FREE:
            own = free_of.get(lo)              # none: a seen cell beside a cut
            if lo == last and own is not None and uniform_grid.boxel_range(own.id) is None:
                kept.add(own.id)               # one cell: its own record
                continue
            name = ('' if lo == last          # one cell out of a bigger boxel: a new record
                    else uniform_grid.boxel_name(uniform_grid.FREE_PREFIX, lo, last))
            if name in old_free:
                kept.add(name)
                continue
            bd = BoxelData(id=name, boxel_type=BoxelType.FREE_SPACE,
                           min_corner=blo, max_corner=bhi)
            new_free.append(bd)
            new.append(bd)
            continue
        name = uniform_grid.boxel_name(uniform_grid.CELL_PREFIX, lo, last)
        by = sorted(key[1], key=rank.get)
        bd = old_occ.get(name)
        if bd is not None:
            kept.add(name)
            if bd.occupied_by != by:
                bd.occupied_by = by
                if viz is not None:
                    viz.draw_boxel_data(bd)
            continue
        if registry.get_boxel(name) is not None:
            continue                   # a hidden boxel's name: it keeps it
        new.append(BoxelData(
            id=name, boxel_type=BoxelType.OCCUPIED, min_corner=blo, max_corner=bhi,
            occupied_by=by, on_surface='table' if lo[2] == 0 else None,
            surface_z=table_z))
    for name in list(old_free) + list(old_occ):
        if name not in kept:
            registry.remove_boxel(name)
            if viz is not None:
                viz.remove_boxel_viz(name)
    if new_free:
        env.annotate_free_space_surface(new_free)     # ours' and the full grid's rule
    for bd in new:
        registry.add_boxel(bd)
        if viz is not None:
            viz.draw_boxel_data(bd)
