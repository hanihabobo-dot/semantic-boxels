"""
voxbox.py: the arm voxbox (Hani, 12 Dec 2026), --grid-merge on.

His words: "we feed the planer a boxelized version of the setup vs a uniform
one at same minimum res. and we do the same after every look. that is it";
"make the apprach blind to whther its working with voxels or boxels. it
should behave in the same way and the code edits are minimal"; and the merge
rule of his email: "for each 'space' fluent, merge it with a neighbour if both
have the same type and the merged region is convex".

Both arms run the full grid's code.  Its cells are the truth: every label,
every look and every action works on them (world/uniform_grid.py).  The
planner and the executor read the plan's places through regions(): without
--grid-merge on that is the registry itself; with it, the same cells merged.
That is the only difference between the two arms.

A cell's type is its kind (unknown, occupied, free) and "by whom" (Hani 12
Dec: "unknow can emmit by whom. that stay, and occupied can also emit be
whom"; "correct"): the blocks that stand in it and, for an unknown cell, what
hides it.  An unknown cell the look gave up on (three blocked looks; the
planner is told it is known empty) does not merge with one it did not, so the
planner is told the same of every cell of a boxel.  Neighbours of one type
merge while the merged region stays a box: from the first cell not yet in a
boxel (lattice order), a box grows along x while the next cell has its type,
then along y while the whole row has it, then along z while the whole slab
has it.  No split step, no size limit.

Right before every plan call (at the start, and after every look and action)
all cells are merged again from scratch (Hani 12 Dec: "just as a look
action, which should be the same one in both baselines, calls replan it also
reboxelize before sending the info to the planner").  The cells change only
through what the actions find, as in the full grid; the merge always runs in
lattice order, so the same labels give the same boxels.  A boxel of one cell
is that cell's own record; a bigger one is named after its first and last
cell.
"""

import time
from typing import Dict, Iterable, List, Optional, Tuple

from world import uniform_grid
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType

ON = False
BOX_PREFIX = 'box_'
_KIND = {'free': BoxelType.FREE_SPACE, 'occupied': BoxelType.OCCUPIED,
         'unknown': BoxelType.SHADOW}
# Hani 13 Dec 2026, the merge timer (measurement only): the seconds each merge
# took, one per plan call (regions()).  The run's summary sums them beside the
# planner time, which leaves them out (console/run_logger.py,
# total_merge_time_s).  Emptied by configure(), once per run.
MERGE_TIMES: List[float] = []


def configure(value) -> None:
    """--grid-merge: 'on' or 'off' (None: off)."""
    global ON
    v = str(value if value is not None else 'off').strip().lower()
    if v not in ('on', 'off'):
        raise ValueError(f"--grid-merge must be on or off, got {value!r}")
    ON = v == 'on'
    MERGE_TIMES.clear()


def cell_type(rec, known_empty) -> tuple:
    """The type a cell merges by: its kind and by whom (module docstring)."""
    if rec.boxel_type == BoxelType.FREE_SPACE:
        return ('free',)
    blocks = frozenset(str(b) for b in rec.occupied_by)
    if rec.boxel_type == BoxelType.OCCUPIED:
        return ('occupied', blocks)
    hiders = getattr(rec, 'occluders', None)
    if hiders is None:
        hiders = [x for x in (rec.created_by_object,) if x]
    return ('unknown', blocks, frozenset(str(x) for x in hiders), rec.id in known_empty)


def grow(types: Dict[Tuple[int, int, int], tuple], cells: Iterable) -> List[tuple]:
    """Boxes of one type over ``cells`` (module docstring): one
    (first, last, type) per box, first and last its corner cells."""
    left = set(cells)
    out = []
    for idx in sorted(left):
        if idx not in left:
            continue
        t = types[idx]
        lo, hi = list(idx), list(idx)

        def fits(axis):
            span = [range(lo[a], hi[a] + 1) for a in range(3)]
            span[axis] = [hi[axis] + 1]
            return all((x, y, z) in left and types[(x, y, z)] == t
                       for x in span[0] for y in span[1] for z in span[2])

        for axis in range(3):
            while fits(axis):
                hi[axis] += 1
        out.append((tuple(lo), tuple(hi), t))
        left.difference_update(cells_in(out[-1]))
    return out


def cells_in(box) -> List[Tuple[int, int, int]]:
    """The lattice cells of a box (first, last, type), in lattice order."""
    (x0, y0, z0), (x1, y1, z1) = box[0], box[1]
    return [(x, y, z) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1)
            for z in range(z0, z1 + 1)]


def boxels(registry, grid, known_empty=()) -> Tuple[List[tuple], Dict]:
    """(this plan call's boxes, the cell records: uniform_grid.cell_records):
    every cell merged again from scratch (module docstring)."""
    records = uniform_grid.cell_records(registry, grid)
    known = set(known_empty or ())
    types = {idx: cell_type(rec, known) for idx, rec in records.items()}
    return grow(types, types), records


def regions(registry, grid, known_empty=()):
    """The registry the planner and the executor read the plan's places from:
    without --grid-merge on the registry itself; with it a registry of the
    same records with the cells replaced by the boxels (boxels())."""
    if not ON:
        return registry
    t0 = time.perf_counter()                 # the merge timer (MERGE_TIMES)
    boxes, records = boxels(registry, grid, known_empty)
    out = BoxelRegistry()
    out.cell_grid = grid
    cell_ids = {id(r) for r in records.values()}
    for b in registry.boxels.values():
        if id(b) not in cell_ids:
            out.boxels[b.id] = b          # the blocks and every record that is no cell
    table_z = float(grid.ws_min[2])
    for box in boxes:
        first, last, t = box
        if first == last:
            rec = records[first]
            out.boxels[rec.id] = rec      # a boxel of one cell: the cell itself
            continue
        lo, _ = grid.cell_box(first)
        _, hi = grid.cell_box(last)
        inset = uniform_grid.CELL_INSET if t[0] == 'unknown' else 0.0
        ref = records[first]
        name = BOX_PREFIX + '_'.join(str(i) for i in first) + '_to_' + '_'.join(str(i) for i in last)
        bd = BoxelData(id=name, boxel_type=_KIND[t[0]],
                       min_corner=lo + inset, max_corner=hi - inset,
                       occupied_by=list(ref.occupied_by),
                       created_by_object=ref.created_by_object,
                       created_by_boxel_id=ref.created_by_boxel_id,
                       on_surface='table' if first[2] == 0 else None,
                       surface_z=table_z)
        if getattr(ref, 'occluders', None) is not None:
            bd.occluders = list(ref.occluders)
        bd.cell_idx = cells_in(box)
        bd.cells = [records[c].id for c in bd.cell_idx]
        out.boxels[name] = bd
    MERGE_TIMES.append(time.perf_counter() - t0)
    return out


def cells_of(regs, name) -> List[str]:
    """The cells a region of ``regs`` holds: a boxel's cells; a cell, or a
    name that is no region (a block in a pose look), gives itself."""
    b = regs.get_boxel(str(name)) if regs is not None else None
    cs = getattr(b, 'cells', None) if b is not None else None
    return list(cs) if cs else [str(name)]


def names(regs, cell_names) -> list:
    """The region names for a list of cell names (the known-empty unknown
    cells): every region all of whose cells are in it.  Without --grid-merge
    on, the list itself."""
    if not ON:
        return cell_names
    s = set(cell_names or ())
    return [b.id for b in regs.boxels.values()
            if all(c in s for c in cells_of(regs, b.id))]


def counts(regs) -> Dict[str, List[int]]:
    """Per kind, [regions, cells they hold]: a plan call's console line and
    the run's record (the fluent table)."""
    out = {'free': [0, 0], 'unknown': [0, 0], 'occupied': [0, 0]}
    kind = {v: k for k, v in _KIND.items()}
    for b in regs.boxels.values():
        k = kind.get(b.boxel_type)
        if k is None or (k == 'unknown' and getattr(b, 'region_kind', 'lateral') != 'lateral'):
            continue
        out[k][0] += 1
        out[k][1] += len(getattr(b, 'cell_idx', None) or [None])
    return out


def draw(viz, regs, registry, show_free: bool = False) -> None:
    """--grid-merge on: the window shows the places the planner got.  Every
    cell or boxel drawn before goes; the blocks stay."""
    if viz is None or not ON:
        return
    drawn = getattr(viz, '_voxbox_drawn', set())
    gone = drawn | {b.id for b in registry.boxels.values()
                    if b.boxel_type != BoxelType.OBJECT}
    for bid in gone:
        if viz.tracks_boxel(bid):
            viz.remove_boxel_viz(bid)
    now = set()
    for b in regs.boxels.values():
        if b.boxel_type == BoxelType.OBJECT:
            continue
        if b.boxel_type == BoxelType.FREE_SPACE and not show_free:
            continue
        viz.draw_boxel_data(b)
        now.add(b.id)
    viz._voxbox_drawn = now
