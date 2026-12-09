"""--hidden-min-side-mode grow (Hani, 2026-12-09): a hidden region with a side
under the run's minimum is not dropped but made bigger.

"if a shadow region is smaller than that limit we don't delete but over
estimate it up to our resolution, meaning we give it a bigger boxel and
possibly also merge that."

A small region becomes the lattice columns it shares volume with: squares of
the minimum's side on x and y, on the lattice grid + bounding boxels uses
(the safe window's corner), as high as what they hold.  The last column
before the window's high edge takes the strip that is left there, so a region
in the window grows into the free seen space of the window and never past its
edge (Hani: "take from the free visible space").  Whatever another
hidden region holds inside such a column joins the column, so every table
point stays in at most one hidden region (audit #68's rule,
world/boxel_env.py); a remainder that is small in its turn becomes columns
too.  No hidden volume is lost.  A column is cast by the block whose regions
fill most of it (none: the part the first image misses), and the regions of
one block are merged with the merger of world/cell_merger.py.  A column can
hold a seen block, as a cell of the whole grid can (world/uniform_grid.py).

The minimum holds for the whole episode (Hani's brief of 9 Dec, cc_samesize):
  - first observation: grow_small (world_setup.first_observation);
  - a look that saw a part of a region empty: hold_min_side, the cut is no
    smaller than the minimum (execution._shrink_shadow_fragment), so a region
    at the minimum goes only when one image shows all of it, as a cell of the
    whole grid does (uniform_grid.keeps_whole);
  - a body registered later casts its regions: grow_new, the same columns
    over the regions the registry holds (execution.register_new_detections
    and _register_discovered_bodies, beside uniform_grid.new_unknown_cells).
check() is what the loop prints before each planner call.
"""
from typing import Dict, List, Optional, Tuple

import numpy as np

from console.run_logger import provenance
from sensing import arm_eye
from world import shadow_calculator
from world import uniform_grid
from world.boxel_data import BoxelData, BoxelType

# A region counts in a column when they share more than this on x and on y
# (uniform_grid.CELL_OVERLAP_EPS: touching faces and FP slivers do not).
COLUMN_OVERLAP_EPS = 1e-3
ON_SURFACE_TOL = 0.01


class _Columns:
    """The lattice on x and y: squares of ``side`` from the window's low
    corner; the last one inside the window ends at the window's high edge
    (wider by the strip the squares leave there).  Past the window, on either
    side, the squares go on, for a region that lies out there already."""

    def __init__(self, low, high, side):
        self.low = np.asarray(low, dtype=float)[:2]
        self.side = float(side)
        self.n = [max(int(np.floor((float(high[a]) - self.low[a]) / self.side + 1e-9)), 1)
                  for a in range(2)]
        # A window under one square: the square stands.
        self.high = np.array([max(float(high[a]), self.low[a] + self.n[a] * self.side)
                              for a in range(2)])

    def edge(self, a, i) -> float:
        """Low edge of column ``i`` on axis ``a``."""
        if i < self.n[a]:
            return float(self.low[a] + i * self.side)
        return float(self.high[a] + (i - self.n[a]) * self.side)

    def index(self, a, p) -> int:
        """The column on axis ``a`` that holds the coordinate ``p``."""
        if p < self.high[a]:
            return min(int(np.floor((p - self.low[a]) / self.side)), self.n[a] - 1)
        return self.n[a] + int(np.floor((p - self.high[a]) / self.side))

    def box(self, idx) -> Tuple[np.ndarray, np.ndarray]:
        """Low and high corner (x and y) of the column ``idx``."""
        return (np.array([self.edge(a, idx[a]) for a in range(2)]),
                np.array([self.edge(a, idx[a] + 1) for a in range(2)]))

    def of(self, lo, hi) -> List[Tuple[int, int]]:
        """The columns a box shares more than COLUMN_OVERLAP_EPS with on x and
        y (one at least: a box thinner than that is in the column of its low
        side)."""
        spans = []
        for a in range(2):
            i = self.index(a, float(lo[a]) + COLUMN_OVERLAP_EPS)
            span = [i]
            while self.edge(a, i + 1) < float(hi[a]) - COLUMN_OVERLAP_EPS:
                i += 1
                span.append(i)
            spans.append(span)
        return [(ix, iy) for ix in spans[0] for iy in spans[1]]


def _shared(lo, hi, c_lo, c_hi) -> float:
    """Volume of the box inside the column [c_lo, c_hi] (x and y)."""
    xy = np.clip(np.minimum(hi[:2], c_hi) - np.maximum(lo[:2], c_lo), 0.0, None)
    return float(xy[0] * xy[1] * (hi[2] - lo[2]))


def _volume(boxes) -> float:
    return float(sum(np.prod(np.asarray(hi, dtype=float) - np.asarray(lo, dtype=float))
                     for lo, hi in boxes))


def _common(lo, hi, o_lo, o_hi) -> float:
    """Volume two boxes share."""
    return float(np.prod(np.clip(np.minimum(hi, o_hi) - np.maximum(lo, o_lo), 0.0, None)))


def lost_volume(before, after) -> float:
    """Volume of the boxes ``before`` that no box of ``after`` holds
    (``after``: boxes that share no volume with each other)."""
    return float(sum(max(_volume([(lo, hi)]) - sum(_common(lo, hi, a, b) for a, b in after), 0.0)
                     for lo, hi in before))


def _lateral(boxels) -> List[BoxelData]:
    return [b for b in boxels if b.boxel_type == BoxelType.SHADOW
            and getattr(b, 'region_kind', 'lateral') == 'lateral']


def _corners(boxels) -> list:
    return [(np.array(b.min_corner, dtype=float), np.array(b.max_corner, dtype=float))
            for b in boxels]


def active(env) -> bool:
    """True when this run grows small hidden regions: --hidden-min-side-mm in
    mode grow, and not the whole grid, whose cells are whole already."""
    return (shadow_calculator.HIDDEN_MIN_SIDE_M is not None
            and shadow_calculator.HIDDEN_MIN_SIDE_MODE == 'grow'
            and not uniform_grid.whole(env))


def _to_columns(hidden: List[BoxelData], cols: '_Columns', side: float, axes: int
                ) -> Optional[tuple]:
    """The grow rule on the lateral regions ``hidden``: None when none is
    small, else (what is left of the big regions as (low, high, region), the
    columns as index -> [z low, z high, {caster: volume}], one region per
    caster)."""
    def small(lo, hi) -> bool:
        return bool(np.any((hi - lo)[:axes] < side - 1e-9))

    big, todo = [], []
    for h in hidden:
        lo = np.asarray(h.min_corner, dtype=float)
        hi = np.asarray(h.max_corner, dtype=float)
        (todo if small(lo, hi) else big).append((lo, hi, h))
    if not todo:
        return None

    # column -> [z low, z high, {caster: volume}]; casters by their block's id
    columns: Dict[Tuple[int, int], list] = {}
    sources: Dict[object, BoxelData] = {}

    def give(idx, lo, hi, src) -> None:
        vol = _shared(lo, hi, *cols.box(idx))
        col = columns.setdefault(idx, [float(lo[2]), float(hi[2]), {}])
        col[0], col[1] = min(col[0], float(lo[2])), max(col[1], float(hi[2]))
        col[2][src.created_by_boxel_id] = col[2].get(src.created_by_boxel_id, 0.0) + vol
        sources.setdefault(src.created_by_boxel_id, src)

    while todo:
        fresh = set()
        for lo, hi, src in todo:
            for idx in cols.of(lo, hi):
                if idx not in columns:
                    fresh.add(idx)
                give(idx, lo, hi, src)
        todo, rest = [], []
        for lo, hi, src in big:
            parts = [(lo, hi)]
            for idx in sorted(fresh):
                c_lo, c_hi = cols.box(idx)
                if _shared(lo, hi, c_lo, c_hi) <= 0.0:
                    continue
                if idx in cols.of(lo, hi):
                    give(idx, lo, hi, src)
                parts = [q for a, b in parts for q in arm_eye.box_minus(
                    a, b, np.append(c_lo, lo[2] - 1.0), np.append(c_hi, hi[2] + 1.0))]
            for a, b in parts:
                (todo if small(a, b) else rest).append((a, b, src))
        big = rest
    return big, columns, sources


def grow_small(boxels: List[BoxelData], side: float, low, high, axes: int = 2
               ) -> List[BoxelData]:
    """``boxels`` with every lateral hidden region that has a side under
    ``side`` (x and y; the height too when ``axes`` is 3) replaced by the
    lattice columns it shares volume with, and the hidden regions renamed
    (shadow_of_<block>[__NN], unseen_NNN).  ``low`` and ``high``: the window's
    corners on x and y.  Interior regions stay."""
    hidden = _lateral(boxels)
    keep = [b for b in boxels if not any(b is h for h in hidden)]
    cols = _Columns(low, high, side)
    grown = _to_columns(hidden, cols, side, axes)
    if grown is None:
        return boxels
    big, columns, sources = grown

    # The regions of each caster: what is left of its big regions, and the
    # columns it fills most of (a tie: the caster met first), merged.
    by_caster: Dict[object, list] = {}
    for h in hidden:
        by_caster.setdefault(h.created_by_boxel_id, [])
        sources.setdefault(h.created_by_boxel_id, h)
    for lo, hi, src in big:
        by_caster[src.created_by_boxel_id].append((lo, hi))
    for idx in sorted(columns):
        z_lo, z_hi, vols = columns[idx]
        caster = max(vols, key=vols.get)
        c_lo, c_hi = cols.box(idx)
        by_caster[caster].append((np.append(c_lo, z_lo), np.append(c_hi, z_hi)))

    out: List[BoxelData] = []
    ids: Dict[object, List[str]] = {}
    for caster, boxes in by_caster.items():
        src = sources[caster]
        boxes = arm_eye.merge_boxes(boxes)
        ids[caster] = []
        for i, (lo, hi) in enumerate(boxes):
            if caster is None:
                name = f"unseen_{len([o for o in out if o.created_by_boxel_id is None]):03d}"
            else:
                name = f"shadow_of_{caster}" + (f"__{i:02d}" if len(boxes) > 1 else "")
            surface_z = src.surface_z
            out.append(BoxelData(
                id=name, boxel_type=BoxelType.SHADOW,
                min_corner=np.asarray(lo, dtype=float), max_corner=np.asarray(hi, dtype=float),
                created_by_boxel_id=caster, created_by_object=src.created_by_object,
                on_surface=('table' if surface_z is not None
                            and lo[2] <= surface_z + ON_SURFACE_TOL else None),
                surface_z=surface_z))
            ids[caster].append(name)
    for b in keep:
        if b.boxel_type == BoxelType.OBJECT:
            b.shadow_boxel_ids = ids.get(b.id, [])
    return keep + out


def hold_min_side(region: BoxelData, lo, hi) -> Tuple[np.ndarray, np.ndarray]:
    """The box [lo, hi] a look cuts the lateral region ``region`` to (the rest
    was seen empty), made no smaller than the run's minimum: an x or y side
    under it is widened to the minimum inside the region as it is, around the
    cut (the region's whole side when that is no wider than the minimum).  So
    the box stays in the region, shares nothing with another region and holds
    all of the cut.  As it comes without --hidden-min-side-mm in mode grow."""
    side = shadow_calculator.HIDDEN_MIN_SIDE_M
    if (side is None or shadow_calculator.HIDDEN_MIN_SIDE_MODE != 'grow'
            or getattr(region, 'region_kind', 'lateral') != 'lateral'):
        return lo, hi
    lo = np.array(lo, dtype=float)
    hi = np.array(hi, dtype=float)
    r_lo = np.asarray(region.min_corner, dtype=float)
    r_hi = np.asarray(region.max_corner, dtype=float)
    for a in range(shadow_calculator.HIDDEN_MIN_SIDE_AXES):
        if hi[a] - lo[a] >= side - 1e-9:
            continue
        if r_hi[a] - r_lo[a] <= side:
            lo[a], hi[a] = r_lo[a], r_hi[a]
        else:
            start = min(max((lo[a] + hi[a] - side) / 2.0, r_lo[a]), r_hi[a] - side)
            lo[a], hi[a] = start, start + side
    return lo, hi


def grow_new(parts: List[BoxelData], caster: str, *, env, registry, belief, viz,
             shadows, shadow_occluder_map, boxel_centers) -> List[BoxelData]:
    """The grow rule after the first observation: ``parts`` are the regions
    the body ``caster``, registered just now, casts (not in the registry yet).
    A small one becomes the lattice columns it touches, as in grow_small, over
    the lateral regions the registry holds:
      - a region no column touches stays as it is;
      - a region a column cuts keeps its id, its belief status and its strikes
        on the largest piece left of it (the look's cut does the same); its
        other pieces are new regions of its caster; with no piece left it
        leaves the registry and the belief (channel hidden_min_side_grow: no
        image saw it empty, the column holds all of it);
      - the columns and the pieces of ``parts`` are new regions, those of one
        caster merged; a new region starts unknown under a new id.
    Returns the new regions of ``caster`` for the caller's own loop; those of
    any other caster are entered here.  ``parts`` as they come when the run
    does not grow or none of them is small."""
    if not parts or not active(env):
        return parts
    side = shadow_calculator.HIDDEN_MIN_SIDE_M
    cols = _Columns((env._SAFE_TABLE_X_RANGE[0], env._SAFE_TABLE_Y_RANGE[0]),
                    (env._SAFE_TABLE_X_RANGE[1], env._SAFE_TABLE_Y_RANGE[1]), side)
    for sp in parts:
        sp.created_by_boxel_id = caster
    old = _lateral(registry.get_shadow_boxels())
    grown = _to_columns(old + list(parts), cols, side, shadow_calculator.HIDDEN_MIN_SIDE_AXES)
    if grown is None:
        return parts
    big, columns, sources = grown
    for h in old + list(parts):
        sources.setdefault(h.created_by_boxel_id, h)
    before = _corners(old + list(parts))
    left: Dict[int, list] = {}
    for lo, hi, src in big:
        left.setdefault(id(src), []).append((lo, hi))

    new: Dict[object, list] = {caster: []}       # caster -> boxes of new regions
    cut, gone = [], []
    for b in old:
        pieces = sorted(left.get(id(b), []), key=lambda q: -_volume([q]))
        if (len(pieces) == 1 and np.array_equal(pieces[0][0], b.min_corner)
                and np.array_equal(pieces[0][1], b.max_corner)):
            continue
        if not pieces:
            gone.append(b.id)
            with provenance('hidden_min_side_grow', body=caster):
                registry.remove_boxel(b.id)
                belief.remove_shadow(b.id)
            if viz is not None:
                viz.remove_boxel_viz(b.id)
            if b.id in shadows:
                shadows.remove(b.id)
            shadow_occluder_map.pop(b.id, None)
            boxel_centers.pop(b.id, None)
            owner = registry.get_boxel(b.created_by_boxel_id) if b.created_by_boxel_id else None
            if owner is not None and b.id in owner.shadow_boxel_ids:
                owner.shadow_boxel_ids.remove(b.id)
            continue
        cut.append(b.id)
        b.min_corner, b.max_corner = pieces[0]
        boxel_centers[b.id] = b.center
        if viz is not None:
            viz.remove_boxel_viz(b.id)
            viz.draw_boxel_data(b)
        new.setdefault(b.created_by_boxel_id, []).extend(pieces[1:])
    for sp in parts:
        new[caster].extend(left.get(id(sp), []))
    for idx in sorted(columns):
        z_lo, z_hi, vols = columns[idx]
        c_lo, c_hi = cols.box(idx)
        new.setdefault(max(vols, key=vols.get), []).append(
            (np.append(c_lo, z_lo), np.append(c_hi, z_hi)))

    out: List[BoxelData] = []
    n_new = 0
    table_z = env.table_surface_height
    for owner_id, boxes in new.items():
        for lo, hi in arm_eye.merge_boxes(boxes):
            n_new += 1
            bd = BoxelData(
                boxel_type=BoxelType.SHADOW,
                min_corner=np.asarray(lo, dtype=float), max_corner=np.asarray(hi, dtype=float),
                created_by_boxel_id=owner_id,
                created_by_object=sources[owner_id].created_by_object,
                on_surface='table' if lo[2] <= table_z + ON_SURFACE_TOL else None,
                surface_z=table_z)
            if owner_id == caster:
                out.append(bd)
                continue
            s_id = registry.add_boxel(bd)
            owner = registry.get_boxel(owner_id) if owner_id else None
            if owner is not None:
                owner.shadow_boxel_ids.append(s_id)
            shadows.append(s_id)
            shadow_occluder_map[s_id] = [owner_id] if owner_id else []
            boxel_centers[s_id] = bd.center
            belief.add_shadow(s_id)
            if viz is not None:
                viz.draw_boxel_data(bd)
    setattr(registry, "_dirty", True)
    after = _corners(_lateral(registry.get_shadow_boxels()) + out)
    print(f"    [hidden-min-side] grow after {caster}: {len(parts)} cast, "
          f"{len(columns)} columns, {n_new} new regions ({len(out)} of {caster}); "
          f"cut {cut}, taken whole into columns {gone}; hidden "
          f"{_volume(before) * 1000:.2f} l -> {_volume(after) * 1000:.2f} l, "
          f"lost {lost_volume(before, after) * 1000:.4f} l")
    return out


def check(registry) -> dict:
    """What the minimum's proof wants of the registry one planner call reads:
    the lateral hidden regions and their smallest tested side, the volume two
    hidden regions share and the volume a hidden region shares with a free
    boxel (both 0 when the partition is sound)."""
    side = shadow_calculator.HIDDEN_MIN_SIDE_M
    axes = shadow_calculator.HIDDEN_MIN_SIDE_AXES
    hidden = registry.get_shadow_boxels()
    lateral = _lateral(hidden)
    boxes = _corners(hidden)
    free = _corners(registry.get_free_space_boxels())
    sides = [float(np.min((b.max_corner - b.min_corner)[:axes])) for b in lateral]
    return {
        "hidden_min_side_m": float(side),
        "n_lateral_hidden": len(lateral),
        "smallest_side_m": round(min(sides), 6) if sides else None,
        "under_min": [b.id for b, s in zip(lateral, sides) if s < side - 1e-9],
        "hidden_l": round(_volume(boxes) * 1000, 4),
        "shared_by_two_hidden_l": round(1000 * sum(
            _common(*a, *b) for i, a in enumerate(boxes) for b in boxes[i + 1:]), 6),
        "hidden_in_free_l": round(1000 * sum(
            _common(*h, *f) for h in boxes for f in free), 6),
    }
