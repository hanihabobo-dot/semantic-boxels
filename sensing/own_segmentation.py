"""The method's own segmentation of a camera image (cc_segfix, Hani 10 Dec 2026).

Hani: "this is very important otherwise we would be cheating and lieing."
Before this module the executing camera's object pixels came from the
simulator's id mask: segmentation, recognition and "which object is which"
were free and exact.  Here the method finds objects itself:

1. every pixel is back projected with the known intrinsics and the camera
   pose from forward kinematics (perception.unproject_depth_pixels);
2. the table: the largest near-horizontal plane within TABLE_PRIOR_BAND of
   the known table height (Open3D's RANSAC plane fit on the image's points;
   the known height alone if no plane is found).  Points within TABLE_BAND
   of it are table, points below it are background (floor);
3. the robot: a self filter, given by the caller as a pixel mask;
4. the rest is cut into clusters: 4-neighbours join when their 3D points
   are closer than JOIN_DIST and, where both are bright enough, their
   chromaticities differ by less than CHROMA_EDGE (a color edge splits
   touching objects of different colors); scipy finds the components.
   Clusters under perception.DETECTION_MIN_PIXELS are dropped, as before.
   A cluster the image edge or a nearer surface cuts is marked
   (Cluster.cut): its top may lie beyond what the image shows;
5. associate() names each cluster from the known object models (declared
   prior: a 3D model of each object, its color included; Hani 10 Dec:
   the paper discloses the models): by color, then, where colors repeat,
   by the belief's boxes (a 3D gate and the model's footprint) and the
   model height; the held object by the grip and its color.  Nothing here
   reads a body id, a mask or a true pose.

Every threshold is declared from sensor or object scale and is the same on
every task.  numpy, scipy and Open3D (no pybullet), like perception.
"""
from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from sensing.perception import DETECTION_MIN_PIXELS, unproject_depth_pixels

# Depth noise on the executing camera's depth ('off' or 'kinect'); main()
# sets it from --depth-noise.  'kinect': axial sigma(z) = 1.2 mm +
# 1.9 mm * (z - 0.4 m)^2 / m^2 (Nguyen, Izadi, Lovell 2012, Kinect v1),
# z the distance along the view axis.
DEPTH_NOISE = 'off'
_NOISE_RNG = np.random.default_rng(0)
# This run's counts (world/own_eye adds to it; run_logger writes it).
RUN_STATS: Counter = Counter()

# Points within 4 mm of the table plane are table: above the depth step of
# one pixel on the table at 1 m (under 2 mm), far below the smallest object
# side (3 cm).
TABLE_BAND = 0.004
# The table plane is searched within 5 cm of the known table height
# (declared prior: the robot knows roughly where its table is); the plane
# may tilt at most 5 degrees.
TABLE_PRIOR_BAND = 0.05
TABLE_MAX_TILT_COS = float(np.cos(np.radians(5.0)))
RANSAC_ITERS = 100
# Neighbour pixels join when their 3D points are closer than 1 cm: about
# five pixel footprints at 1 m (one pixel ~ 1.9 mm there), a third of the
# smallest object side.
JOIN_DIST = 0.01
# Chromaticity (r, g, b) / (r + g + b): shading scales intensity but keeps
# chromaticity.  Neighbours split when it differs by more than 0.10 (L1);
# the closest two object colors of our scenes differ by 0.21.  Only where
# both pixels have r + g + b of at least 60 (of 765): dark pixels have no
# reliable chromaticity.
CHROMA_EDGE = 0.10
CHROMA_MIN_SUM = 60.0
# A cluster has a model's color when its mean chromaticity lies within 0.08
# of it (under half the 0.21 gap between the palette's colors).
MODEL_CHROMA_TOL = 0.08
# A cluster whose top stands more than 1 cm above a model's height (on the
# table) is not that model (1 cm: the support prior's scale, 2 cm, halved).
HEIGHT_TOL = 0.01
# A cluster belongs to a known object when its box comes within 2 cm of the
# object's box (half the smallest object side) and the object's box, grown
# by the cluster, still fits one object of the model (_within_reach): a
# hidden target stands 0.5 to about 3.5 cm behind its block, closer than
# the gate.
ASSOC_GATE = 0.02
# While the hand holds something, a cluster of the held model's color with
# a point within 4.5 cm of the grasp point is the held object (half the
# gripper's 8 cm opening plus 5 mm).
HELD_GATE = 0.045


@dataclass
class Cluster:
    """One segment of an image."""
    rows: np.ndarray
    cols: np.ndarray
    points: np.ndarray            # N x 3 world points
    chroma: Optional[np.ndarray]  # mean chromaticity of its bright pixels
    bmin: np.ndarray
    bmax: np.ndarray
    # The image edge or a nearer surface (the robot, another object) cuts
    # it: its top may lie beyond what the image shows.
    cut: bool = False

    @property
    def centre(self) -> np.ndarray:
        return (self.bmin + self.bmax) / 2.0

    @property
    def size(self) -> int:
        return int(self.rows.size)


@dataclass
class Segmentation:
    clusters: List[Cluster]
    table_z: float
    table_fitted: bool
    table_mask: np.ndarray
    below_mask: np.ndarray
    stats: Dict[str, float] = field(default_factory=dict)
    points: Optional[np.ndarray] = None    # H x W x 3 world points


def add_depth_noise(depth_buffer: np.ndarray, near: float, far: float
                    ) -> np.ndarray:
    """The raw depth buffer with DEPTH_NOISE applied (a copy; unchanged
    when off).  Pixels at the far plane stay there."""
    buf = np.asarray(depth_buffer, dtype=float)
    if DEPTH_NOISE == 'off':
        return buf
    z = far * near / (far - (far - near) * buf)
    sigma = 0.0012 + 0.0019 * (z - 0.4) ** 2
    zn = np.clip(z + _NOISE_RNG.normal(0.0, 1.0, z.shape) * sigma, near, far)
    out = (far - far * near / zn) / (far - near)
    return np.where(buf >= 1.0 - 1e-7, buf, out)


def seed_noise(seed: int) -> None:
    """Start of a run: the noise generator from the scene seed, counts reset."""
    global _NOISE_RNG
    _NOISE_RNG = np.random.default_rng(int(seed))
    RUN_STATS.clear()


def _chromaticity(rgb: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    rgb = np.asarray(rgb, dtype=float)[..., :3]
    s = rgb.sum(axis=-1)
    with np.errstate(divide='ignore', invalid='ignore'):
        c = rgb / s[..., None]
    c[~np.isfinite(c)] = 0.0
    return c, s


def color_chroma(rgba: Sequence[float]) -> np.ndarray:
    """Chromaticity of a declared color (0..1 floats)."""
    c = np.asarray(rgba, dtype=float)[:3]
    return c / max(float(c.sum()), 1e-9)


def _fit_table(pts: np.ndarray, ok: np.ndarray, table_z_prior: float,
               seed: int):
    """The plane with most points within TABLE_BAND among the points within
    TABLE_PRIOR_BAND of the prior height: Open3D's RANSAC plane fit
    (PointCloud.segment_plane, RANSAC_ITERS tries), seeded before the fit
    so an image's plane does not depend on what ran before it.  Returns
    (normal, d) with normal . x = d and the normal up, or None when fewer
    than 50 points lie in the band, the plane tilts by more than 5 degrees
    or holds under a fifth of the band's points."""
    near = ok & (np.abs(pts[:, 2] - table_z_prior) < TABLE_PRIOR_BAND)
    P = pts[near]
    if len(P) < 50:
        return None
    import open3d as o3d        # here, on first use: the import takes seconds
    o3d.utility.random.seed(int(seed))
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    (a, b, c, d), inliers = cloud.segment_plane(
        distance_threshold=TABLE_BAND, ransac_n=3, num_iterations=RANSAC_ITERS)
    n = np.array([a, b, c], dtype=float)
    k = float(np.linalg.norm(n))
    if k < 1e-12:
        return None
    n, d = n / k, -float(d) / k          # a x + b y + c z + d = 0
    if n[2] < 0:
        n, d = -n, -d
    if n[2] < TABLE_MAX_TILT_COS or len(inliers) < 0.2 * len(P):
        return None
    return n, d


def _components(valid: np.ndarray, join_r: np.ndarray, join_d: np.ndarray
                ) -> np.ndarray:
    """Connected components on the pixel grid along the allowed right and
    down edges (scipy.sparse.csgraph.connected_components).  Returns per
    pixel its component's number, -1 off valid."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    H, W = valid.shape
    big = H * W
    idx = np.arange(big).reshape(H, W)
    a = np.concatenate([idx[:, :-1][join_r], idx[:-1, :][join_d]])
    b = np.concatenate([idx[:, 1:][join_r], idx[1:, :][join_d]])
    g = coo_matrix((np.ones(a.size, dtype=np.int8), (a, b)), shape=(big, big))
    _, comp = connected_components(g, directed=False)
    return np.where(valid, comp.reshape(H, W), -1)


def _cut_pixels(P: np.ndarray, buf: np.ndarray, front: np.ndarray,
                lab: np.ndarray) -> np.ndarray:
    """Pixels where a cluster may go on beyond what the image shows: the
    image edge, and pixels beside a nearer surface (``front``: anything hit
    that is not table or floor, the robot included) of another component,
    across a 3D step of at least JOIN_DIST."""
    cut = np.zeros(buf.shape, dtype=bool)
    cut[0, :] = cut[-1, :] = cut[:, 0] = cut[:, -1] = True
    for a, b in ((np.s_[:, :-1], np.s_[:, 1:]), (np.s_[:-1, :], np.s_[1:, :])):
        step = ((np.linalg.norm(P[a] - P[b], axis=-1) >= JOIN_DIST)
                & (lab[a] != lab[b]))
        cut[a] |= step & front[b] & (buf[b] < buf[a])
        cut[b] |= step & front[a] & (buf[a] < buf[b])
    return cut


def segment(depth_buffer: np.ndarray, rgb: np.ndarray, view_matrix,
            projection_matrix, self_mask: np.ndarray, table_z_prior: float,
            seed: int = 0, min_pixels: int = DETECTION_MIN_PIXELS
            ) -> Segmentation:
    """Steps 1 to 4 of the module docstring on one image."""
    buf = np.asarray(depth_buffer, dtype=float)
    H, W = buf.shape
    rr, cc = np.mgrid[0:H, 0:W]
    pts = unproject_depth_pixels(rr.ravel(), cc.ravel(), buf.ravel(),
                                 view_matrix, projection_matrix, W, H)
    hit = (buf < 1.0 - 1e-7).ravel()
    ok = hit & ~np.asarray(self_mask, dtype=bool).ravel()
    plane = _fit_table(pts, ok, table_z_prior, seed)
    if plane is None:
        n, d, fitted = np.array([0.0, 0.0, 1.0]), float(table_z_prior), False
        print(f"  [own-seg] no table plane in this image: the known table "
              f"height {float(table_z_prior):.3f} m stands in")
    else:
        (n, d), fitted = plane, True
    height = pts @ n - d
    table = ok & (np.abs(height) < TABLE_BAND)
    below = ok & (height <= -TABLE_BAND)
    valid = (ok & (height >= TABLE_BAND)).reshape(H, W)
    P = pts.reshape(H, W, 3)
    chroma, csum = _chromaticity(rgb)
    bright = csum >= CHROMA_MIN_SUM

    def edges(a, b, ca, cb, ba, bb, va, vb):
        close = np.linalg.norm(a - b, axis=-1) < JOIN_DIST
        same = ~(ba & bb) | (np.abs(ca - cb).sum(axis=-1) <= CHROMA_EDGE)
        return va & vb & close & same

    join_r = edges(P[:, :-1], P[:, 1:], chroma[:, :-1], chroma[:, 1:],
                   bright[:, :-1], bright[:, 1:], valid[:, :-1], valid[:, 1:])
    join_d = edges(P[:-1, :], P[1:, :], chroma[:-1, :], chroma[1:, :],
                   bright[:-1, :], bright[1:, :], valid[:-1, :], valid[1:, :])
    lab = _components(valid, join_r, join_d)
    cut = _cut_pixels(P, buf, (hit & ~table & ~below).reshape(H, W), lab)
    ids, counts = np.unique(lab[lab >= 0], return_counts=True)
    clusters: List[Cluster] = []
    small = 0
    for cid, cnt in zip(ids, counts):
        if cnt < min_pixels:
            small += 1
            continue
        rows, cols = np.nonzero(lab == cid)
        cp = P[rows, cols]
        br = bright[rows, cols]
        ch = chroma[rows, cols][br].mean(axis=0) if br.any() else None
        clusters.append(Cluster(rows, cols, cp, ch, cp.min(axis=0), cp.max(axis=0),
                                bool(cut[rows, cols].any())))
    clusters.sort(key=lambda c: -c.size)
    return Segmentation(clusters, float(d / max(n[2], 1e-9)), fitted,
                        table.reshape(H, W), below.reshape(H, W),
                        {'clusters': len(clusters), 'small_dropped': small,
                         'table_fitted': int(fitted)}, P)


def _box_gap(amin, amax, bmin, bmax) -> float:
    """Euclidean gap between two boxes (0 when they overlap)."""
    g = np.maximum(0.0, np.maximum(np.asarray(amin) - bmax, np.asarray(bmin) - amax))
    return float(np.linalg.norm(g))


def _within_reach(c: Cluster, box, reach: Optional[float]) -> bool:
    """Does the box, grown by the cluster, still fit one object of the
    model?  Its x and y sides may exceed neither the model's reach (the
    diagonal of its footprint: the widest an upright object's box gets at
    any turn) nor the box's own sides where those are wider, by more than
    JOIN_DIST (the segmentation's own resolution).  No reach, no limit."""
    if reach is None:
        return True
    lo, hi = np.asarray(box[0], dtype=float), np.asarray(box[1], dtype=float)
    grown = np.maximum(hi, c.bmax)[:2] - np.minimum(lo, c.bmin)[:2]
    return bool(np.all(grown <= np.maximum(hi - lo, reach)[:2] + JOIN_DIST))


def same_color(a: np.ndarray, b: np.ndarray) -> bool:
    """One color to the segmentation: chromaticities within MODEL_CHROMA_TOL
    (L1).  associate gives a cluster the models of its color by it."""
    return float(np.abs(np.asarray(a) - np.asarray(b)).sum()) <= MODEL_CHROMA_TOL


def twins(models: Dict[str, Tuple[np.ndarray, Optional[Sequence[float]]]]
          ) -> Dict[str, List[str]]:
    """Per model name, the names of its twins: the models the segmentation
    cannot tell from it, of one color (same_color) and with every side
    within JOIN_DIST, its own resolution (the two footprint sides compared
    in sorted order, the heights with each other).  ``models``: name ->
    (chromaticity, the model's size (x, y, z)); a model without a size has
    no twin.  No pose is read.  A difference of exactly JOIN_DIST is within
    (twins): the scenes' sizes are whole centimetres (Hani, 11 Dec 2026), so
    a 1 cm difference is common, and the 1e-9 m keeps float noise from
    deciding it (|0.04 - 0.03| is 0.010000000000000002 in floats)."""
    sides = {n: np.array(sorted(float(v) for v in s[:2]) + [float(s[2])])
             for n, (_ch, s) in models.items() if s is not None}
    out: Dict[str, List[str]] = {n: [] for n in models}
    for a in sorted(sides):
        for b in sorted(sides):
            if (a != b and same_color(models[a][0], models[b][0])
                    and bool(np.all(np.abs(sides[a] - sides[b]) <= JOIN_DIST + 1e-9))):
                out[a].append(b)
    return out


def associate(clusters: List[Cluster],
              models: Dict[str, Tuple[np.ndarray, float]],
              known: Dict[str, Tuple[np.ndarray, np.ndarray]],
              held: Optional[str], grasp_point: Optional[np.ndarray],
              table_z: float, reach: Optional[Dict[str, float]] = None
              ) -> List[Tuple[Cluster, Optional[str], str]]:
    """Name each cluster: (cluster, name or None, rule).

    ``models``: the known object models (declared prior: the robot has a 3D
    model of each object, its color included), name -> (chromaticity,
    height).  ``known``: the belief's object boxes, name -> (min, max).
    ``reach``: name -> the diagonal of the model's footprint (optional).
    ``held``: the name the robot's own pick gave the object in its hand.
    Rules, in order:
      'held'    the cluster has the held model's color and a point within
                HELD_GATE of the grasp point;
      'model'   exactly one model has the cluster's color, and it is not
                the held one;
      'known'   several models have it: of those that fit it, at least as
                tall as the cluster's top above the table (less HEIGHT_TOL)
                and with a footprint diagonal (reach) plus JOIN_DIST no
                smaller than the cluster's x and y sides, the one whose box
                (believed, or given to a larger cluster of this image) lies
                within ASSOC_GATE of the cluster and, grown by it, still
                fits the model (_within_reach); nearest first.  The held
                model's box is not asked: that object is in the hand;
      'cut'     else, when the image edge or a nearer surface cuts the
                cluster and more than one of those models fits it: its top
                is not its height, so nothing names it (None);
      'height'  else a model whose height matches the cluster's top
                (within HEIGHT_TOL) first, then a model not in the belief
                yet before one that is, then the nearest height;
      'unnamed' no model has the cluster's color, or the rules chose the
                held model for a cluster away from the hand (it may have
                slipped out): None.
    Several clusters may get one name (pieces of one object cut by the arm
    or by another object); clusters come largest first."""
    out: List[Tuple[Cluster, Optional[str], str]] = []
    known = dict(known)
    reach = reach or {}
    for c in clusters:
        color = [] if c.chroma is None else sorted(
            n for n, (ch, _h) in models.items() if same_color(c.chroma, ch))
        if (held in color and grasp_point is not None
                and float(np.min(np.linalg.norm(c.points - grasp_point, axis=1))) < HELD_GATE):
            out.append((c, held, 'held'))
            continue
        if not [n for n in color if n != held]:
            out.append((c, None, 'unnamed'))
            continue
        if len(color) == 1:
            name, rule = color[0], 'model'
        else:
            top = float(c.bmax[2]) - table_z
            wide = float(np.max(c.bmax[:2] - c.bmin[:2]))
            fit = [n for n in color if models[n][1] >= top - HEIGHT_TOL
                   and reach.get(n, np.inf) + JOIN_DIST >= wide] or color
            near = [(_box_gap(c.bmin, c.bmax, *known[n]), n) for n in fit
                    if n != held and n in known
                    and _within_reach(c, known[n], reach.get(n))]
            near = [x for x in near if x[0] <= ASSOC_GATE]
            if near:
                name, rule = min(near)[1], 'known'
            elif c.cut and len(fit) > 1:
                name, rule = None, 'cut'
            else:
                name = min(fit, key=lambda n: (abs(models[n][1] - top) > HEIGHT_TOL,
                                               n in known, abs(models[n][1] - top), n))
                rule = 'height'
            if name is not None and name == held:
                name, rule = None, 'unnamed'
        out.append((c, name, rule))
        if name is None:
            continue
        if name in known:
            a, b = known[name]
            known[name] = (np.minimum(a, c.bmin), np.maximum(b, c.bmax))
        else:
            known[name] = (c.bmin, c.bmax)
    return out
