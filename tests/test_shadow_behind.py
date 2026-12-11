"""The shadow rule (Hani, 10 Dec 2026): a shadow split where its caster hides
only part of it, never under the minimum boxel size, the pieces with nothing
behind the caster dropped (world/shadow_calculator.behind_planes and
behind_pieces)."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from world.shadow_calculator import behind_pieces, behind_planes  # noqa: E402

# Instance 33186's first picture: the arm camera, red's believed box and the
# box today's code makes for red's shadow.
CAMERA = np.array([-0.2202, 0.0595, 0.6656])
RED = (np.array([0.1549, -0.1266, 0.325]), np.array([0.2102, -0.0713, 0.4533]))
BOX = (np.array([0.2102, -0.2392, 0.325]), np.array([0.4705, -0.0713, 0.4533]))


def _hidden_by_rays(pts):
    """Whether the segment from the camera to each point passes through red's
    box first (the slab test)."""
    d = pts - CAMERA
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (RED[0] - CAMERA) / d
        t2 = (RED[1] - CAMERA) / d
    t_in = np.max(np.minimum(t1, t2), axis=1)
    t_out = np.min(np.maximum(t1, t2), axis=1)
    return (t_in <= t_out) & (t_out >= 0.0) & (t_in < 1.0)


def test_the_planes_hold_what_the_rays_from_the_camera_hide():
    a, b = behind_planes(CAMERA, *RED)
    pts = np.random.RandomState(0).uniform(BOX[0], BOX[1], (50000, 3))
    assert np.array_equal(np.all(pts @ a.T + b >= 0.0, axis=1), _hidden_by_rays(pts))


def test_the_pieces_hold_the_hidden_part_of_the_box_and_no_side_is_under_the_minimum():
    """With a minimum of 3 cm the box halves to pieces of 3.25 by 4.2 by 3.2
    cm at the smallest: every hidden point is held, no two pieces share a
    volume, none has a side under the minimum, and a piece that holds a seen
    point is one the minimum allows no halving of."""
    floor = 0.03
    pieces = behind_pieces(behind_planes(CAMERA, *RED), *BOX, floor, 0.20)
    pts = np.random.RandomState(1).uniform(BOX[0], BOX[1], (50000, 3))
    hidden = _hidden_by_rays(pts)
    lo = np.array([q[0] for q in pieces])
    hi = np.array([q[1] for q in pieces])
    held = np.any(np.all((pts[:, None] >= lo[None]) & (pts[:, None] <= hi[None]), axis=2), axis=1)
    assert not np.any(hidden & ~held)
    for i, (l, h) in enumerate(pieces):
        assert np.all(l >= BOX[0] - 1e-9) and np.all(h <= BOX[1] + 1e-9)
        assert np.all(h - l >= floor - 1e-9)
        assert np.all((h - l)[:2] <= 0.20 + 1e-9)
        for l2, h2 in pieces[i + 1:]:
            assert not np.all(np.minimum(h, h2) - np.maximum(l, l2) > 1e-9)
        inside = np.all((pts > l) & (pts < h), axis=1)
        if np.any(inside & ~hidden):
            assert np.all(h - l < 2.0 * floor - 1e-9)


def test_a_box_the_minimum_allows_no_halving_of_stays_one_piece():
    """Instance 33186 at its automatic size: the minimum is 13.8 cm, the box
    is 26 by 16.8 by 12.8 cm, so no side can be halved and the one piece is
    the box itself, 26 cm long though the limit is 20."""
    pieces = behind_pieces(behind_planes(CAMERA, *RED), *BOX, 0.138, 0.20)
    assert len(pieces) == 1
    assert np.allclose(pieces[0][0], BOX[0]) and np.allclose(pieces[0][1], BOX[1])
