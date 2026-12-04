"""The glue's saved grasps per box (tampura_on_sb.box_models).  `top` is
TAMPURA's own four top grasps, the library of every batch up to 12 Nov 2026
and the default.  `tilted` (Hani's pick for the comparison on our table, 30 Nov
2026: 28 for every box) adds each of them with the hand turned about its pinch
axis through the grasp point.  Needs TAMPURA's venv; under any other
interpreter the module is skipped.
"""
import math
import os
import sys

import numpy as np
import pytest

pytest.importorskip('tampura_environments.panda_utils.robot')

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import tampura_environments.panda_utils.pb_utils as pbu  # noqa: E402
from tampura_on_sb import box_models  # noqa: E402

EXT = (0.0389, 0.0389, 0.0389)
TOL = 1e-6      # pybullet's pose arithmetic is single precision (errors near 1e-9)


def tool_axis(grasp, axis):
    """An axis of the tool, in the object's frame (the tool's pose there is
    the inverse of the grasp)."""
    return np.array(pbu.tform_point(((0.0, 0.0, 0.0), pbu.invert(grasp)[1]), axis))


def same(a, b):
    return np.allclose(a[0], b[0], atol=1e-12) and np.allclose(a[1], b[1], atol=1e-12)


def test_top_is_the_default_and_comes_straight_from_above():
    tops = box_models.box_grasps(EXT)
    assert len(tops) == 4
    assert all(same(a, b) for a, b in zip(tops, box_models.box_grasps(EXT, 'top')))
    for g in tops:
        assert np.allclose(tool_axis(g, (1.0, 0.0, 0.0)), (0.0, 0.0, -1.0), atol=TOL)


def test_tilted_is_the_four_and_each_at_six_angles():
    tops = box_models.box_grasps(EXT)
    lib = box_models.box_grasps(EXT, 'tilted')
    assert len(lib) == 28
    assert all(same(a, b) for a, b in zip(lib[:4], tops))
    angles = sorted(round(math.degrees(math.acos(-tool_axis(g, (1.0, 0.0, 0.0))[2])))
                    for g in lib[4:])
    assert angles == [15] * 8 + [30] * 8 + [45] * 8


def test_a_tilt_keeps_the_grasp_point_and_the_pinch_axis():
    tops = box_models.box_grasps(EXT)
    lib = box_models.box_grasps(EXT, 'tilted')
    n = len(box_models.TILTS_DEG)
    for i, top in enumerate(tops):
        point = pbu.invert(top)[0]
        pinch = tool_axis(top, (0.0, 1.0, 0.0))
        leans = []
        for g in lib[4 + n * i: 4 + n * (i + 1)]:
            assert np.allclose(pbu.invert(g)[0], point, atol=TOL)
            assert np.allclose(tool_axis(g, (0.0, 1.0, 0.0)), pinch, atol=TOL)
            lean = -tool_axis(g, (1.0, 0.0, 0.0))[:2]
            assert abs(float(np.dot(lean, pinch[:2]))) < TOL       # it leans across the pinch
            leans.append(lean)
        # three angles to either side
        side = [float(np.cross(pinch[:2], lean)) for lean in leans]
        assert sum(1 for s in side if s > 0) == sum(1 for s in side if s < 0) == 3


def test_each_library_has_its_own_folder(tmp_path):
    top = box_models.write_box_model(str(tmp_path), EXT)
    tilted = box_models.write_box_model(str(tmp_path), EXT, 'tilted')
    assert top != tilted
    assert top == os.path.join(str(tmp_path), 'box_0.03890_0.03890_0.03890')
    assert len(os.listdir(os.path.join(top, 'grasps'))) == 4
    assert len(os.listdir(os.path.join(tilted, 'grasps'))) == 28
    assert box_models.write_box_model(str(tmp_path), EXT, 'tilted') == tilted


def test_an_unknown_library_is_refused():
    with pytest.raises(ValueError):
        box_models.box_grasps(EXT, 'side')
