"""The pick fixes of the box audit (tracks/shadows/pick_size_audit; Hani,
2026-12-03, "okay go"): A the pinch from the body outline, B no blind box
grasp, C one aim point, D no 76 mm cut.  Each behind its own switch in
pose_belief.PICK_FIXES; B and D are off by default, A is top (A2) and C is
on by default with --m9 on (Hani, 4 Dec 2026, "A2 top band, switch it on",
and his card "On" for C the same evening); with every switch off the code
is today's (the other suites pin that)."""
import argparse
import ast
import inspect
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pybullet as p
import pytest

from sensing import perception, pose_belief
from sensing.perception import ObjectDetection
from world.boxel_data import BoxelData, BoxelType

STEPS = np.array([[0.0005, 0.0], [0.0, 0.0005]])


@pytest.fixture
def fixes():
    """M8 to M10 and the aperture rule on (the paper's setup), every pick fix
    off; the test turns on what it tests.  Everything is put back."""
    saved, saved_fix = dict(pose_belief.SWITCHES), dict(pose_belief.PICK_FIXES)
    saved_outline = perception.OUTLINE_XY, perception.OUTLINE_TOP_DEPTH
    pose_belief.SWITCHES.update({k: True for k in saved})
    pose_belief.PICK_FIXES.update({k: False for k in saved_fix})
    perception.OUTLINE_TOP_DEPTH = None
    yield pose_belief.PICK_FIXES
    pose_belief.SWITCHES.clear()
    pose_belief.SWITCHES.update(saved)
    pose_belief.PICK_FIXES.clear()
    pose_belief.PICK_FIXES.update(saved_fix)
    perception.OUTLINE_XY, perception.OUTLINE_TOP_DEPTH = saved_outline


def square_outline(side, yaw, centre=(0.0, 0.0), n=20):
    """Points on the edges of a square of ``side`` turned by ``yaw``."""
    h = side / 2.0
    t = np.linspace(-h, h, n)
    local = np.concatenate([np.stack([t, np.full(n, -h)], 1), np.stack([t, np.full(n, h)], 1),
                            np.stack([np.full(n, -h), t], 1), np.stack([np.full(n, h), t], 1)])
    c, s = math.cos(yaw), math.sin(yaw)
    return local @ np.array([[c, s], [-s, c]]) + np.asarray(centre)


def det(yaw=0.0, ext=(0.058, 0.058), valid=True, centre=(0.0, 0.0), outline=None,
        box=None):
    c = np.asarray(centre, dtype=float)
    bx = np.asarray(box if box is not None else ext, dtype=float)
    est_min = np.array([c[0] - bx[0] / 2, c[1] - bx[1] / 2, 0.0])
    est_max = np.array([c[0] + bx[0] / 2, c[1] + bx[1] / 2, 0.14])
    d = ObjectDetection(name='o', body_id=1, pixel_count=900, est_min=est_min,
                        est_max=est_max, yaw=yaw, yaw_valid=valid,
                        rect_center=c.copy() if valid else None,
                        body_extents=np.array([ext[0], ext[1], 0.14]) if valid else None,
                        pixel_steps=STEPS, raw_xy_ext=bx.copy())
    d.outline_xy = outline
    return d


def boxel(box=(0.058, 0.058), centre=(0.0, 0.0)):
    c = np.asarray(centre, dtype=float)
    b = np.asarray(box, dtype=float)
    return BoxelData(id='o', boxel_type=BoxelType.OBJECT,
                     min_corner=np.array([c[0] - b[0] / 2, c[1] - b[1] / 2, 0.0]),
                     max_corner=np.array([c[0] + b[0] / 2, c[1] + b[1] / 2, 0.14]))


# ----- A: the pinch from the body outline -------------------------------------

def test_a_seed78_turned_block_gets_its_own_width(fixes):
    # Seed 78: a 58 mm block turned about 40 deg; its box is 78.4 mm, over
    # the 76 mm limit, so Q-H (a) offers no grasp.  The outline gives 58 mm.
    yaw = math.radians(40)
    box = (0.058 * (math.cos(yaw) + math.sin(yaw)),) * 2
    hull = square_outline(0.058, yaw)
    off = pose_belief.fitted_grasp_candidates(yaw, [0.058, 0.058, 0.14], 0.005, np.array(box))
    assert off[0][1] > 0.076
    on = pose_belief.fitted_grasp_candidates(yaw, [0.058, 0.058, 0.14], 0.005,
                                             np.array(box), hull=hull)
    assert [s for _, s in on] == [pytest.approx(0.058, abs=1e-6)]


def test_a_upturned_cup_keeps_its_base_width(fixes):
    # Q-H (a)'s purpose: an upturned cup's top (52.8 mm) is narrower than its
    # base (71.8 mm).  Seen from one side the near wall reaches the base rim,
    # the far rim is hidden; the outline about the top's centre still gives
    # the base diameter.
    a = np.linspace(-math.pi / 2, math.pi / 2, 61)
    near = 0.0359 * np.stack([np.cos(a), np.sin(a)], 1)
    top = 0.0264 * np.stack([np.cos(2 * a), np.sin(2 * a)], 1)
    hull = np.concatenate([near, top])
    for gy in (0.0, 0.4, -1.1):
        assert 2 * pose_belief.hull_half_along(pose_belief.pad_direction(gy), hull) \
            == pytest.approx(0.0718, abs=2e-4)


def test_a_eye_deadband_block_is_measured_along_the_real_pads(fixes):
    # REVIEW e-F1-1: a 58 mm block truly at 9 deg, fitted by the eye, is
    # stored at yaw 0 (the deadband).  The pads close along 0 deg, where the
    # block is 58 (cos 9 + sin 9) = 66.4 mm wide: the margin stays under the
    # eye's radius, so the planner looks with the wrist first, as today.
    fixes['width_outline'] = True
    yaw = math.radians(9)
    b = boxel(box=(0.0664, 0.0664))
    pose_belief.record_detection(
        b, det(yaw=yaw, outline=square_outline(0.058, yaw), box=(0.0664, 0.0664)), 'eye', True)
    assert b.yaw == 0.0
    m = pose_belief.believed_margin(b, 0.04, 0.076, 0.005)
    assert m == pytest.approx(0.04 - 0.058 * (math.cos(yaw) + math.sin(yaw)) / 2 - 0.002, abs=2e-4)
    # Holds by about 0.5 mm here: the radius (5.3 mm) is the yaw term plus
    # this test's 0.5 mm pixel step, against a 4.8 mm margin.  The real
    # eye's pixels are larger, so its margin to the flip is wider.
    assert not pose_belief.pose_known(b, 0.04, 0.076, 0.005)


def test_a_wrist_outline_stays_over_a_consistent_eye_view_and_goes_after_a_move(fixes):
    fixes['width_outline'] = True
    b = boxel()
    pose_belief.record_detection(b, det(outline=square_outline(0.058, 0.0)), 'wrist', True)
    wrist = b.body_hull.copy()
    pose_belief.record_detection(b, det(outline=square_outline(0.060, 0.0)), 'eye', True)
    assert np.allclose(b.body_hull, wrist)
    moved = det(centre=(0.05, 0.0), outline=square_outline(0.060, 0.0, centre=(0.05, 0.0)))
    pose_belief.record_detection(b, moved, 'eye', True)
    assert 2 * pose_belief.hull_half_along([1.0, 0.0], b.body_hull) == pytest.approx(0.060)
    assert b.body_hull_ref['cam'] == 'eye'


def test_a_an_eye_view_turned_in_place_replaces_the_wrist_outline_a_side_swap_does_not(fixes):
    # REVIEW_BUILD R2-1: the fitted rectangle may name either side first, so
    # a quarter turn between two views of an unmoved rectangle is the same
    # pose (the wrist outline stays); a 20 deg turn in place is a new one.
    fixes['width_outline'] = True
    b = boxel(box=(0.07, 0.07))
    pose_belief.record_detection(b, det(yaw=0.3, ext=(0.04, 0.07), box=(0.07, 0.07),
                                        outline=square_outline(0.05, 0.3)), 'wrist', True)
    pose_belief.record_detection(b, det(yaw=0.3 + math.pi / 2 + 0.01, ext=(0.07, 0.04),
                                        box=(0.07, 0.07), outline=square_outline(0.05, 0.3)),
                                 'eye', True)
    assert b.body_hull_ref['cam'] == 'wrist'
    turned = 0.3 + math.radians(20)
    pose_belief.record_detection(b, det(yaw=turned, ext=(0.04, 0.07), box=(0.07, 0.07),
                                        outline=square_outline(0.05, turned)), 'eye', True)
    assert b.body_hull_ref['cam'] == 'eye'
    assert b.body_hull_ref['yaw'] == pytest.approx(turned)


def test_a_a_refused_larger_rectangle_still_renews_the_outline(fixes):
    # REVIEW e-F1-3 / b3: a first reading too small sticks in the fused
    # rectangle (a larger one is refused); the outline takes the latest.
    fixes['width_outline'] = True
    b = boxel(box=(0.06, 0.06))
    pose_belief.record_detection(b, det(ext=(0.037, 0.075), outline=square_outline(0.04, 0.0)),
                                 'wrist', True)
    pose_belief.record_detection(b, det(ext=(0.053, 0.053), outline=square_outline(0.053, 0.0)),
                                 'wrist', True)
    assert np.allclose(b.body_extents[:2], [0.037, 0.075])          # refused, as today
    assert 2 * pose_belief.hull_half_along([1.0, 0.0], b.body_hull) == pytest.approx(0.053)


def test_a_off_reads_no_outline(fixes):
    b = boxel(box=(0.0784, 0.0784))
    b.yaw, b.yaw_valid, b.body_extents = math.radians(40), True, np.array([0.058, 0.058, 0.14])
    b.body_hull = square_outline(0.058, math.radians(40))
    assert pose_belief.body_hull(b) is None
    assert pose_belief.believed_margin(b, 0.04, 0.076, 0.005) is None
    fixes['width_outline'] = True
    assert pose_belief.believed_margin(b, 0.04, 0.076, 0.005) == pytest.approx(0.04 - 0.029 - 0.002)


def _render_stack(layers, yaw=0.0):
    """Boxes stacked into one body on a plane at x = 0.5, ``layers`` =
    [(side_x, side_y, z_low, z_high)], all turned by ``yaw``, seen obliquely
    by a 640 x 480 camera at (0, 0, 0.6).  The boxes' pixels carry the first
    box's id in the mask, so perception sees one body.  Returns (seg, depth,
    view, proj, body id)."""
    cid = p.connect(p.DIRECT)
    try:
        p.createMultiBody(0, p.createCollisionShape(p.GEOM_PLANE, physicsClientId=cid),
                          physicsClientId=cid)
        orn = p.getQuaternionFromEuler([0, 0, yaw])
        ids = []
        for sx, sy, z0, z1 in layers:
            half = [sx / 2, sy / 2, (z1 - z0) / 2]
            ids.append(p.createMultiBody(
                0, p.createCollisionShape(p.GEOM_BOX, halfExtents=half, physicsClientId=cid),
                p.createVisualShape(p.GEOM_BOX, halfExtents=half, physicsClientId=cid),
                basePosition=[0.5, 0.0, (z0 + z1) / 2], baseOrientation=orn,
                physicsClientId=cid))
        view = p.computeViewMatrix([0.0, 0.0, 0.6], [0.5, 0.0, 0.0], [0, 0, 1])
        proj = p.computeProjectionMatrixFOV(50, 640 / 480, 0.02, 5.0)
        _, _, _, d, seg = p.getCameraImage(640, 480, viewMatrix=view, projectionMatrix=proj,
                                           renderer=p.ER_TINY_RENDERER, physicsClientId=cid)
    finally:
        p.disconnect(cid)
    seg = np.asarray(seg).reshape(480, 640)
    seg = np.where(np.isin(seg, ids), ids[0], seg)
    return seg, np.asarray(d, dtype=float).reshape(480, 640), view, proj, ids[0]


def _detect(scene, depth, outline=True):
    """detect_objects_from_render on a _render_stack scene, with fix A's
    switch and the slice depth as given."""
    seg, buf, view, proj, body = scene
    perception.OUTLINE_XY, perception.OUTLINE_TOP_DEPTH = outline, depth
    return perception.detect_objects_from_render(seg, buf, view, proj, {body: 'o'},
                                                 (0.0, 0.0), 0.0)['o']


def _widths(found, yaw):
    """The outline's widths along the body's own two axes, about the fitted
    centre, and the pixel step."""
    assert found.yaw_valid
    hull = perception._convex_hull(found.outline_xy) - found.rect_center[:2]
    return ([2 * pose_belief.hull_half_along(a, hull) for a in pose_belief.grasp_axes(yaw)],
            float(np.max(np.abs(found.pixel_steps))))


def test_a_perception_outline_of_a_turned_block_is_its_size(fixes):
    """A rendered 58 x 58 x 140 mm block turned 30 deg, seen obliquely: the
    box is about 79 mm, the outline's width along the block's own axes is
    58 mm within about two pixels."""
    yaw = math.radians(30)
    scene = _render_stack([(0.058, 0.058, 0.0, 0.14)], yaw)
    assert _detect(scene, None, outline=False).outline_xy is None
    on = _detect(scene, None)
    assert on.yaw_valid and len(on.outline_xy) <= 2 * perception.OUTLINE_DIRS
    widths, px = _widths(on, yaw)
    assert np.max(on.est_max[:2] - on.est_min[:2]) > 0.075
    for w in widths:
        assert abs(w - 0.058) <= 2.5 * px + 1e-4, (w, px)


# ----- A2: the outline of the top slice the pads can touch --------------------

# The slice depth main() sets for --grasp-width-outline top: execute_pick's
# 5 mm contact margin below the top plus the fingertips' 11.25 mm reach
# below the grasp point (test_a2_main_sets_the_slice_from_the_executors_
# constants pins the sum).
PAD_SLICE = 0.01625
REPO = Path(__file__).resolve().parent.parent


def test_a2_the_slice_of_a_cone_cloud_is_its_width_at_the_pads_reach(fixes):
    """Cup e as a straight cone (top 55.4 mm, the eye's M9 fit; base 76.7 mm
    and height 71.9 mm, task_spec.CLASS_EXTENTS), its top face and the near
    half of its wall, through perception's own outline step: the whole cloud
    gives the base (fix A, over the 76 mm limit, no grasp family), its top
    16.25 mm give 55.4 + 21.3 * 16.25 / 71.9 = 60.2 mm along any pad
    direction (A2, under the limit, a family is offered)."""
    h, r_top, r_base = 0.0719, 0.0277, 0.03835
    z, a = np.meshgrid(np.linspace(0.0, h, 145), np.linspace(-math.pi / 2, math.pi / 2, 181))
    r = r_base + (r_top - r_base) * z / h
    wall = np.stack([-r * np.cos(a), r * np.sin(a), z], -1).reshape(-1, 3)
    rr, aa = np.meshgrid(np.linspace(0.0, r_top, 12), np.linspace(-math.pi, math.pi, 73))
    face = np.stack([rr * np.cos(aa), rr * np.sin(aa), np.full_like(rr, h)], -1).reshape(-1, 3)
    pts = np.concatenate([wall, face])
    want = {None: 2 * r_base, PAD_SLICE: 2 * (r_top + (r_base - r_top) * PAD_SLICE / h)}
    assert want[None] > 0.076 > want[PAD_SLICE]
    assert want[PAD_SLICE] == pytest.approx(0.0602, abs=1e-4)
    # The cup's belief: the top face as its fitted rectangle, the outline
    # about the face's centre as its hull (with a hull the box is not read).
    fixes['width_outline'] = True
    b = boxel(box=(0.0745, 0.0745))
    b.yaw, b.yaw_valid, b.body_extents = 0.0, True, np.array([2 * r_top, 2 * r_top, h])
    for depth, width in want.items():
        perception.OUTLINE_TOP_DEPTH = depth
        hull = perception._convex_hull(perception._cloud_outline(pts, float(pts[:, 2].max())))
        for gy in (0.0, 0.4, -1.1):
            got = 2 * pose_belief.hull_half_along(pose_belief.pad_direction(gy), hull)
            assert got == pytest.approx(width, abs=3e-4), (depth, gy)
        b.body_hull = hull
        margin = pose_belief.believed_margin(b, 0.04, 0.076, 0.005)
        if depth is None:
            assert margin is None
        else:
            assert margin == pytest.approx(0.04 - width / 2 - 0.002, abs=2e-4)


def test_a2_the_rendered_slice_ends_between_10_and_20_mm_below_the_top(fixes):
    """A 30 x 30 mm knob on a 90 x 90 x 50 mm base, rendered.  The whole
    outline is the base (fix A, over the 76 mm limit).  A knob 20 mm high:
    the slice stays on the knob, A2 measures 30 mm.  The same knob 10 mm
    high: the slice reaches the base's top face, A2 measures 90 mm, as the
    fingertips would reach it.  So the depth lies between 10 and 20 mm; the
    two widths differ by 60 mm, far above the pixel tolerance."""
    for knob, want in ((0.020, 0.030), (0.010, 0.090)):
        scene = _render_stack([(0.090, 0.090, 0.0, 0.050),
                               (0.030, 0.030, 0.050, 0.050 + knob)])
        whole, px = _widths(_detect(scene, None), 0.0)
        sliced = _detect(scene, PAD_SLICE)
        top, _ = _widths(sliced, 0.0)
        tol = 2.5 * px + 1e-4
        assert sliced.est_max[2] == pytest.approx(0.050 + knob, abs=2e-3)
        for w in whole:
            assert abs(w - 0.090) <= tol, (knob, w, px)
        for w in top:
            assert abs(w - want) <= tol, (knob, w, px)


def test_a2_a_prism_keeps_its_whole_outline(fixes):
    """A 58 x 58 x 140 mm block turned 40 deg (seed 78's kind; its box is
    over 75 mm): its top 16.25 mm hold its whole footprint, so A2 measures
    58 mm as A does."""
    yaw = math.radians(40)
    scene = _render_stack([(0.058, 0.058, 0.0, 0.14)], yaw)
    whole_det = _detect(scene, None)
    whole, px = _widths(whole_det, yaw)
    top, _ = _widths(_detect(scene, PAD_SLICE), yaw)
    assert np.max(whole_det.est_max[:2] - whole_det.est_min[:2]) > 0.075
    for a, b in zip(whole, top):
        assert abs(b - 0.058) <= 2.5 * px + 1e-4, (b, px)
        assert abs(b - a) <= px + 1e-4, (a, b, px)


def test_a2_a_body_under_the_slice_depth_keeps_its_whole_cloud(fixes):
    """A block 12 mm tall (30 x 20 mm, turned 20 deg) is lower than the
    slice, so A2's outline points are A's, point for point; with fix A off
    there is no outline, whatever the depth."""
    scene = _render_stack([(0.030, 0.020, 0.0, 0.012)], math.radians(20))
    whole = _detect(scene, None)
    assert whole.outline_xy is not None and len(whole.outline_xy) >= 3
    assert np.array_equal(whole.outline_xy, _detect(scene, PAD_SLICE).outline_xy)
    assert _detect(scene, PAD_SLICE, outline=False).outline_xy is None
    assert _detect(scene, None, outline=False).outline_xy is None


def test_a2_a_slice_too_small_for_a_hull_keeps_no_outline(fixes):
    """One path: a cloud whose top slice holds one point gives one outline
    point, the belief keeps no outline from it, and the pinch is sized by
    the box rule (execute_pick's "[A] ...: no outline kept"), as with fix A.
    The same cloud's whole outline (fix A) is kept and sizes the pinch."""
    fixes['width_outline'] = True
    low = [[x, y, 0.05] for x in (-0.03, 0.03) for y in (-0.03, 0.03)]   # 50 mm down
    pts = np.array([[0.0, 0.0, 0.10]] + low)
    pads = pose_belief.pad_direction(0.0)
    for depth, kept, half in ((PAD_SLICE, False, 0.0745 / 2), (None, True, 0.03)):
        perception.OUTLINE_TOP_DEPTH = depth
        outline = perception._cloud_outline(pts, 0.10)
        assert (len(outline) >= 3) == kept, (depth, outline)
        b = boxel(box=(0.0745, 0.0745))
        pose_belief.record_detection(b, det(outline=outline), 'wrist', True)
        hull = pose_belief.body_hull(b)
        assert (hull is not None) == kept, depth
        got = pose_belief.sized_pinch_half(pads, 0.0, [0.058, 0.058, 0.14],
                                           np.array([0.0745, 0.0745]), hull=hull)
        assert got == pytest.approx(half), depth


def test_a2_the_outline_line_names_the_slice(fixes, capsys):
    fixes['width_outline'] = True
    for depth, words in ((None, 'outline from the wrist view, '),
                         (PAD_SLICE, 'outline (top 16 mm) from the wrist view, ')):
        perception.OUTLINE_TOP_DEPTH = depth
        pose_belief.record_detection(boxel(), det(outline=square_outline(0.058, 0.0)),
                                     'wrist', True)
        assert f'[A] o: {words}58.0 x 58.0 mm along its fitted axes' \
            in capsys.readouterr().out


def test_a2_parse_takes_top_with_m9_and_refuses_it_without(fixes, capsys):
    from console import run_logger
    args = run_logger.parse_pipeline_args(['--no-gui', '--grasp-width-outline', 'top'])
    assert args.grasp_width_outline == 'top' and args.m9 == 'on'
    for value in ('top', 'on'):
        with pytest.raises(SystemExit):
            run_logger.parse_pipeline_args(['--no-gui', '--grasp-width-outline', value,
                                            '--m9', 'off'])
        assert f'--grasp-width-outline {value} needs --m9 on (got --m9 off)' \
            in capsys.readouterr().err
    with pytest.raises(SystemExit):
        run_logger.parse_pipeline_args(['--no-gui', '--grasp-width-outline', 'slice'])


def test_a2_is_the_default_with_m9_and_off_without_it(capsys):
    """Hani, 4 Dec 2026 ("A2 top band, switch it on"): unset, the flag is
    top with --m9 on (the default) and off with --m9 off, which parses
    without an error; a value given is kept; B and D stay off (C has its own
    default, the test below)."""
    from console import run_logger
    args = run_logger.parse_pipeline_args(['--no-gui'])
    assert (args.m9, args.grasp_width_outline) == ('on', 'top')
    assert (args.grasp_fit_first, args.fitted_size_uncapped) == ('off',) * 2
    assert run_logger.parse_pipeline_args(['--no-gui', '--m9', 'off']).grasp_width_outline == 'off'
    for value in ('off', 'on', 'top'):
        assert run_logger.parse_pipeline_args(
            ['--no-gui', '--grasp-width-outline', value]).grasp_width_outline == value
    assert run_logger.parse_pipeline_args(
        ['--no-gui', '--grasp-width-outline', 'off', '--m9', 'off']).grasp_width_outline == 'off'
    assert capsys.readouterr().err == ''


def test_c_is_the_default_with_m9_and_off_without_it(capsys):
    """Hani, 4 Dec 2026 (his card "On" for fix C): unset, --grasp-aim-fitted
    is on with --m9 on (the default) and off with --m9 off, which parses
    without an error; a value given is kept; on without M9 is refused as
    before."""
    from console import run_logger
    assert run_logger.parse_pipeline_args(['--no-gui']).grasp_aim_fitted == 'on'
    assert run_logger.parse_pipeline_args(['--no-gui', '--m9', 'off']).grasp_aim_fitted == 'off'
    for value in ('off', 'on'):
        assert run_logger.parse_pipeline_args(
            ['--no-gui', '--grasp-aim-fitted', value]).grasp_aim_fitted == value
    assert capsys.readouterr().err == ''
    with pytest.raises(SystemExit) as e:
        run_logger.parse_pipeline_args(['--no-gui', '--grasp-aim-fitted', 'on', '--m9', 'off'])
    assert e.value.code == 2
    assert '--grasp-aim-fitted on needs --m9 on (got --m9 off)' in capsys.readouterr().err


DRIVER = REPO / 'tampura_bridge' / 'run_bridge_on_finddice.py'
# The driver's argv after --global-seed 0, with the value --grasp-aim-fitted
# resolves to.
DRIVER_C_CASES = [
    ((), 'on'),                                         # unset, M9 on: C
    (('--m9', 'off'), 'off'),                           # unset without M9: off, no error
    (('--grasp-aim-fitted', 'off'), 'off'),
    (('--grasp-aim-fitted', 'on'), 'on'),
]
# The driver's argv after --global-seed 0, with the value --grasp-width-outline
# resolves to.
DRIVER_A2_CASES = [
    ((), 'top'),                                        # unset, M9 on: A2
    (('--m9', 'off'), 'off'),                           # unset without M9: off, no error
    (('--grasp-width-outline', 'off'), 'off'),
    (('--grasp-width-outline', 'on'), 'on'),
    (('--grasp-width-outline', 'top'), 'top'),
]


def _driver_main():
    (main,) = [n for n in ast.parse(DRIVER.read_text(encoding='utf-8')).body
               if isinstance(n, ast.FunctionDef) and n.name == 'main']
    return main


def _driver_args(monkeypatch, *argv):
    """The driver's arguments for argv as its main() resolves them: the
    statements from 'ap = argparse.ArgumentParser()' through
    'a = ap.parse_args()' and the pipeline_args rules right after it
    (pipeline_args._check_<name>(a, ap)), run from its source, so without
    their trees (bridge_policy stands in by DRAW_KINDS, which feeds one help
    text)."""
    import pipeline_args
    main = _driver_main()
    texts = [ast.unparse(s) for s in main.body]
    start = texts.index('ap = argparse.ArgumentParser()')
    end = texts.index('a = ap.parse_args()')
    while texts[end + 1].startswith('pipeline_args._check_'):
        end += 1
    ns = {'argparse': argparse, 'os': os, 'time': time, 'pipeline_args': pipeline_args,
          'bridge_policy': SimpleNamespace(DRAW_KINDS=('boxels', 'cameras'))}
    monkeypatch.setattr(sys, 'argv', [DRIVER.name, '--global-seed', '0', *argv])
    exec(compile(ast.Module(body=main.body[start:end + 1], type_ignores=[]), str(DRIVER), 'exec'), ns)
    return ns['a']


def _driver_switches(monkeypatch, *argv):
    """The episode's switches as the driver builds them for argv: its one
    EpisodeConfig(switches=...) literal, evaluated with those arguments, and
    the 'eye' entry set after it.  exec and eval here run the repository's
    own source, as tools/readable/pin_outputs.py driver_config does."""
    from acting import slip_fixes
    a = _driver_args(monkeypatch, *argv)
    (cfg,) = [n for n in ast.walk(_driver_main()) if isinstance(n, ast.Call)
              and ast.unparse(n.func) == 'bridge_policy.EpisodeConfig']
    (literal,) = [k.value for k in cfg.keywords if k.arg == 'switches']
    switches = eval(compile(ast.Expression(body=literal), str(DRIVER), 'eval'),
                    {'a': a, 'slip_fixes': slip_fixes})
    switches['eye'] = a.eye
    return switches


def test_a2_the_bridge_takes_the_flag_unset_and_records_the_resolved_value():
    """The find_dice driver (read from its source: it imports TAMPURA's
    trees) declares top for this flag only, takes it unset, applies
    pipeline_args._check_grasp_fixes right after its parser (before any
    scene is loaded), records a.grasp_width_outline, the resolved value, and
    the pipeline parses the flag with that value."""
    tree = ast.parse(DRIVER.read_text(encoding='utf-8'))
    calls = [n for n in ast.walk(tree)
             if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and n.func.attr == 'add_argument' and n.args
             and isinstance(n.args[0], ast.Constant)
             and n.args[0].value == '--grasp-width-outline']
    assert len(calls) == 1
    kw = {k.arg: ast.literal_eval(k.value) for k in calls[0].keywords}
    assert tuple(kw['choices']) == ('off', 'on', 'top') and kw['default'] is None
    assert 'import pipeline_args' in [ast.unparse(n) for n in tree.body]
    texts = [ast.unparse(s) for s in _driver_main().body]
    after = texts[texts.index('a = ap.parse_args()') + 1:]
    rules = after[:[t.startswith('pipeline_args._check_') for t in after].index(False)]
    assert 'pipeline_args._check_grasp_fixes(a, ap)' in rules
    recorded = [v for n in ast.walk(tree) if isinstance(n, ast.Dict)
                for k, v in zip(n.keys, n.values)
                if isinstance(k, ast.Constant) and k.value == 'grasp_width_outline']
    assert len(recorded) == 1
    assert isinstance(recorded[0], ast.Attribute) and recorded[0].attr == 'grasp_width_outline'
    from console import run_logger
    argv = ['--no-gui', '--goal', 'holding', '--grasp-width-outline', 'top', '--m9', 'on']
    assert run_logger.parse_pipeline_args(argv).grasp_width_outline == 'top'


@pytest.mark.parametrize('argv,want', DRIVER_A2_CASES)
def test_a2_the_bridge_value_is_the_tables_and_reaches_the_pipeline(monkeypatch, argv, want):
    """The episode records the resolved value (bridge_episode.json writes
    dict(cfg.switches)), our table resolves the same flags to the same value,
    and the pipeline parses that value from the argv policy.py builds."""
    from console import run_logger
    from test_bridge_corridor_passthrough import _pipeline_argv
    switches = _driver_switches(monkeypatch, *argv)
    assert switches['grasp_width_outline'] == want
    assert run_logger.parse_pipeline_args(['--no-gui', *argv]).grasp_width_outline == want
    assert run_logger.parse_pipeline_args(_pipeline_argv(switches)).grasp_width_outline == want


@pytest.mark.parametrize('argv,want', DRIVER_C_CASES)
def test_c_the_bridge_value_is_the_tables_and_reaches_the_pipeline(monkeypatch, argv, want):
    """Fix C in the bridge as fix A above: the driver takes the flag unset
    (its one add_argument for it has default None), records the resolved
    value, our table resolves the same flags to the same value, and the
    pipeline parses that value from the argv policy.py builds."""
    from console import run_logger
    from test_bridge_corridor_passthrough import _pipeline_argv
    calls = [n for n in ast.walk(_driver_main())
             if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and n.func.attr == 'add_argument' and n.args
             and isinstance(n.args[0], ast.Constant) and n.args[0].value == '--grasp-aim-fitted']
    assert len(calls) == 1
    kw = {k.arg: ast.literal_eval(k.value) for k in calls[0].keywords}
    assert tuple(kw['choices']) == ('off', 'on') and kw['default'] is None
    switches = _driver_switches(monkeypatch, *argv)
    assert switches['grasp_aim_fitted'] == want
    assert run_logger.parse_pipeline_args(['--no-gui', *argv]).grasp_aim_fitted == want
    assert run_logger.parse_pipeline_args(_pipeline_argv(switches)).grasp_aim_fitted == want


def test_c_the_bridge_refuses_on_without_m9(monkeypatch, capsys):
    with pytest.raises(SystemExit) as e:
        _driver_args(monkeypatch, '--grasp-aim-fitted', 'on', '--m9', 'off')
    assert e.value.code == 2
    assert '--grasp-aim-fitted on needs --m9 on (got --m9 off)' in capsys.readouterr().err


@pytest.mark.parametrize('value', ['top', 'on'])
def test_a2_the_bridge_refuses_a_given_value_without_m9(monkeypatch, capsys, value):
    with pytest.raises(SystemExit) as e:
        _driver_args(monkeypatch, '--grasp-width-outline', value, '--m9', 'off')
    assert e.value.code == 2
    assert f'--grasp-width-outline {value} needs --m9 on (got --m9 off)' in capsys.readouterr().err


def test_a2_the_real_driver_refuses_top_without_m9_before_any_scene(tmp_path):
    pytest.importorskip('tampura')      # the driver imports their trees (WSL)
    from test_bridge_corridor_passthrough import _driver
    rc, out = _driver(tmp_path, '--global-seed', '0', '--grasp-width-outline', 'top', '--m9', 'off')
    assert rc == 2, out
    assert '--grasp-width-outline top needs --m9 on (got --m9 off)' in out, out
    assert 'Loading scene from' not in out, out


def test_a2_main_sets_the_slice_from_the_executors_constants():
    from acting import execution
    assert (execution._GRASP_MARGIN_FROM_TOP + execution._FINGER_TIP_REACH
            == pytest.approx(PAD_SLICE))
    # The default contact floor is the fingertips' reach plus 2 mm (BF#78);
    # A2's slice does not change it.
    assert execution._FINGER_TIP_DEPTH == pytest.approx(execution._FINGER_TIP_REACH + 0.002)
    # execute_pick reads the module's margin: no local of the same name.
    src = inspect.getsource(execution.execute_pick)
    assert 'cube_top_z - _GRASP_MARGIN_FROM_TOP' in src
    assert '_GRASP_MARGIN_FROM_TOP =' not in src
    main_src = (REPO / 'test_full_pipeline.py').read_text(encoding='utf-8')
    assert 'execution._GRASP_MARGIN_FROM_TOP + execution._FINGER_TIP_REACH' in main_src
    assert "getattr(args, 'grasp_width_outline', 'off') == 'top' else None)" in main_src
    # Only fix A takes top; the other three switch on for on alone.
    assert "('width_outline', 'grasp_width_outline', ('on', 'top'))," in main_src
    assert "getattr(args, _flag, 'off') in _values" in main_src
    # The run record keeps the value parsed (off, on or top; unset, top with
    # --m9 on and off with --m9 off).
    assert ("\"grasp_width_outline\": getattr(args, 'grasp_width_outline', 'off'),"
            in main_src)


# ----- B: no blind box grasp --------------------------------------------------

def test_b_unfitted_body_waits_for_one_complete_wrist_view(fixes):
    fixes['fit_first'] = True
    b = boxel(box=(0.04, 0.04))
    b.pose_radius = 0.001                       # well inside the box margin
    assert pose_belief.awaiting_fit(b)
    assert not pose_belief.pose_known(b, 0.04, 0.076, 0.005)
    assert pose_belief.look_eligible(b, 0.04, 0.076, 0.005)
    pose_belief.record_detection(b, det(valid=False, box=(0.04, 0.04)), 'eye', True)
    assert pose_belief.awaiting_fit(b)          # an eye view does not count
    pose_belief.record_detection(b, det(valid=False, box=(0.04, 0.04)), 'wrist', False)
    assert pose_belief.awaiting_fit(b)          # nor a partial wrist view
    pose_belief.record_detection(b, det(valid=False, box=(0.04, 0.04)), 'wrist', True)
    assert not pose_belief.awaiting_fit(b)      # the fallback: the box sizes it
    assert pose_belief.pose_known(b, 0.04, 0.076, 0.005)
    pose_belief.mark_pose_unknown(b)            # it moved: wait again
    assert pose_belief.awaiting_fit(b)


def test_b_box_too_wide_still_looked_at(fixes):
    fixes['fit_first'] = True
    b = boxel(box=(0.09, 0.09))
    assert pose_belief.believed_margin(b, 0.04, 0.076, 0.005) is None
    assert pose_belief.look_eligible(b, 0.04, 0.076, 0.005)
    fixes['fit_first'] = False
    assert not pose_belief.look_eligible(b, 0.04, 0.076, 0.005)


def test_b_needs_m8_and_m9_and_leaves_fitted_bodies(fixes):
    fixes['fit_first'] = True
    b = boxel(box=(0.04, 0.04))
    assert pose_belief.awaiting_fit(b)
    for switch in ('M8', 'M9'):
        pose_belief.SWITCHES[switch] = False
        assert not pose_belief.awaiting_fit(b), switch
        pose_belief.SWITCHES[switch] = True
    pose_belief.record_detection(b, det(ext=(0.04, 0.04), box=(0.04, 0.04)), 'eye', True)
    assert pose_belief.uses_fitted_pose(b) and not pose_belief.awaiting_fit(b)


def test_b_every_move_resets_the_wait(fixes):
    # The commanded place and the disturbed pose both reset the count.
    fixes['fit_first'] = True
    for mark in (pose_belief.mark_pose_commanded, pose_belief.mark_pose_unknown,
                 pose_belief.note_moved):
        b = boxel(box=(0.04, 0.04))
        pose_belief.record_detection(b, det(valid=False, box=(0.04, 0.04)), 'wrist', True)
        assert not pose_belief.awaiting_fit(b)
        mark(b)
        assert pose_belief.awaiting_fit(b), mark.__name__


def test_b_parse_refuses_without_m8(fixes, capsys):
    from console import run_logger
    with pytest.raises(SystemExit):
        run_logger.parse_pipeline_args(['--no-gui', '--grasp-fit-first', 'on', '--m8', 'off'])
    assert '--grasp-fit-first on needs --m8 on and --m9 on (got --m8 off)' \
        in capsys.readouterr().err
    run_logger.parse_pipeline_args(['--no-gui', '--m8', 'off'])        # alone it parses
    args = run_logger.parse_pipeline_args(['--no-gui'])
    assert (args.grasp_width_outline, args.grasp_fit_first, args.grasp_aim_fitted,
            args.fitted_size_uncapped) == ('top', 'off', 'on', 'off')    # A2 and C by default (4 Dec)


# ----- C: one aim point -------------------------------------------------------

def test_c_aim_is_the_fitted_centre_else_the_box_centre(fixes):
    b = boxel(box=(0.07, 0.06), centre=(0.5, 0.1))
    assert np.allclose(pose_belief.pick_aim_xy(b), [0.5, 0.1])
    b.yaw, b.yaw_valid, b.body_extents = 0.3, True, np.array([0.05, 0.05, 0.14])
    b.rect_center = np.array([0.505, 0.098])
    assert np.allclose(pose_belief.pick_aim_xy(b), [0.505, 0.098])
    b.rect_center = None
    assert np.allclose(pose_belief.pick_aim_xy(b), [0.5, 0.1])


def test_c_refused_rectangle_still_renews_the_centre(fixes):
    fixes['aim_fitted'] = True
    b = boxel(box=(0.06, 0.06))
    assert pose_belief.record_detection(b, det(ext=(0.037, 0.075)), 'wrist', True)
    later = det(ext=(0.053, 0.053), centre=(0.004, 0.0))
    assert pose_belief.record_detection(b, later, 'wrist', True)
    assert np.allclose(b.body_extents[:2], [0.037, 0.075])          # refused, as today
    assert np.allclose(b.rect_center, [0.004, 0.0])
    fixes['aim_fitted'] = False
    assert not pose_belief.record_detection(b, det(ext=(0.053, 0.053), centre=(0.008, 0.0)),
                                            'wrist', True)
    assert np.allclose(b.rect_center, [0.004, 0.0])


def test_c_box_writes_keep_move_or_drop_the_centre(fixes):
    b = boxel(centre=(0.5, 0.0))
    b.yaw, b.yaw_valid, b.body_extents = 0.0, True, np.array([0.05, 0.05, 0.14])
    b.rect_center = np.array([0.5, 0.0])
    pose_belief.aim_after_box_write(b, [0.4, 0.0], False)            # switch off
    assert b.rect_center is not None
    fixes['aim_fitted'] = True
    pose_belief.aim_after_box_write(b, [0.49, 0.0], False)           # 10 mm: jitter
    assert np.allclose(b.rect_center, [0.5, 0.0])
    pose_belief.aim_after_box_write(b, [0.48, 0.0], True)            # renewed by its view
    assert b.rect_center is not None
    pose_belief.aim_after_box_write(b, None, False, set_to=[0.6, 0.1])
    assert np.allclose(b.rect_center, [0.6, 0.1])
    pose_belief.aim_after_box_write(b, [0.40, 0.0], False)           # 100 mm: it moved
    assert b.rect_center is None
    b.rect_center = np.array([0.5, 0.0])
    pose_belief.aim_after_box_write(b, None, False, drop=True, why='stacked')
    assert b.rect_center is None


def test_c_contact_target_aims_at_the_fitted_centre(fixes):
    from planning import streams
    b = boxel(box=(0.07, 0.07), centre=(0.5, 0.0))
    b.yaw, b.yaw_valid, b.body_extents = 0.2, True, np.array([0.05, 0.05, 0.14])
    b.rect_center = np.array([0.507, 0.003])
    s = SimpleNamespace(registry=SimpleNamespace(get_boxel=lambda i: b),
                        surface_z_default=0.0, contact_floor=0.0,
                        CONTACT_TOP_CLEARANCE=streams.BoxelStreams.CONTACT_TOP_CLEARANCE)
    g = SimpleNamespace(position=np.array([0.0, 0.0, 0.1]))
    off = streams.BoxelStreams.contact_target(s, 'o', b, g)
    assert np.allclose(off[:2], [0.5, 0.0])
    fixes['aim_fitted'] = True
    on = streams.BoxelStreams.contact_target(s, 'o', b, g)
    assert np.allclose(on[:2], [0.507, 0.003]) and on[2] == pytest.approx(off[2])


def test_c_a_complete_view_moves_the_centre_only_after_a_box_by_the_same_camera(fixes):
    # REVIEW_BUILD S3 and R2-2: that view re-set the radius around the new
    # box, so the aim follows the box, when the box before it carried the
    # same camera's completion; a partial view, a box by the other camera
    # or by none (a commanded place) keeps the centre.
    fixes['aim_fitted'] = True
    b = boxel(centre=(0.5, 0.0))
    assert pose_belief.record_detection(b, det(ext=(0.05, 0.05), centre=(0.5, 0.0)), 'eye', True)

    def write(dx, camera, complete):
        old = pose_belief._box_centre_xy(b).copy()
        b.min_corner[0] += dx
        b.max_corner[0] += dx
        seen = det(valid=False, centre=pose_belief._box_centre_xy(b), box=(0.058, 0.058))
        renewed = pose_belief.record_detection(b, seen, camera, complete)
        pose_belief.aim_after_box_write(b, old, renewed, camera=camera, complete=complete)

    def centre_x():
        return None if b.rect_center is None else round(float(b.rect_center[0]), 6)
    write(0.004, 'eye', False)
    assert centre_x() == 0.5                                         # partial: kept
    write(0.004, 'eye', True)
    assert centre_x() == 0.504                                       # eye after eye: moves
    write(0.004, 'wrist', True)
    assert centre_x() == 0.504                                       # after the eye's box: kept
    write(0.004, 'eye', True)
    assert centre_x() == 0.504                                       # after the wrist's box: kept
    write(0.004, 'eye', True)
    assert centre_x() == 0.508                                       # eye after eye: moves
    pose_belief.aim_after_box_write(b, None, False, set_to=[0.6, 0.0], why='commanded place')
    write(0.004, 'eye', True)
    assert centre_x() == 0.6                                         # after no camera's box: kept
    write(0.004, 'eye', True)
    assert centre_x() == 0.604
    write(0.02, 'eye', True)
    assert b.rect_center is None                                     # over 15 mm: dropped


def test_c_pose_unknown_drops_the_centre(fixes):
    b = boxel(centre=(0.5, 0.0))
    b.yaw, b.yaw_valid, b.body_extents = 0.0, True, np.array([0.05, 0.05, 0.14])
    b.rect_center = np.array([0.503, 0.0])
    pose_belief.mark_pose_unknown(b)                                 # switch off: kept
    assert b.rect_center is not None
    fixes['aim_fitted'] = True
    pose_belief.mark_pose_unknown(b)
    assert b.rect_center is None and b._box_cam is None
    assert np.allclose(pose_belief.pick_aim_xy(b), [0.5, 0.0])


def _exec_case(monkeypatch, complete, rect_center=(0.505, 0.098)):
    from acting import execution
    monkeypatch.setattr(execution, 'detection_complete', lambda *a: complete)
    b = boxel(box=(0.06, 0.06), centre=(0.5, 0.1))
    b.yaw, b.yaw_valid, b.body_extents = 0.3, True, np.array([0.05, 0.05, 0.14])
    b.rect_center = None if rect_center is None else np.array(rect_center)
    env = SimpleNamespace(_depth_buffer_to_meters=lambda d: d,
                          _view_and_projection_matrices=lambda: (None, None))
    fresh = SimpleNamespace(yaw_valid=True, rect_center=np.array([0.51, 0.09]))
    aabb = (b.min_corner.copy(), b.max_corner.copy())
    shift = np.array([0.003, -0.002])
    est = np.array([0.5 + shift[0], 0.1 + shift[1], 0.07])
    return execution, b, env, fresh, aabb, shift, est


def test_c_executor_aims_at_the_fresh_centre_only_from_a_complete_render(monkeypatch, fixes):
    # REVIEW_BUILD S2, REVIEW e-F4-2: the arm above the body can hide part
    # of its top, so only a complete pre-descent render gives the aim.
    fixes['aim_fitted'] = True
    box_after = ([0, 0, 0], [1, 1, 1])
    ex, b, env, fresh, aabb, shift, est = _exec_case(monkeypatch, True)
    aim = ex._aim_fitted_xy(env, b, 'o', aabb, fresh, None, est, (0, 0, 'd', 's'), box_after)
    assert np.allclose(aim, [0.51, 0.09])
    ex, b, env, fresh, aabb, shift, est = _exec_case(monkeypatch, False)
    aim = ex._aim_fitted_xy(env, b, 'o', aabb, fresh, None, est, (0, 0, 'd', 's'), box_after)
    assert np.allclose(aim, np.array([0.505, 0.098]) + shift)     # held centre + shift
    ex, b, env, fresh, aabb, shift, est = _exec_case(monkeypatch, True)
    reg = np.array([0.5, 0.1, 0.07])                                # no re-observation
    aim = ex._aim_fitted_xy(env, b, 'o', aabb, None, 'not seen', reg, None, None)
    assert np.allclose(aim, [0.505, 0.098])                          # the held centre
    ex, b, env, fresh, aabb, shift, est = _exec_case(monkeypatch, False, rect_center=None)
    aim = ex._aim_fitted_xy(env, b, 'o', aabb, fresh, None, est, (0, 0, 'd', 's'), box_after)
    assert np.allclose(aim, np.array([0.5, 0.1]) + shift)          # box centre + shift


def _grasp():
    return SimpleNamespace(position=np.array([0.0, 0.0, 0.1]),
                           orientation=np.array([1.0, 0.0, 0.0, 0.0]))


def test_c_compute_kin_checks_the_reach_at_the_aim(fixes):
    from planning import streams
    b = boxel(box=(0.07, 0.07), centre=(0.5, 0.0))
    b.yaw, b.yaw_valid, b.body_extents = 0.2, True, np.array([0.05, 0.05, 0.14])
    b.rect_center = np.array([0.507, 0.003])
    seen = []
    s = SimpleNamespace(view_boxel_ids=set(), registry=SimpleNamespace(get_boxel=lambda i: b),
                        place_centre=lambda o, bd: np.asarray(bd.center, dtype=float),
                        ee_reachable=lambda t: seen.append(np.asarray(t)) or False,
                        region_reach_aim=lambda *a: None)
    assert list(streams.BoxelStreams.compute_kin_solution(s, 'o', 'o', _grasp())) == []
    fixes['aim_fitted'] = True
    assert list(streams.BoxelStreams.compute_kin_solution(s, 'o', 'o', _grasp())) == []
    assert np.allclose(seen[0][:2], [0.5, 0.0]) and np.allclose(seen[1][:2], [0.507, 0.003])
    assert seen[0][2] == pytest.approx(seen[1][2])


def test_c_blocked_pick_descent_starts_above_the_aim(fixes):
    from planning import pick_blockers
    b = boxel(box=(0.07, 0.07), centre=(0.5, 0.0))
    b.yaw, b.yaw_valid, b.body_extents = 0.2, True, np.array([0.05, 0.05, 0.14])
    b.rect_center = np.array([0.507, 0.003])
    seen = []
    s = SimpleNamespace(robot_id=0, physics_client=0,
                        ee_reachable=lambda t: seen.append(np.asarray(t)) or False)
    assert pick_blockers.descent(s, b, _grasp()) is None
    fixes['aim_fitted'] = True
    assert pick_blockers.descent(s, b, _grasp()) is None
    assert np.allclose(seen[0][:2], [0.5, 0.0]) and np.allclose(seen[1][:2], [0.507, 0.003])


# ----- D: no 76 mm cut --------------------------------------------------------

def test_d_wide_body_stored_as_measured_and_refused(fixes):
    b = boxel(box=(0.09, 0.03))
    pose_belief.record_detection(b, det(ext=(0.09, 0.03), box=(0.09, 0.03)), 'wrist', True)
    assert b.body_extents[0] == pytest.approx(0.076)                 # today: cut
    fixes['size_uncapped'] = True
    c = boxel(box=(0.09, 0.03))
    pose_belief.record_detection(c, det(ext=(0.09, 0.03), box=(0.09, 0.03)), 'wrist', True)
    assert c.body_extents[0] == pytest.approx(0.09)
    # From the rectangle alone (no box): today the cut stored 76 mm, so the
    # family pinching along the body passes the 76 mm span gate; with D the
    # measured 90 mm fails it.  The family across (30 mm) stays either way.
    def passing(bd):
        spans = [s for _, s in pose_belief.fitted_grasp_candidates(
            bd.yaw, bd.body_extents, 0.005)]
        return sorted(round(s, 6) for s in spans if s <= 0.076 + 1e-9)
    assert passing(b) == [0.03, 0.076]
    assert passing(c) == [0.03]
