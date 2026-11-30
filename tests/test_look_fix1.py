"""
Tests of the two look fixes of 30 Nov 2026 (tracks/shadows/STATE.md, "Switch
on by default"), without a simulator:

  * look_views.without_other_bodies: an object's widened look goal drops the
    points that lie inside another registered body's believed box (seed 784:
    blue 9 mm from red, red's pose radius 21.6 mm);
  * look_action._hidden: the box a still_blocked region is cut to is the
    look's own unseen box, so the points behind a body standing at the region
    (a cell's caster), which the sense does not count, stay in it
    (tracks/look/PLAN.md 11.14 and 11.16).
"""

from types import SimpleNamespace

import numpy as np

from sensing import look_action, look_views
from sensing.perception import sense_ray_slices


def _boxel(bid, lo, hi, radius=0.0):
    return SimpleNamespace(id=bid, min_corner=np.asarray(lo, dtype=float),
                           max_corner=np.asarray(hi, dtype=float), pose_radius=radius)


# ----- without_other_bodies -----------------------------------------------------

# Seed 784's geometry (run_2026-11-27_19-23-40): red's believed box, its pose
# radius, and blue (about 38 mm wide) standing about 9 mm beside red in x.
RED = _boxel('red_object', [0.0347, 0.2273, 0.325], [0.0891, 0.2817, 0.4119], 0.0216)
BLUE_LO, BLUE_HI = np.array([0.098, 0.278, 0.325]), np.array([0.136, 0.316, 0.363])


def _all_points(goal):
    return np.vstack([np.asarray(s).reshape(-1, 3) for s in goal.slices]
                     + [np.asarray(goal.probe).reshape(-1, 3)])


def test_the_grown_goal_reaches_into_the_neighbour_without_the_fix():
    goal = look_views.object_goal(RED)
    pts = _all_points(goal)
    assert look_views.points_in_box(pts, BLUE_LO, BLUE_HI).any()


def test_no_point_inside_the_neighbour_is_left():
    goal = look_views.object_goal(RED)
    boxes = [('red_object', RED.min_corner, RED.max_corner), ('blue_object', BLUE_LO, BLUE_HI)]
    cut = look_views.without_other_bodies(goal, boxes)
    pts = _all_points(cut)
    assert len(pts) > 0
    assert not look_views.points_in_box(pts, BLUE_LO, BLUE_HI).any()
    # every point outside the neighbour (grown by the content tolerance) stays
    before = _all_points(goal)
    outside = ~look_views.points_in_box(before, BLUE_LO, BLUE_HI)
    assert len(pts) == int(np.count_nonzero(outside))
    # the goal's own box and tolerance are unchanged
    assert np.allclose(cut.lo, goal.lo) and np.allclose(cut.hi, goal.hi)
    assert cut.tol == goal.tol and cut.kind == 'object'


def test_the_goal_itself_and_far_bodies_take_nothing():
    goal = look_views.object_goal(RED)
    far = ('green_object', np.array([0.5, 0.5, 0.325]), np.array([0.55, 0.55, 0.45]))
    cut = look_views.without_other_bodies(goal, [('red_object', RED.min_corner, RED.max_corner), far])
    assert len(_all_points(cut)) == len(_all_points(goal))


def test_a_region_goal_is_unchanged():
    region = look_views.region_goal(_boxel('unseen_009', [0.0, 0.0, 0.325], [0.1, 0.1, 0.4]))
    cut = look_views.without_other_bodies(region, [('blue_object', BLUE_LO, BLUE_HI)])
    assert cut is region


def test_a_slice_wholly_inside_a_neighbour_keeps_its_points():
    goal = look_views.object_goal(_boxel('tiny', [0.0, 0.0, 0.3], [0.01, 0.01, 0.31]))
    cut = look_views.without_other_bodies(
        goal, [('big', np.array([-1.0, -1.0, 0.0]), np.array([1.0, 1.0, 1.0]))])
    assert len(_all_points(cut)) == len(_all_points(goal))


# ----- the look's own unseen box --------------------------------------------------

REGION = _boxel('cell', [0.0, 0.0, 0.325], [0.10, 0.10, 0.40])
CASTER = 7


def _stub_render(monkeypatch, hidden_from_x):
    """Every endpoint in view; an endpoint with x >= hidden_from_x has the
    caster's surface in front of it, the others nothing."""
    def interceptors(points, depth_m, seg, view, proj):
        pts = np.asarray(points, dtype=float).reshape(-1, 3)
        icp = pts[:, 0] >= hidden_from_x
        return icp, np.where(icp, CASTER, -1), np.ones(len(pts), dtype=bool)
    monkeypatch.setattr(look_action, 'first_surface_interceptors', interceptors)
    return (None, None, None, None)


def test_points_behind_a_body_at_the_region_stay_in_the_cut_box(monkeypatch):
    render = _stub_render(monkeypatch, 0.06)
    # The caster stands at the region; its believed box holds none of the
    # endpoints it hides, so they are hidden, not the caster itself.
    content = {CASTER: (np.array([0.12, 0.0, 0.325]), np.array([0.16, 0.10, 0.45]))}
    frac, box = look_action._hidden(REGION, render, set(), content, None)
    assert frac > 0.0 and box is not None
    lo, hi = box
    slices, _ = sense_ray_slices(REGION.min_corner, REGION.max_corner)
    xs = np.concatenate([np.asarray(s.points)[:, 0] for s in slices])
    assert lo[0] <= xs[xs >= 0.06].min() and hi[0] >= xs[xs >= 0.06].max()
    assert lo[0] > REGION.min_corner[0]                 # the seen part is cut away
    assert np.all(lo >= REGION.min_corner - 1e-12) and np.all(hi <= REGION.max_corner + 1e-12)


def test_a_region_seen_whole_has_no_unseen_box(monkeypatch):
    render = _stub_render(monkeypatch, 1.0)            # nothing in front of any point
    frac, box = look_action._hidden(REGION, render, set(), {}, None)
    assert frac == 0.0 and box is None


def test_the_fraction_alone_is_unchanged(monkeypatch):
    render = _stub_render(monkeypatch, 0.06)
    content = {CASTER: (np.array([0.12, 0.0, 0.325]), np.array([0.16, 0.10, 0.45]))}
    assert look_action._hidden_fraction(REGION, render, set(), content, None) == \
        look_action._hidden(REGION, render, set(), content, None)[0]
