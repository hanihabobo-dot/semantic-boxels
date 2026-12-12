"""The seen rule (Hani, 10 Dec 2026, "ok" about 23:05): at the first picture a
voxel the minimum boxel size keeps whole while the picture shows part of it
counts as seen, and is dropped whole, when no whole cube of the scene's
smallest object fits in its part out of sight (Hani, 11 Dec 2026: the cube
wholly inside the voxel); nothing is cut, so nothing goes under the minimum
(sensing/arm_eye.py SEEN_WHEN_NO_ROOM, off unless --seen-rule on;
SeenRule; world/free_space.py room_to_hide, seen_when_no_room).

No episode, no simulator: instance 33186's first picture (the arm camera at
the start view, red's believed box, the box today's code makes for red's
shadow, as tests/test_shadow_behind.py has them), small boxes of our own, and
the scene presets' declared sizes.
"""
import ast
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sensing import arm_eye  # noqa: E402
from world import uniform_grid  # noqa: E402
from world import world_scenes  # noqa: E402
from world.boxel_data import BoxelData, BoxelType  # noqa: E402
from world.free_space import clip_box, room_to_hide, seen_when_no_room, split_mixed  # noqa: E402
from world.shadow_calculator import behind_pieces, behind_planes  # noqa: E402

TABLE_Z = 0.325
WINDOW = ((-0.1, 0.70), (-0.40, 0.40))      # boxel_env's safe placement window
CUBE = 0.03                                  # random pairs at scale 1: 2 x 0.015 m
# Instance 33186's first picture (setup_counts/before/s33186_ours_auto, eye.jsonl):
# the camera looks along +x, 30 degrees down, the image's horizon level.
CAMERA = np.array([-0.2202, 0.0595, 0.6656])
TARGET = np.array([0.6458, 0.0595, 0.1656])
RED = (np.array([0.1549, -0.1266, 0.325]), np.array([0.2102, -0.0713, 0.4533]))
SHADOW_BOX = (np.array([0.2102, -0.2392, 0.325]), np.array([0.4705, -0.0713, 0.4533]))
MINIMUM = 0.138                              # its automatic minimum boxel size


def _pose(camera, target):
    f = (target - camera) / np.linalg.norm(target - camera)
    right = np.cross(f, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    pose = np.eye(4)
    pose[:3, 0], pose[:3, 1], pose[:3, 2], pose[:3, 3] = right, np.cross(f, right), f, camera
    return pose


POSE = _pose(CAMERA, TARGET)


def _red():
    return BoxelData(id='red_object', boxel_type=BoxelType.OBJECT, min_corner=RED[0].copy(),
                     max_corner=RED[1].copy(), object_name='red_object')


def _split(rule=None, floor=MINIMUM):
    """The unseen voxels of the window, as high as the minimum (UNSEEN_TOP)."""
    seen_whole = rule.test([RED], 'unseen') if rule is not None else None
    return arm_eye.unseen_pieces(POSE, (WINDOW[0][0], WINDOW[1][0], TABLE_Z),
                                 (WINDOW[0][1], WINDOW[1][1], TABLE_Z + floor), floor,
                                 seen_whole=seen_whole)


def _key(box):
    return tuple(np.round(np.concatenate([box[0], box[1]]), 6))


def _hidden_cubes_inside(lo, hi, rule, blocks, step=0.002):
    """A plain search: the cubes of the rule's side standing on the table
    wholly inside [lo, hi] (Hani's loose test), low corners every ``step``,
    clear of the blocks, each judged on points ``step`` apart over its faces
    (out of the frame or behind a block); the number found out of sight."""
    side = rule.side
    lo, hi = np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)
    if lo[2] > rule.table_z + 1e-6 or hi[2] < rule.table_z + side - 1e-9:
        return 0
    xs = np.arange(lo[0], hi[0] - side + 1e-12, step)
    ys = np.arange(lo[1], hi[1] - side + 1e-12, step)
    gx, gy = np.meshgrid(xs, ys, indexing='ij')
    low = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, rule.table_z)])
    for b_lo, b_hi in blocks:
        low = low[~np.all((low < b_hi) & (low + side > b_lo), axis=1)]
    t = np.linspace(0.0, side, int(np.ceil(side / step)) + 1)
    u, v = (g.ravel() for g in np.meshgrid(t, t, indexing='ij'))
    faces = []
    for ax in range(3):
        o1, o2 = [i for i in range(3) if i != ax]
        for w in (0.0, side):
            f = np.empty((len(u), 3))
            f[:, ax], f[:, o1], f[:, o2] = w, u, v
            faces.append(f)
    offs = np.unique(np.vstack(faces), axis=0)
    behind = [behind_planes(rule.camera, b_lo, b_hi) for b_lo, b_hi in blocks]
    found = 0
    for i in range(0, len(low), 256):
        pts = (low[i:i + 256, None, :] + offs[None]).reshape(-1, 3)
        hidden = np.any(pts @ rule.frame[0].T + rule.frame[1] < 0.0, axis=1)
        for a, b in behind:
            hidden |= np.all(pts @ a.T + b >= -1e-9, axis=1)
        found += int(hidden.reshape(-1, len(offs)).all(axis=1).sum())
    return found


# ----- the core: room_to_hide ------------------------------------------------------------

# A frame of one plane: in sight is x <= 0.5 (a @ p + b >= 0 with a = -x, b = 0.5).
HALF = (np.array([[-1.0, 0.0, 0.0]]), np.array([0.5]))


def test_a_band_out_of_sight_narrower_than_the_cube_leaves_no_room():
    """Out of sight is x > 0.5: a box reaching 2 cm past it holds no 3 cm
    cube there, one reaching 3.1 cm past it does, one reaching 10 cm does."""
    assert not room_to_hide((0.30, 0.0, 0.0), (0.52, 0.2, 0.1), CUBE, HALF)
    assert room_to_hide((0.30, 0.0, 0.0), (0.531, 0.2, 0.1), CUBE, HALF)
    assert room_to_hide((0.45, 0.0, 0.0), (0.60, 0.2, 0.1), CUBE, HALF)


def test_an_object_may_hide_across_a_voxels_border():
    """With a window to stay in, the cube need only reach into the box: the
    box reaching 2 cm past x = 0.5 holds no cube out of sight, but a cube
    across its border is out of sight; not when the window ends with the box;
    never for a box wholly in sight; and half a millimetre of the box out of
    sight is enough when the space beyond it is out of sight too."""
    wide = ((0.0, 1.0), (-1.0, 1.0))
    assert room_to_hide((0.30, 0.0, 0.0), (0.52, 0.2, 0.1), CUBE, HALF, domain=wide)
    assert not room_to_hide((0.30, 0.0, 0.0), (0.52, 0.2, 0.1), CUBE, HALF,
                            domain=((0.0, 0.52), (-1.0, 1.0)))
    assert not room_to_hide((0.30, 0.0, 0.0), (0.49, 0.2, 0.1), CUBE, HALF, domain=wide)
    assert room_to_hide((0.30, 0.0, 0.0), (0.5005, 0.2, 0.1), CUBE, HALF, domain=wide)


def test_the_cube_stands_on_the_floor_and_fits_inside_the_box():
    """The cube stands on the floor: a box whose floor is above it holds
    none, and a box shorter than the cube on any side holds none."""
    assert not room_to_hide((0.45, 0.0, 0.05), (0.60, 0.2, 0.15), CUBE, HALF, floor_z=0.0)
    assert room_to_hide((0.45, 0.0, 0.0), (0.60, 0.2, 0.15), CUBE, HALF, floor_z=0.0)
    assert not room_to_hide((0.45, 0.0, 0.0), (0.60, 0.02, 0.1), CUBE, HALF)
    assert not room_to_hide((0.45, 0.0, 0.0), (0.60, 0.2, 0.02), CUBE, HALF)


def test_the_cube_may_touch_a_block_but_not_share_volume_with_it():
    """Out of sight is x > 0.5, 10 cm deep; a block fills it but for a 2.5
    cm strip: no room.  Moved so the strip is 3 cm: room, the cube touching
    the block's face."""
    block = ((0.5, -0.1, 0.0), (0.6, 0.175, 0.2))
    assert not room_to_hide((0.45, 0.0, 0.0), (0.60, 0.2, 0.1), CUBE, HALF, blocks=[block])
    block = ((0.5, -0.1, 0.0), (0.6, 0.17, 0.2))
    assert room_to_hide((0.45, 0.0, 0.0), (0.60, 0.2, 0.1), CUBE, HALF, blocks=[block])


def test_out_of_the_frame_the_four_corners_decide_as_a_search_of_the_places_does():
    """Step 1 against a search of 12 by 12 places (the rectangle's corners
    among them) with the arm camera's real frame, for the cube inside the box
    and for the cube reaching into it within the window: were the four
    corners not enough, the search would find a place they miss."""
    rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW)
    (wx, wy), share = rule.window, 1e-6
    rng = np.random.RandomState(0)
    found = {None: 0, 'window': 0}
    for _ in range(40):
        lo = np.array([rng.uniform(-0.1, 0.64), rng.uniform(-0.4, 0.34), TABLE_Z])
        hi = lo + np.array([rng.uniform(0.03, 0.06), rng.uniform(0.03, 0.06), 0.04])
        for mode, domain, (x0, x1), (y0, y1) in (
                (None, None, (lo[0], hi[0] - CUBE), (lo[1], hi[1] - CUBE)),
                ('window', rule.window,
                 (max(lo[0] - CUBE + share, wx[0]), min(hi[0] - share, wx[1] - CUBE)),
                 (max(lo[1] - CUBE + share, wy[0]), min(hi[1] - share, wy[1] - CUBE)))):
            search = any(clip_box((x, y, TABLE_Z), (x + CUBE, y + CUBE, TABLE_Z + CUBE),
                                  rule.frame) is None
                         for x in np.linspace(x0, x1, 12) for y in np.linspace(y0, y1, 12))
            assert room_to_hide(lo, hi, CUBE, rule.frame, domain=domain) == search, (mode, lo, hi)
            found[mode] += search
    assert 0 < found[None] < found['window'] < 40


EVERYTHING = (np.array([[0.0, 0.0, 1.0]]), np.array([10.0]))     # a frame that holds all


def test_behind_one_block_the_polygon_of_places_decides():
    """Step 2: red hides a cube standing just behind it (instance 33186's
    target stood there); beside red's shadow it hides a wedge too thin for
    the cube."""
    planes = behind_planes(CAMERA, *RED)
    behind_red = ((0.21, -0.14, TABLE_Z), (0.27, -0.08, TABLE_Z + 0.04))
    assert room_to_hide(*behind_red, CUBE, EVERYTHING, [planes], [RED])
    wedge = ((0.25, -0.10, TABLE_Z), (0.45, 0.0, TABLE_Z + 0.04))
    assert clip_box(*wedge, planes) is not None                  # red hides part of it
    assert not room_to_hide(*wedge, CUBE, EVERYTHING, [planes], [RED])


# A camera far out on +y, high, and a tall block between it and the box below:
# the block hides x 0.48 to about 0.507 of the box; out of the frame (HALF) is
# x 0.5 to 0.52.  Neither alone holds a 3 cm cube, the two together do.
CAMERA_Y = np.array([0.485, 1.0, 0.5])
WALL = (np.array([0.45, 0.15, 0.0]), np.array([0.505, 0.20, 0.30]))
BOX3 = ((0.48, 0.0, 0.0), (0.52, 0.10, 0.04))


def test_out_of_the_frame_and_behind_a_block_together_the_dense_step_finds_room():
    planes = behind_planes(CAMERA_Y, *WALL)
    assert not room_to_hide(*BOX3, CUBE, HALF)                              # the frame alone
    assert not room_to_hide(*BOX3, CUBE, EVERYTHING, [planes], [WALL])      # the block alone
    assert room_to_hide(*BOX3, CUBE, HALF, [planes], [WALL])                # both: step 3
    # A block 1.5 cm narrower leaves a seen gap of about 1 cm between the two:
    # no cube fits across it.
    narrow = (WALL[0], np.array([0.49, 0.20, 0.30]))
    assert not room_to_hide(*BOX3, CUBE, HALF, [behind_planes(CAMERA_Y, *narrow)], [narrow])


# ----- the split: what the first picture of instance 33186 keeps and drops ---------------

def test_on_33186_the_rule_drops_the_two_voxels_shown_but_for_a_sliver():
    """The build keeps every voxel the minimum (13.8 cm) allows no halving of
    whole; with the rule two voxels the picture shows but for a sliver (99.5 %
    and over 99.9 % in sight; no 3 cm cube out of sight fits in them or
    reaches into them) are dropped, and the rest stays, the voxel 82 % in
    sight with room behind red among them."""
    rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW)
    off = {_key(p): p for p in _split()}
    on = {_key(p): p for p in _split(rule)}
    assert set(on) <= set(off)
    gone = sorted(set(off) - set(on))
    assert [tuple(np.round(k[:2], 2)) + tuple(np.round(k[3:5], 2)) for k in gone] == [
        (0.3, 0.2, 0.5, 0.4), (0.5, -0.4, 0.7, -0.2)]
    assert rule.dropped == {'unseen': 2, 'shadow': 0}
    kept = _key(((0.1, -0.2, TABLE_Z), (0.3, 0.0, TABLE_Z + MINIMUM)))
    assert kept in on


def test_wholly_hidden_voxels_are_kept_and_wholly_seen_ones_dropped_as_before():
    """The rule judges only the voxels the minimum keeps whole while partly
    seen: a voxel with no volume in the frame is kept (its test is never
    asked), a voxel the image holds whole is dropped by the split itself."""
    asked = []

    def seen_whole(lo, hi):
        asked.append((lo.copy(), hi.copy()))
        return True

    def empty(lo, hi):
        return lo[0] >= 0.5          # wholly seen: x >= 0.5

    def full(lo, hi):
        return hi[0] <= 0.25         # wholly hidden: x <= 0.25

    pieces = split_mixed((0.0, 0.0, 0.0), (1.0, 0.1, 0.1), empty, full, 0.25, None, seen_whole)
    assert [(round(float(lo[0]), 2), round(float(hi[0]), 2)) for lo, hi in pieces] == [(0.0, 0.25)]
    assert [(round(float(lo[0]), 2), round(float(hi[0]), 2)) for lo, hi in asked] == [(0.25, 0.5)]


def test_no_voxel_goes_under_the_minimum_and_none_is_cut():
    """Every voxel with the rule is a voxel of the build, whole: nothing is
    cut, so no side is under the minimum (the height is the window's own)."""
    rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW)
    off = {_key(p) for p in _split()}
    for lo, hi in _split(rule):
        assert _key((lo, hi)) in off
        assert np.all((hi - lo)[:2] >= MINIMUM - 1e-9)
        assert (hi - lo)[2] == pytest.approx(MINIMUM)


def test_at_small_minimums_only_voxels_no_hidden_cube_fits_in_are_dropped():
    """With a 2 cm and a 3 cm minimum (a grid of small cells) the voxels are
    about the cube's size.  At 2 cm every voxel is shorter than the 3 cm cube
    and none is counted as seen; at 3 cm the rule drops some, and a search
    finds no cube out of sight wholly inside any of them (Hani, 11 Dec 2026:
    the cube wholly inside the voxel; one reaching in across a border does
    not keep it).  Without the window a voxel shorter than the cube is never
    counted as seen."""
    for floor, some in ((0.02, False), (0.03, True)):
        rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW)
        off = {_key(p): p for p in _split(floor=floor)}
        on = {_key(p) for p in _split(rule, floor=floor)}
        gone = set(off) - on
        assert on <= set(off) and bool(gone) == some and rule.dropped['unseen'] == len(gone)
        for k in sorted(gone):
            assert _hidden_cubes_inside(*off[k], rule, [RED]) == 0, (floor, k)
    inside = seen_when_no_room(CUBE, HALF)
    assert not inside(np.array([0.49, 0.0, 0.0]), np.array([0.52, 0.02, 0.1]))
    assert inside(np.array([0.30, 0.0, 0.0]), np.array([0.52, 0.2, 0.1]))


# ----- the shadows ------------------------------------------------------------------------

def test_the_shadow_with_room_behind_its_caster_is_kept():
    """33186: red's shadow box allows no halving at 13.8 cm; red hides a 3 cm
    cube in it (the target stood there), so the rule keeps it."""
    rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW)
    planes = behind_planes(CAMERA, *RED)
    with_rule = behind_pieces(planes, *SHADOW_BOX, MINIMUM, 0.20, rule.test([RED], 'shadow'))
    assert len(with_rule) == 1 and rule.dropped['shadow'] == 0


def test_a_shadow_voxel_over_the_thin_end_of_reds_shadow_is_dropped():
    """A box over the far end of red's shadow, where the space red hides is
    lower than the cube: kept whole without the rule, dropped with it.  A box
    beside the shadow that red hides only a wedge of is dropped too: a cube
    hidden behind red reaches into it across its border, but none fits wholly
    inside its part out of sight (Hani, 11 Dec 2026)."""
    rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW)
    planes = behind_planes(CAMERA, *RED)
    end = (np.array([0.42, -0.24, TABLE_Z]), np.array([0.60, -0.07, TABLE_Z + 0.12]))
    assert clip_box(*end, (planes[0], planes[1] - 1e-6)) is not None     # red hides part of it
    assert len(behind_pieces(planes, *end, MINIMUM, 0.20)) == 1
    assert behind_pieces(planes, *end, MINIMUM, 0.20, rule.test([RED], 'shadow')) == []
    assert rule.dropped['shadow'] == 1
    wedge = (np.array([0.25, -0.10, TABLE_Z]), np.array([0.45, 0.0, TABLE_Z + 0.12]))
    assert len(behind_pieces(planes, *wedge, MINIMUM, 0.20)) == 1
    assert behind_pieces(planes, *wedge, MINIMUM, 0.20, rule.test([RED], 'shadow')) == []
    assert rule.dropped['shadow'] == 2
    assert _hidden_cubes_inside(*wedge, rule, [RED]) == 0


def test_a_shadow_voxel_above_the_table_is_never_counted_as_seen():
    """Red's shadow with a 3 cm minimum is halved in height too: its voxels
    above the table are all kept (an object taller than the cube, standing
    below, can reach into them); the few dropped stand on the table, and no
    cube out of sight fits wholly inside them."""
    rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW)
    planes = behind_planes(CAMERA, *RED)
    off = {_key(p): p for p in behind_pieces(planes, *SHADOW_BOX, 0.03, 0.20)}
    on = {_key(p) for p in behind_pieces(planes, *SHADOW_BOX, 0.03, 0.20, rule.test([RED], 'shadow'))}
    above = {k for k in off if k[2] > TABLE_Z + 1e-6}
    gone = set(off) - on
    assert above and above <= on and gone
    for k in sorted(gone):
        assert k[2] == pytest.approx(TABLE_Z)
        assert _hidden_cubes_inside(*off[k], rule, [RED]) == 0, k
    seen = seen_when_no_room(CUBE, HALF, floor_z=0.0, domain=((0.0, 1.0), (-1.0, 1.0)))
    assert not seen(np.array([0.30, 0.0, 0.05]), np.array([0.52, 0.2, 0.10]))


def test_the_shadow_calculator_judges_among_the_caster_and_the_objects():
    """_behind_only hands the rule the caster and every object among the
    obstacles (not the shadows) as blocks."""
    from world.shadow_calculator import ShadowCalculator

    class Rule:
        def __init__(self):
            self.blocks = None

        def test(self, blocks, kind):
            self.blocks = [(tuple(np.round(lo, 4)), tuple(np.round(hi, 4))) for lo, hi in blocks]
            assert kind == 'shadow'
            return lambda lo, hi: False

    calc = ShadowCalculator(CAMERA, TABLE_Z)
    calc.split_min_side, calc.max_fragment_side = MINIMUM, 0.20
    calc.seen_rule = Rule()
    other = BoxelData(id='green_object', boxel_type=BoxelType.OBJECT,
                      min_corner=np.array([0.5, 0.2, TABLE_Z]), max_corner=np.array([0.55, 0.25, 0.43]))
    fragment = BoxelData(boxel_type=BoxelType.SHADOW, min_corner=np.array([0.6, 0.2, TABLE_Z]),
                         max_corner=np.array([0.65, 0.3, 0.43]))
    shadow = BoxelData(boxel_type=BoxelType.SHADOW, min_corner=SHADOW_BOX[0].copy(),
                       max_corner=SHADOW_BOX[1].copy())
    calc._behind_only([shadow], _red(), [other, fragment])
    assert calc.seen_rule.blocks == [
        (tuple(np.round(RED[0], 4)), tuple(np.round(RED[1], 4))),
        (tuple(np.round(other.min_corner, 4)), tuple(np.round(other.max_corner, 4)))]


# ----- both arms: the grid's unknown cells follow -----------------------------------------

def test_the_grids_unknown_cells_follow_with_the_grids_cell_as_the_minimum():
    """The grid's cell as the minimum (13.8 cm, as a grid run at the
    automatic size): the grid's unknown cells are made from the same hidden
    regions, so the cells only the dropped voxels reached are not unknown."""
    old = uniform_grid.SCOPE
    uniform_grid.SCOPE = 'cells'
    try:
        grid = uniform_grid.UniformGridGenerator(TABLE_Z, cell_size=MINIMUM, table_x_range=WINDOW[0],
                                                 table_y_range=WINDOW[1])
        known = [_red()]
        regions = {}
        for on in (False, True):
            rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW) if on else None
            boxes = arm_eye.unseen_boxels(POSE, WINDOW[0], WINDOW[1], TABLE_Z, MINIMUM, floor=MINIMUM,
                                          known=known, rule=rule)
            regions[on] = {c.id for c in grid.unknown_cells(boxes)}
    finally:
        uniform_grid.SCOPE = old
    assert regions[True] < regions[False]
    assert len(regions[False]) - len(regions[True]) == 2


def test_on_33186_the_unseen_regions_hold_none_of_the_two_voxels_taken_out():
    """The first picture's unseen regions as a run counts them ("[eye] N
    unseen regions"), with red and the box of its shadow known: 10 with the
    40 cm merge limit (sensing/arm_eye.py HIDDEN_MAX_SIDE_M), with the rule
    and without it.  The rule takes out the two voxels shown but for a
    sliver, the boxes the run of 11 Dec 2026 took out, and no region with
    the rule shares volume with them."""
    known = [_red(), BoxelData(id='shadow_of_red_object', boxel_type=BoxelType.SHADOW,
                               min_corner=SHADOW_BOX[0].copy(), max_corner=SHADOW_BOX[1].copy(),
                               created_by_object='red_object')]
    regions = {}
    for on in (False, True):
        rule = arm_eye.SeenRule(POSE, CUBE, TABLE_Z, *WINDOW) if on else None
        regions[on] = arm_eye.unseen_boxels(POSE, WINDOW[0], WINDOW[1], TABLE_Z, MINIMUM, floor=MINIMUM,
                                            known=known, rule=rule)
    assert (len(regions[False]), len(regions[True])) == (10, 10)
    assert rule.dropped == {'unseen': 2, 'shadow': 0}
    out = sorted((tuple(np.round(lo[:2], 3)), tuple(np.round(hi[:2], 3))) for lo, hi, _ in rule.excluded)
    assert out == [((0.3, 0.2), (0.5, 0.4)), ((0.5, -0.4), (0.7, -0.2))]
    for b in regions[True]:
        for lo, hi, _ in rule.excluded:
            assert not np.all(np.minimum(b.max_corner, hi) - np.maximum(b.min_corner, lo) > 1e-9), b.id


# ----- the size, the switch and the wiring -------------------------------------------------

def test_every_preset_that_declares_a_least_side_draws_boxes_no_smaller_and_keeps_them_in_the_window():
    """stack, scalability and random pairs draw boxes only, each declares a
    side no object it can draw goes under, and each stands its objects inside
    the safe placement window (constrain_to_reach), where the rule's cube
    stays.  The mixed scene draws cylinders and a sphere, which no cube
    standing on the table stands in for, and the default scene stands
    blue_object across the window's edge: they declare none, so the rule
    keeps their voxels whole."""
    scenes = [world_scenes.stack_scene(3, 0, 0.02)]
    for seed in range(6):
        for occ in (0, 1, 4):
            scenes.append(world_scenes.scalability_scene(occ, 4, min(occ, 4), seed))
        scenes.append(world_scenes.random_pairs_scene(3, 1, seed))
    for cfg in scenes:
        specs = cfg.occluders + cfg.targets
        assert all(spec.shape == world_scenes.ObjectShape.BOX for spec in specs)
        least = min(float(np.min(spec.full_extents)) for spec in specs)
        assert cfg.least_extent is not None and cfg.least_extent <= least + 1e-12
        assert cfg.constrain_to_reach
    default = world_scenes.default_scene()
    for cfg in (default, world_scenes.mixed_shapes_scene(42)):
        assert cfg.least_extent is None and arm_eye.hide_side(cfg) is None
    past = [spec.name for spec, (_, y) in zip(default.targets, default.target_positions)
            if abs(y) + spec.aabb_half_extents[1] > WINDOW[1][1] + 1e-9]
    assert past == ['blue_object']


def test_the_random_pairs_size_is_a_prior_three_cm_times_the_scale():
    """Never a drawn size: the same for every instance and block count, and
    it follows SB_SCENE_SCALE (1.8 cm at 0.6)."""
    sizes = {world_scenes.random_pairs_scene(n, 0, seed).least_extent
             for n in (1, 2, 4) for seed in (3, 33186, 7)}
    assert len(sizes) == 1 and sizes.pop() == pytest.approx(2 * 0.015 * world_scenes.SCENE_SCALE)
    old = world_scenes.SCENE_SCALE
    world_scenes.SCENE_SCALE = 0.6
    try:
        assert world_scenes.random_pairs_scene(3, 0, 3).least_extent == pytest.approx(0.018)
    finally:
        world_scenes.SCENE_SCALE = old


def test_the_switch_is_off_by_default_and_a_scene_without_a_size_keeps_the_build():
    assert arm_eye.SEEN_WHEN_NO_ROOM is False                    # off unless --seen-rule on
    cfg = world_scenes.random_pairs_scene(1, 0, 33186)
    assert arm_eye.hide_side(cfg) is None
    assert arm_eye.seen_rule(POSE, cfg, TABLE_Z, *WINDOW) is None
    old = arm_eye.SEEN_WHEN_NO_ROOM
    arm_eye.SEEN_WHEN_NO_ROOM = True
    try:
        assert arm_eye.hide_side(cfg) == pytest.approx(0.03)
        assert arm_eye.hide_side(None) is None                   # the bridge passes none
        assert arm_eye.hide_side(world_scenes.SceneConfig(occluders=[], targets=[])) is None
        assert arm_eye.seen_rule(POSE, None, TABLE_Z, *WINDOW) is None
        assert arm_eye.seen_rule(POSE, cfg, TABLE_Z, *WINDOW).window == WINDOW
    finally:
        arm_eye.SEEN_WHEN_NO_ROOM = old


def test_the_flag_is_off_by_default_and_main_sets_the_switch_every_run():
    """--seen-rule takes off or on, off when not given; main() refuses it
    with the grid, then sets arm_eye.SEEN_WHEN_NO_ROOM from it by a plain
    statement of its own (under no if) before the first picture, and the
    __main__ block writes it into every record, 'off' too."""
    import pipeline_args
    assert pipeline_args.parse_pipeline_args(['--no-gui']).seen_rule == 'off'
    assert pipeline_args.parse_pipeline_args(['--no-gui', '--seen-rule', 'on']).seen_rule == 'on'
    with pytest.raises(SystemExit):
        pipeline_args.parse_pipeline_args(['--no-gui', '--seen-rule', 'yes'])
    tree = ast.parse((ROOT / 'test_full_pipeline.py').read_text(encoding='utf-8'))
    (main,) = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main']
    (block,) = [n for n in tree.body if isinstance(n, ast.If)
                and ast.unparse(n.test) == "__name__ == '__main__'"]
    (sets,) = [s for s in main.body if isinstance(s, ast.Assign)
               and ast.unparse(s.targets[0]) == 'arm_eye.SEEN_WHEN_NO_ROOM']
    assert ast.unparse(sets.value) == "getattr(args, 'seen_rule', 'off') == 'on'"
    (refuse,) = [s for s in main.body if isinstance(s, ast.If) and 'seen_rule' in ast.unparse(s.test)]
    assert "getattr(args, 'baseline', 'semantic') == 'uniform'" in ast.unparse(refuse.test)
    assert isinstance(refuse.body[0], ast.Raise) and 'SystemExit' in ast.unparse(refuse.body[0])
    assert main.body.index(refuse) < main.body.index(sets)
    (first,) = [s for s in main.body if isinstance(s, ast.Expr)
                and ast.unparse(s.value) == 'first_observation(st, env)']
    assert main.body.index(sets) < main.body.index(first)
    (rec,) = [s for s in block.body if isinstance(s, ast.Assign)
              and ast.unparse(s.targets[0]) == "run_config['seen_rule']"]
    assert ast.unparse(rec.value) == "getattr(args, 'seen_rule', 'off')"


def test_the_first_observation_hands_the_rule_to_its_shadows_and_its_unseen_space_only():
    """world_setup.first_observation: the rule is made under the arm camera
    alone, set on the shadow calculator for the first scan's casts and
    cleared after them (later casts never see it), and handed to the unseen
    space."""
    tree = ast.parse((ROOT / 'world' / 'world_setup.py').read_text(encoding='utf-8'))
    (fn,) = [f for f in tree.body if isinstance(f, ast.FunctionDef) and f.name == 'first_observation']
    text = ast.unparse(fn)
    assert ("_rule = arm_eye.seen_rule(st.setup.eye_camera_pose, st.opts.scene_config, "
            "env.table_surface_height, env._SAFE_TABLE_X_RANGE, env._SAFE_TABLE_Y_RANGE)") in text
    (scan,) = [t for t in ast.walk(fn) if isinstance(t, ast.Try)]
    assert [ast.unparse(s) for s in scan.body] == ['obs = env.get_camera_observation()']
    assert [ast.unparse(s) for s in scan.finalbody] == [
        'if _rule is not None:\n    env.shadow_calculator.seen_rule = None']
    sets = sorted((n for n in ast.walk(fn) if isinstance(n, ast.Assign)
                   and ast.unparse(n.targets[0]) == 'env.shadow_calculator.seen_rule'),
                  key=lambda n: n.lineno)
    assert [ast.unparse(n.value) for n in sets] == ['_rule', 'None']
    assert sets[0].lineno < scan.lineno
    # Two unseen spaces since 12 Dec 2026: the arm camera's, which takes the
    # rule, and after it the fixed camera's (--eye fixed, the thesis camera
    # setup), which takes none: that mode refuses --seen-rule.
    calls = sorted((c for c in ast.walk(fn) if isinstance(c, ast.Call)
                    and getattr(c.func, 'attr', None) == 'unseen_boxels'),
                   key=lambda c: c.lineno)
    assert [('rule', '_rule') in [(k.arg, ast.unparse(k.value)) for k in c.keywords]
            for c in calls] == [True, False]
