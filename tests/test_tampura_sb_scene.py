"""tampura_on_sb/sb_scene.py: the replica of SB's target draw among several hidden
targets (`run boxels` seeds the global `random` and calls `random.choice` on the
hidden targets in scene order).  The four cases are the S rows of batch 1 and 2
(2026-11-06, `tracks/reverse/batch1/results.jsonl`): SB's own console named
blue_object on seeds 5, 7 and 11 and orange_object on seed 10."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tampura_on_sb'))
import sb_scene  # noqa: E402

HIDDEN = ['orange_object', 'blue_object']        # the scene order of seeds 5, 7, 10 and 11


def test_the_replica_names_what_sb_drew_on_the_four_checked_seeds():
    assert sb_scene.sb_draw(5, HIDDEN) == 'blue_object'
    assert sb_scene.sb_draw(7, HIDDEN) == 'blue_object'
    assert sb_scene.sb_draw(10, HIDDEN) == 'orange_object'
    assert sb_scene.sb_draw(11, HIDDEN) == 'blue_object'


def test_the_global_random_stream_is_not_touched():
    import random
    random.seed(123)
    before = random.getstate()
    sb_scene.sb_draw(5, HIDDEN)
    assert random.getstate() == before


def test_one_hidden_target_is_that_target():
    assert sb_scene.sb_draw(3, ['orange_object']) == 'orange_object'


# ---- the edge of a box nearest the TAMPURA planner's grid ----------------------------------------------

def _box(position, orientation=(0.0, 0.0, 0.0, 1.0), extents=(0.06, 0.04, 0.12)):
    return sb_scene.SbObject('red_object', 'occluder', extents, position, orientation, (1, 0, 0, 1), True)


def test_the_near_edge_of_an_upright_box_is_its_centre_less_half_its_size_in_their_frame():
    # our frame to theirs: +0.4 in x
    assert abs(sb_scene.footprint_near_edge_x(_box((0.2, 0.1, 0.385))) - (0.6 - 0.03)) < 1e-12


def test_a_box_turned_about_the_vertical_reaches_further():
    import math
    quarter = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))       # 90 degrees: x and y swap
    assert abs(sb_scene.footprint_near_edge_x(_box((0.2, 0.1, 0.385), quarter)) - (0.6 - 0.02)) < 1e-12
    eighth = (0.0, 0.0, math.sin(math.pi / 8), math.cos(math.pi / 8))        # 45 degrees: the corner leads
    reach = (0.03 + 0.02) * math.cos(math.pi / 4)
    assert abs(sb_scene.footprint_near_edge_x(_box((0.2, 0.1, 0.385), eighth)) - (0.6 - reach)) < 1e-12
