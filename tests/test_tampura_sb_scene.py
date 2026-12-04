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
