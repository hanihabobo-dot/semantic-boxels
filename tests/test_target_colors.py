"""Every target of a generated scene has a colour no other object of the scene has.

Hani, 11 Dec 2026, on his window run of random-pairs 33759 with ten blocks: "an occluder and the [target] looked
similar.  the target should have a unique color".  scalability_scene (and random_pairs_scene through it) cycled
the blocks and then the targets through one seven-colour palette, so once blocks plus targets passed seven, a
target took a block's colour (33759: cyan_object_2, blue_object_2 and purple_object_2 in the colours of three
blocks).  Now the palette has twelve colours, the blocks cycle through the first ones and the targets take the
next ones, one each; no random draw is made for the colours.
"""
import itertools

import numpy as np
import pytest

from sensing import own_segmentation as own
from world import world_scenes
from world.world_scenes import OBJECT_COLORS, random_pairs_scene, scalability_scene

OLD7 = list(OBJECT_COLORS)[:7]


def _objects(cfg):
    return list(cfg.occluders) + list(cfg.targets)


def _assert_every_target_unique(cfg):
    for t in cfg.targets:
        same = [o.name for o in _objects(cfg) if o is not t and list(o.color) == list(t.color)]
        assert not same, f"{t.name} shares its colour with {same}"
    names = [o.name for o in _objects(cfg)]
    assert len(names) == len(set(names))


@pytest.mark.parametrize('blocks', [0, 1, 2, 3, 4, 7, 10, 50])
@pytest.mark.parametrize('targets', [1, 2, 4, 7, 10])
def test_every_target_has_a_colour_no_other_object_has(blocks, targets):
    for seed in (0, 1, 33759):
        _assert_every_target_unique(
            scalability_scene(n_occluders=blocks, n_targets=targets, n_hidden=0, seed=seed))


def test_hanis_instance_33759_with_ten_blocks():
    cfg = random_pairs_scene(n_occluders=10, extra_distractors=0, seed=33759)
    assert (len(cfg.occluders), len(cfg.targets)) == (10, 3)
    _assert_every_target_unique(cfg)
    assert [t.name for t in cfg.targets] == ['lime_object', 'violet_object', 'mint_object']


@pytest.mark.parametrize('blocks, targets', [(1, 1), (2, 2), (3, 4), (4, 3), (2, 5), (0, 7)])
def test_up_to_seven_objects_the_colours_are_those_of_before(blocks, targets):
    cfg = scalability_scene(n_occluders=blocks, n_targets=targets, n_hidden=0, seed=5)
    assert [o.name for o in cfg.occluders] == [f'{c}_object' for c in OLD7[:blocks]]
    assert [t.name for t in cfg.targets] == [f'{c}_object' for c in OLD7[blocks:blocks + targets]]


@pytest.mark.parametrize('blocks, targets, seed', [(10, 3, 33759), (4, 4, 7), (50, 6, 2), (9, 8, 34624)])
def test_the_colours_draw_nothing_from_the_random_stream(blocks, targets, seed):
    """The sizes are RandomState(seed)'s draws in the order the scene makes them, as before the colours changed
    (each side rounded to whole centimetres after it is drawn, world_scenes._whole_cm, since 11 Dec 2026)."""
    cfg = scalability_scene(n_occluders=blocks, n_targets=targets, n_hidden=0, seed=seed)
    rng, s = np.random.RandomState(seed), world_scenes.SCENE_SCALE
    whole = world_scenes._whole_cm
    want_occ = []
    for _ in range(blocks):
        xy, z = rng.uniform(0.025, 0.030) * s, rng.uniform(0.050, 0.075) * s
        xy, z = whole(2 * xy) / 2, whole(2 * z) / 2
        want_occ.append([xy, xy, z])
    want_tgt = [[whole(2 * rng.uniform(0.015 * s, 0.020 * s)) / 2] * 3 for _ in range(targets)]
    assert [list(o.size) for o in cfg.occluders] == want_occ
    assert [list(t.size) for t in cfg.targets] == want_tgt


def test_the_palette_keeps_its_spacing_for_the_own_segmentation():
    """Every two colours' chromaticities differ (L1) by at least the closest pair of the first seven, which is
    more than twice the association tolerance and more than the colour edge."""
    dist = {(a, b): float(np.abs(own.color_chroma(OBJECT_COLORS[a]) - own.color_chroma(OBJECT_COLORS[b])).sum())
            for a, b in itertools.combinations(OBJECT_COLORS, 2)}
    old_min = min(v for (a, b), v in dist.items() if a in OLD7 and b in OLD7)
    assert len(OBJECT_COLORS) == 12
    assert min(dist.values()) >= old_min - 1e-12
    assert old_min > 2 * own.MODEL_CHROMA_TOL and old_min > own.CHROMA_EDGE


def test_more_targets_than_the_palette_can_keep_apart_are_refused():
    with pytest.raises(ValueError, match='colour of its own'):
        scalability_scene(n_occluders=1, n_targets=12)
    with pytest.raises(ValueError, match='colour of its own'):
        scalability_scene(n_occluders=0, n_targets=13)
    _assert_every_target_unique(scalability_scene(n_occluders=0, n_targets=12))
    _assert_every_target_unique(scalability_scene(n_occluders=30, n_targets=11))
