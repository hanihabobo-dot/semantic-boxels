"""The block count of random-pairs drawn per instance from a range (Hani
2026-12-06: "it should be random but within some range", "this is the
range: (1-4)").  world_scenes.parse_occluder_range / occluder_count and the
driver's --n-occluders rules (pipeline_args)."""
import pytest

from pipeline_args import parse_pipeline_args
from world.world_scenes import (OCCLUDER_RANGE_DEFAULT, occluder_count,
                                parse_occluder_range, random_pairs_scene)


def test_default_range_is_hanis():
    assert OCCLUDER_RANGE_DEFAULT == "1-4"


@pytest.mark.parametrize("text,want", [("2", (2, 2)), ("1-4", (1, 4)), (" 3-3 ", (3, 3)),
                                       (0, (0, 0)), (2, (2, 2))])
def test_parse(text, want):
    assert parse_occluder_range(text) == want


@pytest.mark.parametrize("text", ["", "a", "4-1", "1-2-3", "-1", "1-"])
def test_parse_refuses(text):
    with pytest.raises(ValueError):
        parse_occluder_range(text)


def test_count_is_the_count():
    assert all(occluder_count("2", s) == 2 for s in range(50))


def test_draw_covers_the_range_and_repeats():
    drawn = [occluder_count("1-4", s) for s in range(200)]
    assert set(drawn) == {1, 2, 3, 4}
    assert drawn == [occluder_count("1-4", s) for s in range(200)]
    # roughly uniform: each count at least 30 of 200
    assert min(drawn.count(k) for k in (1, 2, 3, 4)) >= 30


def test_drawn_scene_is_the_fixed_counts_scene():
    """An instance that draws n builds the scene --n-occluders n builds: the
    draw has its own stream."""
    for s in range(30):
        n = occluder_count("1-4", s)
        a, b = random_pairs_scene(n_occluders=n, seed=s), random_pairs_scene(n_occluders=n, seed=s)
        assert len(a.occluders) == n
        assert [o.size for o in a.occluders] == [o.size for o in b.occluders]
        assert a.n_hidden_targets == b.n_hidden_targets


def _args(*extra):
    return parse_pipeline_args(['--no-gui', *extra])


def test_driver_default_random_pairs_draws_from_1_4():
    for s in (0, 1, 2, 3, 94, 127):
        a = _args('--scene', 'random-pairs', '--goal', 'holding', '--seed', str(s))
        assert a.n_occluders_range == "1-4"
        assert a.n_occluders == occluder_count("1-4", s)


def test_driver_count_stays_fixed():
    a = _args('--scene', 'random-pairs', '--goal', 'holding', '--seed', '5', '--n-occluders', '2')
    assert (a.n_occluders, a.n_occluders_range) == (2, "2")


def test_driver_range_given():
    a = _args('--scene', 'random-pairs', '--goal', 'holding', '--seed', '7', '--n-occluders', '2-3')
    assert a.n_occluders_range == "2-3"
    assert a.n_occluders == occluder_count("2-3", 7)


def test_driver_scalability_default_three_and_refuses_range():
    a = _args('--scene', 'scalability', '--goal', 'holding')
    assert (a.n_occluders, a.n_occluders_range) == (3, "3")
    with pytest.raises(SystemExit):
        _args('--scene', 'scalability', '--goal', 'holding', '--n-occluders', '1-4')


def test_driver_range_reaching_zero_refused_on_random_pairs():
    with pytest.raises(SystemExit):
        _args('--scene', 'random-pairs', '--goal', 'holding', '--seed', '1', '--n-occluders', '0-2')


def test_driver_stack_scene_takes_a_launchers_range():
    a = _args('--scene', 'stack', '--goal', 'stack', '--n-occluders', '1-4')
    assert a.n_occluders_range == "1-4"
