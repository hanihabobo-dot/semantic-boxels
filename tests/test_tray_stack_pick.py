"""The tray tower's two cubes (6 Dec 2026): one cube placed behind a block and
one other cube, base and top at random, and the pre-flight that needs them."""
import random
from types import SimpleNamespace

import test_full_pipeline as tfp
from world.boxel_env import BoxelTestEnv


def _cfg(names, n_hidden):
    return SimpleNamespace(targets=[SimpleNamespace(name=n) for n in names],
                           n_hidden_targets=n_hidden)


def test_roles_follow_the_scene_config():
    cfg = _cfg(['a', None, 'c'], 1)
    assert tfp.tray_stack_roles(cfg) == (['target_2', 'c'], ['a'])
    assert tfp.tray_stack_roles(cfg, ['a', 'c']) == (['c'], ['a'])


def test_the_pair_holds_a_hidden_cube_and_base_and_top_vary():
    seen_base_hidden = seen_base_open = seen_other_hidden = False
    for s in range(200):
        base, top = tfp.tray_stack_pick(['o1', 'o2'], ['h1', 'h2'], random.Random(s))
        assert base != top
        assert {base, top} & {'h1', 'h2'}
        seen_base_hidden |= base in ('h1', 'h2') and top in ('o1', 'o2')
        seen_base_open |= base in ('o1', 'o2')
        seen_other_hidden |= {base, top} <= {'h1', 'h2'}
    assert seen_base_hidden and seen_base_open and seen_other_hidden


def test_the_pick_replays_with_the_seed():
    a = tfp.tray_stack_pick(['o1'], ['h1', 'h2'], random.Random(7))
    assert a == tfp.tray_stack_pick(['o1'], ['h1', 'h2'], random.Random(7))


def test_preflight_needs_a_hidden_cube_and_two_cubes():
    assert tfp.tray_stack_preflight(_cfg(['a', 'b'], 1)) is None
    assert tfp.tray_stack_preflight(_cfg(['a', 'b'], 2)) is None
    assert 'behind a block' in tfp.tray_stack_preflight(_cfg(['a', 'b'], 0))
    assert 'needs 2' in tfp.tray_stack_preflight(_cfg(['a'], 1))


def test_the_tray_stands_within_reach():
    bx, by = BoxelTestEnv._ROBOT_BASE_XY
    tx, ty = BoxelTestEnv._TRAY_XY
    assert ((tx - bx) ** 2 + (ty - by) ** 2) ** 0.5 < BoxelTestEnv._PANDA_REACH_RADIUS
