"""The mirror's scene loader and the scene family (tampura_on_sb.sb_scene.
load_sb_scene, hide_from): 'fixed', the default, is the scene and the goal
object as always; 'arm' is the scene `run boxels --hide-from arm` builds, with
the goal object drawn among the targets the generator hid.

No window, no episode, no planner; TAMPURA is not imported (arm O's venv).
"""
import random

import numpy as np
import pybullet as p
import pytest

import boxel_env
from tampura_on_sb import sb_scene


@pytest.fixture(autouse=True)
def no_world_left_open():
    """The generator casts its rays on PyBullet's default client (0)."""
    assert not any(p.isConnected(c) for c in range(8))
    yield
    for c in range(32):
        if p.isConnected(c):
            p.disconnect(c)


def as_rows(scene):
    return [(o.name, o.role, o.extents, o.position, o.orientation, o.visible)
            for o in scene.objects]


def test_the_default_is_the_scene_as_always():
    a = sb_scene.load_sb_scene(seed=3)
    b = sb_scene.load_sb_scene(seed=3, hide_from='fixed')
    assert a.hide_from == 'fixed' and b.hide_from == 'fixed'
    assert as_rows(a) == as_rows(b)
    assert (a.target, a.target_source, a.hidden, a.notes) == \
           (b.target, b.target_source, b.hidden, b.notes)
    assert a.target in a.hidden
    assert a.hidden_by_generator == a.hidden      # the fixed camera's rule held


def test_arm_is_the_arm_hidden_scene_with_the_generators_target():
    scene = sb_scene.load_sb_scene(seed=3, hide_from='arm')
    assert scene.hide_from == 'arm'
    assert scene.target in scene.hidden_by_generator
    cfg = boxel_env.random_pairs_scene(n_occluders=2, extra_distractors=0, seed=3,
                                       hide_from='arm')
    assert scene.hidden_by_generator == [s.name for s in
                                         cfg.targets[:int(cfg.n_hidden_targets)]]
    env = boxel_env.BoxelTestEnv(gui=False, scene_config=cfg)
    try:
        _, poses = env.oracle_detect_objects()
    finally:
        env.close()
    for o in scene.objects:
        assert np.allclose(o.position, poses[o.name][0], atol=1e-9), o.name
    assert any('arm camera' in n for n in scene.notes)


def test_the_callers_random_streams_are_left_alone_with_arm():
    random.seed(11)
    np.random.seed(11)
    want = (random.random(), float(np.random.rand()))
    random.seed(11)
    np.random.seed(11)
    sb_scene.load_sb_scene(seed=3, hide_from='arm')
    assert (random.random(), float(np.random.rand())) == want
