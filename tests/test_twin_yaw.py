"""
The plan client stands a body at its believed turn about the vertical
(Hani, 30 Nov 2026; tracks/shadows/STATE.md): BoxelTestEnv.sync_to_plan_client
with a registry uses boxel_env.believed_orientation on our own table.
Without a fitted yaw, or for a footprint that is not square, the body stands
at 0 as before; the find_dice bridge keeps every twin at 0 (gate G8(c)).
"""

import inspect
import math
from types import SimpleNamespace

import numpy as np
import pybullet as p
import pytest

from world import boxel_env

UPRIGHT = [0.0, 0.0, 0.0, 1.0]
SQUARE = np.array([0.054, 0.054, 0.145])


def _bd(yaw, valid=True, ext=SQUARE):
    return SimpleNamespace(yaw=yaw, yaw_valid=valid, body_extents=ext)


def test_no_boxel_or_no_fitted_yaw_keeps_the_default():
    assert boxel_env.believed_orientation(None, UPRIGHT) is UPRIGHT
    assert boxel_env.believed_orientation(_bd(0.5, valid=False), UPRIGHT) is UPRIGHT
    assert boxel_env.believed_orientation(SimpleNamespace(), UPRIGHT) is UPRIGHT
    assert boxel_env.believed_orientation(_bd(0.5, ext=None), UPRIGHT) is UPRIGHT


@pytest.mark.parametrize('yaw', [0.0, math.radians(30.0), -1.2])
def test_a_square_body_turns_about_the_vertical_only(yaw):
    q = boxel_env.believed_orientation(_bd(yaw), UPRIGHT)
    roll, pitch, got = p.getEulerFromQuaternion(q)
    assert abs(roll) < 1e-9 and abs(pitch) < 1e-9
    assert abs(math.remainder(got - yaw, 2.0 * math.pi)) < 1e-9


def test_a_footprint_within_the_tolerance_counts_as_square():
    ext = np.array([0.054, 0.054 + boxel_env.TWIN_YAW_SQUARE_TOL_M, 0.1])
    assert boxel_env.believed_orientation(_bd(0.3, ext=ext), UPRIGHT) is not UPRIGHT


def test_a_body_that_is_not_square_keeps_the_default():
    """Its fitted yaw names the rectangle's first side, which can be either
    of its own sides: a quarter turn off would stand it crosswise."""
    ext = np.array([0.10, 0.04, 0.05])
    assert boxel_env.believed_orientation(_bd(-math.pi / 2 + 0.05, ext=ext), UPRIGHT) is UPRIGHT


def test_the_sync_uses_it_on_our_table_and_not_on_the_bridge():
    src = inspect.getsource(boxel_env.BoxelTestEnv.sync_to_plan_client)
    assert 'orn = believed_orientation(bd, orn)' in src and 'if self.PLAN_TWIN_YAW:' in src
    assert src.index('orn = [0.0, 0.0, 0.0, 1.0]') < src.index('if gid == held_body_id')
    assert boxel_env.BoxelTestEnv.PLAN_TWIN_YAW is True
    import ast
    import pathlib
    src = (pathlib.Path(boxel_env.__file__).resolve().parents[1]
           / 'tampura_bridge' / 'env_adapter.py').read_text(encoding='utf-8')
    (cls,) = [n for n in ast.parse(src).body
              if isinstance(n, ast.ClassDef) and n.name == 'TampuraWorldEnv']
    flags = [ast.literal_eval(s.value) for s in cls.body if isinstance(s, ast.Assign)
             and [ast.unparse(t) for t in s.targets] == ['PLAN_TWIN_YAW']]
    assert flags == [False]
