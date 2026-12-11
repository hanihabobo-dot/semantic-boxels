"""SB_EDGE_MARGIN and batch.py --edge-margin (Hani 11 Dec 2026: crowded scenes
spread over the whole reachable table; "all objects were crowded in the middle
so the grid planner still found free space").

The variable is the edge margin of the window _random_xy_positions draws
spawned objects in.  Unset it is 0.10, today's window (x 0.0 to 0.6 m, y -0.3
to 0.3 m inside the workspace); 0.03 lets a block stand anywhere inside the
workspace (x -0.1 to 0.7, y -0.4 to 0.4), still within the arm's 0.65 m.  It
is read once at import, so each case runs in a fresh interpreter.  batch.py
gives every arm the same value, our arms and TAMPURA's."""
import argparse
import json
import os
import subprocess
import sys

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

PROBE = '''
import inspect, json
import numpy as np
from world import world_placement as wp
from world.boxel_env import BoxelTestEnv as E

class Stub(wp.WorldPlacement):
    _SAFE_TABLE_X_RANGE, _SAFE_TABLE_Y_RANGE = E._SAFE_TABLE_X_RANGE, E._SAFE_TABLE_Y_RANGE
    _TABLE_PLACE_X_RANGE, _TABLE_PLACE_Y_RANGE = E._TABLE_PLACE_X_RANGE, E._TABLE_PLACE_Y_RANGE
    _ROBOT_BASE_XY, _PANDA_REACH_RADIUS = E._ROBOT_BASE_XY, E._PANDA_REACH_RADIUS
    _tray_xy = None

rng = np.random.RandomState(0)
pts = [xy for _ in range(400) for xy in Stub()._random_xy_positions(1, rng, constrain_to_reach=True)]
sig = inspect.signature(wp.WorldPlacement._random_xy_positions)
print(json.dumps({'const': wp.EDGE_MARGIN_M, 'default': sig.parameters['edge_margin'].default,
                  'pts': pts}))
'''


def _draws(value):
    env = dict(os.environ)
    env.pop('SB_EDGE_MARGIN', None)
    if value is not None:
        env['SB_EDGE_MARGIN'] = value
    out = subprocess.run([sys.executable, '-c', PROBE], cwd=REPO, env=env,
                         capture_output=True, text=True, check=True).stdout
    return json.loads(out.strip().splitlines()[-1])


def _in_reach(x, y):
    return ((x + 0.4) ** 2 + y ** 2) ** 0.5 <= 0.65 + 1e-9


def test_unset_keeps_todays_window():
    r = _draws(None)
    assert r['const'] == r['default'] == pytest.approx(0.10)
    assert all(0.0 <= x <= 0.6 and -0.3 <= y <= 0.3 and _in_reach(x, y) for x, y in r['pts'])


def test_set_spreads_the_draw_over_the_whole_workspace_within_reach():
    r = _draws('0.03')
    assert r['const'] == r['default'] == pytest.approx(0.03)
    pts = r['pts']
    assert all(-0.07 <= x <= 0.67 and -0.37 <= y <= 0.37 and _in_reach(x, y) for x, y in pts)
    # the parts today's window leaves out get blocks: the robot's side and both sides
    assert any(x < 0.0 for x, _ in pts)
    assert any(abs(y) > 0.3 for _, y in pts)


def test_batch_gives_every_arm_the_same_margin(tmp_path, monkeypatch):
    pytest.importorskip('fcntl')    # batch.py runs in WSL and on the cluster, not on Windows
    monkeypatch.delenv('SB_EDGE_MARGIN', raising=False)
    sys.path.insert(0, os.path.join(REPO, 'tampura_on_sb'))
    import batch
    ns = dict(no_lock=True, glue='/g', wait_max=1, sb_snapshot='/s', out=str(tmp_path), occluders=2,
              cap=60, setup='c2', camera='fixed', code='test', min_avail_gb=0.0, peak_report_gb=6.0,
              seeds='3', targets=None)
    spread = argparse.Namespace(edge_margin=0.03, **ns)
    assert batch.sb_command(spread, 7)[1]['SB_EDGE_MARGIN'] == '0.03'
    assert batch.sb_command(spread, 7, 'U')[1]['SB_EDGE_MARGIN'] == '0.03'
    assert batch.t_command(spread, '/d', 7, None)[1]['SB_EDGE_MARGIN'] == '0.03'
    plain = argparse.Namespace(**ns)
    assert 'SB_EDGE_MARGIN' not in batch.sb_command(plain, 7)[1]
    assert 'SB_EDGE_MARGIN' not in batch.t_command(plain, '/d', 7, None)[1]
