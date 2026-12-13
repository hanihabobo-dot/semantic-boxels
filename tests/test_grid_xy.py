"""--grid-xy (Hani 13 Dec 2026, via the coordinator): the x and y region the grid
of cells only (the full grid and voxbox) is cut from, a switch with two values on
Find Die.  w, the default: today's window W.  tampura: TAMPURA's visibility region
(find_dice/env.py:89-100: x from 0.37 m to their table's far edge minus 5 cm, y the
table's whole width), still cut at our arm's flat reach.  A place stays inside W.
On our own table only w."""
from types import SimpleNamespace

import numpy as np
import pytest

from console import run_logger
from tampura_bridge import task_spec
from world import uniform_grid as ug
from world.boxel_env import BoxelTestEnv
from test_bridge_grid_passthrough import DRIVER, _add_argument

W = (tuple(task_spec.WINDOW_X), tuple(task_spec.WINDOW_Y))


def _env():
    return SimpleNamespace(_SAFE_TABLE_X_RANGE=task_spec.WINDOW_X,
                           _SAFE_TABLE_Y_RANGE=task_spec.WINDOW_Y, table_surface_height=0.0)


def test_the_switch_takes_w_or_tampura():
    assert ug.GRID_XY == 'w'
    try:
        ug.configure_xy('tampura')
        assert ug.GRID_XY == 'tampura'
        ug.configure_xy(None)
        assert ug.GRID_XY == 'w'
        with pytest.raises(ValueError):
            ug.configure_xy('table')
    finally:
        ug.configure_xy('w')


def test_our_table_takes_its_window_and_refuses_tampura(monkeypatch):
    assert BoxelTestEnv.grid_window(_env()) == W
    monkeypatch.setattr(ug, 'GRID_XY', 'tampura')
    with pytest.raises(SystemExit):
        BoxelTestEnv.grid_window(_env())


def test_find_die_takes_w_or_their_visibility_region(monkeypatch, capsys):
    pytest.importorskip('tampura_environments.panda_utils.panda_env_utils')
    from tampura_bridge.env_adapter import TampuraWorldEnv, visibility_ranges
    region = visibility_ranges()
    assert np.allclose(region, ((0.37, 0.815), (-0.61, 0.61)))
    assert TampuraWorldEnv.grid_window(_env()) == W
    monkeypatch.setattr(ug, 'GRID_XY', 'tampura')
    assert TampuraWorldEnv.grid_window(_env()) == region
    assert ("  [grid] --grid-xy tampura: their visibility region x 0.370 to 0.815, "
            "y -0.610 to 0.610 m (find_dice/env.py 89-100), before the cut at the "
            "arm's flat reach") in capsys.readouterr().out
    # still cut at our arm's flat reach: their robot at the origin, the planner's 0.80 m
    x, y = ug.flat_reach_ranges(*region, (0.0, 0.0), 0.80)
    assert np.allclose(x, (0.37, 0.80)) and np.allclose(y, (-0.61, 0.61))


def test_a_place_stays_inside_w():
    g = ug.UniformGridGenerator(0.0, cell_size=0.05, table_x_range=(0.37, 0.80),
                                table_y_range=(-0.61, 0.61), top=0.081)
    env = SimpleNamespace(**vars(_env()), uniform_grid_generator=g, use_uniform_grid=True)
    free = g.generate([])
    BoxelTestEnv.annotate_free_space_surface(env, free)
    low = [b for b in free if b.min_corner[2] < 0.01]
    inside = {id(b) for b in low
              if task_spec.WINDOW_Y[0] <= b.center[1] <= task_spec.WINDOW_Y[1]
              and task_spec.WINDOW_X[0] <= b.center[0] <= task_spec.WINDOW_X[1]}
    assert inside and all(b.on_surface == 'table' for b in low if id(b) in inside)
    outside = [b for b in low if id(b) not in inside]
    assert outside and all(b.on_surface is None for b in outside)


def test_the_flag_and_the_bridge_switch():
    assert run_logger.parse_pipeline_args(['--no-gui']).grid_xy == 'w'
    assert run_logger.parse_pipeline_args(['--no-gui', '--grid-xy', 'tampura']).grid_xy == 'tampura'
    with pytest.raises(SystemExit):
        run_logger.parse_pipeline_args(['--no-gui', '--grid-xy', 'table'])
    kw = _add_argument('--grid-xy')
    assert tuple(kw['choices']) == ('w', 'tampura') and kw['default'] == 'w'
    assert ("    if a.grid_xy != 'w':\n"
            "        cfg.switches['grid_xy'] = a.grid_xy\n") in DRIVER.read_text(encoding='utf-8')
