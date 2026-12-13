"""The height limit of the grid of cells (the full grid and voxbox), Hani 13 Dec
2026, "Both arms": on our table the grid reaches 1 cm above the tallest of the
objects the first image shows (their measured tops) and the target's known
model, never a hidden object's declared size.  On Find Die --grid-height takes
two values: tallest, 8.1 cm on every instance; tampura, their 2 to 10 cm band,
whose bottom layer still takes a place ("make sure that the domain doent forbid
placing in that bottem flowing layer").  The place check stays as it is ("keep
it talles object + 1 for now")."""
import inspect
from types import SimpleNamespace

import numpy as np
import pytest

from console import run_logger
from world import uniform_grid as ug
from world.boxel_data import BoxelData, BoxelType
from world.boxel_env import BoxelTestEnv
from test_bridge_grid_passthrough import DRIVER, _add_argument

T = 0.325                                  # table top
X, Y = (0.30, 0.60), (-0.15, 0.15)


def _grid(side, **band):
    return ug.UniformGridGenerator(T, cell_size=side, table_x_range=X, table_y_range=Y, **band)


def _seen(top):
    """An object the first image shows, its measured top ``top`` above the table."""
    return BoxelData(id=f'seen_{top}', boxel_type=BoxelType.OBJECT,
                     min_corner=np.array([0.40, 0.0, T]), max_corner=np.array([0.44, 0.04, T + top]))


def _info(height, occluder=True):
    return SimpleNamespace(size=np.array([0.04, 0.04, height]), is_occluder=occluder, is_tray=False)


def test_the_limit_sets_the_grids_z_bounds_and_the_table_stays():
    g = _grid(0.03, top=0.081)
    assert g.ws_min[2] == pytest.approx(T) and g.ws_max[2] == pytest.approx(T + 0.081)
    assert g._shape[2] == 3                                   # 0-3, 3-6 and 6-8.1 cm
    assert g.cell_box((0, 0, 2))[1][2] == pytest.approx(T + 0.081)   # the top layer cut at the limit
    band = _grid(0.03, bottom=0.02, top=0.10)
    assert band.ws_min[2] == pytest.approx(T + 0.02) and band._shape[2] == 3   # 2-5, 5-8, 8-10 cm
    assert g.table_surface_height == band.table_surface_height == T
    assert _grid(0.05)._shape[2] == 10                        # no limit: the 50 cm of before


def test_the_lattice_lines_the_kit_checks_are_unchanged():
    src = inspect.getsource(ug.UniformGridGenerator._build_lattice)
    assert 'self._cut = tuple(cut)' in src
    assert 'np.ceil((self.ws_max[a] - self.ws_min[a]) / cs - eps)' in src


def test_our_table_takes_the_tallest_seen_object_and_the_targets_model():
    objects = {'green': _info(0.04, occluder=False), 'hidden_tall': _info(0.12)}
    env = SimpleNamespace(table_surface_height=T, objects=objects)
    # the seen tops 3 and 5 cm, the target's model 4 cm; the hidden 12 cm block is not read
    assert BoxelTestEnv.grid_band(env, [_seen(0.03), _seen(0.05)], [None])[:2] == pytest.approx((0.0, 0.06))
    # the target's model taller than every seen object
    objects['green'] = _info(0.07, occluder=False)
    assert BoxelTestEnv.grid_band(env, [_seen(0.05)], ['green'])[:2] == pytest.approx((0.0, 0.08))


def test_a_named_target_brings_its_model_alone():
    objects = {'green': _info(0.03, occluder=False), 'red': _info(0.09, occluder=False)}
    env = SimpleNamespace(table_surface_height=T, objects=objects)
    assert BoxelTestEnv.grid_band(env, [_seen(0.05)], ['green'])[:2] == pytest.approx((0.0, 0.06))


def test_our_table_refuses_the_tampura_band(monkeypatch):
    monkeypatch.setattr(ug, 'GRID_HEIGHT', 'tampura')
    with pytest.raises(SystemExit):
        BoxelTestEnv.grid_band(SimpleNamespace(table_surface_height=T, objects={}), [], [None])
    with pytest.raises(ValueError):
        ug.configure_height('top')


@pytest.mark.parametrize('value,band', [('tallest', (0.0, 0.081)), ('tampura', (0.02, 0.10))])
def test_find_die_takes_its_own_values_on_every_instance(monkeypatch, value, band):
    from tampura_bridge.env_adapter import TampuraWorldEnv
    monkeypatch.setattr(ug, 'GRID_HEIGHT', value)
    for seen in ([], [_seen(0.30)]):                          # the seen objects are not read
        assert TampuraWorldEnv.grid_band(None, seen, ['x'])[:2] == band


def test_the_rebuild_keeps_the_window_and_the_cell_and_logs_z(capsys):
    env = SimpleNamespace(table_surface_height=T, uniform_grid_generator=_grid(0.05))
    BoxelTestEnv.set_grid_band(env, 0.0, 0.06, 'why')
    g = env.uniform_grid_generator
    assert g.cell_size == 0.05 and g._shape[2] == 2
    assert tuple(g.ws_min[:2]) == (X[0], Y[0]) and tuple(g.ws_max[:2]) == (X[1], Y[1])
    assert g.ws_max[2] == pytest.approx(T + 0.06)
    assert ("  [grid] the height limit: z 0.000 to 0.060 m above the table, 2 layers of "
            "cells (why)") in capsys.readouterr().out


def test_the_bands_bottom_layer_takes_a_place_and_the_table_is_the_surface():
    g = _grid(0.03, bottom=0.02, top=0.10)
    env = SimpleNamespace(table_surface_height=T, uniform_grid_generator=g, use_uniform_grid=True,
                          _SAFE_TABLE_X_RANGE=X, _SAFE_TABLE_Y_RANGE=Y)
    free = g.generate([])
    BoxelTestEnv.annotate_free_space_surface(env, free)
    low = [b for b in free if b.min_corner[2] < T + 0.03]
    assert low and all(b.on_surface == 'table' for b in low)
    assert all(b.on_surface is None for b in free if b.min_corner[2] > T + 0.03)
    assert all(b.surface_z == T for b in free)
    # a cup (the tallest class, 7.19 cm) put down on a bottom-layer cell stays inside the band
    anchor = next(b for b in low if g.index_at(b.center) == (5, 5, 0))
    lo, hi = ug.place_box(anchor, (0.0767, 0.0767, 0.0719))
    assert g.meets(lo, hi)[1]
    # an unknown cell of the bottom layer is on the table too, its surface the table
    (cell,) = g.unknown_cells([BoxelData(boxel_type=BoxelType.SHADOW,
                                         min_corner=np.array([0.451, 0.001, T]),
                                         max_corner=np.array([0.479, 0.029, T + 0.03]))])
    assert g.index_of_name(cell.id) == (5, 5, 0)
    assert cell.on_surface == 'table' and cell.surface_z == T


def test_the_place_check_stays_a_body_over_the_limit_does_not_fit():
    g = _grid(0.03, top=0.06)
    anchor = BoxelData(boxel_type=BoxelType.FREE_SPACE, min_corner=np.array([0.45, 0.0, T]),
                       max_corner=np.array([0.48, 0.03, T + 0.03]))
    assert g.meets(*ug.place_box(anchor, (0.03, 0.03, 0.05)))[1]
    assert not g.meets(*ug.place_box(anchor, (0.03, 0.03, 0.07)))[1]


def test_the_flag_and_the_bridge_switch():
    assert run_logger.parse_pipeline_args(['--no-gui']).grid_height == 'tallest'
    assert run_logger.parse_pipeline_args(
        ['--no-gui', '--grid-height', 'tampura']).grid_height == 'tampura'
    with pytest.raises(SystemExit):
        run_logger.parse_pipeline_args(['--no-gui', '--grid-height', 'top'])
    kw = _add_argument('--grid-height')
    assert tuple(kw['choices']) == ('tallest', 'tampura') and kw['default'] == 'tallest'
    assert ("    if a.grid_height != 'tallest':\n"
            "        cfg.switches['grid_height'] = a.grid_height\n") in DRIVER.read_text(encoding='utf-8')
