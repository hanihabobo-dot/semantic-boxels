"""The height limit of the grid of cells only (the full grid and voxbox), Hani 13
Dec 2026: a fixed height above the table, the same on every instance, nothing
read from perception.  Our table: "a fixed number bigger than all object we
generate. try to make it a whole number", 16 cm (the tallest body the scene
generator makes is a 15 cm block).  Find Die: 8.1 cm, Hani's number ("the hight
is the side of the tales object er have + 1. a fixed number").  No band and no
flag ("kill the 2 - 10 cm", "just use a fixed value")."""
import inspect
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from console import run_logger
from tampura_bridge import task_spec
from world import uniform_grid as ug
from world import world_scenes
from world.boxel_data import BoxelData, BoxelType
from world.boxel_env import BoxelTestEnv
from test_bridge_grid_passthrough import DRIVER

T = 0.325                                  # table top
X, Y = (0.30, 0.60), (-0.15, 0.15)


def _env(top):
    return SimpleNamespace(GRID_TOP_M=top, table_surface_height=T, use_uniform_grid=True,
                           _grid_xy_ranges=lambda: (X, Y))


def test_our_limit_is_a_whole_cm_above_every_body_the_generator_makes(monkeypatch):
    top = BoxelTestEnv.GRID_TOP_M
    assert top == pytest.approx(0.16) and float(np.round(top * 100)) == pytest.approx(top * 100)
    # the block height's bound (world_scenes.py:374) snapped to whole cm, at scale 1
    assert world_scenes._whole_cm(2 * 0.075) == pytest.approx(0.15)
    monkeypatch.setattr(world_scenes, 'SCENE_SCALE', 1.0)
    tallest = max(2 * spec.size[2]
                  for seed in range(200)
                  for cfg in [world_scenes.scalability_scene(n_occluders=10, n_targets=1,
                                                             n_hidden=1, seed=seed)]
                  for spec in cfg.occluders + cfg.targets)
    assert tallest == pytest.approx(0.15) and tallest < top
    # the must-move table (world/mustmove_instances.json): blocks and cubes
    table = json.loads((Path(world_scenes.__file__).parent / 'mustmove_instances.json')
                       .read_text(encoding='utf-8'))
    sizes = [b[4] for s in ('mustmove_arm', 'mustmove_fixed')
             for inst in table[s]['instances'].values() for b in inst['blocks']]
    sizes += [inst['cube'][2] for s in ('mustmove_arm', 'mustmove_fixed')
              for inst in table[s]['instances'].values()]
    assert max(sizes) < top


def test_find_die_is_8_1_cm_above_every_class():
    from tampura_bridge.env_adapter import TampuraWorldEnv
    assert TampuraWorldEnv.GRID_TOP_M == task_spec.GRID_TOP_M == pytest.approx(0.081)
    assert max(e[2] for e in task_spec.CLASS_EXTENTS.values()) < task_spec.GRID_TOP_M


def test_the_grid_of_cells_only_ends_at_the_limit_and_logs_it(monkeypatch, capsys):
    monkeypatch.setattr(ug, 'SCOPE', 'cells')
    env = _env(0.16)
    BoxelTestEnv.set_uniform_cell_size(env, 0.05)
    g = env.uniform_grid_generator
    assert g.ws_min[2] == pytest.approx(T) and g.ws_max[2] == pytest.approx(T + 0.16)
    assert g._shape[2] == 4                                    # 0-5, 5-10, 10-15 and 15-16 cm
    assert g.cell_box((0, 0, 3))[1][2] == pytest.approx(T + 0.16)   # the top layer cut at the limit
    assert tuple(g.ws_min[:2]) == (X[0], Y[0]) and tuple(g.ws_max[:2]) == (X[1], Y[1])
    assert ("  [grid] the height limit: z 0 to 0.160 m above the table, 4 layers of cells"
            in capsys.readouterr().out)
    env = _env(0.081)                                          # Find Die at 3 cm
    BoxelTestEnv.set_uniform_cell_size(env, 0.03)
    assert env.uniform_grid_generator._shape[2] == 3            # 0-3, 3-6 and 6-8.1 cm
    assert ("  [grid] the height limit: z 0 to 0.081 m above the table, 3 layers of cells"
            in capsys.readouterr().out)


@pytest.mark.parametrize('scope', ['free', 'all'])
def test_every_other_grid_keeps_the_50_cm_of_before(monkeypatch, capsys, scope):
    monkeypatch.setattr(ug, 'SCOPE', scope)
    env = _env(0.16)
    BoxelTestEnv.set_uniform_cell_size(env, 0.05)
    assert env.uniform_grid_generator.ws_max[2] == pytest.approx(T + 0.5)
    assert env.uniform_grid_generator._shape[2] == 10
    assert 'height limit' not in capsys.readouterr().out


def test_the_lattice_lines_the_kit_checks_are_unchanged():
    src = inspect.getsource(ug.UniformGridGenerator._build_lattice)
    assert 'self._cut = tuple(cut)' in src
    assert 'np.ceil((self.ws_max[a] - self.ws_min[a]) / cs - eps)' in src


def test_the_tallest_bodies_fit_under_the_limit_and_the_place_check_stays():
    def anchor(side):
        return BoxelData(boxel_type=BoxelType.FREE_SPACE, min_corner=np.array([0.45, 0.0, T]),
                         max_corner=np.array([0.45 + side, side, T + side]))
    ours = ug.UniformGridGenerator(T, cell_size=0.05, table_x_range=X, table_y_range=Y, top=0.16)
    assert ours.meets(*ug.place_box(anchor(0.05), (0.06, 0.06, 0.15)))[1]   # a 15 cm block
    find_die = ug.UniformGridGenerator(T, cell_size=0.03, table_x_range=X, table_y_range=Y,
                                       top=0.081)
    assert find_die.meets(*ug.place_box(anchor(0.03), task_spec.CLASS_EXTENTS['e_cups_ud']))[1]
    # a body over the limit still does not fit (the place check is as it was)
    assert not ours.meets(*ug.place_box(anchor(0.05), (0.06, 0.06, 0.17)))[1]


def test_no_band_and_no_flag():
    with pytest.raises(SystemExit):
        run_logger.parse_pipeline_args(['--no-gui', '--grid-height', 'tallest'])
    assert 'grid-height' not in DRIVER.read_text(encoding='utf-8')
    assert not hasattr(BoxelTestEnv, 'grid_band') and not hasattr(task_spec, 'GRID_BANDS')
