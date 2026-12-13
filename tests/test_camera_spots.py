"""The camera spots above the height limit of the grid of cells (the full grid and
voxbox), Hani 13 Dec 2026: "is that nessary, the look rn rwquires that its in a
boxel?", "cant we just remove this requirement?".  The grid ends at a fixed
height (BoxelTestEnv.GRID_TOP_M: 16 cm on our table, 8.1 cm on Find Die), low in
or under the camera band, so the hand camera's view search also takes its spots
from the space above the grid, split as the run splits free space (in
cells; merged with --grid-merge on).  That space is for camera spots only: not in
the registry, never a fact; a view found there names its configuration's
stand-in viewpoint boxel, as the fixed camera's views do, and the executor's look
takes it."""
from types import SimpleNamespace

import numpy as np
import pytest

from planning.streams import RobotConfig
from sensing import arm_eye, look_action, observe_views
from sensing.look_views import Cert, LookViews
from world import uniform_grid as ug
from world import voxbox
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType

T = 0.325                                  # table top
X, Y = (0.30, 0.60), (-0.15, 0.15)


def _views(top):
    grid = ug.UniformGridGenerator(T, cell_size=0.05, table_x_range=X, table_y_range=Y, top=top)
    lv = LookViews.__new__(LookViews)
    lv.env = SimpleNamespace(table_surface_height=T, uniform_grid_generator=grid,
                             use_uniform_grid=True)
    return lv


def test_the_full_grids_spots_are_cells_of_its_size_above_the_limit(monkeypatch):
    monkeypatch.setattr(voxbox, 'ON', False)
    spots = _views(0.06)._camera_space(T)
    assert len(spots) == 6 * 6 * 9               # the grid's window in x and y, 6 cm to 50 cm in z
    assert all(s.id.startswith('spot_') and s.boxel_type == BoxelType.FREE_SPACE for s in spots)
    assert min(s.min_corner[2] for s in spots) == pytest.approx(T + 0.06)
    assert max(s.max_corner[2] for s in spots) == pytest.approx(T + 0.50)
    assert {round(float(s.max_corner[0] - s.min_corner[0]), 6) for s in spots} == {0.05}


def test_voxboxs_spots_are_merged_into_one_box(monkeypatch):
    monkeypatch.setattr(voxbox, 'ON', True)
    (box,) = _views(0.06)._camera_space(T)
    assert np.allclose(box.min_corner, [X[0], Y[0], T + 0.06])
    assert np.allclose(box.max_corner, [X[1], Y[1], T + 0.50])


def test_the_band_picks_the_spots_and_the_registry_gets_none(monkeypatch):
    monkeypatch.setattr(voxbox, 'ON', False)
    monkeypatch.setattr(ug, 'SCOPE', 'cells')
    lv, reg = _views(0.06), BoxelRegistry()
    free = lv._free_boxels(reg, T)
    # 11 to 46 cm: the layers that reach 12 cm and start at most 45 cm over the table
    assert len(free) == 6 * 6 * 7 and all(f.id.startswith('spot_') for f in free)
    assert not reg.boxels
    monkeypatch.setattr(ug, 'SCOPE', 'free')
    assert lv._free_boxels(reg, T) == []           # every other run: the registry's free boxels


def _facts_with_one_view(monkeypatch, scope):
    monkeypatch.setattr(ug, 'SCOPE', scope)
    lv = _views(0.06)
    q = RobotConfig(joint_positions=np.zeros(7), name='q_now')
    lv.views = SimpleNamespace(_arm=lambda: None, _set_arm=lambda s: None,
                               _ee_to_camera=lambda: np.eye(4))
    lv._movable = lambda registry: ({}, [])
    lv._camera_at = lambda joints: np.zeros(3)
    lv._certify_current = lambda *a: Cert(q, 'spot_1_1_3', None, {}, np.eye(4))
    facts, _ = lv.facts(BoxelRegistry(), [], [], q)
    return q, facts


def test_a_view_names_its_configurations_stand_in_in_a_grid_run(monkeypatch):
    q, facts = _facts_with_one_view(monkeypatch, 'cells')
    v = observe_views.view_boxel(q)
    assert facts == [('Boxel', v), ('config_for_boxel', q, v)]
    q, facts = _facts_with_one_view(monkeypatch, 'free')       # every other run as before
    assert facts == [('config_for_boxel', q, 'spot_1_1_3')]


def test_the_hand_cameras_look_takes_a_stand_in_in_a_grid_run_only(monkeypatch):
    q = RobotConfig(joint_positions=np.zeros(7), name='look_cell_1_1_0_spot_2_2_3_0a1b2c3d')
    reg = BoxelRegistry()
    reg.add_boxel(BoxelData(id='cell_1_1_0', boxel_type=BoxelType.SHADOW,
                            min_corner=np.zeros(3), max_corner=np.full(3, 0.05)))
    env = SimpleNamespace(objects={'green': None}, client_id=0, use_uniform_grid=True)
    kw = dict(env=env, registry=reg, robot_id=1, held_body_id=None,
              params=('green', 'cell_1_1_0', observe_views.view_boxel(q), q))
    monkeypatch.setattr(arm_eye, 'FIXED_ONLY', False)
    monkeypatch.setattr(look_action.robot_utils, 'arm_joint_positions', lambda r, c: np.zeros(7))
    monkeypatch.setattr(ug, 'SCOPE', 'cells')
    assert look_action.check_preconditions(**kw) is None
    monkeypatch.setattr(ug, 'SCOPE', 'free')
    assert 'is not in the registry' in look_action.check_preconditions(**kw)
    # the arm must still stand at the look's configuration
    monkeypatch.setattr(ug, 'SCOPE', 'cells')
    monkeypatch.setattr(look_action.robot_utils, 'arm_joint_positions',
                        lambda r, c: np.full(7, 0.2))
    assert 'at_config' in look_action.check_preconditions(**kw)
