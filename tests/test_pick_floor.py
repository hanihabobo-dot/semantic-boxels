"""BF#78 (Hani, 10 Dec 2026: "lower the pick floor"): the pick's default
contact floor is the fingertips' reach below the grasp point plus 2 mm
(13.25 mm); --pick-floor-mm gives a run another (35: the floor before
BF#78), and a scene's own floor (D8, the find_dice bridge's 13.2 mm) wins
over both.  The executor (execute_pick and _grasp_ee_to_obj_z through
pick_contact_floor) and the planner's contact check (streams.contact_target,
whose floor planner_setup sets from pick_contact_floor) read the same floor,
and the run record names it.  No physics client is started."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import pipeline_args
from acting import execution
from planning import streams
from sensing import pose_belief
from tampura_bridge import task_spec
from world.boxel_data import BoxelData, BoxelType

REPO = Path(__file__).resolve().parent.parent
TABLE = 0.325                       # our table's top, world z
NO_FLOOR = SimpleNamespace()        # a scene that declares no floor of its own


def test_the_default_floor_is_the_reach_plus_2_mm():
    assert execution._FINGER_TIP_DEPTH == pytest.approx(execution._FINGER_TIP_REACH + 0.002)
    assert execution._FINGER_TIP_DEPTH == pytest.approx(0.01325)
    # main() sets the run's floor every run; at its default it is this one.
    assert execution.PICK_FLOOR == execution._FINGER_TIP_DEPTH
    # The planner's class default is the same number (streams cannot import
    # execution, which imports streams).
    assert streams.BoxelStreams.contact_floor == pytest.approx(execution._FINGER_TIP_DEPTH)


def test_a_declared_floor_wins_over_the_runs(monkeypatch):
    for run_floor in (execution._FINGER_TIP_DEPTH, 0.035):
        monkeypatch.setattr(execution, 'PICK_FLOOR', run_floor)
        assert execution.pick_contact_floor(NO_FLOOR) == run_floor
        assert execution.pick_contact_floor(SimpleNamespace(pick_contact_floor=None)) == run_floor
        # The find_dice bridge declares its own (D8): it stays, whatever the run's.
        bridge = SimpleNamespace(pick_contact_floor=task_spec.PICK_CONTACT_FLOOR)
        assert execution.pick_contact_floor(bridge) == 0.0132


def test_the_grasp_offset_of_a_20_mm_cube(monkeypatch):
    cube = ((0.49, -0.01, TABLE), (0.51, 0.01, TABLE + 0.020))
    monkeypatch.setattr(execution, 'PICK_FLOOR', execution._FINGER_TIP_DEPTH)
    assert execution._grasp_ee_to_obj_z(cube, TABLE) == pytest.approx(-0.005)
    monkeypatch.setattr(execution, 'PICK_FLOOR', 0.035)       # the floor of 82d52010
    assert execution._grasp_ee_to_obj_z(cube, TABLE) == pytest.approx(-0.025)


@pytest.mark.parametrize('floor', [execution._FINGER_TIP_DEPTH, 0.035])
@pytest.mark.parametrize('h', [0.012, 0.016, 0.018, 0.0203, 0.024, 0.030, 0.040, 0.060, 0.150])
def test_the_place_releases_where_the_pick_pinched(monkeypatch, floor, h):
    """execute_place's release height, table + half the height - the offset,
    is the pick's grasp height max(top - 5 mm, table + floor), and the
    offset's own default floor is the run's."""
    monkeypatch.setattr(execution, 'PICK_FLOOR', floor)
    used = execution.pick_contact_floor(NO_FLOOR)
    box = ((0.5, 0.0, TABLE), (0.5 + h, h, TABLE + h))
    off = execution._grasp_ee_to_obj_z(box, TABLE, used)
    grasp = max(TABLE + h - execution._GRASP_MARGIN_FROM_TOP, TABLE + floor)
    assert TABLE + h / 2.0 - off == pytest.approx(grasp)
    assert execution._grasp_ee_to_obj_z(box, TABLE) == pytest.approx(off)
    if floor == execution._FINGER_TIP_DEPTH:
        # The fingertips end 2 mm or more above the table.
        assert grasp - execution._FINGER_TIP_REACH - TABLE >= 0.002 - 1e-9


def _planner(floor, boxel):
    return SimpleNamespace(registry=SimpleNamespace(get_boxel=lambda i: boxel),
                           surface_z_default=TABLE, contact_floor=floor,
                           CONTACT_TOP_CLEARANCE=streams.BoxelStreams.CONTACT_TOP_CLEARANCE)


GRASP = SimpleNamespace(position=np.array([0.0, 0.0, 0.10]))


@pytest.mark.parametrize('h, above', [(0.018, 0.01325), (0.024, 0.019),
                                      (0.030, 0.025), (0.040, 0.035)])
def test_the_planners_contact_is_the_picks(monkeypatch, h, above):
    """contact_target for a pick at the body's own boxel, at the class default
    floor: the executor's grasp height for that body."""
    monkeypatch.setitem(pose_belief.PICK_FIXES, 'aim_fitted', False)
    monkeypatch.setattr(execution, 'PICK_FLOOR', execution._FINGER_TIP_DEPTH)
    cube = BoxelData(id='green_object', boxel_type=BoxelType.OBJECT,
                     min_corner=np.array([0.49, -0.01, TABLE]),
                     max_corner=np.array([0.51, 0.01, TABLE + h]),
                     on_surface='table', surface_z=TABLE)
    s = _planner(streams.BoxelStreams.contact_floor, cube)
    z = streams.BoxelStreams.contact_target(s, 'green_object', cube, GRASP)[2]
    assert z - TABLE == pytest.approx(above)
    assert z == pytest.approx(max(TABLE + h - execution._GRASP_MARGIN_FROM_TOP,
                                  TABLE + execution.pick_contact_floor(NO_FLOOR)))


def test_a_region_pick_without_a_box_keeps_its_contact():
    """A target without a box takes the class prior's 40 mm height
    (NOMINAL_HIDDEN_EXTENTS): its contact is 35 mm above the surface at the
    default floor and at 35 mm alike, the floor binds at neither."""
    region = BoxelData(id='shadow_of_red', boxel_type=BoxelType.SHADOW,
                       min_corner=np.array([0.45, 0.05, TABLE]),
                       max_corner=np.array([0.55, 0.15, TABLE + 0.09]),
                       on_surface='table', surface_z=TABLE)
    for floor in (streams.BoxelStreams.contact_floor, 0.035):
        z = streams.BoxelStreams.contact_target(_planner(floor, None), 'dice', region, GRASP)[2]
        assert z - TABLE == pytest.approx(streams.NOMINAL_HIDDEN_EXTENTS[2] - 0.005)
        assert z - TABLE == pytest.approx(0.035)


def test_the_switch_takes_millimetres_and_refuses_what_is_no_floor():
    assert pipeline_args.parse_pipeline_args(['--no-gui']).pick_floor_mm is None
    old = pipeline_args.parse_pipeline_args(['--no-gui', '--pick-floor-mm', '35'])
    assert old.pick_floor_mm == 35.0
    assert old.pick_floor_mm / 1000.0 == 0.035                   # the float 82d52010 used
    new = pipeline_args.parse_pipeline_args(['--no-gui', '--pick-floor-mm', '13.25'])
    assert new.pick_floor_mm / 1000.0 == execution._FINGER_TIP_DEPTH
    for bad in ('-1', 'nan', 'inf', 'x'):
        with pytest.raises(SystemExit) as e:
            pipeline_args.parse_pipeline_args(['--no-gui', '--pick-floor-mm', bad])
        assert e.value.code == 2, bad


def _statements(body, target):
    return [s for s in body if isinstance(s, ast.Assign) and ast.unparse(s.targets[0]) == target]


MAIN_SETS = ("execution._FINGER_TIP_DEPTH if _pick_floor_mm is None "
             "else float(_pick_floor_mm) / 1000.0")
RECORD_HOLDS = ("round(_execution._FINGER_TIP_DEPTH * 1000.0, 3) if _pick_floor_mm is None "
                "else float(_pick_floor_mm)")


def test_main_sets_the_floor_every_run_and_the_record_names_it():
    """main() sets execution.PICK_FLOOR by a plain statement of its own (under
    no if), before the planner is built; the __main__ block writes the same
    value in mm into every record, the default too."""
    tree = ast.parse((REPO / 'test_full_pipeline.py').read_text(encoding='utf-8'))
    (main,) = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main']
    (block,) = [n for n in tree.body if isinstance(n, ast.If)
                and ast.unparse(n.test) == "__name__ == '__main__'"]
    got = {}
    for where, body, target, value in (
            ('main', main.body, 'execution.PICK_FLOOR', MAIN_SETS),
            ('record', block.body, "run_config['pick_floor_mm']", RECORD_HOLDS)):
        (given,) = _statements(body, '_pick_floor_mm')
        assert ast.unparse(given.value) == "getattr(args, 'pick_floor_mm', None)"
        (stmt,) = _statements(body, target)
        assert ast.unparse(stmt.value) == value
        assert body.index(given) < body.index(stmt)
        got[where] = stmt
    assert any(isinstance(s, ast.ImportFrom) and s.module == 'acting'
               and [(a.name, a.asname) for a in s.names] == [('execution', '_execution')]
               for s in block.body[:block.body.index(got['record'])])
    (build,) = [s for s in main.body if isinstance(s, ast.Expr)
                and ast.unparse(s.value) == 'build_planner(st, env, slip_fixes, args)']
    assert main.body.index(got['main']) < main.body.index(build)
    # The record's default, in mm, is the floor main() sets, to the bit.
    assert round(execution._FINGER_TIP_DEPTH * 1000.0, 3) == 13.25
    assert 13.25 / 1000.0 == execution._FINGER_TIP_DEPTH
