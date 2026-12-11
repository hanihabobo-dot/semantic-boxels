"""The pick's arrival check (acting/execution.py: PICK_ARRIVAL_CHECK, on by
default, and PICK_ARRIVAL_MARGIN_M; the pipeline's --pick-arrival-check).

After the descent and before the fingers close, execute_pick compares the
hand's own position (the forward-kinematics read of the [#P1-diag] arrival
line) with the grip pose it sent the hand to.  Farther than the limit, side
and height together, the fingers do not close and the pick fails the way a
failed grip check does: the hand opens, one second try where the retry rule
allows it, else the failed result with the names the pads touched.  The
limit is half the object's width (the larger horizontal side of the
estimated box the pick aims at) plus PICK_ARRIVAL_MARGIN_M: 30 mm for a
40 mm block.

The picks run through the real execute_pick in a world of their own: a
DIRECT client as the default client the executor drives, the plane as the
table, pybullet_data's Panda where the env loads it (pad friction, open
fingers and solver iterations as the env sets them), a block with the
scene default's mass and friction (40 mm unless a case names another), and
a stand-in env that names the bodies and detects nothing (the pick aims at
the box it is given).

1. A hand held back by a static block under one finger (instance 33045: a
   finger resting on the neighbouring block): with the check on the pick
   fails before the close, on both tries; with it off it reaches the close.
2. A free pick holds the block with the check on, with the same simulator
   calls and the same lines as with the check off; with a limit below zero
   the same pick stops at the check.
3. The limit's two sides (the test moves the contact IK's target, so the
   hand really ends there): a 40 mm block is held with the hand 16.9 to
   29 mm off along the pads' faces and fails 32 mm off or 50 mm above;
   33045's 33.8 mm target gets 26.9 mm and its 97 mm arrival fails; Find
   Die's 17.6 mm die gets 18.8 mm, its recorded arrivals (within 3.4 mm)
   pass and 22 mm fails.
4. The pins: the margin and the default, where the check stands and what it
   reads, the flag, main() and the run record, the bridge's value.
"""
import ast
import contextlib
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pybullet as p
import pybullet_data
import pytest

import pipeline_args
from acting import execution
from acting import robot_utils
from acting import slip_fixes
from planning.streams import Grasp, RobotConfig
from sensing import pose_belief
from tampura_bridge import task_spec

ROOT = Path(__file__).resolve().parents[1]

BASE = (-0.4, 0.0)                    # the Panda's base, where the env loads it
TARGET_XY = (0.10, 0.0)               # 0.5 m in front of the base
TARGET_HALF = (0.02, 0.02, 0.02)      # a 40 mm block
# A static block beside the target along the pinch axis (world y at the grasp's
# yaw), 2 mm from its face and 80 mm tall: the finger on that side comes down
# on its top, 40 mm above the target's.
BLOCK_HALF = (0.03, 0.03, 0.04)
BLOCK_GAP = 0.002
# Instance 33045: the green target's estimated box, 33.8 mm wide (its log's
# "estimate 16.9 mm" half-width), and where the hand ended, 44.4 mm to the
# side of its grip pose and 86.3 mm above it.
GREEN_HALF = (0.0169, 0.0169, 0.0169)
ARRIVAL_33045 = (0.0444, 0.0, 0.0863)
# Find Die's die: its class box, mass and contact floor (task_spec).
DIE_HALF = tuple(v / 2.0 for v in task_spec.CLASS_EXTENTS['dice'])
DIE = dict(half=DIE_HALF, mass=task_spec.CLASS_MASS_KG['dice'],
           floor=task_spec.PICK_CONTACT_FLOOR)
# sample_grasp's top-down grasp at yaw 0, 10 cm above the box centre.
GRASP = Grasp(position=np.array([0.0, 0.0, 0.10]),
              orientation=np.array(p.getQuaternionFromEuler([0.0, np.pi, 0.0])),
              name='grasp_target')
ERROR_LINE = re.compile(
    r'ERROR: the hand ended ([\d.]+) mm from its grip pose for target '
    r'\(([\d.]+) mm to the side, ([\d.]+) mm (above|below) it\), farther than '
    r"the ([\d.]+) mm limit \(half the estimated box's ([\d.]+) mm width plus "
    r'10 mm\)\. Opening gripper\.')
ARRIVAL_LINE = re.compile(r'\[#P1-diag\] pick arrival target: ee_xy_err=([\d.]+)mm '
                          r'ee_vs_obj_xy=[\d.]+mm ee_z=([\d.]+) contact_z=([\d.]+)')


def _box(centre, half, mass):
    body = p.createMultiBody(
        baseMass=mass,
        baseCollisionShapeIndex=p.createCollisionShape(p.GEOM_BOX, halfExtents=list(half)),
        baseVisualShapeIndex=p.createVisualShape(p.GEOM_BOX, halfExtents=list(half)),
        basePosition=[float(v) for v in centre])
    p.changeDynamics(body, -1, lateralFriction=1.0)       # world_scenes.ObjectSpec's default
    return body


@contextlib.contextmanager
def _world(block=False, half=TARGET_HALF, mass=0.5, floor=None):
    """The pick's world, the arm settled at the approach configuration the
    planned move ends at: the stand-in env (with the scene's contact floor
    when one is given), the robot, the target's box (the estimate
    execute_pick aims at) and the approach configuration."""
    cid = p.connect(p.DIRECT)
    try:
        assert cid == 0, f'execute_pick drives the default client 0; this world is client {cid}'
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)
        p.setPhysicsEngineParameter(numSolverIterations=robot_utils.SOLVER_ITERATIONS)
        plane = p.loadURDF('plane.urdf')
        robot = p.loadURDF('franka_panda/panda.urdf', [BASE[0], BASE[1], 0.0], useFixedBase=True)
        rm = robot_utils.robot_model()
        for j in rm.finger_joints:
            p.changeDynamics(robot, j, lateralFriction=1.2)
            p.resetJointState(robot, j, 0.04)
        centre = np.array([TARGET_XY[0], TARGET_XY[1], half[2]])
        bodies = {'plane': plane, 'robot': robot, 'target': _box(centre, half, mass)}
        if block:
            y = TARGET_XY[1] + half[1] + BLOCK_GAP + BLOCK_HALF[1]
            bodies['block'] = _box((TARGET_XY[0], y, BLOCK_HALF[2]), BLOCK_HALF, 0.0)
        env = SimpleNamespace(objects={n: SimpleNamespace(object_id=b) for n, b in bodies.items()},
                              client_id=cid, table_surface_height=0.0,
                              pick_contact_floor=floor, detect_objects=lambda: ({},))
        q = robot_utils.solve_ik(robot, centre + GRASP.position, GRASP.orientation, cid)
        assert q is not None, 'no IK for the approach'
        for j, v in zip(rm.arm_joints, q):
            p.resetJointState(robot, j, float(v))
        robot_utils.move_robot_smooth(robot, q, settle=True)
        hx = np.array(half)
        yield SimpleNamespace(env=env, robot=robot, target=bodies['target'],
                              box=(centre - hx, centre + hx),
                              config=RobotConfig(joint_positions=np.array(q), name='q_approach'))
    finally:
        p.disconnect(cid)


@pytest.fixture
def run(monkeypatch, capsys):
    """run(check, block=False, descent_off=None, half=TARGET_HALF, mass=0.5,
    floor=None): one pick in a fresh world with the check on or off.
    ``descent_off`` moves the target of the contact IK (the call whose
    target is the grip pose's height) by that vector.  Returns the result,
    the printed text, the number of closes and of opens, the two tries'
    results (the second try first), and the fingers once the arm is back at
    the approach, as the next planned move takes it away.  The run's
    defaults of --m10 and --slip-fixes hold here too."""
    monkeypatch.setattr(robot_utils, '_robot_model', robot_utils.PANDA_PYBULLET_DATA)
    monkeypatch.setitem(pose_belief.SWITCHES, 'M10', True)
    monkeypatch.setattr(slip_fixes, 'ENABLED', slip_fixes.DEFAULT_ON)
    closes, opens, tries = [], [], []
    real_close, real_open, real_pick, real_ik = (
        execution.close_gripper_until_contact, execution.open_gripper,
        execution.execute_pick, execution.solve_ik)

    def close(*a, **k):
        closes.append(1)
        return real_close(*a, **k)

    def open_(*a, **k):
        opens.append(1)
        return real_open(*a, **k)

    def pick(*a, **k):
        res = real_pick(*a, **k)
        tries.append(res)
        return res

    monkeypatch.setattr(execution, 'close_gripper_until_contact', close)
    monkeypatch.setattr(execution, 'open_gripper', open_)
    monkeypatch.setattr(execution, 'execute_pick', pick)

    def go(check, block=False, descent_off=None, half=TARGET_HALF, mass=0.5, floor=None):
        # raising=False: a module without the switch still runs the pick, and
        # a test that needs the check fails at the close
        monkeypatch.setattr(execution, 'PICK_ARRIVAL_CHECK', check, raising=False)
        del closes[:], opens[:], tries[:]
        with _world(block, half, mass, floor) as w:
            # execute_pick's contact height here: 5 mm under the top, never
            # under the scene's contact floor
            grip_z = max(float(w.box[1][2]) - execution._GRASP_MARGIN_FROM_TOP,
                         w.env.table_surface_height + execution.pick_contact_floor(w.env))

            def ik(robot_id, target_pos, target_orn=None, physics_client=0, seed=None):
                if descent_off is not None and abs(float(target_pos[2]) - grip_z) < 1e-6:
                    target_pos = np.asarray(target_pos, dtype=float) + np.asarray(descent_off)
                return real_ik(robot_id, target_pos, target_orn, physics_client, seed=seed)

            monkeypatch.setattr(execution, 'solve_ik', ik)
            capsys.readouterr()
            res = execution.execute_pick(w.robot, w.env, 'target', (w.box[0] + w.box[1]) / 2.0,
                                         GRASP, w.config, False, obj_aabb=w.box)
            out = capsys.readouterr().out
            robot_utils.move_robot_smooth(w.robot, w.config.joint_positions, settle=True)
            fingers = [p.getJointState(w.robot, j)[0]
                       for j in robot_utils.robot_model().finger_joints]
            return SimpleNamespace(res=res, out=out, closes=len(closes), opens=len(opens),
                                   tries=list(tries), fingers=fingers, target=w.target)
    return go


def _arrivals(out):
    """(side, height) in mm of every [#P1-diag] arrival line."""
    return [(float(m.group(1)), 1000.0 * (float(m.group(2)) - float(m.group(3))))
            for m in ARRIVAL_LINE.finditer(out)]


def _failed_at_the_check(r, limit, width):
    """Both tries stopped at the check with this limit and width (the error
    lines' strings), the fingers never closed; returns the error lines."""
    errors = ERROR_LINE.findall(r.out)
    assert r.closes == 0 and r.res.held_body_id is None, r.out
    assert len(errors) == 2, r.out                        # the first try and the second
    assert {(e[4], e[5]) for e in errors} == {(limit, width)}, errors
    return errors


# ----- 1. a hand held back -----------------------------------------------------

def test_a_hand_held_back_fails_before_the_close_with_the_check_on(run):
    """W1 and W7.  Catches a pick that closes the fingers on a hand that never
    reached its grip pose."""
    r = run(True, block=True)
    errors = _failed_at_the_check(r, '30.0', '40.0')
    assert r.res.config is None
    assert r.res.touched == frozenset({'block'})          # the pads touched it on the way
    assert 'Grip verified' not in r.out
    # each failed try opens the hand; a finger the arm still presses onto the
    # block stays there (open_gripper's warning) until the arm moves off
    assert r.opens == 2 and min(r.fingers) >= 0.038
    assert r.out.count('-> resampling the grasp against the live pose') == 1
    # the error line's numbers are the arrival line's, to the two lines' printed
    # precision (0.1 mm in the error line, the arrival line's heights to 0.1 mm)
    for (dist, side, height, way, limit, _w), (a_side, a_height) in zip(errors, _arrivals(r.out)):
        assert float(dist) > float(limit) and way == 'above'
        assert float(side) == pytest.approx(a_side, abs=0.06)
        assert float(height) == pytest.approx(a_height, abs=0.2)
        assert float(dist) == pytest.approx(np.hypot(a_side, a_height), abs=0.25)
    # the second try failed the same way, and the first returns its result
    # with the names both tries touched
    second, first = r.tries
    assert second.held_body_id is None and second.touched == frozenset({'block'})
    assert first == r.res and first.touched >= second.touched


def test_the_failed_result_carries_the_touched_names_of_both_tries(run, monkeypatch):
    """W7: a name only the second try reports is in the first try's result."""
    real_pick = execution.execute_pick

    def pick(*a, **k):
        res = real_pick(*a, **k)
        return res._replace(touched=res.touched | {'second'}) if k.get('_retry') else res

    monkeypatch.setattr(execution, 'execute_pick', pick)
    r = run(True, block=True)
    assert r.closes == 0
    assert r.res.touched == frozenset({'block', 'second'})


def test_the_same_scene_with_the_check_off_reaches_the_close(run):
    """W5: off is the pick without the check: the hand held back closes, where
    the check on stops it."""
    off = run(False, block=True)
    assert off.closes >= 1
    assert not ERROR_LINE.search(off.out) and 'farther than the' not in off.out
    side, height = _arrivals(off.out)[0]
    assert np.hypot(side, height) > 30.0                  # the hand was held back here too
    assert run(True, block=True).closes == 0


# ----- 2. a free pick ------------------------------------------------------------

def _recorded_pick(run, check):
    """A free pick with every pybullet call of it recorded (name and
    arguments)."""
    calls, saved = [], {}
    for name in dir(p):
        fn = getattr(p, name)
        if name.startswith('_') or isinstance(fn, type) or not callable(fn):
            continue
        saved[name] = fn

        def rec(*a, _name=name, _fn=fn, **k):
            calls.append((_name, repr(a), repr(sorted(k.items()))))
            return _fn(*a, **k)
        setattr(p, name, rec)
    try:
        r = run(check)
    finally:
        for name, fn in saved.items():
            setattr(p, name, fn)
    return r, calls


def test_a_free_pick_holds_with_the_check_on_and_the_check_adds_no_call_or_line(run, monkeypatch):
    """W2: the same simulator calls in the same order and the same lines as
    the pick with the check off; and the check is read in this pick: with
    the margin at -30 mm (a limit of -10 mm) the same pick stops at it."""
    on, calls_on = _recorded_pick(run, True)
    off, calls_off = _recorded_pick(run, False)
    assert on.res.held_body_id == on.target and on.closes == 1
    assert 'Grip verified for target' in on.out
    (arrival,) = _arrivals(on.out)
    assert np.hypot(*arrival) < 2.0                       # within a few mm, as recorded runs
    assert on.out == off.out
    assert calls_on == calls_off and len(calls_on) > 1000
    monkeypatch.setattr(execution, 'PICK_ARRIVAL_MARGIN_M', -0.030, raising=False)
    below = run(True)
    assert below.closes == 0 and 'farther than the -10.0 mm limit' in below.out


# ----- 3. the limit's two sides --------------------------------------------------

def test_a_40_mm_block_holds_16_9_to_29_mm_off_along_the_pads_and_fails_32_mm(run):
    """W3 and W8: 16.9 mm is the farthest arrival whose grip held in the
    records; a 40 mm block holds with the hand 25 to 29 mm off along the
    pads' faces, inside its 30 mm limit (half its width plus the margin);
    32 mm off fails at the check."""
    for off_mm in (16.9, 25.0, 29.0):
        r = run(True, descent_off=(off_mm / 1000.0, 0.0, 0.0))
        side, height = _arrivals(r.out)[0]
        assert np.hypot(side, height) == pytest.approx(off_mm, abs=1.5)
        assert np.hypot(side, height) < 30.0
        assert r.closes >= 1 and not ERROR_LINE.search(r.out), (off_mm, r.out)
        assert r.res.held_body_id == r.target, (off_mm, r.out)     # held through the lift
    far = run(True, descent_off=(0.032, 0.0, 0.0))
    side, height = _arrivals(far.out)[0]
    assert np.hypot(side, height) == pytest.approx(32.0, abs=1.5)
    _failed_at_the_check(far, '30.0', '40.0')


def test_a_hand_50_mm_too_high_fails_before_the_close(run):
    """W4: the records' verified grips lost at the lift ended 47.5 to 52 mm
    away, the hand too high."""
    r = run(True, descent_off=(0.0, 0.0, 0.050))
    side, height = _arrivals(r.out)[0]
    assert height == pytest.approx(50.0, abs=2.0)
    _failed_at_the_check(r, '30.0', '40.0')


def test_the_33045_target_gets_a_26_9_mm_limit_and_its_97_mm_arrival_fails(run):
    """W9: the green target of instance 33045 (33.8 mm wide) with the hand
    where it ended there, 44.4 mm to the side and 86.3 mm above its grip
    pose (97.1 mm)."""
    r = run(True, descent_off=ARRIVAL_33045, half=GREEN_HALF)
    for dist, side, height, way, _l, _w in _failed_at_the_check(r, '26.9', '33.8'):
        assert float(dist) == pytest.approx(97.1, abs=2.0)
        assert float(side) == pytest.approx(44.4, abs=2.0)
        assert float(height) == pytest.approx(86.3, abs=2.0) and way == 'above'


def test_a_die_gets_an_18_8_mm_limit_its_recorded_arrivals_pass_and_22_mm_fails(run):
    """W10: Find Die's 17.6 mm die on its own contact floor.  Its recorded
    arrivals all ended within 3.4 mm of their grip poses."""
    near = run(True, descent_off=(0.0034, 0.0, 0.0), **DIE)
    side, height = _arrivals(near.out)[0]
    assert np.hypot(side, height) == pytest.approx(3.4, abs=1.5)
    assert near.closes >= 1 and not ERROR_LINE.search(near.out), near.out
    far = run(True, descent_off=(0.022, 0.0, 0.0), **DIE)
    side, height = _arrivals(far.out)[0]
    assert np.hypot(side, height) == pytest.approx(22.0, abs=1.5)
    _failed_at_the_check(far, '18.8', '17.6')


# ----- 4. the pins -----------------------------------------------------------------

def _module_values():
    tree = ast.parse((ROOT / 'acting' / 'execution.py').read_text(encoding='utf-8'))
    return {t.id: ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
            for t in n.targets if isinstance(t, ast.Name) and t.id.startswith('PICK_ARRIVAL_')}


def _execute_pick():
    text = (ROOT / 'acting' / 'execution.py').read_text(encoding='utf-8')
    (fn,) = [n for n in ast.parse(text).body
             if isinstance(n, ast.FunctionDef) and n.name == 'execute_pick']
    return ast.get_source_segment(text, fn), fn


def test_the_check_is_on_by_default_and_its_margin_is_10_mm():
    """The limit follows the object's size; the margin is its one number."""
    assert _module_values() == {'PICK_ARRIVAL_CHECK': True, 'PICK_ARRIVAL_MARGIN_M': 0.010}


def test_the_check_stands_between_the_descent_and_the_close_and_reads_the_hand_alone():
    src, fn = _execute_pick()
    descent = src.index('move_robot_smooth(robot_id, contact_joints, gui, settle=True,')
    arrival = src.index('[#P1-diag] pick arrival')
    check = src.index('if PICK_ARRIVAL_CHECK:')
    assert descent < arrival < check < src.index('close_gripper_until_contact(')
    # the arrival line keeps its text (logs are compared across builds)
    for piece in ('"    [#P1-diag] pick arrival {obj_name}: "', '"ee_xy_err={ee_xy_err * 1000:.2f}mm "',
                  '"ee_vs_obj_xy={ee_vs_obj_xy * 1000:.2f}mm "',
                  '"ee_z={live_ee_pos[2]:.4f} contact_z={contact_z:.4f}")'):
        assert 'f' + piece in src, piece
    (node,) = [n for n in ast.walk(fn) if isinstance(n, ast.If)
               and ast.unparse(n.test) == 'PICK_ARRIVAL_CHECK']
    assert [ast.unparse(s) for s in node.body[:3]] == [
        'arrival_err = float(np.linalg.norm(np.asarray(live_ee_pos, dtype=float) - contact_ee))',
        'arrival_width = float(max(rigid_ext[0], rigid_ext[1]))',
        'arrival_limit = arrival_width / 2.0 + PICK_ARRIVAL_MARGIN_M']
    (miss,) = [n for n in node.body if isinstance(n, ast.If)]
    assert ast.unparse(miss.test) == 'arrival_err > arrival_limit'
    # the width is the estimate's: rigid_ext is set once, from the estimated
    # box the dispatcher passes (est_min, est_max from obj_aabb)
    sets = [n for n in ast.walk(fn) if isinstance(n, (ast.Assign, ast.AugAssign))
            and 'rigid_ext' in [ast.unparse(t) for t in
                                (n.targets if isinstance(n, ast.Assign) else [n.target])]]
    assert [ast.unparse(n.value) for n in sets] == ['est_max - est_min']
    # no simulator call and no object in the check
    calls = [ast.unparse(c.func) for c in ast.walk(node) if isinstance(c, ast.Call)]
    assert not [c for c in calls if c.startswith('p.')]
    names = {n.id for n in ast.walk(node) if isinstance(n, ast.Name)}
    assert not names & {'obj_live_pos', 'ee_vs_obj_xy', 'obj_id', 'p'}
    # the failure path of the two grip checks: open (not a place's release),
    # the one second try, else the failed result
    (opened,) = [c for c in ast.walk(node) if isinstance(c, ast.Call)
                 and ast.unparse(c.func) == 'open_gripper']
    assert ast.unparse(opened) == 'open_gripper(robot_id, gui)'
    (again,) = [c for c in ast.walk(node) if isinstance(c, ast.Call)
                and ast.unparse(c.func) == 'execute_pick']
    assert {k.arg: ast.unparse(k.value) for k in again.keywords}['_retry'] == 'True'
    assert '_retry_allowed' in calls and '_failed' in calls


def test_the_flag_is_on_by_default():
    assert pipeline_args.parse_pipeline_args(['--no-gui']).pick_arrival_check == 'on'
    off = pipeline_args.parse_pipeline_args(['--no-gui', '--pick-arrival-check', 'off'])
    assert off.pick_arrival_check == 'off'
    with pytest.raises(SystemExit):
        pipeline_args.parse_pipeline_args(['--no-gui', '--pick-arrival-check', 'maybe'])


def test_main_sets_the_switch_every_run_and_the_run_record_names_it():
    tree = ast.parse((ROOT / 'test_full_pipeline.py').read_text(encoding='utf-8'))
    (main,) = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main']
    (stmt,) = [n for n in main.body if isinstance(n, ast.Assign)
               and [ast.unparse(t) for t in n.targets] == ['execution.PICK_ARRIVAL_CHECK']]
    assert ast.unparse(stmt.value) == "getattr(args, 'pick_arrival_check', 'on') == 'on'"
    (imp,) = [n for n in main.body if isinstance(n, ast.ImportFrom) and n.module == 'acting'
              and [a.name for a in n.names] == ['execution']]
    assert main.body.index(imp) < main.body.index(stmt)
    (rc,) = [n.value for n in ast.walk(tree) if isinstance(n, ast.Assign)
             and [ast.unparse(t) for t in n.targets] == ['run_config']
             and isinstance(n.value, ast.Dict)]
    entries = {k.value: ast.unparse(v) for k, v in zip(rc.keys, rc.values)
               if isinstance(k, ast.Constant)}
    assert entries['pick_arrival_check'] == "getattr(args, 'pick_arrival_check', 'on')"


def test_the_bridge_runs_with_the_check_on():
    """W6: the find_dice driver names no such flag, and the pipeline parses
    its argv with the default, on."""
    from test_bridge_corridor_passthrough import DRIVER, POLICY, SWITCH_VALUES, _pipeline_argv
    for path in (DRIVER, POLICY):
        text = path.read_text(encoding='utf-8')
        assert 'pick_arrival_check' not in text and 'pick-arrival-check' not in text, path
    assert pipeline_args.parse_pipeline_args(_pipeline_argv(SWITCH_VALUES)).pick_arrival_check == 'on'
