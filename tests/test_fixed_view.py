"""The thesis camera setup, --eye fixed (Hani 12 Dec 2026): the table's fixed
overview camera is the run's only camera; the hand camera renders nothing.
No episode.

1. main() with --eye fixed refuses a look other than the look from a boxel
   and every switch written for the arm camera.
2. main() up to the first plan-twin sync with --eye fixed: every image of
   the set-up is rendered with the fixed camera's view matrix (a spy on
   pybullet.getCameraImage, so in both clients), the arm stands at the rest
   pose through the settle, q_home is that pose, the env's camera is the
   base's, and the unseen space is cut with the fixed camera's pose.
3. The plan-time views (LookViews._fixed_certs) on a DIRECT world: the views
   are at home (and, only when home does not show a goal, at the retract
   configurations), never "where the arm stands"; each is one render with
   the fixed view matrix; the viewpoint boxel is the configuration's view
   pseudo-boxel; a region behind a registered block names that block as what
   hides it, and no longer once the block stands somewhere else.
4. The run-time look: its image is observe_views.fixed_observation, the wrist
   image is in the other branch; its camera name is 'eye'; the check that
   the camera stands in its viewpoint boxel is skipped.  One look run through
   its handler takes every image with the fixed camera's view matrix (the
   same spy), and fixed_observation is one render of the env's own camera.
   The loop names only the planned region; a block a grasp family fits is
   pose-known without a hand-camera image; the blocker census stays off.
5. The launcher: run boxels -Eye fixed names the fixed camera and hides the
   targets from it; run tampura -Eye fixed is refused before any command.
"""
import ast
import subprocess
import sys
from pathlib import Path

import numpy as np
import pybullet as p
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sensing import arm_eye  # noqa: E402
from sensing import look_action  # noqa: E402
from sensing import observe_views  # noqa: E402
from sensing import pose_belief  # noqa: E402
from acting import robot_utils  # noqa: E402
from console import run_logger  # noqa: E402
from planning import streams  # noqa: E402
from world.boxel_data import BoxelType  # noqa: E402
from world.boxel_env import BoxelTestEnv  # noqa: E402
from test_look_views import _boxel, world  # noqa: E402,F401  (fixture)
from test_look_correspondence import (_Loop, _PWSH, _dry, m1_calls,  # noqa: E402,F401  (fixture)
                                      needs_pwsh)

REST = [float(v) for v in robot_utils.REST_POSES]
# The base's overview camera (boxel_env.BoxelTestEnv.__init__): the thesis camera.
FIXED_EYE, FIXED_TARGET, FIXED_UP = [0.1, -0.8, 0.7], [0.1, 0.0, 0.5], [0, 0, 1]


@pytest.fixture
def fixed_mode(monkeypatch):
    """The mode's module state, on for one test and back as it was after it
    (arm_eye.FIXED_ONLY, its field of view, pose_belief.EYE_ONLY)."""
    monkeypatch.setattr(arm_eye, 'FIXED_ONLY', True)
    monkeypatch.setattr(arm_eye, '_FIXED_FOV_DEG', 60.0)
    monkeypatch.setattr(pose_belief, 'EYE_ONLY', True)


def _spy_on_renders(monkeypatch):
    """Every pybullet.getCameraImage call from here on leaves its view matrix
    in the returned list, whatever client it renders in."""
    views = []
    real = p.getCameraImage

    def spy(*a, **kw):
        views.append(tuple(kw['viewMatrix'] if 'viewMatrix' in kw else a[2]))
        return real(*a, **kw)

    monkeypatch.setattr(p, 'getCameraImage', spy)
    return views


def _main_to_the_first_sync(tmp_path, monkeypatch, flags, after_settle=None):
    """main() with the given flags on the default scene, returning before
    planning (stop_before_planning); the module state main() writes is put
    back after the test."""
    from console import telemetry
    import test_full_pipeline as tfp
    from sensing import perception
    from world import world_eye
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(pose_belief, 'SWITCHES', dict(pose_belief.SWITCHES))
    monkeypatch.setattr(pose_belief, 'PICK_FIXES', dict(pose_belief.PICK_FIXES))
    monkeypatch.setattr(pose_belief, 'EYE_ONLY', pose_belief.EYE_ONLY)
    monkeypatch.setattr(perception, 'OUTLINE_XY', perception.OUTLINE_XY)
    monkeypatch.setattr(perception, 'OUTLINE_TOP_DEPTH', perception.OUTLINE_TOP_DEPTH)
    monkeypatch.setattr(arm_eye, 'FIXED_ONLY', arm_eye.FIXED_ONLY)
    monkeypatch.setattr(arm_eye, '_FIXED_FOV_DEG', arm_eye._FIXED_FOV_DEG)
    monkeypatch.setattr(tfp, 'args', run_logger.parse_pipeline_args(
        ['--no-gui', '--log-level', 'quiet'] + list(flags)), raising=False)
    logger = run_logger.RunLogger(verbosity='quiet', log_dir=str(tmp_path / 'logs'))
    env = BoxelTestEnv(gui=False)
    fixed_view = tuple(env._view_and_projection_matrices()[0])
    try:
        out = tfp.main(gui=False, run_logger=logger, goal_kind='holding',
                       draw_boxel_overlays=False, env=env,
                       target_name='purple_object', oracle_phases=False,
                       gui_hold_s=0, after_settle=after_settle,
                       stop_before_planning=True)
    finally:
        telemetry.disable()
        world_eye.disable()
        logger.close()
        env.close()
    return out, fixed_view


# ----- 1. the refusals ----------------------------------------------------------

@pytest.mark.parametrize('flags, named', [
    (['--look', 'centred'], '--look centred'),
    (['--look', 'boxel', '--grasp-fit-first', 'on'], '--grasp-fit-first on'),
    (['--look', 'boxel', '--seen-rule', 'on'], '--seen-rule on'),
    (['--look', 'boxel', '--hide-from', 'arm'], '--hide-from arm'),
    (['--look', 'boxel', '--grid-look', 'group'], '--grid-look group'),
    (['--look', 'boxel', '--eye-start-joints', '0,0,0,0,0,0,0'], '--eye-start-joints 0,0,0,0,0,0,0'),
    (['--look', 'boxel', '--eye-start-tilt', '30'], '--eye-start-tilt 30'),
    (['--look', 'boxel', '--pick-blockers', 'off', '--lw1', 'literals'], '--lw1 literals')])
def test_the_fixed_camera_takes_the_boxel_look_and_no_arm_camera_switch(
        tmp_path, monkeypatch, flags, named):
    with pytest.raises(ValueError, match='--eye fixed needs --look boxel') as err:
        _main_to_the_first_sync(tmp_path, monkeypatch, ['--eye', 'fixed'] + flags)
    assert named in str(err.value)


def test_the_parser_takes_the_fixed_camera():
    args = run_logger.parse_pipeline_args(['--no-gui', '--eye', 'fixed'])
    assert args.eye == 'fixed' and args.look == 'boxel'


def test_the_mode_is_on_only_when_the_command_names_it():
    """modes_from_args switches it by the command's own --eye: an args object
    without one (a caller of the base's time) leaves the mode off."""
    tree = ast.parse((ROOT / 'test_full_pipeline.py').read_text(encoding='utf-8'))
    calls = [c for c in ast.walk(tree) if isinstance(c, ast.Call)
             and getattr(c.func, 'attr', None) == 'configure_fixed_only']
    assert [ast.unparse(c.args[0]) for c in calls] == ["getattr(args, 'eye', None)"]
    try:
        for eye, on in (('fixed', True), ('arm', False), (None, False), ('', False)):
            arm_eye.configure_fixed_only(eye)
            assert arm_eye.fixed_only() is on
    finally:
        arm_eye.configure_fixed_only('arm')


# ----- 2. main(): no image but the fixed camera's ------------------------------

def test_main_renders_every_image_from_the_fixed_camera(tmp_path, monkeypatch):
    placed, homes, unseen, seen = [], [], [], {}
    real_place, real_home = arm_eye.place_arm, streams.BoxelStreams.set_home_joints
    real_unseen, real_follow, real_start = (arm_eye.unseen_boxels, arm_eye.follow_arm,
                                            arm_eye.use_start_view)

    def place(env, joints):
        placed.append([float(v) for v in joints])
        return real_place(env, joints)

    def set_home(self, joints):
        homes.append([float(v) for v in joints])
        return real_home(self, joints)

    def cut(pose, *a, **kw):
        out = real_unseen(pose, *a, **kw)
        unseen.append((np.asarray(pose, dtype=float), out))
        return out

    def never(*a, **kw):
        raise AssertionError('the arm camera was set up in a --eye fixed run')

    def after_settle(e):
        robot = e.objects['robot'].object_id
        seen['joints'] = np.array([p.getJointState(robot, j, physicsClientId=e.client_id)[0]
                                   for j in robot_utils.robot_model().arm_joints])
        seen['camera'] = [float(v) for v in e.camera_position]
        seen['following'] = arm_eye.following(e)

    monkeypatch.setattr(arm_eye, 'place_arm', place)
    monkeypatch.setattr(streams.BoxelStreams, 'set_home_joints', set_home)
    monkeypatch.setattr(arm_eye, 'unseen_boxels', cut)
    monkeypatch.setattr(arm_eye, 'follow_arm', never)
    monkeypatch.setattr(arm_eye, 'use_start_view', never)
    views = _spy_on_renders(monkeypatch)
    out, fixed_view = _main_to_the_first_sync(
        tmp_path, monkeypatch, ['--look', 'boxel', '--eye', 'fixed', '--hide-from', 'fixed'],
        after_settle=after_settle)
    assert out is None
    # every render of the set-up, in the executing client and in the plan twin
    assert views, 'the first picture was rendered'
    assert all(np.allclose(v, fixed_view, rtol=0, atol=1e-12) for v in views)
    # the arm at the rest pose before the settle, held through it; q_home is that pose
    assert placed == [REST] and homes == [REST]
    assert np.allclose(seen['joints'], REST, rtol=0, atol=2e-3)
    assert seen['camera'] == FIXED_EYE and not seen['following']
    # the unseen space: cut once, with the fixed camera's pose, into hidden regions
    (pose, boxes), = unseen
    # (the pose is read back from PyBullet's single-precision view matrix)
    assert np.allclose(pose[:3, 3], FIXED_EYE, rtol=0, atol=1e-6)
    assert all(b.boxel_type == BoxelType.SHADOW and b.id.startswith('unseen_') for b in boxes)


# ----- 3. the plan-time views ---------------------------------------------------

def _home():
    return streams.RobotConfig(joint_positions=np.array(REST, dtype=float), name='q_home')


def _fixed_camera_on(w, eye=(0.1, -0.8, 0.375), target=(0.1, 0.0, 0.175)):
    """The fixture's env gets the fixed camera's attributes (its table top is
    z 0, so the thesis camera stands 0.325 m lower than on our table)."""
    view = p.computeViewMatrix(cameraEyePosition=list(eye), cameraTargetPosition=list(target),
                               cameraUpVector=FIXED_UP)
    proj = p.computeProjectionMatrixFOV(fov=60.0, aspect=640 / 480, nearVal=0.01, farVal=5.0)
    w.env._view_and_projection_matrices = lambda: (view, proj)
    w.env.image_width, w.env.image_height = 640, 480
    w.env.near_plane, w.env.far_plane, w.env.fov = 0.01, 5.0, 60.0
    w.env.camera_position = list(eye)
    return tuple(view)


def _two_regions(w):
    """One hidden region beside the occluder and one straight behind it, as
    the fixed camera sees them (it looks along +y from y -0.8)."""
    w.reg.add_boxel(_boxel('beside', BoxelType.SHADOW, [0.25, -0.05, 0.0], [0.35, 0.05, 0.05]))
    w.reg.add_boxel(_boxel('behind', BoxelType.SHADOW, [0.06, 0.08, 0.0], [0.14, 0.16, 0.05]))
    return [w.reg.get_boxel('beside'), w.reg.get_boxel('behind')]


def _by_predicate(facts):
    by = {}
    for f in facts:
        by.setdefault(f[0], []).append(f)
    return by


def test_the_views_are_the_fixed_cameras_at_home(world, fixed_mode, monkeypatch):
    fixed_view = _fixed_camera_on(world)
    regions = _two_regions(world)
    world.lv.home_config = _home()
    # the plan believes the arm stands somewhere else: no view is offered from there
    here = streams.RobotConfig(joint_positions=np.array(REST, dtype=float) + 0.2,
                               name='q_kin_block_7')
    before = np.array(world.views._arm(), dtype=float)
    views = _spy_on_renders(monkeypatch)
    facts, stats = world.lv.facts(world.reg, regions, [], here)
    by = _by_predicate(facts)
    assert stats['certified'] == 1 and stats['no_view'] == []
    assert views and len(views) == stats['twin_renders']
    assert all(np.allclose(v, fixed_view, rtol=0, atol=1e-12) for v in views)
    assert by['Boxel'] == [('Boxel', 'view__q_home')]
    assert {str(f[1]) for f in by['reveals']} == {'q_home'}
    assert {str(f[2]) for f in by['reveals']} == {'beside', 'behind'}
    assert [(str(f[1]), str(f[2])) for f in by['config_for_boxel']] == [('q_home', 'view__q_home')]
    # the block in front is what hides the region behind it, and only that region
    hides = {(str(f[1]), str(f[4])) for f in by.get('blocks_look_at', [])}
    assert ('occluder', 'behind') in hides
    assert not any(r == 'beside' for _o, r in hides)
    # the arm is put back where the twin had it
    assert np.allclose(np.array(world.views._arm(), dtype=float), before, rtol=0, atol=1e-9)


def test_a_region_is_free_to_look_at_once_its_block_stands_somewhere_else(
        world, fixed_mode):
    _fixed_camera_on(world)
    regions = _two_regions(world)
    world.lv.home_config = _home()
    occ = world.env.objects['occluder'].object_id
    p.resetBasePositionAndOrientation(occ, [0.45, -0.25, 0.075], [0, 0, 0, 1],
                                      physicsClientId=world.cid)
    b = world.reg.get_boxel('occluder')
    shift = np.array([0.45 - 0.10, -0.25 - 0.0, 0.0])
    b.min_corner, b.max_corner = b.min_corner + shift, b.max_corner + shift
    facts, stats = world.lv.facts(world.reg, regions, [], _home())
    by = _by_predicate(facts)
    assert stats['no_view'] == []
    assert {str(f[2]) for f in by['reveals']} == {'beside', 'behind'}
    assert not any(str(f[4]) == 'behind' for f in by.get('blocks_look_at', []))


# ----- 4. the run-time look -----------------------------------------------------

LOOK = ast.parse(Path(look_action.__file__).read_text(encoding='utf-8'))


def _calls_in(nodes):
    return {getattr(c.func, 'attr', getattr(c.func, 'id', None))
            for n in nodes for c in ast.walk(n) if isinstance(c, ast.Call)}


def test_the_looks_image_is_the_fixed_cameras_and_the_wrists_is_in_the_other_branch():
    (fn,) = [n for n in LOOK.body if isinstance(n, ast.FunctionDef)
             and n.name == 'handle_look_action']
    (branch,) = [n for n in ast.walk(fn) if isinstance(n, ast.If)
                 and ast.unparse(n.test) == 'arm_eye.fixed_only()']
    assert 'fixed_observation' in _calls_in(branch.body)
    assert 'wrist_observation' not in _calls_in(branch.body)
    assert 'wrist_observation' in _calls_in(branch.orelse)
    # no other image in the handler: the one wrist call is the branch's
    rest = [n for n in ast.walk(fn) if isinstance(n, ast.Call)
            and getattr(n.func, 'attr', None) in ('wrist_observation', 'wrist_render',
                                                  'getCameraImage')]
    inside = {id(n) for s in branch.orelse for n in ast.walk(s)}
    assert rest and all(id(n) in inside for n in rest)


def test_a_fixed_look_is_recorded_under_the_eye_and_needs_no_viewpoint_boxel(
        world, monkeypatch):
    q = _home()
    world.views._set_arm(q.joint_positions)
    params = ('die', 'shadow_a', 'view__q_home', q)
    kw = dict(env=world.env, registry=world.reg, robot_id=world.robot, held_body_id=None,
              params=params)
    monkeypatch.setattr(arm_eye, 'FIXED_ONLY', False)
    assert look_action._camera() == 'wrist'
    assert 'view__q_home is not in the registry' in look_action.check_preconditions(**kw)
    monkeypatch.setattr(arm_eye, 'FIXED_ONLY', True)
    assert look_action._camera() == 'eye'
    assert look_action.check_preconditions(**kw) is None
    # the arm must still stand at the look's configuration
    world.views._set_arm(np.array(REST, dtype=float) + 0.2)
    assert 'at_config' in look_action.check_preconditions(**kw)


def _never(what):
    def raiser(*a, **kw):
        raise AssertionError(f'{what} was called in a --eye fixed look')
    return raiser


def _the_env_detects_with_its_fixed_camera(w):
    """The fixture's env stands in for BoxelTestEnv.detect_objects: one render
    with the env's own view matrix (through pybullet.getCameraImage, so the
    spy sees it), the detections of every task body, and the depth helper."""
    near, far = float(w.env.near_plane), float(w.env.far_plane)

    def detect():
        view, proj = w.env._view_and_projection_matrices()
        width, height = int(w.env.image_width), int(w.env.image_height)
        _, _, rgb, depth, seg = p.getCameraImage(
            width=width, height=height, viewMatrix=view, projectionMatrix=proj,
            renderer=p.ER_TINY_RENDERER, physicsClientId=w.cid)
        buf = np.asarray(depth, dtype=float).reshape((height, width))
        seg = np.asarray(seg).reshape((height, width))
        names = {info.object_id: n for n, info in w.env.objects.items()
                 if n not in ('plane', 'table', 'robot')}
        dets = observe_views.detect_objects_from_render(
            seg, buf, view, proj, names, np.array(w.env.camera_position[:2], dtype=float),
            w.env.table_surface_height)
        return dets, rgb, buf, seg

    w.env.detect_objects = detect
    w.env._depth_buffer_to_meters = lambda buf: far * near / (far - (far - near) * buf)


def test_an_executed_look_takes_every_image_with_the_fixed_cameras_view(
        world, fixed_mode, m1_calls, monkeypatch):
    """One look through its handler (handle_look_action) with the mode on:
    whatever it renders, it renders with the fixed camera's view matrix, and
    no hand-camera function is called."""
    fixed_view = _fixed_camera_on(world)
    _the_env_detects_with_its_fixed_camera(world)
    q = _home()
    world.views._set_arm(q.joint_positions)
    loop = _Loop(world, target='die')
    for name in ('wrist_observation', 'wrist_render'):
        monkeypatch.setattr(observe_views, name, _never(f'observe_views.{name}'))
    for name in ('wrist_camera_pose', 'wrist_camera_matrices'):
        monkeypatch.setattr(robot_utils, name, _never(f'robot_utils.{name}'))
    views = _spy_on_renders(monkeypatch)
    res = loop.look(('die', 'shadow_a', 'view__q_home', q), ['shadow_a'])
    assert res.reached, res.stale                 # the look was made, not refused
    assert views, 'the look took an image'
    assert all(np.allclose(v, fixed_view, rtol=0, atol=1e-12) for v in views)
    assert 'shadow_a' in res.outcomes, res.outcomes      # the planned region was judged on it


def test_the_fixed_observation_is_one_image_of_the_envs_own_camera(monkeypatch):
    """On a real BoxelTestEnv: fixed_observation renders with the env's own
    view matrix alone (the thesis camera's; detect_objects takes more than one
    pass of it) and hands that view on."""
    env = BoxelTestEnv(gui=False)
    try:
        fixed_view, fixed_proj = (tuple(m) for m in env._view_and_projection_matrices())
        assert [float(v) for v in env.camera_position] == FIXED_EYE
        for name in ('wrist_camera_pose', 'wrist_camera_matrices'):
            monkeypatch.setattr(robot_utils, name, _never(f'robot_utils.{name}'))
        views = _spy_on_renders(monkeypatch)
        _dets, (depth_m, seg, view, proj) = observe_views.fixed_observation(env)
        assert views and all(np.allclose(v, fixed_view, rtol=0, atol=1e-12) for v in views)
        assert tuple(view) == fixed_view and tuple(proj) == fixed_proj
        assert depth_m.shape == seg.shape == (int(env.image_height), int(env.image_width))
    finally:
        env.close()


MAIN_TREE = ast.parse((ROOT / 'test_full_pipeline.py').read_text(encoding='utf-8'))


def test_the_loop_names_only_the_planned_region_of_a_fixed_look():
    """do_look: with --eye fixed the handler is given ?h alone as named (the
    frame holds every region, so only the planned one may take a strike)."""
    (fn,) = [n for n in MAIN_TREE.body if isinstance(n, ast.FunctionDef) and n.name == 'do_look']
    (branch,) = [n for n in ast.walk(fn) if isinstance(n, ast.If)
                 and ast.unparse(n.test) == 'arm_eye.fixed_only()']
    assigns = [n for s in branch.body for n in ast.walk(s) if isinstance(n, ast.Assign)]
    assert [(ast.unparse(a.targets[0]), ast.unparse(a.value)) for a in assigns] == [
        ('_named', '[str(params[1])]')]
    # the reveals facts of the configuration name regions in the other branch only
    assert 'reveals' in ast.unparse(branch.orelse[0]) and 'reveals' not in ast.unparse(branch.body[0])


def test_a_block_a_grasp_fits_is_pose_known_with_the_fixed_camera_alone(world, monkeypatch):
    """pose_belief.pose_known: with the hand camera the radius must be inside
    the commit margin; with the fixed camera alone no image could bring it
    down, so a block a grasp family fits is pose-known and one too wide for
    the hand is not."""
    die, wide = world.reg.get_boxel('die'), world.reg.get_boxel('occluder')
    die.pose_radius = wide.pose_radius = float('inf')
    known = lambda b: pose_belief.pose_known(b, 0.04, 0.076, 0.005)   # noqa: E731
    monkeypatch.setattr(pose_belief, 'EYE_ONLY', False)
    assert not known(die) and not known(wide)
    monkeypatch.setattr(pose_belief, 'EYE_ONLY', True)
    assert known(die) and not known(wide)


def test_execution_runs_no_blocker_census_with_the_fixed_camera():
    """acting/execution.py: both census sites (off with the arm camera) are
    off with the fixed camera too."""
    from acting import execution
    tree = ast.parse(Path(execution.__file__).read_text(encoding='utf-8'))
    tests = [ast.unparse(n.test) for n in ast.walk(tree) if isinstance(n, ast.If)
             and 'not arm_eye.following(env)' in ast.unparse(n.test)]
    assert len(tests) == 2, tests
    assert all('not arm_eye.fixed_only()' in t for t in tests), tests


# ----- 5. the launcher ----------------------------------------------------------

@needs_pwsh
def test_run_boxels_with_the_fixed_camera_names_it_and_hides_the_targets_from_it():
    out = _dry(ROOT / 'run.ps1', 'boxels -Seed 3 -Headless -Eye fixed')
    assert "--look boxel --eye fixed --interior-regions on --hide-from fixed'" in out
    assert out.count('--eye') == 1 and '--eye arm' not in out


@needs_pwsh
def test_the_bridge_is_refused_the_fixed_camera_before_any_command():
    ps1 = ROOT / 'run.ps1'
    win = subprocess.run(['wslpath', '-w', str(ps1)], capture_output=True, text=True,
                         check=True).stdout.strip()
    proc = subprocess.run([_PWSH, '-NoProfile', '-NonInteractive', '-Command',
                           f"& '{win}' tampura -Seed 5 -Look boxel -Eye fixed -DryRun"],
                          capture_output=True, timeout=120, cwd=str(ps1.parent))
    said = (proc.stdout.decode('utf-8', errors='replace')
            + proc.stderr.decode('utf-8', errors='replace'))
    assert proc.returncode == 1, said
    assert 'run_bridge_on_finddice' not in said and 'test_full_pipeline' not in said
