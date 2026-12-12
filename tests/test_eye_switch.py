"""Path 9, the arm camera only, steps 1 and 2 of three (tracks/look/
ARM_ONLY_DESIGN.md, the switch, part 1 and part 2): --eye arm, the start
configuration, the first image and the part of the table it does not show.  No
episode; one test drives main() up to the first plan-twin sync
(stop_before_planning), the planner built but never asked for a plan.

1. The flag: arm, the default; fixed, the thesis camera setup (Hani 12 Dec
   2026: the table's fixed camera alone, tests/test_fixed_view.py); arm needs
   a look (arm_eye.check_mode); a start configuration from the command line.
2. Without the switch the env's camera is the base's (track/freeze 15d5ff4),
   attribute for attribute.
3. With it, the first image is observe_views.wrist_render at the start
   configuration, pixel for pixel, and the shadow code casts from there.
4. The start configuration is scene construction in a world of our own and
   moves nothing in an adopted one.
5. The launcher: without -Eye the command names no camera; -Eye arm adds one
   flag, with or without -Look; a value -Look or -Eye does not take is refused.
6. The unseen regions after the first scan, on a scene of ours: none shares a
   volume with an object box, a shadow fragment or another region; each lies
   in the safe window; free space made with them enters none.
7. The wiring in main(): with --eye arm the unseen regions join the first
   scan's boxels before free space is made; without it none of it runs and
   the run's record names the camera; main() cuts no region to a look's
   cell side (PLAN 11.16: a region is cut only by what an image saw).  With
   --eye arm and no joints given, the arm starts at our table's start (30
   degrees below the horizon, arm_eye.TABLE_START_JOINTS), the first image is
   the wrist there, and q_home is the same joints.
"""
import ast
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pybullet as p
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sensing import arm_eye  # noqa: E402
from sensing import observe_views  # noqa: E402
from acting import robot_utils  # noqa: E402
from console import run_logger  # noqa: E402
from planning import streams  # noqa: E402
from world.boxel_data import BoxelType  # noqa: E402
from world.boxel_env import BoxelTestEnv  # noqa: E402
from test_look_correspondence import _PWSH, _dry, needs_pwsh  # noqa: E402

# The base's overview camera (boxel_env.BoxelTestEnv.__init__ at 15d5ff4).
BASE_CAMERA = dict(camera_position=[0.1, -0.8, 0.7], camera_target=[0.1, 0.0, 0.5],
                   camera_up=[0, 0, 1], fov=60.0, image_width=640, image_height=480,
                   near_plane=0.01, far_plane=5.0)
START = list(robot_utils.REST_POSES)


@pytest.fixture
def env():
    e = BoxelTestEnv(gui=False)
    yield e
    e.close()


def _arm(env, client=None, robot=None):
    client = env.client_id if client is None else client
    robot = env.objects['robot'].object_id if robot is None else robot
    return np.array([p.getJointState(robot, j, physicsClientId=client)[0]
                     for j in robot_utils.robot_model().arm_joints])


# ----- 1. the flag ---------------------------------------------------------------

def test_the_flag_is_arm_by_default_and_takes_fixed():
    assert run_logger.parse_pipeline_args(['--no-gui']).eye == 'arm'
    assert run_logger.parse_pipeline_args(['--no-gui']).eye_start_joints == ''
    args = run_logger.parse_pipeline_args(['--no-gui', '--look', 'centred', '--eye', 'arm'])
    assert args.eye == 'arm'
    # fixed (Hani 12 Dec 2026): the thesis camera setup, the fixed camera alone
    assert run_logger.parse_pipeline_args(['--no-gui', '--eye', 'fixed']).eye == 'fixed'
    with pytest.raises(SystemExit):
        run_logger.parse_pipeline_args(['--no-gui', '--eye', 'wrist'])


@pytest.mark.parametrize('eye, look, ok', [
    ('fixed', 'off', True), ('fixed', 'boxel', True), ('fixed', 'centred', True),
    ('arm', 'boxel', True), ('arm', 'centred', True), ('arm', 'off', False)])
def test_the_arm_camera_needs_a_look(eye, look, ok):
    if ok:
        arm_eye.check_mode(eye, look)
    else:
        with pytest.raises(ValueError, match='needs --look'):
            arm_eye.check_mode(eye, look)


def test_an_unknown_eye_is_refused():
    with pytest.raises(ValueError, match='--eye is one of'):
        arm_eye.check_mode('wrist', 'boxel')


def test_a_start_configuration_from_the_command_line():
    assert arm_eye.parse_joints('') is None and arm_eye.parse_joints(None) is None
    text = '-0.08,-1.67, 0.07,-2.74,0.08,1.75,0.78'
    assert arm_eye.parse_joints(text) == [-0.08, -1.67, 0.07, -2.74, 0.08, 1.75, 0.78]
    args = run_logger.parse_pipeline_args(['--no-gui', f'--eye-start-joints={text}'])
    assert arm_eye.parse_joints(args.eye_start_joints) == arm_eye.parse_joints(text)
    with pytest.raises(ValueError, match='7 joint angles'):
        arm_eye.parse_joints('0,0,0')
    with pytest.raises(ValueError, match='radians'):
        arm_eye.parse_joints('a,b,c,d,e,f,g')


# ----- 2. without the switch -------------------------------------------------------

def test_without_the_switch_the_camera_is_the_bases(env):
    for name, want in BASE_CAMERA.items():
        assert np.array_equal(np.asarray(getattr(env, name)), np.asarray(want)), name
    assert np.array_equal(env.shadow_calculator.camera_position, BASE_CAMERA['camera_position'])
    view, proj = env._view_and_projection_matrices()
    assert view == p.computeViewMatrix(cameraEyePosition=BASE_CAMERA['camera_position'],
                                       cameraTargetPosition=BASE_CAMERA['camera_target'],
                                       cameraUpVector=BASE_CAMERA['camera_up'])
    assert proj == p.computeProjectionMatrixFOV(fov=60.0, aspect=640 / 480,
                                                nearVal=0.01, farVal=5.0)
    assert set(arm_eye.CAMERA_ATTRIBUTES) == set(BASE_CAMERA)


# ----- 3. the first image ----------------------------------------------------------

def test_the_first_image_is_the_wrist_render_at_the_start_configuration(env):
    """Pixel for pixel: the env's own render path, with the switched
    attributes, and the look's wrist render give one depth image.  The env's
    label image is the own segmentation's (cc_segfix: no simulator mask is
    asked for, test_own_segmentation): it has the image's shape and shows
    the scene."""
    robot = env.objects['robot'].object_id
    assert arm_eye.place_arm(env, START)
    cam = arm_eye.use_start_view(env)
    assert np.allclose(cam['camera_pose'], robot_utils.wrist_camera_pose(robot, env.client_id))
    _dets, _rgb, depth_buffer, seg = env.detect_objects()
    wcam, wbuf, wdepth_m, _wseg, wview, wproj = observe_views.wrist_render(env.client_id, robot)
    assert env._view_and_projection_matrices() == (wview, wproj)
    assert depth_buffer.shape == (robot_utils.WRIST_CAMERA_HEIGHT, robot_utils.WRIST_CAMERA_WIDTH)
    assert np.array_equal(depth_buffer, wbuf)
    assert seg.shape == depth_buffer.shape
    assert np.allclose(env._depth_buffer_to_meters(depth_buffer), wdepth_m, rtol=0, atol=1e-12)
    assert (seg >= 0).any(), 'the image shows nothing of the scene'
    assert np.allclose(wcam, cam['camera_pose'])


def test_the_first_scan_runs_from_the_arm_cameras_view(env):
    """Today's first scan (detections, boxels, shadows) with the arm camera's
    view: the shadow code casts from the arm camera's position."""
    arm_eye.place_arm(env, START)
    cam = arm_eye.use_start_view(env)
    assert np.array_equal(env.shadow_calculator.camera_position, cam['camera_position'])
    assert np.array_equal(env.camera_position, cam['camera_position'])
    obs = env.get_camera_observation()
    assert obs.depth_image.shape == (480, 640) and isinstance(obs.boxels, list)
    assert set(obs.visible_objects) <= set(env.objects)


# ----- 4. the start configuration --------------------------------------------------

def test_the_arm_stands_at_the_start_configuration_in_both_clients_and_holds(env):
    assert not np.allclose(_arm(env), START, atol=1e-3)          # the scene leaves it elsewhere
    assert arm_eye.place_arm(env, START)
    assert np.allclose(_arm(env), START, atol=1e-9)
    assert np.allclose(_arm(env, env.plan_client_id, env.plan_robot_id), START, atol=1e-9)
    env.step_simulation(50)                                      # main()'s settle
    assert np.allclose(_arm(env), START, atol=2e-3)


def test_an_adopted_world_is_not_moved(env):
    before = _arm(env)
    env._adopted = True
    try:
        assert arm_eye.place_arm(env, START) is False
        assert np.array_equal(_arm(env), before)
        cam = arm_eye.use_start_view(env)                        # from where the arm is
        robot = env.objects['robot'].object_id
        assert np.allclose(cam['camera_pose'],
                           robot_utils.wrist_camera_pose(robot, env.client_id))
    finally:
        env._adopted = False


def test_a_start_configuration_that_touches_a_body_is_refused(env):
    robot = env.objects['robot'].object_id
    arm_eye.place_arm(env, START)
    hand = p.getLinkState(robot, robot_utils._hand_link(robot, env.client_id),
                          computeForwardKinematics=True, physicsClientId=env.client_id)[4]
    half = [0.03, 0.03, 0.03]
    body = p.createMultiBody(
        0.0, p.createCollisionShape(p.GEOM_BOX, halfExtents=half, physicsClientId=env.client_id),
        basePosition=list(hand), physicsClientId=env.client_id)
    env.objects['in_the_way'] = SimpleNamespace(object_id=body)
    try:
        with pytest.raises(ValueError, match="touches \\['in_the_way'\\]"):
            arm_eye.place_arm(env, START)
    finally:
        env.objects.pop('in_the_way')


def test_a_start_configuration_of_the_wrong_length_is_refused(env):
    with pytest.raises(ValueError, match='joints'):
        arm_eye.place_arm(env, START[:5])


# ----- 5. the launcher -------------------------------------------------------------

@needs_pwsh
@pytest.mark.parametrize('args', ['tampura -Seed 5', 'tampura -Seed 5 -Look centred'])
def test_without_the_eye_switch_no_flag_is_added(args):
    assert '--eye' not in _dry(ROOT / 'run.ps1', args)


@needs_pwsh
@pytest.mark.parametrize('look', ['boxel', 'centred'])
def test_run_boxels_names_the_arm_camera_once(look):
    # every form of run boxels names the arm camera and our table's scene: interior regions on, targets
    # hidden from the arm
    bare = _dry(ROOT / 'run.ps1', f'boxels -Seed 3 -Headless -Look {look}')
    on = _dry(ROOT / 'run.ps1', f'boxels -Seed 3 -Headless -Look {look} -Eye arm')
    assert on.count('--eye') == 1
    assert on == bare
    assert f"--look {look} --eye arm --interior-regions on --hide-from arm'" in on


@needs_pwsh
def test_run_boxels_names_the_papers_setup_without_an_option():
    """run boxels with no -Look and no -Eye names the look from a boxel, the
    arm camera and our table's scene; -Eye arm adds nothing to it."""
    bare = _dry(ROOT / 'run.ps1', 'boxels -Seed 3 -Headless')
    arm = _dry(ROOT / 'run.ps1', 'boxels -Seed 3 -Headless -Eye arm')
    assert arm == bare and bare.count('--eye') == 1
    assert "--n-occluders 1-4 --look boxel --eye arm --interior-regions on --hide-from arm'" in bare


@needs_pwsh
@pytest.mark.parametrize('args', ['boxels -Seed 3 -Headless -Look off', 'boxels -Seed 3 -Headless -Eye wrist',
                                  'tampura -Seed 5 -Look off -Eye fixed'])
def test_the_launcher_refuses_a_look_or_camera_it_does_not_take(args):
    """-Look takes boxel, centred or on and -Eye takes arm or fixed (fixed:
    the thesis camera setup, tests/test_fixed_view.py): PowerShell refuses
    any other value (the ValidateSet of run.ps1's param block) before the
    script runs, so no command is printed."""
    ps1 = ROOT / 'run.ps1'
    win = subprocess.run(['wslpath', '-w', str(ps1)], capture_output=True, text=True,
                         check=True).stdout.strip()
    # pwsh -Command ends with 1 when its last command failed; a parameter the
    # script refuses never sets $LASTEXITCODE, so no explicit exit here.
    proc = subprocess.run([_PWSH, '-NoProfile', '-NonInteractive', '-Command',
                           f"& '{win}' {args} -DryRun"],
                          capture_output=True, timeout=120, cwd=str(ps1.parent))
    # PowerShell's own refusal comes in the console's code page and language,
    # so the bytes are read leniently and no word of it is asserted.
    out = proc.stdout.decode('utf-8', errors='replace')
    said = out + proc.stderr.decode('utf-8', errors='replace')
    assert proc.returncode == 1, said
    assert out.strip() == '', said
    assert 'run_bridge_on_finddice' not in said and 'test_full_pipeline' not in said


# ----- 6. the unseen regions on a scene of ours ------------------------------------

# TAMPURA's home joints, their DEFAULT_ARM_POS, as recorded in
# tracks/look/evidence/arm_camera_home_pose_20261112.txt.
THEIR_HOME = [-0.0806406098426434, -1.6722951504174777, 0.07069076842695393,
              -2.7449419709102822, 0.08184716251979611, 1.7516337599063168,
              0.7849295270972781]
# Our table's level start (arm_eye.TABLE_START_JOINTS), main()'s default under
# --eye arm when neither the caller nor --eye-start-joints gives joints.
OUR_START = list(arm_eye.TABLE_START_JOINTS)


def _overlap(a_lo, a_hi, b_lo, b_hi):
    """True when two boxes share a volume; touching faces do not."""
    return bool(np.all(np.minimum(a_hi, b_hi) - np.maximum(a_lo, b_lo) > 1e-9))


@pytest.mark.parametrize('joints', [START, THEIR_HOME, OUR_START],
                         ids=['rest_poses', 'their_home', 'our_start'])
def test_the_unseen_regions_after_the_first_scan(env, joints):
    """The env fixture's scene, boxel_env.default_scene (seven blocks at x 0.0
    to 0.3, none taller than 0.075 m): none of the start configurations touches a
    body in it.  Main()'s steps up to free space: the arm at the start
    configuration, the settle, the arm camera, the first scan, the unseen
    regions over the safe window, as high as the smallest boxel and split
    no finer than it."""
    assert arm_eye.place_arm(env, joints)
    env.step_simulation(50)
    env.update_object_positions()
    cam = arm_eye.use_start_view(env)
    known = env.get_camera_observation().boxels
    if joints == THEIR_HOME:
        assert known, 'blocks of this scene stand in the home view'
    table_z = env.table_surface_height
    height = arm_eye.unseen_height(env)
    (x_lo, x_hi), (y_lo, y_hi) = env._SAFE_TABLE_X_RANGE, env._SAFE_TABLE_Y_RANGE
    unseen = arm_eye.unseen_boxels(cam['camera_pose'], env._SAFE_TABLE_X_RANGE,
                                   env._SAFE_TABLE_Y_RANGE, table_z, height,
                                   floor=arm_eye.min_boxel_side(env), known=known)
    assert unseen, 'the window is larger than the start view'
    assert [u.id for u in unseen] == [f"unseen_{i:03d}" for i in range(len(unseen))]
    eps = 1e-9
    for i, u in enumerate(unseen):
        assert u.boxel_type == BoxelType.SHADOW
        assert u.created_by_object is None and u.created_by_boxel_id is None
        assert x_lo - eps <= u.min_corner[0] < u.max_corner[0] <= x_hi + eps
        assert y_lo - eps <= u.min_corner[1] < u.max_corner[1] <= y_hi + eps
        assert table_z - eps <= u.min_corner[2] < u.max_corner[2] <= table_z + height + eps
        for k in known:
            assert not _overlap(u.min_corner, u.max_corner, k.min_corner, k.max_corner), (u.id, k.id)
        for v in unseen[i + 1:]:
            assert not _overlap(u.min_corner, u.max_corner, v.min_corner, v.max_corner), (u.id, v.id)
    free = env.generate_free_space(known + unseen, visualize=False)
    assert free
    for fb in free:
        for u in unseen:
            assert not _overlap(fb.min_corner, fb.max_corner, u.min_corner, u.max_corner), u.id


# ----- 7. the wiring in main() ------------------------------------------------------

PIPELINE = ast.parse((ROOT / 'test_full_pipeline.py').read_text(encoding='utf-8'))


def _main_and_its_stages():
    """main() with the functions cut out of it, as one tree, and the file
    tree of each: the functions whose first parameter is the episode state
    st, defined in test_full_pipeline.py or in a file beside it that it
    imports them from by name.  What this section read in main() it reads
    in this tree."""
    home = {}
    for n in PIPELINE.body:
        if isinstance(n, ast.FunctionDef):
            home[n] = PIPELINE
        elif isinstance(n, ast.ImportFrom) and (ROOT / f"{(n.module or '').replace('.', '/')}.py").exists():
            other = ast.parse((ROOT / f"{(n.module or '').replace('.', '/')}.py").read_text(encoding='utf-8'))
            names = {a.name for a in n.names}
            home.update({f: other for f in other.body
                         if isinstance(f, ast.FunctionDef) and f.name in names})
    home = {f: tree for f, tree in home.items()
            if f.name == 'main' or [a.arg for a in f.args.args][:1] == ['st']}
    return ast.Module(body=list(home), type_ignores=[]), home


MAIN, _FILE_OF = _main_and_its_stages()


def _holder(node):
    """The function of MAIN that holds the node."""
    (fn,) = [f for f in MAIN.body if any(n is node for n in ast.walk(f))]
    return fn


def _runs_before_in_main(first, second):
    """Both functions are called once in the whole tree MAIN (main() and the
    functions cut out of it), each by a statement of main()'s own body
    (under no branch and no loop), the first before the second."""
    (main,) = [f for f in MAIN.body if f.name == 'main']
    at = {s.value.func.id: i for i, s in enumerate(main.body)
          if isinstance(s, ast.Expr) and isinstance(s.value, ast.Call)
          and isinstance(s.value.func, ast.Name)}
    called = [c.func.id for c in ast.walk(MAIN)
              if isinstance(c, ast.Call) and isinstance(c.func, ast.Name)]
    return (called.count(first.name) == called.count(second.name) == 1
            and first.name in at and second.name in at
            and at[first.name] < at[second.name])


def _under(tree, test):
    """The ids of every node in the body (not the else) of an ``if`` whose
    test reads ``test``."""
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.If) and ast.unparse(node.test) == test:
            for stmt in node.body:
                out.update(id(n) for n in ast.walk(stmt))
    return out


def _calls(tree, name):
    return [c for c in ast.walk(tree) if isinstance(c, ast.Call)
            and getattr(c.func, 'attr', getattr(c.func, 'id', None)) == name]


def _assigns(tree, target):
    return [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
            and len(n.targets) == 1 and ast.unparse(n.targets[0]) == target]


def test_with_the_arm_camera_the_unseen_regions_join_the_first_scan_before_free_space():
    # Each name below is read under the arm switch: with --eye fixed the same
    # steps run once more under arm_eye.fixed_only() (tests/test_fixed_view.py).
    arm = _under(MAIN, "st.setup.eye == 'arm'")
    (call,) = [c for c in _calls(MAIN, 'unseen_boxels') if id(c) in arm]
    assert [ast.unparse(a) for a in call.args] == [
        'st.setup.eye_camera_pose', 'env._SAFE_TABLE_X_RANGE', 'env._SAFE_TABLE_Y_RANGE',
        'env.table_surface_height', 'arm_eye.unseen_height(env)']
    assert [(k.arg, ast.unparse(k.value)) for k in call.keywords] == [
        ('floor', 'arm_eye.min_boxel_side(env)'), ('known', 'all_known'), ('rule', '_rule')]
    (scan,) = [n for n in _assigns(MAIN, 'all_known') if ast.unparse(n.value) == 'obs.boxels']
    (join,) = [n for n in _assigns(MAIN, 'all_known')
               if ast.unparse(n.value) == 'all_known + _unseen' and id(n) in arm]
    (free,) = _calls(MAIN, 'generate_free_space')
    # The seen rule's boxes (an empty list with the rule off) are the first free space's extra obstacles.
    assert id(join) in arm and ast.unparse(free.args[0]) == 'all_known + _excluded'
    # The four stand in one function, so their lines give their order.
    assert _holder(scan) is _holder(call) is _holder(join) is _holder(free)
    assert scan.lineno < call.lineno < join.lineno < free.lineno
    # The camera pose is the one use_start_view returned, kept in the settle
    # block; its function runs in main() before the scan's function.
    (pose,) = [n for n in _assigns(MAIN, 'st.setup.eye_camera_pose') if id(n) in arm]
    (start_view,) = _calls(MAIN, 'use_start_view')
    assert id(pose) in arm and ast.unparse(pose.value) == "_cam['camera_pose']"
    assert _holder(start_view) is _holder(pose) and start_view.lineno < pose.lineno
    assert _runs_before_in_main(_holder(pose), _holder(scan))
    # main() cuts no region to a look's cell side (PLAN 11.16); the cap it
    # sets is the hidden regions' limit (arm_eye.HIDDEN_MAX_SIDE_M).
    text = ast.unparse(MAIN)
    assert 'look_cell_side' not in text
    (cap,) = [n for n in _assigns(MAIN, 'env.shadow_calculator.max_fragment_side')
              if id(n) in arm]
    assert ast.unparse(cap.value) == 'arm_eye.HIDDEN_MAX_SIDE_M'


def test_main_sets_a_camera_up_under_a_switch_alone_and_the_record_names_every_switch():
    """Case 7: every path-9 call in main() and in the functions cut out of it
    is under ``if st.setup.eye == 'arm':`` or, for the thesis camera setup
    (--eye fixed, Hani 12 Dec 2026), under ``if arm_eye.fixed_only():``; the
    arm camera's start view is under the arm switch alone.  So without a
    switch (a branch the code keeps; the parser offers arm and fixed) none
    runs.  The record names every switch always, at its default too: the
    look in the literal, the camera and the page by one plain statement each
    after it, under no ``if``."""
    arm = _under(MAIN, "st.setup.eye == 'arm'")
    fixed = _under(MAIN, 'arm_eye.fixed_only()')
    for name in ('place_arm', 'use_start_view', 'unseen_boxels'):
        calls = _calls(MAIN, name)
        assert calls and all(id(c) in arm or id(c) in fixed for c in calls), name
    assert all(id(c) in arm for c in _calls(MAIN, 'use_start_view'))
    assert all(id(c) in fixed for c in _calls(MAIN, 'use_fixed_view'))
    (literal,) = [n for n in _assigns(PIPELINE, 'run_config') if isinstance(n.value, ast.Dict)]
    keys = [k.value for k in literal.value.keys if isinstance(k, ast.Constant)]
    spread = [ast.unparse(v) for k, v in zip(literal.value.keys, literal.value.values)
              if k is None]
    assert not spread                                   # no entry that a default leaves out
    assert 'look' in keys and 'eye' not in keys and 'gui_page' not in keys
    look = literal.value.values[keys.index('look')]
    assert ast.unparse(look) == "look_domain.mode_of(getattr(args, 'look', 'off'))"
    (record,) = _assigns(PIPELINE, "run_config['eye']")
    assert ast.unparse(record.value) == "getattr(args, 'eye', 'fixed')"
    (page,) = _assigns(PIPELINE, "run_config['gui_page']")
    assert ast.unparse(page.value) == ("'on' if getattr(args, 'gui_page', 'off') == 'on' "
                                       "and (not args.no_gui) else 'off'")
    (hide,) = _assigns(PIPELINE, "run_config['hide_from']")       # world/hide_from.py, beside the camera
    (main_block,) = [node for node in PIPELINE.body if isinstance(node, ast.If)
                     and ast.unparse(node.test) == "__name__ == '__main__'"]
    # the literal, then the camera, the scene's hiding eye and the page: statements of the
    # __main__ block itself, one after the other, so none is under an inner if
    at = [main_block.body.index(n) for n in (literal, record, hide, page)]
    assert at == [at[0], at[0] + 1, at[0] + 2, at[0] + 3]
    # then the region under a cover and the arm's start configuration, as the parser
    # read them: plain statements too, so a default table record names both
    (interior,) = _assigns(PIPELINE, "run_config['interior_regions']")
    assert ast.unparse(interior.value) == "getattr(args, 'interior_regions', 'off')"
    (start,) = _assigns(PIPELINE, "run_config['eye_start_joints']")
    assert ast.unparse(start.value) == "getattr(args, 'eye_start_joints', '')"
    assert [main_block.body.index(n) for n in (interior, start)] == [at[0] + 4, at[0] + 5]


def test_the_arm_cameras_default_start_is_set_under_the_switch_alone():
    """Our table's level start enters under --eye arm only.  With --eye fixed
    home_joints stays the caller's, or with none given becomes the tabletop's
    rest pose (REST_POSES, the planner's default q_home), where the arm is
    put before the first image."""
    arm = _under(MAIN, "st.setup.eye == 'arm'")
    (default,) = [a for a in _assigns(MAIN, 'st.setup.home_joints')
                  if ast.unparse(a.value) == 'list(arm_eye.TABLE_START_JOINTS)']
    assert id(default) in arm
    (rest,) = [a for a in _assigns(MAIN, 'st.setup.home_joints')
               if ast.unparse(a.value) == 'list(robot_utils.REST_POSES)']
    assert id(rest) in _under(MAIN, 'arm_eye.fixed_only() and st.setup.home_joints is None')
    assert id(rest) not in arm
    (start,) = _assigns(MAIN, 'st.setup.eye_start')
    assert id(start) in arm and ast.unparse(start.value) == 'list(st.setup.home_joints)'


def test_main_starts_the_arm_camera_at_our_table_start_and_makes_it_q_home(
        tmp_path, monkeypatch):
    """--eye arm with no caller joints and no --eye-start-joints (run boxels
    -Look boxel -Eye arm, tools/eye_render_audit.py): main() puts the arm at
    our table's level start before the settle, the first image's camera is the
    wrist there, and q_home gets the same joints, so the planner's first
    current_config (planner.home_config) is where the arm stands.  main()
    returns before planning (stop_before_planning): no episode.  The target
    is named and the oracle phases are off (the bridge's way), so Phase 4
    draws no target at random."""
    from console import telemetry
    import test_full_pipeline as tfp
    from world import world_eye
    assert list(arm_eye.TAMPURA_HOME_JOINTS) == THEIR_HOME
    monkeypatch.chdir(tmp_path)
    placed, homes, seen = [], [], {}
    real_place = arm_eye.place_arm
    real_home = streams.BoxelStreams.set_home_joints

    def place(env, joints):
        placed.append([float(v) for v in joints])
        return real_place(env, joints)

    def set_home(self, joints):
        homes.append([float(v) for v in joints])
        return real_home(self, joints)

    def after_settle(e):
        robot = e.objects['robot'].object_id
        seen['joints'] = _arm(e)
        seen['camera'] = np.asarray(e.camera_position, dtype=float)
        seen['wrist'] = robot_utils.wrist_camera_pose(robot, e.client_id)[:3, 3]

    monkeypatch.setattr(arm_eye, 'place_arm', place)
    monkeypatch.setattr(streams.BoxelStreams, 'set_home_joints', set_home)
    # main() writes M8-M10 into pose_belief.SWITCHES; a copy keeps that out of later tests
    # (test_pose_writers, test_m9_grasp and test_interior_regions read the module defaults)
    from sensing import perception, pose_belief
    monkeypatch.setattr(pose_belief, 'SWITCHES', dict(pose_belief.SWITCHES))
    # Likewise the pick fixes and fix A's two values in perception, which main() sets from the
    # flags (A2 is on by default with --m9 on since 4 Dec 2026)
    monkeypatch.setattr(pose_belief, 'PICK_FIXES', dict(pose_belief.PICK_FIXES))
    monkeypatch.setattr(perception, 'OUTLINE_XY', perception.OUTLINE_XY)
    monkeypatch.setattr(perception, 'OUTLINE_TOP_DEPTH', perception.OUTLINE_TOP_DEPTH)
    monkeypatch.setattr(tfp, 'args', run_logger.parse_pipeline_args(
        ['--no-gui', '--look', 'boxel', '--eye', 'arm', '--log-level', 'quiet']),
        raising=False)
    logger = run_logger.RunLogger(verbosity='quiet', log_dir=str(tmp_path / 'logs'))
    env = BoxelTestEnv(gui=False)          # default_scene: our start touches no body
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
        env.close()                        # idempotent; main() closed it already
    assert out is None
    assert placed == [OUR_START]
    assert np.allclose(seen['joints'], OUR_START, rtol=0, atol=2e-3)   # held through the settle
    assert np.allclose(seen['camera'], seen['wrist'], rtol=0, atol=1e-9)  # the first image's camera
    assert homes == [OUR_START]            # q_home, the planner's first current_config
