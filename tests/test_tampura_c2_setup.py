"""The switches of the comparison on our table (tampura_on_sb.sb_env, card C2):
the named set-up, the clipped floor, the start pose, the reward, and the times
up to the first reward (tampura_on_sb.score).  No planner, no episode, no
window.  Needs TAMPURA's venv; under any other interpreter the module is
skipped:

  PYTHONPATH=<this checkout> /root/tampura-work/.venv/bin/python -m pytest \\
      tests/test_tampura_c2_setup.py
"""
import os
import sys
import types

import numpy as np
import pytest

pytest.importorskip('tampura_environments.panda_utils.robot')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import pybullet as p  # noqa: E402
from pybullet_utils import bullet_client  # noqa: E402

import tampura_environments.panda_utils.pb_utils as pbu  # noqa: E402
from tampura.symbolic import And, Atom, Exists  # noqa: E402
from tampura_environments.find_dice.env import FindDiceEnv, SceneBelief  # noqa: E402
from tampura_environments.panda_utils.robot import ARM_GROUP, DEFAULT_ARM_POS  # noqa: E402

from sensing import arm_eye  # noqa: E402
from tampura_on_sb import box_models, sb_env, sb_robot, sb_scene, score  # noqa: E402

C2 = {'sb_camera': 'hand', 'sb_hide_from': 'arm', 'sb_start': 'ours',
      'sb_floor': 'clip', 'sb_goal': 'held', 'sb_grasps': 'tilted'}
OLD = {'sb_camera': 'fixed', 'sb_hide_from': 'fixed', 'sb_start': 'home',
       'sb_floor': 'table', 'sb_goal': 'shipped', 'sb_grasps': 'top'}


@pytest.fixture(autouse=True)
def no_world_left_open():
    assert not any(p.isConnected(c) for c in range(8))
    yield
    for c in range(32):
        if p.isConnected(c):
            p.disconnect(c)


@pytest.fixture
def client():
    return bullet_client.BulletClient(connection_mode=p.DIRECT)


# ----- the named set-up ------------------------------------------------------

def test_with_nothing_given_every_switch_is_what_the_old_batches_ran():
    config = {}
    assert sb_env.resolve_setup(config) == OLD
    assert config == OLD                       # written back for the env and the record


def test_c2_is_hanis_picks():
    config = {'sb_setup': 'c2', 'sb_seed': 3}
    assert sb_env.resolve_setup(config) == C2
    assert {k: config[k] for k in C2} == C2 and config['sb_setup'] == 'c2' and config['sb_seed'] == 3


def test_a_switch_that_agrees_with_c2_passes_and_one_that_contradicts_it_is_refused():
    assert sb_env.resolve_setup({'sb_setup': 'c2', 'sb_goal': 'held'}) == C2
    for key, other in OLD.items():
        with pytest.raises(ValueError, match=key):
            sb_env.resolve_setup({'sb_setup': 'c2', key: other})


def test_unknown_names_are_refused():
    with pytest.raises(ValueError, match='sb_setup'):
        sb_env.resolve_setup({'sb_setup': 'c3'})
    with pytest.raises(ValueError, match='sb_floor'):
        sb_env.resolve_setup({'sb_floor': 'half'})


def test_our_start_pose_needs_the_scene_hidden_from_the_arm_camera():
    with pytest.raises(ValueError, match='sb_hide_from arm'):
        sb_env.resolve_setup({'sb_start': 'ours'})
    assert sb_env.resolve_setup({'sb_start': 'ours', 'sb_hide_from': 'arm'})['sb_start'] == 'ours'


# ----- the clipped floor -----------------------------------------------------

def test_the_clipped_floor_is_our_table_top_inside_their_tables_outline():
    top_lo, top_hi = sb_env.table_top_bounds()
    assert np.allclose(top_lo, [0.15, -0.5, -0.05], atol=1e-9), top_lo
    assert np.allclose(top_hi, [1.65, 0.5, 0.0], atol=1e-9), top_hi
    lo, hi = sb_env.clipped_floor_bounds()
    assert np.allclose(lo, [0.15, -0.5, -0.05], atol=1e-9), lo      # x and y: where both tables are
    assert np.allclose(hi, [0.865, 0.5, 0.0], atol=1e-9), hi        # z: our own top's slab


def test_the_floor_box_has_that_box_and_is_static(client):
    lo, hi = sb_env.clipped_floor_bounds()
    body = sb_env.create_floor_box(client, lo, hi)
    aabb = client.getAABB(body)
    assert np.allclose(aabb[0], lo, atol=1e-6) and np.allclose(aabb[1], hi, atol=1e-6), aabb
    assert client.getDynamicsInfo(body, -1)[0] == 0.0


def _image(client):
    pose = sb_robot.camera_pose_from((0.5, -0.8, 0.6), (0.5, 0.0, 0.0))
    matrix = sb_robot.camera_matrix_for(60.0, 320, 240)
    return pbu.get_image_at_pose(pose, matrix, tiny=False, segment=True, segment_links=False,
                                 client=client)


def test_the_floor_box_adds_no_pixel_to_an_image(client):
    slab = sb_env.create_table_slab(client)
    centre = np.array(sb_scene.OUR_TABLE_BASE) + [0, 0, sb_scene.TABLE_SLAB_CENTRE_ABOVE_BASE]
    pbu.set_pose(slab, (sb_scene.shifted(centre), (0, 0, 0, 1)), client=client)
    before = _image(client)
    box = sb_env.create_floor_box(client, *sb_env.clipped_floor_bounds())
    after = _image(client)
    seg = np.asarray(after.segmentationMaskBuffer)
    assert slab in set(np.unique(seg[:, :, 0].astype(int)))          # the table is in the picture
    assert np.array_equal(np.asarray(before.segmentationMaskBuffer), seg)
    assert np.array_equal(np.asarray(before.depthPixels), np.asarray(after.depthPixels))
    assert box not in set(np.unique(seg[:, :, 0].astype(int)))


# ----- the world -------------------------------------------------------------

SCENE = sb_scene.SbScene(
    seed=0, n_occluders=1,
    objects=[sb_scene.SbObject('red_object', 'occluder', (0.06, 0.06, 0.12), (0.2, 0.1, 0.385),
                               (0, 0, 0, 1), (1, 0, 0, 1), True),
             sb_scene.SbObject('orange_object', 'target', (0.04, 0.04, 0.04), (0.3, 0.1, 0.345),
                               (0, 0, 0, 1), (1, 0.5, 0, 1), False)],
    hidden=['orange_object'], target='orange_object', target_source='given', camera={})


def _world(tmp_path, **kw):
    pose = sb_robot.camera_pose_from(sb_scene.shifted((0.1, -0.8, 0.7)), sb_scene.shifted((0.1, 0.0, 0.5)))
    robot, client = sb_robot.setup_sb_robot(
        False, pose, sb_robot.camera_matrix_for(60.0, 640, 480),
        (sb_scene.shifted(sb_scene.OUR_ROBOT_BASE), (0, 0, 0, 1)), camera_mode='hand')
    return sb_env.setup_sb_world(robot, client, SCENE, str(tmp_path), **kw), robot, client


def _arm(robot, client):
    return pbu.get_joint_positions(robot, robot.get_group_joints(ARM_GROUP, client=client),
                                   client=client)


def test_the_table_floor_keeps_the_world_of_the_old_batches(tmp_path):
    world, robot, client = _world(tmp_path)
    first = int(robot.body) + 1                 # plane, table, slab, then the objects
    assert world.floor == first + 2
    assert world.objects == [first + 3, first + 4]
    assert world.environment == [world.floor] + world.objects
    assert world.categories == ['red_object', 'dice']
    assert np.allclose(_arm(robot, client), DEFAULT_ARM_POS)
    assert len(SceneBelief(world, vis_grid=True).get_all_voxels()) == 11288     # as every old row has it
    folder = box_models.write_box_model(str(tmp_path), SCENE.objects[0].extents, 'top')
    assert len(os.listdir(os.path.join(folder, 'grasps'))) == 4


def test_the_clipped_floor_is_the_floor_and_the_whole_top_stays_an_obstacle(tmp_path):
    start = [float(q) for q in arm_eye.TABLE_START_JOINTS]
    world, robot, client = _world(tmp_path, start_conf=start, floor_mode='clip', grasps='tilted')
    first = int(robot.body) + 1                 # plane, table, slab, the floor box, then the objects
    slab, floor = first + 2, first + 3
    assert world.floor == floor
    assert world.objects == [first + 4, first + 5]
    assert world.environment == [floor, slab] + world.objects
    lo, hi = sb_env.clipped_floor_bounds()
    aabb = pbu.get_aabb(world.floor, client=client)
    assert np.allclose(aabb.lower, lo, atol=1e-6) and np.allclose(aabb.upper, hi, atol=1e-6), aabb
    top = pbu.get_aabb(slab, client=client)
    assert np.isclose(top.upper[0], 1.65, atol=1e-6) and np.isclose(top.upper[2], aabb.upper[2], atol=1e-9)
    assert np.allclose(_arm(robot, client), start)                   # their arm at our start joints
    for obj in SCENE.objects:
        folder = box_models.write_box_model(str(tmp_path), obj.extents, 'tilted')
        assert len(os.listdir(os.path.join(folder, 'grasps'))) == 28
    # their belief grid on that floor: x from their own 0.37 to the floor's far edge less 0.05,
    # y over our table's width; 31 columns x 68 rows x 2 layers of 15 mm cells
    belief = SceneBelief(world, vis_grid=True)
    grid = belief.visibility_grid.aabb
    assert np.isclose(grid.lower[0], 0.37) and np.isclose(grid.upper[0], 0.815), grid
    assert np.isclose(grid.lower[1], -0.5) and np.isclose(grid.upper[1], 0.5), grid
    assert len(belief.get_all_voxels()) == 31 * 68 * 2 == 4216


def test_the_two_worlds_of_an_episode_have_the_same_body_numbers(tmp_path):
    a, robot_a, _ = _world(tmp_path, floor_mode='clip')
    b, robot_b, _ = _world(tmp_path, floor_mode='clip')
    assert (a.floor, a.objects, a.environment) == (b.floor, b.objects, b.environment)
    assert int(robot_a.body) == int(robot_b.body) and a.client_id != b.client_id


# ----- the reward ------------------------------------------------------------

HELD_PDDL = '(exists (?o - physical) (and (is-target ?o) (holding ?o)))'


def _env(monkeypatch, reward=None, **switches):
    """The glue's env over a stand-in for their problem spec with the given reward (default:
    the shape of find_dice's own, `And([holding_die, Atom("at-home")])`)."""
    if reward is None:
        reward = And([Exists(And([Atom("is-target", ["?o"]), Atom("holding", ["?o"])]),
                             ["?o"], ["physical"]), Atom("at-home")])
    monkeypatch.setattr(FindDiceEnv, 'get_problem_spec',
                        lambda self: types.SimpleNamespace(reward=reward, actions='THEIRS'))
    return sb_env.SbFindDiceEnv(config=dict({'vis': False, 'save_dir': 'unused'}, **switches))


def test_under_held_the_reward_is_their_own_first_conjunct(monkeypatch):
    env = _env(monkeypatch, sb_goal='held')
    theirs = FindDiceEnv.get_problem_spec(env).reward
    spec = env.get_problem_spec()
    assert spec.reward is theirs.components[0]  # their object, not a copy of its text
    assert spec.reward.pddl() == HELD_PDDL and 'at-home' not in spec.reward.pddl()
    assert spec.actions == 'THEIRS'             # nothing else of their problem is touched


def test_as_shipped_the_reward_is_theirs(monkeypatch):
    assert _env(monkeypatch, reward='THEIR REWARD').get_problem_spec().reward == 'THEIR REWARD'
    assert _env(monkeypatch, reward='THEIR REWARD', sb_goal='shipped').get_problem_spec().reward == \
        'THEIR REWARD'


def test_under_held_a_reward_of_another_shape_is_refused(monkeypatch):
    holding = Atom("holding", ["?o"])
    for other in (holding,                                  # no conjunction
                  And([holding, Atom("at-table")]),         # the second part is not at-home
                  And([holding, Atom("at-home"), Atom("x")])):
        with pytest.raises(ValueError, match='sb_goal held'):
            _env(monkeypatch, reward=other, sb_goal='held').get_problem_spec()


# (find_dice's real reward, nothing replaced, is read in the episode test at this file's end:
# their problem spec needs the env's worlds)


# ----- the world test (score.world_hold, score.arm_at_home) ------------------

def _held_env(world, body, grasp=True):
    state = types.SimpleNamespace(grasp=types.SimpleNamespace(body=body) if grasp else None)
    return types.SimpleNamespace(world=world, target_body=world.objects[1], state=state)


def test_the_world_test_reads_held_only_with_the_fingers_closed_on_the_target(tmp_path):
    import tampura_environments.panda_utils.panda_env_utils as peu
    from tampura_environments.find_dice import env as fd
    from tampura_environments.panda_utils.robot import GRIPPER_GROUP, OPEN_GRIPPER_POS
    start = [float(q) for q in arm_eye.TABLE_START_JOINTS]
    world, robot, client = _world(tmp_path, start_conf=start, floor_mode='clip', grasps='tilted')
    target = world.objects[1]
    assert score.world_hold(_held_env(world, target, grasp=False)) == \
        (False, {'tolerance_m': 0.005, 'reason': 'the executor holds nothing'})
    held, detail = score.world_hold(_held_env(world, world.objects[0]))
    assert held is False and detail['reason'] == 'the executor holds another body'
    # the grasp on the target, the box still on the table: no finger is at it
    held, detail = score.world_hold(_held_env(world, target))
    assert held is False and detail['reason'].endswith('is not at the target')
    # as their pick does it: a saved grasp, the box in the hand, the fingers at its closed position
    g = peu.get_grasp(world, target, world.environment, grasp_mode=fd.GRASP_MODE, use_saved=False,
                      client=client)
    assert g is not None
    joints = robot.get_group_joints(GRIPPER_GROUP, client=client)
    pbu.set_pose(target, pbu.multiply(robot.get_tool_link_pose(client=client), g.grasp), client=client)
    pbu.set_joint_positions(robot, joints, [g.closed_position] * len(joints), client=client)
    held, detail = score.world_hold(_held_env(world, target))
    assert held is True and all(detail[name + '_m'] <= score.PAD_TOLERANCE for name in score.FINGER_LINKS)
    pbu.set_joint_positions(robot, joints, OPEN_GRIPPER_POS, client=client)
    held, detail = score.world_hold(_held_env(world, target))
    assert held is False and detail['reason'].endswith('is not at the target')


def test_at_home_is_their_home_joints_and_not_our_start_joints(tmp_path):
    world, robot, client = _world(tmp_path)
    assert score.arm_at_home(types.SimpleNamespace(world=world)) is True
    world, robot, client = _world(tmp_path, start_conf=[float(q) for q in arm_eye.TABLE_START_JOINTS])
    assert score.arm_at_home(types.SimpleNamespace(world=world)) is False


# ----- a whole episode's start under c2, on a real scene ----------------------

def test_an_episode_under_c2_starts_at_our_joints_sees_through_its_hand_camera_and_is_not_at_home(
        tmp_path, monkeypatch):
    """The env as run_planner builds it (their parser, find_dice.yml as shipped, --sb-setup c2), up
    to initialize: no planner, no motion.  Dev seed 3: one hidden target behind the red block."""
    from tampura.config import config as tconfig
    from tampura_on_sb import run_planner
    monkeypatch.chdir(tmp_path)                 # TAMPURA writes temp/ relative to the cwd
    cfg_file = os.path.join(os.environ.get('TAMPURA_WORK', '/root/tampura-work'),
                            'tampura_environments', 'env_configs', 'find_dice.yml')
    argv = ['--config', cfg_file, '--task', 'find_dice_sb', '--global-seed', '3', '--sb-seed', '3',
            '--sb-setup', 'c2', '--save-dir', str(tmp_path / 'run')]
    args = {k: v for k, v in vars(run_planner.create_parser().parse_args(argv)).items() if v is not None}
    config = tconfig.load_config(config_file=args['config'], arg_dict=args)
    config['sb_cache'] = str(tmp_path / 'models')
    env = tconfig.get_env(config['task'])(config=config)
    b0, store = env.initialize()
    info = env.sb_info
    start = [float(q) for q in arm_eye.TABLE_START_JOINTS]
    assert info['setup'] == dict(C2, sb_setup='c2') and config['max_steps'] == 20
    # their arm stands at our start joints, in the world and in their first belief, and touches nothing
    assert np.allclose(info['start_conf'], start) and np.allclose(b0.current_conf, start)
    assert info['start_conf_touches'] == []
    # the first image is their hand camera's, from where our arm camera stands at our start
    assert info['camera'] == 'hand' and info['start_view']['position_gap_mm'] < 0.1
    assert info['target'] == 'orange_object' and info['target_source'] == 'only_hidden'
    assert info['target_pixels_in_first_image'] == 0 and info['target_pixels_in_our_first_image'] == 0
    assert info['grid_cells'] == 4216 and set(info['grasps_per_object'].values()) == {28}
    # their first belief: the target is known by name, the arm is not at their home, no reward yet
    first = sorted(str(a) for a in b0.abstract(store).items)
    assert 'at-home' not in first and any(a.startswith('is-target') for a in first)
    spec = env.problem_spec
    assert spec.reward.pddl() == HELD_PDDL and float(spec.get_reward(b0.abstract(store), store)) == 0.0
    # find_dice's own reward, nothing replaced: the shape the `held` reward is taken from
    assert FindDiceEnv.get_problem_spec(env).reward.pddl() == '(and %s (at-home))' % HELD_PDDL
    # each box's edge nearest their grid is the box's own; pybullet's box around the glue's mesh
    # body reads a little nearer and is recorded beside it
    for o in env.sb_scene.objects:
        edge = info['footprint_near_edge_x'][o.name]
        assert abs(edge - sb_scene.footprint_near_edge_x(o)) < 1e-5
        assert abs(edge - (sb_scene.shifted(o.position)[0] - o.extents[0] / 2.0)) < 5e-4    # upright boxes
        assert 0.0 < edge - info['body_aabb_near_edge_x'][o.name] < 0.004
    assert info['footprints_below_grid_x'] == [] and info['objects_below_grid_x'] == []


# ----- the times up to the first reward (score.episode_record) ---------------

class _Action:
    def __init__(self, name):
        self.name = name

    def __str__(self):
        return self.name + '()'


def _record(monkeypatch, rewards, deltas, spans):
    monkeypatch.setattr(score, 'world_hold', lambda env: (True, {}))
    monkeypatch.setattr(score, 'arm_at_home', lambda env: False)
    monkeypatch.setattr(score, 'look_log', lambda env, history: [])
    actions = [_Action(n) for n in ('look', 'pick', 'no-op', 'no-op')][:len(rewards) - 1] + [None]
    history = types.SimpleNamespace(rewards=rewards, actions=actions, time_deltas=deltas)
    return score.episode_record(None, history, spans, 99.0, 20)


SPANS = [{'step': 0, 'get_action_s': 8.0}, {'step': 1, 'get_action_s': 12.0},
         {'step': 2, 'get_action_s': 0.25}, {'step': 3, 'get_action_s': 0.25}]


def test_a_first_reward_after_two_steps_has_the_loop_time_after_step_two_and_their_planning(monkeypatch):
    rec = _record(monkeypatch, [0.0, 0.0, 1.0, 1.0, 1.0], [10.0, 25.0, 26.0, 27.0, 27.0], SPANS)
    assert (rec['t_first_reward'], rec['loop_s_at_first_reward'], rec['planning_s_at_first_reward']) == \
        (2, 25.0, 20.0)
    assert rec['tampura_reward'] is True and rec['loop_s'] == 27.0 and rec['planning_s'] == 20.5
    assert rec['n_actions_executed'] == 2 and rec['actions'] == ['look()', 'pick()', 'no-op()', 'no-op()']


def test_a_reward_at_the_start_costs_nothing(monkeypatch):
    rec = _record(monkeypatch, [1.0, 1.0], [0.5, 0.5], SPANS[:1])
    assert (rec['t_first_reward'], rec['loop_s_at_first_reward'], rec['planning_s_at_first_reward']) == \
        (0, 0.0, 0.0)


def test_no_reward_has_no_first_reward_times(monkeypatch):
    rec = _record(monkeypatch, [0.0, 0.0, 0.0], [10.0, 25.0, 25.0], SPANS[:2])
    assert (rec['t_first_reward'], rec['loop_s_at_first_reward'], rec['planning_s_at_first_reward']) == \
        (None, None, None)
    assert rec['tampura_reward'] is False
