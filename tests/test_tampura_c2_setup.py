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

def _env(monkeypatch, **switches):
    monkeypatch.setattr(FindDiceEnv, 'get_problem_spec',
                        lambda self: types.SimpleNamespace(reward='THEIR REWARD', actions='THEIRS'))
    return sb_env.SbFindDiceEnv(config=dict({'vis': False, 'save_dir': 'unused'}, **switches))


def test_under_held_the_reward_is_their_holding_die_expression_alone(monkeypatch):
    spec = _env(monkeypatch, sb_goal='held').get_problem_spec()
    holding_die = Exists(And([Atom("is-target", ["?o"]), Atom("holding", ["?o"])]),
                         ["?o"], ["physical"])
    assert spec.reward.pddl() == holding_die.pddl()
    assert 'at-home' not in str(spec.reward.pddl())
    assert spec.actions == 'THEIRS'             # nothing else of their problem is touched


def test_as_shipped_the_reward_is_theirs(monkeypatch):
    assert _env(monkeypatch).get_problem_spec().reward == 'THEIR REWARD'
    assert _env(monkeypatch, sb_goal='shipped').get_problem_spec().reward == 'THEIR REWARD'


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
