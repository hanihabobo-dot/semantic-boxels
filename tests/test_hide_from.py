"""SceneConfig.hide_from: the eye point a scene hides its hidden targets from.

"fixed" (the default) is our fixed camera and must leave every scene what it
was, seed for seed: the reference is tests/data/hide_from_fixed_scenes.json,
written from the code before the switch existed.  "arm" hides from the wrist
camera at the arm's start configuration
(TAMPURA's home) with the same rule: rays from that point to the target's
eight corners are all stopped by a block.  In that family the target's box
also keeps the generator's 5 mm from every block's box (the centre-distance
clearance is only exact along a box axis, and from the arm's point the blocks
stand diagonally).

No window, no episode, no planner: scenes are built and read.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pybullet as p
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import pipeline_args  # noqa: E402
from acting import robot_utils  # noqa: E402
from sensing import arm_eye  # noqa: E402
from world import hide_from  # noqa: E402
from world.boxel_env import BoxelTestEnv  # noqa: E402
from world.world_scenes import SceneConfig, random_pairs_scene, stack_scene  # noqa: E402

TABLE = Path(__file__).resolve().parent / 'data' / 'hide_from_fixed_scenes.json'
BACKGROUND = ('plane', 'table', 'robot')
# TAMPURA's hand camera at its home configuration, in our frame, as measured
# off screen three times: 0.263 m over the table top.
ARM_EYE = (-0.2214, 0.0488, 0.5883)
EPS = 1e-3            # the generator's corner shrink


@pytest.fixture(autouse=True)
def no_world_left_open():
    """The generator casts its rays on PyBullet's default client (0): a world
    left open by an earlier test (a scene refused half way through its
    construction) would be the one a later scene is tested against."""
    assert not any(p.isConnected(c) for c in range(8))
    yield
    for c in range(32):
        if p.isConnected(c):
            p.disconnect(c)


def build(seed, hide=None):
    """(config, env or None, error or None) of `run boxels -Seed seed`.
    `hide` is set on the returned config: random_pairs_scene takes no
    hide_from argument in this layout."""
    cfg = random_pairs_scene(n_occluders=2, extra_distractors=0, seed=seed)
    if hide is not None:
        cfg.hide_from = hide
    try:
        return cfg, BoxelTestEnv(gui=False, scene_config=cfg), None
    except RuntimeError as e:
        return cfg, None, str(e)


def objects_of(cfg, env):
    """Per object: the position the generator drew and the pose its body has
    in the built world (the table's 'position' and 'body')."""
    spec_of = {s.name: s for s in list(cfg.occluders) + list(cfg.targets)}
    out = []
    for name, info in env.objects.items():
        if name in BACKGROUND:
            continue
        pos, orn = p.getBasePositionAndOrientation(info.object_id,
                                                   physicsClientId=env.client_id)
        out.append({'name': name, 'role': 'occluder' if info.is_occluder else 'target',
                    'half': [float(v) for v in spec_of[name].aabb_half_extents],
                    'position': [float(v) for v in info.position],
                    'body': [float(v) for v in pos] + [float(v) for v in orn]})
    return out


def corners(position, half):
    return [[position[0] + sx * (half[0] - EPS), position[1] + sy * (half[1] - EPS),
             position[2] + sz * (half[2] - EPS)]
            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]


def stopped_by_a_block(env, eye, name):
    """The generator's rule on the built scene: every ray from the eye to a
    corner of the object (at the position the generator drew, corners shrunk
    by its own 1 mm) ends on a body that is not the plane, the table, the
    robot or the object itself."""
    info = env.objects[name]
    half = [float(v) / 2.0 for v in info.size]
    background = {env.objects[k].object_id for k in BACKGROUND} | {info.object_id}
    ends = corners([float(v) for v in info.position], half)
    hits = [p.rayTest([float(v) for v in eye], end, physicsClientId=env.client_id)[0]
            for end in ends]
    return all(h[0] >= 0 and h[0] not in background for h in hits)


def test_the_default_is_our_fixed_camera():
    cfg = random_pairs_scene(n_occluders=2, extra_distractors=0, seed=3)
    assert cfg.hide_from == 'fixed'
    assert SceneConfig(occluders=[], targets=[]).hide_from == 'fixed'
    assert pipeline_args.parse_pipeline_args(['--no-gui']).hide_from == 'fixed'


def test_the_flag_names_the_arm_camera():
    args = pipeline_args.parse_pipeline_args(
        ['--no-gui', '--scene', 'random-pairs', '--n-occluders', '2', '--hide-from', 'arm'])
    assert args.hide_from == 'arm'
    with pytest.raises(SystemExit):
        pipeline_args.parse_pipeline_args(['--no-gui', '--hide-from', 'somewhere'])


def test_an_unknown_viewpoint_is_refused():
    # In this layout random_pairs_scene has no hide_from argument, so the
    # refusal is tested where the value is checked (hide_from.check) and where
    # it is read when targets are placed (hide_from.viewpoint, reached through
    # the env's construction).
    assert hide_from.HIDE_FROM_CHOICES == ('fixed', 'arm')
    for mode in hide_from.HIDE_FROM_CHOICES:
        assert hide_from.check(mode) == mode
    with pytest.raises(ValueError):
        hide_from.check('somewhere')
    cfg = random_pairs_scene(n_occluders=2, extra_distractors=0, seed=3)
    cfg.hide_from = 'somewhere'
    with pytest.raises(ValueError):
        BoxelTestEnv(gui=False, scene_config=cfg)


def test_switch_off_every_scene_is_what_it_was():
    """Seeds 0 to 39 against the table written from the stable base's code."""
    with open(TABLE) as f:
        table = json.load(f)['seeds']
    assert sorted(int(s) for s in table) == list(range(40))
    worst = 0.0
    for seed in range(40):
        ref = table[str(seed)]
        cfg, env, err = build(seed)
        assert (env is not None) == ref['builds'], (seed, err)
        if env is None:
            assert err[:120] == ref['error'], seed
            continue
        try:
            now = objects_of(cfg, env)
            assert hide_from.viewpoint(env) is env.camera_position
        finally:
            env.close()
        assert [(o['name'], o['role'], o['half']) for o in now] == \
               [(o['name'], o['role'], o['half']) for o in ref['objects']], seed
        for a, b in zip(now, ref['objects']):
            for key in ('position', 'body'):
                worst = max(worst, float(np.abs(np.array(a[key])
                                                - np.array(b[key])).max()))
    assert worst <= 1e-9, f"largest difference in a position or body pose: {worst}"


def test_the_arm_point_is_tampuras_hand_camera_at_its_home():
    cfg, env, err = build(3)
    assert env is not None, err
    try:
        rid, cid = env.plan_robot_id, env.plan_client_id
        arm = robot_utils.robot_model().arm_joints
        joints = hide_from.start_joints(env.scene_config)
        # with no joints given the start configuration is TAMPURA's home
        assert joints == [float(q) for q in arm_eye.TAMPURA_HOME_JOINTS]
        before = [p.getJointState(rid, j, physicsClientId=cid)[0] for j in arm]
        eye = hide_from.arm_start_eye(rid, cid, joints)
        after = [p.getJointState(rid, j, physicsClientId=cid)[0] for j in arm]
        assert before == after                    # the twin is left as it was
        assert np.allclose(eye, ARM_EYE, atol=1e-4), eye
        assert abs((eye[2] - env.table_surface_height) - 0.2633) < 1e-3
        env.scene_config.hide_from = 'arm'
        assert np.allclose(hide_from.viewpoint(env), eye, atol=0.0)
    finally:
        env.close()


def test_arm_scenes_hide_each_hidden_target_from_the_arm_point():
    """Seeds 0 to 19: every scene builds (the blocks are drawn again where
    the first draw leaves no place to hide), the rule holds from the arm point
    for every hidden target, and where the first draw worked the blocks stand
    where they stand with the switch off."""
    with open(TABLE) as f:
        table = json.load(f)['seeds']
    redrawn = []
    for seed in range(20):
        cfg, env, err = build(seed, hide='arm')
        assert env is not None, (seed, err)
        redraws = int(getattr(env, 'hide_from_redraws', 0))
        if redraws:
            redrawn.append(seed)
        try:
            eye = hide_from.arm_start_eye(env.plan_robot_id, env.plan_client_id,
                                          hide_from.start_joints(cfg))
            hidden = [s.name for s in cfg.targets[:int(cfg.n_hidden_targets)]]
            assert hidden, seed
            for name in hidden:
                assert stopped_by_a_block(env, eye, name), (seed, name)
            now = {o['name']: o for o in objects_of(cfg, env)}
            # box against box: a hidden target keeps the generator's 5 mm from
            # every block on at least one axis (as drawn)
            for name in hidden:
                t = now[name]
                for b in (o for o in now.values() if o['role'] == 'occluder'):
                    gap = max(abs(t['position'][i] - b['position'][i])
                              - t['half'][i] - b['half'][i] for i in (0, 1))
                    assert gap >= 0.005 - 1e-9, (seed, name, b['name'], gap)
        finally:
            env.close()
        ref = table[str(seed)]
        if ref['builds'] and not redraws:
            for o in ref['objects']:
                if o['role'] != 'occluder':
                    continue
                # the blocks' first draw does not read the viewpoint
                d = np.abs(np.array(now[o['name']]['position']) - np.array(o['position']))
                assert float(d.max()) <= 1e-12, (seed, o['name'], d)
    # seeds 5, 8 and 11 could not hide two targets behind the blocks as first drawn
    assert {5, 8, 11} <= set(redrawn), redrawn


def test_a_redrawn_scene_moves_its_blocks_in_both_clients_and_is_the_same_twice():
    """Seed 5 needs the blocks drawn again.  The blocks then stand at the new
    places in the executing client and in the plan twin, on the table top, and
    a second build of the same seed gives the same scene."""
    scenes = []
    for _ in range(2):
        cfg, env, err = build(5, hide='arm')
        assert env is not None, err
        try:
            assert int(getattr(env, 'hide_from_redraws', 0)) >= 1
            for name, info in env.objects.items():
                if not info.is_occluder:
                    continue
                here, _ = p.getBasePositionAndOrientation(info.object_id,
                                                          physicsClientId=env.client_id)
                twin, _ = p.getBasePositionAndOrientation(env.plan_body_id(info.object_id),
                                                          physicsClientId=env.plan_client_id)
                assert np.allclose(here, info.position, atol=1e-12), name
                # The twin stands where the block was drawn, on the table top;
                # the executing client's body has settled since (measured on
                # seed 5: 85 micrometres down, under 10 sideways).
                assert abs(twin[2] - (env.table_surface_height + info.size[2] / 2.0)) < 1e-9, name
                assert np.allclose(twin, here, atol=1e-3), name
            scenes.append(objects_of(cfg, env))
        finally:
            env.close()
    assert scenes[0] == scenes[1]


def test_the_fixed_family_draws_no_block_again():
    """Seed 8 cannot hide two targets from the fixed camera; with the switch
    off it still ends there (every scene of that family is what it was)."""
    cfg, env, err = build(8)
    assert env is None and 'Could not place' in err, err
    assert not hide_from.redraws_blocks(cfg)


def build_stack(seed, hide=None):
    """(config, env or None, error or None) of the stack scene (three cubes,
    no block, no hidden target)."""
    cfg = stack_scene(n_objects=3, seed=seed)
    if hide is not None:
        cfg.hide_from = hide
    try:
        return cfg, BoxelTestEnv(gui=False, scene_config=cfg), None
    except RuntimeError as e:
        return cfg, None, str(e)


def test_shown_targets_are_drawn_in_view_only_in_arm_scenes_that_hide_nothing():
    stack = stack_scene(n_objects=3, seed=0)
    assert not hide_from.seen_in_first_image(stack)          # the fixed family
    stack.hide_from = 'arm'
    assert hide_from.seen_in_first_image(stack)
    pairs = random_pairs_scene(n_occluders=2, extra_distractors=0, seed=0)
    pairs.hide_from = 'arm'
    assert int(pairs.n_hidden_targets) >= 1
    assert not hide_from.seen_in_first_image(pairs)          # a scene that hides targets


def test_a_stack_scene_stands_whole_in_the_arm_cameras_first_image():
    """Seeds 0 to 19 of the stack scene in the arm family: every seed builds,
    every cube's box (as drawn) lies in the image of the arm camera at its
    start configuration with the frame margin the checks after an action ask
    for, and no other cube stands between the camera and one of its corners
    (the simulator's own rays).  A seed in which no place was refused stands
    where the plain draw of the fixed family puts it."""
    for seed in range(20):
        cfg, env, err = build_stack(seed, hide='arm')
        assert env is not None, (seed, err)
        try:
            pose = hide_from.arm_start_pose(env.plan_robot_id, env.plan_client_id,
                                            hide_from.start_joints(cfg))
            eye = [float(v) for v in pose[:3, 3]]
            cubes = {n: i for n, i in env.objects.items() if n not in BACKGROUND}
            assert len(cubes) == 3, seed
            name_of = {i.object_id: n for n, i in cubes.items()}
            for name, info in cubes.items():
                half = [float(v) / 2.0 for v in info.size]
                pos = [float(v) for v in info.position]
                lo = [pos[k] - half[k] for k in range(3)]
                hi = [pos[k] + half[k] for k in range(3)]
                assert arm_eye.box_in_frame(pose, lo, hi), (seed, name)
                for end in corners(pos, half):
                    hit = p.rayTest(eye, end, physicsClientId=env.client_id)[0][0]
                    assert name_of.get(hit, name) == name, (seed, name, name_of.get(hit))
            refused = int(getattr(env, 'hide_from_seen_refused', 0))
            now = {n: [float(v) for v in i.position] for n, i in cubes.items()}
        finally:
            env.close()
        if not refused:
            _, plain, err = build_stack(seed)
            assert plain is not None, (seed, err)
            try:
                for n, i in plain.objects.items():
                    if n not in BACKGROUND:
                        assert np.allclose(i.position, now[n], atol=1e-12), (seed, n)
            finally:
                plain.close()


def test_a_stack_scene_in_the_arm_family_is_the_same_twice():
    first = None
    for _ in range(2):
        cfg, env, err = build_stack(0, hide='arm')
        assert env is not None, err
        try:
            scene = objects_of(cfg, env)
        finally:
            env.close()
        if first is None:
            first = scene
    assert first == scene
