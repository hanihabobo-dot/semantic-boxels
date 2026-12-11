"""SceneConfig.hide_from: the eye point a scene hides its hidden targets from.

"fixed" (the default) is our fixed camera and must leave every scene what it
was, seed for seed: the reference is tests/data/hide_from_fixed_scenes.json,
written from the code before the switch existed, and for the scenes that show
targets tests/data/hide_from_fixed_shown_scenes.jsonl, written from the code
just before the switch existed.  "arm" hides from the wrist
camera at the arm's start configuration
(our table's level start, arm_eye.TABLE_START_JOINTS) with the same rule: rays from that point to the target's
eight corners are all stopped by a block.  In that family the target's box
also keeps the generator's 5 mm from every block's box (the centre-distance
clearance is only exact along a box axis, and from the arm's point the blocks
stand diagonally).  The arm family's scenes are pinned in
tests/data/hide_from_arm_scenes.jsonl, written from this code.

On 11 Dec 2026 the blocks and targets got whole-centimetre sizes (Hani), which
changes the scenes of random pairs: their rows in all three tables were written
again from that code (the switch off for the fixed family), so from then on
they pin that code's scenes.  The stack scene's rows are as first written.

No window, no episode, no planner: scenes are built and read (one test runs
the first-image placement on a stand-in instead).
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
from world.world_scenes import (ObjectShape, ObjectSpec, SceneConfig,  # noqa: E402
                                random_pairs_scene, stack_scene)

TABLE = Path(__file__).resolve().parent / 'data' / 'hide_from_fixed_scenes.json'
# Two more tables, one line a scene and seed after a first line that names the
# code which wrote the table, its family, its seeds and each case's builder
# (CASES below):
#   SHOWN_TABLE  the fixed family's scenes that show targets, written from the
#                code just before the switch existed (the random-pairs rows
#                written again for whole-centimetre sizes, 11 Dec 2026);
#   ARM_TABLE    the arm family's scenes, written from this code with the two
#                counts of each build: pinned, so that an edit which moves a
#                block or a target of these scenes is noticed.
# Twelve seeds a case: few, so the tables stay small, and among them seeds 5,
# 8 and 11, whose blocks the arm family draws again.
SHOWN_TABLE = Path(__file__).resolve().parent / 'data' / 'hide_from_fixed_shown_scenes.jsonl'
ARM_TABLE = Path(__file__).resolve().parent / 'data' / 'hide_from_arm_scenes.jsonl'
TABLE_SEEDS = list(range(12))
BACKGROUND = ('plane', 'table', 'robot')
# The hand camera at our table's start (arm_eye.TABLE_START_JOINTS, 30
# degrees below the horizon), in our frame, as measured off screen
# (tracks/startpose/tests/eye.txt): 0.341 m over the table top.  At TAMPURA's
# home it stood at (-0.2214, 0.0488, 0.5883), 0.263 m over the table top.
ARM_EYE = (-0.2202, 0.0596, 0.6656)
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
    in the built world (the table's 'position' and 'body').  A tray is left
    out: it stands at its one place, nothing draws it."""
    spec_of = {s.name: s for s in list(cfg.occluders) + list(cfg.targets)}
    out = []
    for name, info in env.objects.items():
        if name in BACKGROUND or info.is_tray:
            continue
        pos, orn = p.getBasePositionAndOrientation(info.object_id,
                                                   physicsClientId=env.client_id)
        out.append({'name': name, 'role': 'occluder' if info.is_occluder else 'target',
                    'half': [float(v) for v in spec_of[name].aabb_half_extents],
                    'position': [float(v) for v in info.position],
                    'body': [float(v) for v in pos] + [float(v) for v in orn]})
    return out


def first_differences(now, ref, limit=5):
    """Where two lists of objects_of's rows differ, at most ``limit`` of
    them: (name, key, value now, value in the table)."""
    if len(now) != len(ref):
        return [('objects', 'count', len(now), len(ref))]
    out = []
    for a, b in zip(now, ref):
        for key in sorted(set(a) | set(b)):
            if a.get(key) != b.get(key):
                out.append((a.get('name'), key, a.get(key), b.get(key)))
    return out[:limit]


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
    """Seeds 0 to 39 against the table written from the stable base's code,
    number for number: the table's floats read back as they were written, and
    the same draws in the same simulator give the same poses.  Since 11 Dec
    2026 the table holds the scenes of the code with whole-centimetre sizes."""
    with open(TABLE) as f:
        table = json.load(f)['seeds']
    assert sorted(int(s) for s in table) == list(range(40))
    differ = {}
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
        if now != ref['objects']:
            differ[seed] = first_differences(now, ref['objects'])
    assert not differ, f"positions or body poses that differ from the table: {differ}"


def test_the_arm_point_is_the_hand_camera_at_our_table_start():
    cfg, env, err = build(3)
    assert env is not None, err
    try:
        rid, cid = env.plan_robot_id, env.plan_client_id
        arm = robot_utils.robot_model().arm_joints
        joints = hide_from.start_joints(env.scene_config)
        # with no joints given the start configuration is our table's level start
        assert joints == [float(q) for q in arm_eye.TABLE_START_JOINTS]
        before = [p.getJointState(rid, j, physicsClientId=cid)[0] for j in arm]
        eye = hide_from.arm_start_eye(rid, cid, joints)
        after = [p.getJointState(rid, j, physicsClientId=cid)[0] for j in arm]
        assert before == after                    # the twin is left as it was
        assert np.allclose(eye, ARM_EYE, atol=1e-4), eye
        assert abs((eye[2] - env.table_surface_height) - 0.3406) < 1e-3
        env.scene_config.hide_from = 'arm'
        assert np.array_equal(hide_from.viewpoint(env), eye)   # the same read again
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
                assert now[o['name']]['position'] == o['position'], \
                    (seed, o['name'], now[o['name']]['position'], o['position'])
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
                assert np.array_equal(here, info.position), name   # one body read twice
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
    (the simulator's own rays).  A seed whose count of refused draws
    (hide_from_seen_refused) is 0 stands where the plain draw of the fixed
    family puts it."""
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
                        assert [float(v) for v in i.position] == now[n], (seed, n)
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


class _ScriptedDraw:
    """A stand-in for BoxelTestEnv in seen_xy_positions, with no world: the
    scene, the table top, and a draw (``_random_xy_positions``) that hands out
    the places of ``script`` in turn and raises RuntimeError for a None, as
    the rule does when its tries find no place.  It keeps what each call of
    the draw was given."""

    table_surface_height = 0.33
    plan_robot_id = plan_client_id = None   # arm_start_pose is replaced

    def __init__(self, cfg, script):
        self.scene_config = cfg
        self.script = list(script)
        self.calls = []

    def _random_xy_positions(self, n, rng, constrain_to_reach=False, reserved_xys=None):
        self.calls.append((n, [list(xy) for xy in reserved_xys or []]))
        place = self.script.pop(0)
        if place is None:
            raise RuntimeError(f"Could not place {n} objects")
        return [list(place)]


def test_a_draw_that_finds_no_place_is_counted_with_the_refused_places(monkeypatch):
    """seen_xy_positions on a stand-in: the arm camera's pose is replaced by a
    point high over the table, from which neither of the two places below
    hides the other; the image test by "the box lies right of x = -0.5"; the
    draw by a script.  A draw that finds no place starts the layout again and
    is counted with the places refused for not being seen whole, so a count of
    0 means that each target took the first place its draw gave, as the plain
    draw does."""
    pose = np.eye(4)
    pose[:3, 3] = [0.0, 0.0, 5.0]
    monkeypatch.setattr(hide_from, 'arm_start_pose', lambda robot_id, client, joints: pose)
    monkeypatch.setattr(arm_eye, 'box_in_frame',
                        lambda camera_pose, lo, hi, margin_px: lo[0] > -0.5)
    cube = [0.02, 0.02, 0.02]
    cfg = SceneConfig(occluders=[], targets=[ObjectSpec(ObjectShape.BOX, cube, name='a'),
                                             ObjectSpec(ObjectShape.BOX, cube, name='b')],
                      seed=7, hide_from='arm')
    seen_a, seen_b, unseen = [-0.3, 0.0], [0.3, 0.0], [-0.6, 0.0]
    rng = np.random.RandomState(0)   # handed on to the draw, which does not read it

    # nothing refused: each target takes the first place its draw gives
    env = _ScriptedDraw(cfg, [seen_a, seen_b])
    assert hide_from.seen_xy_positions(env, rng, cfg.targets, [], []) == [seen_a, seen_b]
    assert env.hide_from_seen_refused == 0
    # one place a draw, the places already taken reserved
    assert env.calls == [(1, []), (1, [seen_a])]

    # first layout: a takes its place, b's draw finds none (counted) and the
    # layout starts again; second layout: a's first place is not seen whole
    # (counted), its second is, and b takes its place
    env = _ScriptedDraw(cfg, [seen_a, None, unseen, seen_a, seen_b])
    assert hide_from.seen_xy_positions(env, rng, cfg.targets, [], []) == [seen_a, seen_b]
    assert env.hide_from_seen_refused == 2
    assert env.calls == [(1, []), (1, [seen_a]), (1, []), (1, []), (1, [seen_a])]
    assert env.script == []

    # a draw that never finds a place: every layout starts again, and after
    # REDRAW_LAYOUTS layouts the scene is refused, with no count kept
    env = _ScriptedDraw(cfg, [None] * hide_from.REDRAW_LAYOUTS)
    with pytest.raises(RuntimeError, match="first image"):
        hide_from.seen_xy_positions(env, rng, cfg.targets, [], [])
    assert len(env.calls) == hide_from.REDRAW_LAYOUTS and env.script == []
    assert not hasattr(env, 'hide_from_seen_refused')


def tray_scene(seed):
    """The scene of --goal find-and-tray-stack: random pairs with one target
    shown beside the hidden ones, and the tray (test_full_pipeline turns it
    on for that goal)."""
    cfg = random_pairs_scene(n_occluders=2, extra_distractors=1, seed=seed)
    cfg.enable_tray = True
    return cfg


# The cases of SHOWN_TABLE and ARM_TABLE: label -> (the builder as the tables
# name it, the builder).
CASES = {
    'stack': ('stack_scene(n_objects=3, seed)',
              lambda seed: stack_scene(n_objects=3, seed=seed)),
    'pairs': ('random_pairs_scene(n_occluders=2, extra_distractors=0, seed)',
              lambda seed: random_pairs_scene(n_occluders=2, extra_distractors=0, seed=seed)),
    'pairs_tray': ('random_pairs_scene(n_occluders=2, extra_distractors=1, seed), '
                   'enable_tray=True', tray_scene),
}


def table_row(label, seed, hide=None):
    """(row, counts) of a case's scene as this code builds it: the row as the
    tables hold it (an arm row with the two counts of its build), and the two
    counts (hide_from_redraws, hide_from_seen_refused), None when the scene
    is refused."""
    cfg = CASES[label][1](seed)
    if hide is not None:
        cfg.hide_from = hide
    row = {'case': label, 'seed': seed, 'n_hidden': int(cfg.n_hidden_targets)}
    try:
        env = BoxelTestEnv(gui=False, scene_config=cfg)
    except RuntimeError as e:
        row.update(builds=False, error=str(e)[:120])
        return row, None
    try:
        row.update(builds=True, objects=objects_of(cfg, env))
        counts = (int(getattr(env, 'hide_from_redraws', 0)),
                  int(getattr(env, 'hide_from_seen_refused', 0)))
    finally:
        env.close()
    if hide is not None:
        row.update(redraws=counts[0], seen_refused=counts[1])
    return row, counts


def row_differences(now, ref, limit=5):
    """Where a scene's row differs from the table's: its entries other than
    the objects, then the objects (first_differences)."""
    out = [(key, now.get(key), ref.get(key)) for key in sorted(set(now) | set(ref))
           if key != 'objects' and now.get(key) != ref.get(key)]
    return (out + first_differences(now.get('objects', []), ref.get('objects', [])))[:limit]


def compare_with_table(path, family, labels, hide=None):
    """Every row of a table (a first line naming the code, the family, the
    seeds and each case's builder, then a line a case and seed) against this
    code's build of the same scene, number for number.  Returns the two counts
    of every build, by (case, seed)."""
    with open(path, encoding='utf-8') as f:
        header, *rows = [json.loads(line) for line in f if line.strip()]
    assert header['family'] == family and header['seeds'] == TABLE_SEEDS, header
    assert header['cases'] == {k: CASES[k][0] for k in labels}, header['cases']
    assert [(r['case'], r['seed']) for r in rows] == \
           [(k, s) for k in labels for s in TABLE_SEEDS]
    differ, counts = {}, {}
    for ref in rows:
        now, n = table_row(ref['case'], ref['seed'], hide)
        if n is not None:
            counts[(ref['case'], ref['seed'])] = n
        if now != ref:
            differ[(ref['case'], ref['seed'])] = row_differences(now, ref)
    assert not differ, f"scenes that differ from {path.name}: {differ}"
    return counts


def test_switch_off_scenes_that_show_targets_are_what_they_were():
    """The fixed family's scenes that show targets against SHOWN_TABLE, number
    for number: the stack scene (three cubes, all shown) and the scene of
    --goal find-and-tray-stack (one target shown beside the hidden ones).
    _create_targets draws the shown targets after the hidden ones, with the
    blocks, the tray and the hidden places reserved, so this compares that
    draw with what it was before the switch.  No build of the fixed family
    draws its blocks again or draws a target into the first image: both
    counts stay 0."""
    counts = compare_with_table(SHOWN_TABLE, 'fixed', ('stack', 'pairs_tray'))
    assert set(counts.values()) <= {(0, 0)}, counts


def test_arm_scenes_stand_where_the_pinned_table_puts_them():
    """The arm family's scenes against ARM_TABLE, number for number: random
    pairs that hide every target, the scene of --goal find-and-tray-stack (its
    shown target drawn by the plain draw, with the places hidden from the arm
    camera reserved) and the stack scene (every cube drawn into the first
    image); for each, the places of its blocks and of every target, hidden and
    shown, and the two counts of its build.  An edit that moves any of them
    fails here; a move that is meant writes the table again."""
    counts = compare_with_table(ARM_TABLE, 'arm', ('pairs', 'pairs_tray', 'stack'), hide='arm')
    # the table holds blocks drawn again: seeds 5, 8 and 11 of random pairs
    assert all(counts[('pairs', s)][0] >= 1 for s in (5, 8, 11)), counts
