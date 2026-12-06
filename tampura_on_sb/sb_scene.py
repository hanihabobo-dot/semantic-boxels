"""The scene source: our own `run boxels` scene, read from our own BoxelTestEnv.

`run boxels -Seed N` builds random_pairs_scene(n_occluders, 0, seed=N) in
BoxelTestEnv.  This module builds exactly that scene in a throwaway DIRECT
client, reads what TAMPURA's world needs (object names, centres, orientations,
extents, colours, roles, the oracle's hidden set, the cameras), and
disconnects.  Nothing of TAMPURA is imported here.

The frame.  TAMPURA's belief grid is built from absolute numbers (x >= 0.37, a
z layer at GRID_RESOLUTION * 2, find_dice/env.py:91 and 246), so the table top
has to sit at z = 0 and the robot base at the origin in x and y.  Our world is
therefore moved rigidly by SHIFT; no relative geometry changes (the robot base
stays 0.325 m below the table top, 0.15 m from the table's near edge).

The scene is read as our driver has it at its first image (world/
world_setup.py, build_world): for the family hidden from the arm camera the
arm is put at its start joints (arm_eye.place_arm), the world settles for the
driver's 50 steps, the positions are read back, and the env's camera becomes
the arm camera at that start (arm_eye.use_start_view), so the oracle's hidden
set is the one our driver computes.
"""
import random
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

# our frame -> TAMPURA's frame: robot base (-0.4, 0, 0) to the origin in x and
# y, table top (z = 0.325) to z = 0.
SHIFT = np.array([0.4, 0.0, -0.325])
OUR_ROBOT_BASE = (-0.4, 0.0, 0.0)
OUR_TABLE_BASE = (0.5, 0.0, -0.3)      # boxel_env._setup_scene: table/table.urdf
OUR_TABLE_TOP_Z = 0.325
# pybullet_data's table.urdf: the collision box (1.5 x 1.0 x 0.05) sits 0.6
# above its base frame, the top face is at 0.625.
TABLE_SIZE = (1.5, 1.0, 0.05)
TABLE_SLAB_CENTRE_ABOVE_BASE = 0.6
# the driver's settle between the scene's construction and its first image
# (world/world_setup.py, build_world: "for _ in range(50): env.step_simulation()")
SETTLE_STEPS = 50


def shifted(point) -> Tuple[float, float, float]:
    return tuple(float(v) for v in (np.asarray(point, dtype=float) + SHIFT))


@dataclass
class SbObject:
    name: str
    role: str                              # 'occluder' | 'target'
    extents: Tuple[float, float, float]    # full x, y, z
    position: Tuple[float, float, float]   # centre, our frame
    orientation: Tuple[float, float, float, float]
    color: Tuple[float, float, float, float]
    visible: bool                          # oracle: a ray reaches it from the scene's eye


@dataclass
class SbScene:
    seed: int
    n_occluders: int
    objects: List[SbObject]
    hidden: List[str]                      # targets the oracle calls hidden
    target: str                            # the goal object ("dice" for TAMPURA)
    target_source: str                     # 'given' | 'only_hidden' | 'replicated_draw'
    camera: Dict[str, object]              # our env's own camera as built (the report's pictures)
    table_top_z: float = OUR_TABLE_TOP_Z
    notes: List[str] = field(default_factory=list)
    hide_from: str = 'fixed'               # SceneConfig.hide_from of the scene
    hidden_by_generator: List[str] = field(default_factory=list)   # the targets it hid
    # the family hidden from the arm camera only: where our arm starts (the
    # joints our driver puts it at) and our arm camera there (4 x 4, our frame)
    start_joints: Optional[List[float]] = None
    arm_camera_pose: Optional[List[List[float]]] = None
    redraws: int = 0                       # how often the generator drew the blocks again
    # pixels of each object in our own first image (the env's detection render
    # from the scene's eye: the arm camera at its start for the arm family)
    our_first_pixels: Dict[str, int] = field(default_factory=dict)
    # the goal object by the replica of our driver's draw (sb_draw), whatever
    # target was given: the cross-check of a given target
    replica_target: Optional[str] = None

    def index(self, name: str) -> int:
        return [o.name for o in self.objects].index(name)

    def categories(self) -> List[str]:
        """TAMPURA's category per object: 'dice' for the goal object (their
        is-target atom reads exactly this, find_dice/env.py:313-315), our own
        object names elsewhere (never an EXCLUDE_CLASSES entry)."""
        return ['dice' if o.name == self.target else o.name for o in self.objects]


def sb_draw(seed: int, hidden: List[str]) -> str:
    """The target `run boxels -Seed seed` draws among the scene's hidden targets,
    replicated: test_full_pipeline.py seeds the global `random` with the seed
    and later calls `random.choice(hidden_targets_ordered)`.  It holds while no
    other draw from the global `random` sits between the two and while the
    list given here is the driver's own.  For a scene hidden from the arm
    camera the driver's list is the targets its ray check calls hidden plus
    those its first image registered no boxel for; load_sb_scene gives the
    targets the generator hid, so on a scene with two hidden targets the two
    draws can name different objects.  A counted batch does not rest on it: it
    passes the target our own arm named (`--sb-target`), and this draw is
    recorded beside it."""
    return random.Random(seed).choice(hidden)


def footprint_near_edge_x(obj: SbObject) -> float:
    """The smallest x of a box's footprint in TAMPURA's frame: its centre less
    the reach in x of the box as it stands (extents turned by its orientation).
    It is the box our own env has and the measure the scene check before the
    runs uses (the x where a block starts against the belief grid's start).
    pybullet's AABB of the glue's mesh body is not that measure: it reads about
    2 mm wider on every side."""
    x, y, z, w = (float(v) for v in obj.orientation)
    first_row = np.array([1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)])
    reach_x = float(np.abs(first_row) @ (np.asarray(obj.extents, dtype=float) / 2.0))
    return shifted(obj.position)[0] - reach_x


def load_sb_scene(seed: int, n_occluders=2,
                  target: Optional[str] = None,
                  hide_from: str = 'fixed') -> SbScene:
    """The scene `run boxels -Seed seed -Occluders n_occluders` builds, as it
    stands at our driver's first image.

    hide_from (worker H, track/hide; Hani 2026-11-12: "it should only hide it
    from the arm camera"): 'fixed' is the old family, hidden from our env's own
    camera.  'arm' is the family our table runs with (`--hide-from arm`): each
    hidden target is hidden from the arm camera's start view; the goal object
    is then drawn among the targets the generator hid."""
    from sensing import arm_eye
    from world import boxel_env
    from world import hide_from as hide_rule
    from world.world_scenes import occluder_count, random_pairs_scene
    # n_occluders is a count or a range "LO-HI" (--n-occluders): the count
    # our driver draws for this seed, so both arms see the same blocks.
    n_occluders = occluder_count(n_occluders, seed)
    # Our scene code may draw from the global RNGs; TAMPURA's stream must not
    # depend on it, so both states are restored afterwards.
    rng_state = (random.getstate(), np.random.get_state())
    start_joints = None
    arm_pose = None
    try:
        cfg = random_pairs_scene(n_occluders=n_occluders, extra_distractors=0, seed=seed)
        if hide_from != 'fixed':
            # as test_full_pipeline sets it for --hide-from (no --eye-start-joints)
            cfg.hide_from = hide_rule.check(hide_from)
            cfg.hide_from_joints = None
        env = boxel_env.BoxelTestEnv(gui=False, scene_config=cfg)
        try:
            camera = dict(
                eye=tuple(float(v) for v in env.camera_position),
                target=tuple(float(v) for v in env.camera_target),
                up=tuple(float(v) for v in env.camera_up),
                fov=float(env.fov), width=int(env.image_width),
                height=int(env.image_height), near=float(env.near_plane),
                far=float(env.far_plane))
            if hide_from != 'fixed':
                start_joints = [float(q) for q in hide_rule.start_joints(cfg)]
                arm_eye.place_arm(env, start_joints)
            for _ in range(SETTLE_STEPS):
                env.step_simulation()
            env.update_object_positions()
            if hide_from != 'fixed':
                view = arm_eye.use_start_view(env)
                arm_pose = [[float(v) for v in row] for row in np.asarray(view['camera_pose'])]
            visible, poses = env.oracle_detect_objects()
            specs = {s.name: ('occluder', s) for s in cfg.occluders}
            specs.update({s.name: ('target', s) for s in cfg.targets})
            objects: List[SbObject] = []
            for name, (role, spec) in specs.items():
                pos, orn = poses[name]
                objects.append(SbObject(
                    name=name, role=role,
                    extents=tuple(float(v) for v in spec.full_extents),
                    position=tuple(float(v) for v in pos),
                    orientation=tuple(float(v) for v in orn),
                    color=tuple(float(v) for v in spec.color),
                    visible=name in visible))
            all_targets = [s.name for s in cfg.targets]
            hidden = [t for t in all_targets if t not in visible]
            redraws = int(getattr(env, 'hide_from_redraws', 0))
            # our own first image, as our driver's first observation renders it
            seg = np.asarray(env.detect_objects()[3])
            first_pixels = {name: int(np.sum(seg == env.objects[name].object_id))
                            for name in specs}
        finally:
            env.close()
    finally:
        random.setstate(rng_state[0])
        np.random.set_state(rng_state[1])

    notes: List[str] = []
    by_generator = all_targets[:int(cfg.n_hidden_targets)]
    # the targets the goal object is drawn among when none is given: the env
    # camera's hidden set, or for an arm-hidden scene the targets the generator hid
    pool = hidden if hide_from == 'fixed' else by_generator
    if hide_from != 'fixed':
        notes.append(f"scene hidden from the {hide_from} camera's start view; of its hidden "
                     f"targets {by_generator} the ray oracle from that view reaches "
                     f"{[t for t in by_generator if t not in hidden]}")
    replica = None if not pool else pool[0] if len(pool) == 1 else sb_draw(seed, pool)
    if target is not None:
        if target not in all_targets:
            raise ValueError(f"target {target!r} is not a target of this scene "
                             f"({all_targets})")
        source = 'given'
        if target != replica:
            notes.append(f"the given target {target} is not the replica draw's ({replica})")
        if target not in hidden:
            notes.append(f"the given target {target} is visible to the ray oracle")
    elif len(pool) == 1:
        target, source = pool[0], 'only_hidden'
    elif pool:
        target, source = sb_draw(seed, pool), 'replicated_draw'
        notes.append(f"{len(pool)} hidden targets and none given: SB's draw "
                     f"replicated ({target})")
    else:
        raise ValueError(f"no hidden target in seed {seed} (the oracle sees "
                         f"{all_targets}); not a find task")
    return SbScene(seed=seed, n_occluders=n_occluders, objects=objects,
                   hidden=hidden, target=target, target_source=source,
                   camera=camera, notes=notes, hide_from=hide_from,
                   hidden_by_generator=by_generator, start_joints=start_joints,
                   arm_camera_pose=arm_pose, redraws=redraws,
                   our_first_pixels=first_pixels, replica_target=replica)
