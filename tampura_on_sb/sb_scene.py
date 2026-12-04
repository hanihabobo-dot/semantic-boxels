"""The scene source: our own `run boxels` scene, read from our own BoxelTestEnv.

`run boxels -Seed N` builds random_pairs_scene(n_occluders, 0, seed=N) in
BoxelTestEnv.  This module builds exactly that scene in a throwaway DIRECT
client, reads what TAMPURA's world needs (object names, centres, orientations,
extents, colours, roles, the oracle's hidden set, the fixed camera), and
disconnects.  Nothing of TAMPURA is imported here.

The frame.  TAMPURA's belief grid is built from absolute numbers (x >= 0.37, a
z layer at GRID_RESOLUTION * 2, find_dice/env.py:91 and 246), so the table top
has to sit at z = 0 and the robot base at the origin in x and y.  Our world is
therefore moved rigidly by SHIFT; no relative geometry changes (the robot base
stays 0.325 m below the table top, 0.15 m from the table's near edge).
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
    visible: bool                          # oracle: in the first image of our camera


@dataclass
class SbScene:
    seed: int
    n_occluders: int
    objects: List[SbObject]
    hidden: List[str]                      # targets the oracle calls hidden
    target: str                            # the goal object ("dice" for TAMPURA)
    target_source: str                     # 'given' | 'only_hidden' | 'replicated_draw'
    camera: Dict[str, object]
    table_top_z: float = OUR_TABLE_TOP_Z
    notes: List[str] = field(default_factory=list)
    hide_from: str = 'fixed'               # SceneConfig.hide_from of the scene
    hidden_by_generator: List[str] = field(default_factory=list)   # the targets it hid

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
    (:3161) and later calls `random.choice(hidden_targets_ordered)` (:1113).  It
    holds while no other draw from the global `random` sits between the two;
    checked against the S rows of batch 1 and 2 on seeds 5, 7, 10 and 11 (4 of 4,
    both hidden targets drawn), not checked for other occluder counts, where a
    batch passes the S row's own draw (`--sb-target`) instead."""
    return random.Random(seed).choice(hidden)


def load_sb_scene(seed: int, n_occluders: int = 2,
                  target: Optional[str] = None,
                  hide_from: str = 'fixed') -> SbScene:
    """The scene `run boxels -Seed seed -Occluders n_occluders` builds.

    hide_from (worker H, track/hide; Hani 2026-11-12: "it should only hide it
    from the arm camera"): 'fixed' is the scene as always.  'arm' asks the
    generator for the scene family that hides each hidden target from the arm
    camera's start view (`run boxels --hide-from arm`); our fixed camera may
    then see a target, so the goal object is drawn among the targets the
    generator hid, not among the ones the fixed camera's oracle misses."""
    import boxel_env
    # Our scene code may draw from the global RNGs; TAMPURA's stream must not
    # depend on it, so both states are restored afterwards.
    rng_state = (random.getstate(), np.random.get_state())
    try:
        family = {} if hide_from == 'fixed' else {'hide_from': hide_from}
        cfg = boxel_env.random_pairs_scene(n_occluders=n_occluders,
                                           extra_distractors=0, seed=seed, **family)
        env = boxel_env.BoxelTestEnv(gui=False, scene_config=cfg)
        try:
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
            camera = dict(
                eye=tuple(float(v) for v in env.camera_position),
                target=tuple(float(v) for v in env.camera_target),
                up=tuple(float(v) for v in env.camera_up),
                fov=float(env.fov), width=int(env.image_width),
                height=int(env.image_height), near=float(env.near_plane),
                far=float(env.far_plane))
        finally:
            env.close()
    finally:
        random.setstate(rng_state[0])
        np.random.set_state(rng_state[1])

    notes: List[str] = []
    by_generator = all_targets[:int(cfg.n_hidden_targets)]
    # the targets the goal object is drawn among: the fixed camera's hidden set,
    # or for an arm-hidden scene the targets the generator hid
    pool = hidden if hide_from == 'fixed' else by_generator
    if hide_from != 'fixed':
        notes.append(f"scene hidden from the {hide_from} camera's start view; of its hidden "
                     f"targets {by_generator} our fixed camera's oracle sees "
                     f"{[t for t in by_generator if t not in hidden]}")
    if target is not None:
        if target not in all_targets:
            raise ValueError(f"target {target!r} is not a target of this scene "
                             f"({all_targets})")
        source = 'given'
        if target not in hidden:
            notes.append(f"the given target {target} is visible in the oracle's first image")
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
                   hidden_by_generator=by_generator)
