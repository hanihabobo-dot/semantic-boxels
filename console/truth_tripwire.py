"""The truth tripwire: which code asks the simulator for the true state of the world.

The method may use what a robot has: the color and depth image of its
camera, its own joints, and touch.  A simulator also answers what no robot
can ask: where a body really is, how big it really is, which body a pixel
belongs to, what a ray really hits.  This module wraps those PyBullet calls
for the EXECUTING world (never the plan twin, which is the robot's own model
of the world) and sorts each call by the code that makes it:

  * a call from a declared place (SITES and CONTEXTS below) is counted under
    that place's label.  LABELS are simulator side by nature, a stated
    prior or no truth at all: scene construction, the success check, logs,
    touch, the object models, the camera's color and depth image.  OPEN
    labels are oracle reads that are known and still in the method (the
    rays cast in the executing world; the whole id mask of an environment
    that opts out of the own segmentation); the summary lists them apart,
    so no record reads as clean while one of them is used;
  * any other call is an unlisted truth read: counted in mode 'count', an
    error that names the file, the line and the function in mode 'strict'.

The same judgement guards the simulator-side record of the true poses the
environment keeps (ObjectInfo.position, .orientation, .is_visible).  The
method's renders of the executing world ask PyBullet for no id mask
(world/own_eye.render_flags), and PyBullet then leaves in the mask slot
what its last masked render held; in strict mode the slot of every declared
render is emptied before any pipeline code sees it.  Strict mode refuses an
environment that opts out of the own segmentation: its perception image is
the simulator's id mask.

The robot's own body and the surface it is bolted to (plane, table) are no
truth: their state is the robot's own joints and a fixed, declared scene.
The own segmentation's self filter (world/own_eye.robot_pixels) reads the
robot's joints on the executing client (proprioception: no truth, so no
entry below) and renders the robot's model in a DIRECT client of its own,
which, like the plan twin, is not wrapped.

What it cannot see:
  * what declared code does with a value it read.  A place is declared by
    function and kind of read, not by line: a print-only pose read and a
    pose read that steers the arm look the same to it;
  * a comparison of two body ids, or a name looked up from a body id (a
    contact tells which body was touched; whether the method may know its
    name is not judged here);
  * anything read before arm(): the scene's bodies are spawned before the
    environment exists.

The declared places are those of the holding task on our table.  A stack or
tray scene reads more (the check of a stack after each action, the tray's
true pose in the plan twin); those reads are not declared, so count mode
lists them and strict mode stops at the first.

--truth-tripwire off|count|strict (pipeline_args.py).  The counts go into
the run record (timing_summary.json, 'truth_reads').
tests/test_truth_tripwire.py runs a whole episode in strict mode.
"""
import os
import sys
from collections import Counter
from typing import Dict, Optional, Tuple

import numpy as np
import pybullet as p

MODES = ('off', 'count', 'strict')
# The mode of the last arm(); it stays after disarm(), for summary().
MODE = 'off'


class TruthReadError(RuntimeError):
    """Strict mode: code that is not declared to read simulator truth did."""


# PyBullet call -> (kind of truth, its body arguments as (position, keyword),
# the position physicsClientId has when it is passed without its keyword).
# A call whose bodies are all the robot or the fixed scene is no truth read.
# A contact query that leaves a body open asks about every body.
_READS = {
    'getBasePositionAndOrientation': ('pose', ((0, 'bodyUniqueId'),), 1),
    'getBaseVelocity': ('pose', ((0, 'bodyUniqueId'),), 1),
    'getAABB': ('box', ((0, 'bodyUniqueId'),), 2),
    'getContactPoints': ('contact', ((0, 'bodyA'), (1, 'bodyB')), 4),
    'getClosestPoints': ('contact', ((0, 'bodyA'), (1, 'bodyB')), None),
    'getOverlappingObjects': ('box', (), 2),
    'rayTest': ('ray', (), 2),
    'rayTestBatch': ('ray', (), None),
    'getCameraImage': ('image', (), None),
    'getNumBodies': ('bodies', (), 0),
    'getBodyUniqueId': ('bodies', (), 1),
    'getBodyInfo': ('bodies', ((0, 'bodyUniqueId'),), 1),
    'getVisualShapeData': ('model', ((0, 'objectUniqueId'),), 2),
    'getCollisionShapeData': ('model', ((0, 'objectUniqueId'),), 2),
    'getDynamicsInfo': ('model', ((0, 'bodyUniqueId'),), 2),
}
# The fields of ObjectInfo (world/boxel_types.py) that hold simulator truth;
# a read of one is judged as kind 'record'.  Its size, name, id and class
# flags are the declared object model, not a pose.
_RECORD_FIELDS = ('position', 'orientation', 'is_visible')
# The robot and the fixed scene it is bolted to.
_FIXED = ('plane', 'table', 'robot')

# What a label says about a read: simulator side by nature, or a stated prior.
LABELS = {
    'scene_construction': "the scene is built and checked before the first image",
    'task_setup': "the episode's script chooses the task's target and goal",
    'success_check': "the judge of the episode's outcome",
    'logs': "printed or recorded for the run log; no decision reads it",
    'display': "the color image a watcher sees in the window's panes (its "
               "id mask is removed in strict mode)",
    'touch': "contacts of the robot's own links: its sense of touch",
    'image_only': "a render whose id mask nobody reads",
    'camera': "the color and depth image of the robot's camera: no id mask "
              "is asked for or read (the own segmentation)",
    'object_models': "the stated object models: each model's color",
    'true_pose_record': "the environment refreshes its simulator-side record "
                        "of true poses; a read of that record is judged "
                        "where it happens, as kind 'record'",
}
# Oracle reads that are known and still in the method.
OPEN = {
    'shadow_rays': "the rays that bound a hidden region are cast in the "
                   "executing world",
    'id_mask': "an environment that opts out of the own segmentation (the "
               "find_dice bridge): its perception image is the simulator's "
               "whole id mask",
}

# Declared places, part 1: a truth read whose NEAREST frame in this
# repository is (file, function) and whose kind is listed counts under the
# label given.  '*' as the function: any function of the file.
SITES: Dict[Tuple[str, str], Dict[str, str]] = {
    # The two perception renders and the display renders.
    ('world/boxel_env.py', 'BoxelTestEnv.detect_objects'): {'image': 'camera'},
    ('sensing/observe_views.py', 'wrist_observation'): {'image': 'camera'},
    ('world/boxel_env.py', 'BoxelTestEnv.get_camera_observation'): {'image': 'image_only'},
    ('world/boxel_env.py', 'BoxelTestEnv.refresh_debug_camera_views'): {'image': 'display'},
    # The stated priors and the simulator-side record.
    ('world/own_eye.py', 'OwnEye.models'): {'model': 'object_models'},
    ('world/boxel_env.py', 'BoxelTestEnv.update_object_positions'): {'pose': 'true_pose_record'},
    # Touch, and the pose and box reads beside it that are printed only
    # (the [#P1-diag] and [#84-gt-diag] lines of the run log).
    ('acting/execution.py', '_assert_held_contact'): {'contact': 'touch'},
    ('acting/execution.py', '_release_and_verify_drop'): {'contact': 'touch', 'pose': 'logs', 'box': 'logs'},
    ('acting/execution.py', 'execute_pick'): {'contact': 'touch', 'pose': 'logs'},
    ('acting/execution.py', 'held_body_from_pads'): {'contact': 'touch'},
    ('acting/execution_hand.py', 'held_pad_contacts'): {'contact': 'touch'},
    ('acting/execution_hand.py', 'audit_robot_held_state'): {'contact': 'logs'},
    ('acting/robot_utils.py', 'close_gripper_until_contact'): {'contact': 'touch'},
    ('acting/robot_utils.py', 'detect_execution_collisions'): {'contact': 'logs'},
    # Open.
    ('world/shadow_calculator.py', 'ShadowCalculator.calculate_shadow_boxel'): {'ray': 'shadow_rays'},
}
# Declared places, part 2: a truth read with (file, function) ANYWHERE on its
# call stack counts under the label given: whole phases that are simulator
# side by nature.  A site of part 1 on the nearest frame comes first.
CONTEXTS: Dict[Tuple[str, str], str] = {
    ('world/world_setup.py', 'build_world'): 'scene_construction',
    ('test_full_pipeline.py', 'choose_target_and_goal'): 'task_setup',
    ('test_full_pipeline.py', 'judge_success'): 'success_check',
    ('test_full_pipeline.py', 'report_episode'): 'logs',
    ('world/world_eye.py', '*'): 'logs',
    ('console/telemetry.py', '*'): 'logs',
}
# What strict mode leaves of the id mask, by label: 'none' nothing (the
# slot holds -1 only); a label not listed keeps the whole mask (logs and the
# success check may see it).
MASK_POLICY = {'camera': 'none', 'image_only': 'none', 'display': 'none'}

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SELF = os.path.splitext(os.path.abspath(__file__))[0]
_OUTSIDE = ('pddlstream_lib/', 'wsl_env/')      # in the folder, not this repository's code
_armed = False
_orig: Dict[str, object] = {}
_record_was: Dict[str, object] = {}
_env = None
_client: Optional[int] = None
_fixed: frozenset = frozenset()
_fixed_at = -1                                  # len(env.objects) when _fixed was taken
_own = True
_counts: Counter = Counter()
_sites: Counter = Counter()
_unlisted: Counter = Counter()
_rel_cache: Dict[str, str] = {}
_owner_cache: Dict[object, str] = {}


def _rel(filename: str) -> str:
    """The file's path inside this repository; '' for any other file and for
    this module."""
    rel = _rel_cache.get(filename)
    if rel is None:
        rel = ''
        if not filename.startswith('<'):
            full = os.path.abspath(filename)
            if full.startswith(_ROOT + os.sep) and os.path.splitext(full)[0] != _SELF:
                rel = os.path.relpath(full, _ROOT).replace(os.sep, '/')
                if rel.startswith(_OUTSIDE):
                    rel = ''
        _rel_cache[filename] = rel
    return rel


def _owner(code) -> str:
    """The function or method a code object belongs to: a nested function, a
    lambda or a comprehension counts as the function it is written in."""
    owner = _owner_cache.get(code)
    if owner is None:
        owner = getattr(code, 'co_qualname', code.co_name).split('.<locals>', 1)[0]
        _owner_cache[code] = owner
    return owner


def _fixed_bodies() -> frozenset:
    """The body ids of the robot and the fixed scene (taken again when the
    environment's object list has grown)."""
    global _fixed, _fixed_at
    objs = _env.objects
    if len(objs) != _fixed_at:
        _fixed = frozenset(objs[n].object_id for n in _FIXED if n in objs)
        _fixed_at = len(objs)
    return _fixed


def _classify(kind: str):
    """(label or None, (file, line, function) of the nearest frame of this
    repository) for the truth read being made."""
    frame = sys._getframe(1)
    near = None
    while frame is not None:
        path = _rel(frame.f_code.co_filename)
        if path:
            owner = _owner(frame.f_code)
            if near is None:
                near = (path, frame.f_lineno, owner)
                listed = SITES.get((path, owner)) or SITES.get((path, '*')) or {}
                if kind in listed:
                    return listed[kind], near
            label = CONTEXTS.get((path, owner)) or CONTEXTS.get((path, '*'))
            if label is not None:
                return label, near
        frame = frame.f_back
    return None, near or ('?', 0, '?')


def _judge(what: str, kind: str) -> Optional[str]:
    """Count the truth read ``what``; its label, or None when unlisted
    (strict mode raises instead)."""
    label, (path, line, owner) = _classify(kind)
    if label == 'camera' and not _own:
        label = 'id_mask'           # the environment opts out: its image is the mask
    if label is not None:
        _counts[label] += 1
        _sites[(label, what, path, owner)] += 1
        return label
    _unlisted[(what, path, line, owner)] += 1
    if MODE == 'strict':
        raise TruthReadError(
            f"simulator truth read by undeclared code: {what} from {path}:{line} "
            f"in {owner}.  Declare it in console/truth_tripwire.py (SITES or "
            f"CONTEXTS) only if it is simulator side: scene construction, the "
            f"success check, a log, touch.")
    return None


def _wrapped(name: str):
    kind, bodies, client_at = _READS[name]
    orig = _orig[name]

    def call(*args, **kwargs):
        cid = kwargs.get('physicsClientId')
        if cid is None:
            cid = args[client_at] if client_at is not None and len(args) > client_at else 0
        if cid != _client:
            return orig(*args, **kwargs)            # the plan twin, or another world
        fixed = _fixed_bodies()
        if bodies:
            for at, key in bodies:
                body = kwargs[key] if key in kwargs else (args[at] if len(args) > at else -1)
                if body not in fixed:
                    break
            else:
                return orig(*args, **kwargs)        # the robot and the fixed scene only
        label = _judge(name, kind)
        out = orig(*args, **kwargs)
        if kind == 'image' and MODE == 'strict' and label in MASK_POLICY:
            mask = np.array(out[4])
            out = tuple(out[:4]) + (np.full(mask.shape, -1, dtype=mask.dtype),)
        return out

    call.__name__ = name
    call.__doc__ = getattr(orig, '__doc__', None)
    return call


def _guard_records() -> None:
    """ObjectInfo's truth fields become guarded attributes: a read of a task
    object's field is judged like a PyBullet truth read; a write passes."""
    from world.boxel_types import ObjectInfo

    def guarded(field):
        def get(self):
            if _armed and self.__dict__.get('object_id') not in _fixed_bodies():
                _judge(f"ObjectInfo.{field}", 'record')
            return self.__dict__[field]

        def put(self, value):
            self.__dict__[field] = value
        return property(get, put)

    for field in _RECORD_FIELDS:
        _record_was[field] = ObjectInfo.__dict__.get(field)
        setattr(ObjectInfo, field, guarded(field))


def arm(env, mode: str, own_segmentation: bool = True) -> None:
    """Start judging the truth reads of ``env``'s executing world (mode 'off':
    nothing is wrapped).  ``own_segmentation``: the environment uses the own
    segmentation (world/own_eye.uses_own(env)); strict mode refuses one that
    opts out.  Call it once the environment exists, before the scene
    settles; disarm() ends it."""
    global MODE, _armed, _env, _client, _fixed_at, _own
    if mode not in MODES:
        raise ValueError(f"truth tripwire mode {mode!r} is not one of {MODES}")
    if mode == 'strict' and not own_segmentation:
        raise ValueError(f"--truth-tripwire strict needs an environment that uses "
                         f"the own segmentation: {type(env).__name__} opts out, so its "
                         f"perception image is the simulator's id mask")
    disarm()
    MODE = mode
    _counts.clear()
    _sites.clear()
    _unlisted.clear()
    if mode == 'off':
        return
    _env = env
    _client = env.client_id
    _fixed_at = -1
    _own = bool(own_segmentation)
    for name in _READS:
        _orig[name] = getattr(p, name)
    for name in _READS:
        setattr(p, name, _wrapped(name))
    _guard_records()
    _armed = True


def disarm() -> None:
    """PyBullet and ObjectInfo as they were.  The counts stay for summary()."""
    global _armed, _env, _client
    for name, orig in _orig.items():
        setattr(p, name, orig)
    _orig.clear()
    if _record_was:
        from world.boxel_types import ObjectInfo
        for field, was in _record_was.items():
            if was is None:
                delattr(ObjectInfo, field)
            else:
                setattr(ObjectInfo, field, was)
        _record_was.clear()
    _armed = False
    _env = None
    _client = None


def summary(sites: Optional[bool] = None) -> dict:
    """For the run record: the mode, the declared truth reads per label, the
    open ones (known truth reads still in the method), the unlisted reads
    and where they came from.  ``sites`` (or the environment variable
    SB_TRUTH_SITES=1) adds the declared reads per place."""
    if MODE == 'off':
        return {'mode': 'off'}
    if sites is None:
        sites = os.environ.get('SB_TRUTH_SITES') == '1'
    out = {'mode': MODE,
           'declared': {k: n for k, n in sorted(_counts.items()) if k not in OPEN},
           'open': {k: n for k, n in sorted(_counts.items()) if k in OPEN},
           'unlisted': int(sum(_unlisted.values())),
           'unlisted_sites': [f"{what} from {path}:{line} in {owner} x{n}"
                              for (what, path, line, owner), n in sorted(_unlisted.items())][:40]}
    if sites:
        out['declared_sites'] = {f"{label}: {what} in {path} {owner}": n
                                 for (label, what, path, owner), n in sorted(_sites.items())}
    return out
