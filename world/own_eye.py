"""The executing camera's label image from the method's own segmentation
(cc_segfix, Hani 10 Dec 2026).

The two renders of the executing world (BoxelTestEnv.detect_objects and
observe_views.wrist_observation) ask PyBullet for no id mask (render_flags)
and hand their (rgb, depth) to OwnEye.label, which returns the image every
consumer downstream reads in place of the simulator's id mask: the same int
image, but its labels come from sensing/own_segmentation (clusters, named
from the known object models) and from the robot's own model, never from
the simulator's mask.  An environment that opts out (OWN_SEGMENTATION
False: the find_dice bridge) renders as it always did and reads the
simulator's mask (perceive).

What this reads besides the image, and why:
  * the robot's pixels: a self filter from the robot's model and its
    joints (robot_pixels): the robot's URDF, loaded as the environment
    loaded it, alone in a DIRECT client of the eye's own (SelfFilterModel), set
    to the executing robot's joint readings and rendered with the same
    camera; a pixel is the robot's where that model is the first surface
    the camera measured;
  * the object models (declared prior, Hani 10 Dec 09:56: the paper
    discloses 3D models of the objects): per object its model color (the
    body's visual shape color), its model height and the diagonal of its
    footprint (from the model's size), and from both the model's twins
    (OwnEye.twins, for the task's setup).  A model's name is its body's name,
    so a named cluster is painted with that body's id; which cluster is
    which model is decided by own_segmentation.associate only.  No true
    pose or position is read;
  * the held object: the name the plan picked for it (the pipeline's
    belief), and the grasp point from the arm's joints.
A cluster no model is given to, and above-table pixels of no kept cluster
that no named cluster takes (OwnEye._slivers), are painted UNIDENTIFIED:
something is there and the method does not know what.  It blocks sight
like any surface; it is not the arm, not an object and not table.  Counted
in stats ('unnamed', 'cut', 'sliver_px').
"""
from contextlib import contextmanager
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
import pybullet as p
import pybullet_data

from sensing import own_segmentation as own

_STATIC = ("plane", "table", "robot")
# A sliver joins a named cluster within 3 pixels of it (a few pixels of an
# object's outline, far under the 6 pixel detection minimum).
SLIVER_REACH = 3
# The label of what the method sees but cannot name.  Body ids are >= 0,
# the image background is -1 and -2 stands for "no robot" below, so -3
# meets no body.
UNIDENTIFIED = -3


def uses_own(env) -> bool:
    """The environment's images are segmented by the method itself, unless
    the environment opts out (OWN_SEGMENTATION False: the find_dice
    bridge)."""
    return bool(getattr(env, 'OWN_SEGMENTATION', True))


def render_flags(env) -> dict:
    """What a render of the executing world adds to its arguments: no id
    mask (ER_NO_SEGMENTATION_MASK) where the own segmentation runs; an
    environment that opts out renders as it always did."""
    return {'flags': p.ER_NO_SEGMENTATION_MASK} if uses_own(env) else {}


def _view_depth(buf: np.ndarray, proj) -> np.ndarray:
    """Depth along the view axis (m) from a depth buffer, with the near and
    far planes read off the projection matrix."""
    m = np.asarray(proj, dtype=float).ravel()
    near, far = m[14] / (m[10] - 1.0), m[14] / (m[10] + 1.0)
    return far * near / (far - (far - near) * np.asarray(buf, dtype=float))


class SelfFilterModel:
    """The robot's own model for the self filter, alone in a DIRECT client
    of the eye's: the URDF the environment loaded for the robot, loaded
    with the same arguments (its base pose among them) as the environment
    recorded them (BoxelTestEnv._urdf_loads), with pybullet_data's search
    path as the environment's clients have it.  Nothing else is in this
    client, so every pixel of its render that hit a surface is the
    model's.  Raises RuntimeError when the environment recorded no load for
    the robot or PyBullet refuses the load (any other error passes on; the
    client is closed on every failure): without the model the arm's pixels
    would be cut into clusters and named as objects."""

    def __init__(self, env):
        self.robot = env.objects['robot'].object_id
        load = getattr(env, '_urdf_loads', {}).get(self.robot)
        if load is None:
            raise RuntimeError(
                f"own segmentation: no robot model for the self filter: the "
                f"environment recorded no URDF load for the robot (body "
                f"{self.robot})")
        args, kwargs = load
        self.client = p.connect(p.DIRECT)
        try:
            p.setAdditionalSearchPath(pybullet_data.getDataPath(),
                                      physicsClientId=self.client)
            self.body = p.loadURDF(*args, **kwargs, physicsClientId=self.client)
        except p.error as exc:
            p.disconnect(self.client)
            raise RuntimeError(
                f"own segmentation: the robot's model did not load for the "
                f"self filter (loadURDF{tuple(args)!r} {kwargs!r}): {exc}") from exc
        except Exception:
            p.disconnect(self.client)
            raise
        self.joints = p.getNumJoints(self.body, physicsClientId=self.client)

    def close(self) -> None:
        p.disconnect(self.client)


def robot_model_of(env) -> Optional[SelfFilterModel]:
    """The environment's robot model (SelfFilterModel), made at the first image
    that needs it and kept on the environment beside its eye until close()
    drops both; None for a world with no robot, whose images hold no arm."""
    if 'robot' not in env.objects:
        return None
    model = getattr(env, '_own_robot_model', None)
    if model is None:
        model = SelfFilterModel(env)
        env._own_robot_model = model
    return model


def robot_pixels(env, depth_buffer, view, proj) -> np.ndarray:
    """The robot's own pixels from its model and its joints, as a real
    robot's self filter finds them: the robot's model (robot_model_of) is
    set to the executing robot's joint readings (proprioception) and
    rendered alone with the same camera; a pixel is the robot's where the
    model shows a surface and the camera measured nothing more than
    own.JOIN_DIST in front of it.  The model's pixels come from its depth
    buffer: no id mask is made, the plan twin and the executing world's
    mask are not read."""
    buf = np.asarray(depth_buffer, dtype=float)
    H, W = buf.shape
    model = robot_model_of(env)
    if model is None:
        return np.zeros((H, W), dtype=bool)
    for j in range(model.joints):
        p.resetJointState(model.body, j, p.getJointState(
            model.robot, j, physicsClientId=env.client_id)[0],
            physicsClientId=model.client)
    _, _, _, dep, _ = p.getCameraImage(
        width=W, height=H, viewMatrix=view, projectionMatrix=proj,
        renderer=p.ER_TINY_RENDERER, flags=p.ER_NO_SEGMENTATION_MASK,
        physicsClientId=model.client)
    dep = np.asarray(dep, dtype=float).reshape(H, W)
    surface = dep < 1.0 - 1e-7
    return surface & (_view_depth(buf, proj) >= _view_depth(dep, proj) - own.JOIN_DIST)


class OwnEye:
    def __init__(self, env):
        self.env = env
        self.memory: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        # Set by the pipeline: the registry's object boxels (the belief) and
        # the held object's name (the name the plan picked; the body the
        # pads touch stays simulator side).
        self.belief_boxes: Optional[Callable[[], Dict[str, tuple]]] = None
        self.held_name: Optional[Callable[[], Optional[str]]] = None
        self.stats = own.RUN_STATS
        self._models: Optional[Dict[str, Tuple[np.ndarray, float]]] = None
        # name -> the diagonal of the model's footprint (set by models()).
        self.reach: Dict[str, float] = {}
        # The last label image, for the page's third picture.
        self.last_label: Optional[np.ndarray] = None

    def models(self) -> Dict[str, Tuple[np.ndarray, float]]:
        """The known object models: name -> (color chromaticity, height);
        each model's footprint diagonal goes to self.reach."""
        if self._models is None:
            out = {}
            for name, info in self.env.objects.items():
                if name in _STATIC:
                    continue
                vis = p.getVisualShapeData(info.object_id,
                                           physicsClientId=self.env.client_id)
                if not vis:
                    continue
                size = getattr(info, 'size', None)
                out[name] = (own.color_chroma(vis[0][7]),
                             float(size[2]) if size is not None else 0.0)
                if size is not None:
                    self.reach[name] = float(np.hypot(size[0], size[1]))
            self._models = out
        return self._models

    def twins(self) -> Dict[str, List[str]]:
        """Per object model, its twins (own_segmentation.twins), from the
        model data models() reads: each model's color and its size."""
        return own.twins({name: (chroma, getattr(self.env.objects[name], 'size', None))
                          for name, (chroma, _height) in self.models().items()})

    def _grasp_point(self, robot: int) -> np.ndarray:
        """The grasp point from the robot's own joints (forward kinematics)."""
        from acting.robot_utils import robot_model
        return np.asarray(p.getLinkState(
            robot, robot_model().ee_link, computeForwardKinematics=True,
            physicsClientId=self.env.client_id)[0], dtype=float)

    def label(self, rgb, depth_buffer, view, proj) -> np.ndarray:
        """The label image of one render, from its color and depth image."""
        env = self.env
        objs = env.objects
        robot = objs['robot'].object_id if 'robot' in objs else -2
        self_mask = robot_pixels(env, depth_buffer, view, proj)
        self.stats['images'] += 1
        S = own.segment(depth_buffer, rgb, view, proj, self_mask,
                        env.table_surface_height, seed=self.stats['images'])
        self.stats['table_fitted'] += int(S.table_fitted)
        out = np.full(self_mask.shape, -1, dtype=np.int32)
        if 'table' in objs:
            out[S.table_mask] = objs['table'].object_id
        if 'plane' in objs:
            out[S.below_mask] = objs['plane'].object_id
        out[self_mask] = robot
        hit = np.asarray(depth_buffer) < 1.0 - 1e-7
        rest = hit & ~self_mask & ~S.table_mask & ~S.below_mask

        known = dict(self.memory)
        if self.belief_boxes is not None:
            known.update(self.belief_boxes())
        held_name = self.held_name() if self.held_name is not None else None
        grasp = (self._grasp_point(robot)
                 if held_name is not None and robot >= 0 else None)
        boxes: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        named = np.zeros(self_mask.shape, dtype=bool)
        for c, name, rule in own.associate(S.clusters, self.models(), known,
                                           held_name, grasp, S.table_z,
                                           self.reach):
            self.stats[rule] += 1
            rest[c.rows, c.cols] = False
            if name is None or name not in objs:
                # No model is given to it: something is there and the
                # method does not know what.
                out[c.rows, c.cols] = UNIDENTIFIED
                continue
            out[c.rows, c.cols] = objs[name].object_id
            named[c.rows, c.cols] = True
            if name in boxes:
                a, b = boxes[name]
                boxes[name] = (np.minimum(a, c.bmin), np.maximum(b, c.bmax))
            else:
                boxes[name] = (c.bmin, c.bmax)
        for name, box in boxes.items():
            if name != held_name:
                self.memory[name] = box
        self._slivers(out, named, rest, S.points)
        self.last_label = out
        return out

    def _slivers(self, out, named, rest, P) -> None:
        """Above-table pixels in no kept cluster (components under the pixel
        minimum) take the label of the nearest named cluster pixel when it
        lies within SLIVER_REACH pixels (4-neighbour steps,
        scipy.ndimage.distance_transform_cdt) and its 3D point within
        own.JOIN_DIST; the others are UNIDENTIFIED.  Not the robot's id
        (the arm check would refuse views of whole objects), not joined by
        image adjacency alone (pixels of a farther surface would stretch an
        object's box), not table (a sense would read through them)."""
        self.stats['sliver_px'] += int(rest.sum())
        if not rest.any():
            return
        out[rest] = UNIDENTIFIED
        if not named.any():
            return
        from scipy.ndimage import distance_transform_cdt
        dist, (ir, ic) = distance_transform_cdt(~named, metric='taxicab',
                                                return_indices=True)
        take = (rest & (dist <= SLIVER_REACH)
                & (np.linalg.norm(P - P[ir, ic], axis=-1) < own.JOIN_DIST))
        out[take] = out[ir[take], ic[take]]


def eye_of(env) -> OwnEye:
    eye = getattr(env, '_own_eye', None)
    if eye is None:
        eye = OwnEye(env)
        env._own_eye = eye
    return eye


def close(env) -> None:
    """Drop the environment's eye and close its robot model's client
    (BoxelTestEnv.close and reset): the next image builds both again from
    what the environment then holds."""
    model = getattr(env, '_own_robot_model', None)
    env._own_robot_model = None
    env._own_eye = None
    if model is not None:
        model.close()


def twin_refusal(subject: str, twins: Dict[str, List[str]]) -> str:
    """The one line a task refused at setup for twins prints
    (test_full_pipeline.choose_target_and_goal): ``subject`` says which
    objects, ``twins`` names each one's twins."""
    pairs = '; '.join(f"{n}: {', '.join(t)}" for n, t in sorted(twins.items()))
    return (f"  REFUSED at setup: {subject} has a twin ({pairs}): the same "
            f"colour and every side within {own.JOIN_DIST * 100:g} cm, so the "
            f"segmentation cannot tell them apart.")


def last_label(env, height: int, width: int) -> np.ndarray:
    """The eye's last label image (an empty one before the first image or
    when the size differs): the page's third picture between images."""
    out = getattr(getattr(env, '_own_eye', None), 'last_label', None)
    if out is None or out.shape != (height, width):
        return np.full((height, width), -1, dtype=np.int32)
    return out


def perceive(env, rgb, depth_buffer, mask_slot, view, proj, near, far):
    """(depth_buffer, label image) as the perception consumers take them:
    depth noise applied if switched on, and the method's own label image.
    ``mask_slot``: the render's mask slot as getCameraImage returned it,
    read only for an environment that opts out of the own segmentation,
    whose render asked for the mask and whose label image it is (counted,
    so the run record says what its images used).  In own mode the render
    asked for no mask (render_flags) and the slot is not read: PyBullet
    leaves in it what its last masked render held."""
    buf = own.add_depth_noise(depth_buffer, near, far)
    if not uses_own(env):
        own.RUN_STATS['oracle_images'] += 1
        return buf, np.asarray(mask_slot).reshape(buf.shape)
    return buf, eye_of(env).label(rgb, buf, view, proj)


@contextmanager
def no_trace(env):
    """Looks inside it leave the method's perception state as they found it
    (the run log's own look, world_eye.snapshot): a look reads that state as
    the method's next image would, and afterwards, also when a look raises,
    the noise generator's state, the run's counts (own.RUN_STATS, in place;
    the image count gives the next table fit's seed), the eye's memory and
    its last label image are put back, and an eye a look made goes again.
    What a look loads for any image stays: the robot's model (it renders at
    the joints each image sets) and, in an eye that was there, the object
    models (their colors and sizes)."""
    eye = getattr(env, '_own_eye', None)
    kept = None if eye is None else (dict(eye.memory), eye.last_label)
    noise, counts = own._NOISE_RNG.bit_generator.state, dict(own.RUN_STATS)
    try:
        yield
    finally:
        own._NOISE_RNG.bit_generator.state = noise
        own.RUN_STATS.clear()
        own.RUN_STATS.update(counts)
        env._own_eye = eye
        if eye is not None:
            eye.memory, eye.last_label = kept
