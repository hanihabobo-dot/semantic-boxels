"""The executing camera's label image from the method's own segmentation
(cc_segfix, Hani 10 Dec 2026).

The two renders of the executing world (BoxelTestEnv.detect_objects and
observe_views.wrist_observation) hand their (rgb, depth, sim mask) to
OwnEye.label, which returns the image every consumer downstream reads in
place of the simulator's id mask: the same int image, but its object
labels come from sensing/own_segmentation (clusters, named from the known
object models), never from the simulator's mask.

What this reads besides the image, and why:
  * the robot's pixels: the sim mask's robot id, read for those pixels only
    (the declared implementation of a model based self filter: the robot
    knows its own model and joints);
  * the object models (declared prior, Hani 10 Dec 09:56: the paper
    discloses 3D models of the objects): per object its model color (the
    body's visual shape color) and its model height.  A model's name is
    its body's name, so a named cluster is painted with that body's id;
    which cluster is which model is decided by own_segmentation.associate
    only.  No true pose or position is read;
  * the held object: the body the pads hold (the robot's own pick, a
    contact), and the grasp point from the arm's joints.
A cluster no model's color fits is painted as the robot: something
unidentified blocks the view (counted in stats, 'unnamed').  Slivers under
the pixel minimum join the named cluster they touch (OwnEye._slivers).
"""
from typing import Callable, Dict, Optional, Tuple

import numpy as np
import pybullet as p

from sensing import own_segmentation as own

_STATIC = ("plane", "table", "robot")
# A sliver joins a named cluster within 3 pixels of it (a few pixels of an
# object's outline, far under the 6 pixel detection minimum).
SLIVER_REACH = 3


def uses_own(env) -> bool:
    return own.SEGMENTATION == 'own' and getattr(env, 'OWN_SEGMENTATION', True)


class OwnEye:
    def __init__(self, env):
        self.env = env
        self.memory: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        # Set by the pipeline: the registry's object boxels (the belief) and
        # the held body (from the robot's own pick, a pad contact).
        self.belief_boxes: Optional[Callable[[], Dict[str, tuple]]] = None
        self.held_body: Optional[Callable[[], Optional[int]]] = None
        self.stats = own.RUN_STATS
        self._models: Optional[Dict[str, Tuple[np.ndarray, float]]] = None

    def models(self) -> Dict[str, Tuple[np.ndarray, float]]:
        """The known object models: name -> (color chromaticity, height)."""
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
            self._models = out
        return self._models

    def _grasp_point(self, robot: int) -> np.ndarray:
        """The grasp point from the robot's own joints (forward kinematics)."""
        from acting.robot_utils import robot_model
        return np.asarray(p.getLinkState(
            robot, robot_model().ee_link, computeForwardKinematics=True,
            physicsClientId=self.env.client_id)[0], dtype=float)

    def label(self, rgb, depth_buffer, sim_mask, view, proj) -> np.ndarray:
        env = self.env
        objs = env.objects
        robot = objs['robot'].object_id if 'robot' in objs else -2
        sim_mask = np.asarray(sim_mask)
        self_mask = sim_mask == robot          # self filter (see docstring)
        self.stats['images'] += 1
        S = own.segment(depth_buffer, rgb, view, proj, self_mask,
                        env.table_surface_height, seed=self.stats['images'])
        self.stats['table_fitted'] += int(S.table_fitted)
        out = np.full(sim_mask.shape, -1, dtype=sim_mask.dtype)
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
        held_id = self.held_body() if self.held_body is not None else None
        held_name = None
        if held_id is not None:
            held_name = next((n for n, i in objs.items() if i.object_id == held_id), None)
        grasp = (self._grasp_point(robot)
                 if held_name is not None and robot >= 0 else None)
        boxes: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        named = np.zeros(sim_mask.shape, dtype=bool)
        for c, name, rule in own.associate(S.clusters, self.models(), known,
                                           held_name, grasp, S.table_z):
            self.stats[rule] += 1
            rest[c.rows, c.cols] = False
            if name is None or name not in objs:
                # No model has its color: unidentified, it blocks the view.
                out[c.rows, c.cols] = robot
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
        self._slivers(out, named, rest, objs, S.points)
        return out

    def _slivers(self, out, named, rest, objs, P) -> None:
        """Above-table pixels in no kept cluster (components under the pixel
        minimum) take the label of a named cluster pixel they touch whose 3D
        point is within own.JOIN_DIST (growing SLIVER_REACH pixels); the
        others count as table.  Painted as the robot, they made the arm
        check refuse views of whole objects; joined by image adjacency
        alone, pixels of a farther surface stretched an object's box (both
        on instance 33917 of the pilot)."""
        self.stats['sliver_px'] += int(rest.sum())
        for _ in range(SLIVER_REACH):
            if not rest.any():
                break
            for dr, dc in ((0, 1), (0, -1), (1, 0), (-1, 0)):
                src = np.roll(named, (dr, dc), axis=(0, 1))
                lab = np.roll(out, (dr, dc), axis=(0, 1))
                near = np.linalg.norm(P - np.roll(P, (dr, dc), axis=(0, 1)), axis=-1) < own.JOIN_DIST
                take = rest & src & near
                if dr == 1:
                    take[0, :] = False
                elif dr == -1:
                    take[-1, :] = False
                elif dc == 1:
                    take[:, 0] = False
                else:
                    take[:, -1] = False
                out[take] = lab[take]
                named |= take
                rest &= ~take
        if rest.any() and 'table' in objs:
            out[rest] = objs['table'].object_id


def eye_of(env) -> OwnEye:
    eye = getattr(env, '_own_eye', None)
    if eye is None:
        eye = OwnEye(env)
        env._own_eye = eye
    return eye


def perceive(env, rgb, depth_buffer, sim_mask, view, proj, near, far):
    """(depth_buffer, mask) as the perception consumers take them: depth
    noise applied if switched on, and the own label image in place of the
    simulator's mask unless the oracle is switched on."""
    buf = own.add_depth_noise(depth_buffer, near, far)
    if not uses_own(env):
        return buf, np.asarray(sim_mask)
    return buf, eye_of(env).label(rgb, buf, sim_mask, view, proj)
