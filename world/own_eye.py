"""The executing camera's label image from the method's own segmentation
(cc_segfix, Hani 10 Dec 2026).

The two renders of the executing world (BoxelTestEnv.detect_objects and
observe_views.wrist_observation) hand their (rgb, depth, sim mask) to
OwnEye.label, which returns the image every consumer downstream reads in
place of the simulator's id mask: the same int image, but its object
labels come from sensing/own_segmentation (clusters, named by the method's
own rules), never from the simulator.

What is simulator side here, and why it carries no information to the
method:
  * the robot's pixels: the sim mask's robot id, read for those pixels only
    (the declared implementation of a model based self filter: the robot
    knows its model and joints);
  * the binding: execution and the scene look a body up by name (about 67
    sites), so each object the METHOD creates (a cluster no rule names) is
    bound once, at that moment, to the nearest body not bound yet
    (p.getAABB, within BIND_GATE).  Its label is that body's id and name.
    After that the binding is never consulted to decide which cluster is
    which object: the method's rules decide (own_segmentation.associate),
    and a wrong decision stays wrong.  Targets are bound by the task (the
    task names its target; the method recognizes it by color only).
A cluster that no rule names and no free body is near is painted as the
robot: something unidentified blocks the view (counted in stats).
"""
from collections import Counter
from typing import Callable, Dict, Optional, Tuple

import numpy as np
import pybullet as p

from sensing import own_segmentation as own

# A new object binds to a body whose box lies within 5 cm of the cluster's
# box (simulator side; one object side plus the 2 cm association gate).
BIND_GATE = 0.05

_STATIC = ("plane", "table", "robot")


def uses_own(env) -> bool:
    return own.SEGMENTATION == 'own' and getattr(env, 'OWN_SEGMENTATION', True)


class OwnEye:
    def __init__(self, env):
        self.env = env
        self.binding: Dict[str, int] = {}          # simulator side
        self.memory: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        # Set by the pipeline: the registry's object boxels (the belief) and
        # the held body (from the robot's own pick, a pad contact).
        self.belief_boxes: Optional[Callable[[], Dict[str, tuple]]] = None
        self.held_body: Optional[Callable[[], Optional[int]]] = None
        self.stats: Counter = own.RUN_STATS

    # ----- priors ---------------------------------------------------------
    def _target_colors(self) -> Dict[str, np.ndarray]:
        """Declared prior: the robot knows what its target looks like (the
        task's target color)."""
        cfg = getattr(self.env, 'scene_config', None)
        out = {}
        for i, spec in enumerate(getattr(cfg, 'targets', None) or []):
            name = spec.name if spec.name is not None else f"target_{i + 1}"
            if name in self.env.objects:
                out[name] = own.color_chroma(spec.color)
        return out

    def _grasp_point(self, robot: int) -> np.ndarray:
        """The grasp point from the robot's own joints (forward kinematics)."""
        from acting.robot_utils import robot_model
        return np.asarray(p.getLinkState(
            robot, robot_model().ee_link, computeForwardKinematics=True,
            physicsClientId=self.env.client_id)[0], dtype=float)

    # ----- simulator side ---------------------------------------------------
    def _bind_new(self, cmin, cmax, exclude) -> Optional[str]:
        best, best_gap = None, None
        bound = set(self.binding.values())
        for name, info in self.env.objects.items():
            if name in _STATIC or name in exclude or info.object_id in bound:
                continue
            amin, amax = p.getAABB(info.object_id, physicsClientId=self.env.client_id)
            gap = own._box_gap(cmin, cmax, np.asarray(amin), np.asarray(amax))
            if gap <= BIND_GATE and (best_gap is None or gap < best_gap):
                best, best_gap = name, gap
        if best is not None:
            self.binding[best] = self.env.objects[best].object_id
            self.stats['bound'] += 1
        return best

    # ----- the label image ------------------------------------------------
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
        # Pixels above the table in no kept cluster (slivers under the
        # pixel minimum): unidentified, they block the view.
        hit = np.asarray(depth_buffer) < 1.0 - 1e-7
        rest = hit & ~self_mask & ~S.table_mask & ~S.below_mask
        out[rest] = robot

        known = dict(self.memory)
        if self.belief_boxes is not None:
            known.update(self.belief_boxes())
        targets = self._target_colors()
        held_id = self.held_body() if self.held_body is not None else None
        held_name = None
        if held_id is not None:
            held_name = next((n for n, b in self.binding.items() if b == held_id), None)
            if held_name is None:      # held but never named: paint its id
                held_name = next((n for n, i in objs.items()
                                  if i.object_id == held_id), None)
        grasp = (self._grasp_point(robot)
                 if held_name is not None and robot >= 0 else None)
        boxes: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        made_now: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        for c, name, rule in own.associate(S.clusters, known, targets,
                                           held_name, grasp):
            if rule == 'new':
                name = next((n for n, (a, b) in made_now.items()
                             if own._box_gap(c.bmin, c.bmax, a, b) <= own.ASSOC_GATE), None)
                if name is None:
                    name = self._bind_new(c.bmin, c.bmax, set(targets))
                    if name is None:
                        self.stats['unnamed'] += 1
                        continue
                    made_now[name] = (c.bmin, c.bmax)
                rule = 'new'
            if rule == 'target' and name not in self.binding:
                self.binding[name] = objs[name].object_id
            bid = self.binding.get(name)
            if bid is None:
                bid = objs[name].object_id if name in objs else None
            if bid is None:
                self.stats['unnamed'] += 1
                continue
            self.stats[rule] += 1
            out[c.rows, c.cols] = bid
            if name in boxes:
                a, b = boxes[name]
                boxes[name] = (np.minimum(a, c.bmin), np.maximum(b, c.bmax))
            else:
                boxes[name] = (c.bmin, c.bmax)
        for name, box in boxes.items():
            if name != held_name:
                self.memory[name] = box
        return out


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
