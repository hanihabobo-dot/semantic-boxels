"""The world-state test and the episode record of arm T on our env (PLAN
section 6).

Held(T): T is the one body both finger pads grip, read in the executing world
at the end of the episode.  SB's own verifier does that with contact forces
(test_full_pipeline._verify_holding: both pads in contact, summed normal force
>= 0.5 N, the held body is the target).  TAMPURA's executor is kinematic
(pick_execute attaches the object to the tool, no stepSimulation), so there is
no contact force to read; the same question is asked geometrically: the
executor's grasp is on T and both finger links are within PAD_TOLERANCE of T.
The difference in mechanism is declared in the plan, not hidden here.

TAMPURA's own reward (rewards[-1] == 1.0, read in the belief: holding(die) and
at-home as shipped, holding(die) alone under sb_goal held) is recorded beside
it, and so is Held(T) with the arm at their home configuration, read in the
world with their own tolerance.
"""
import numpy as np

import tampura_environments.panda_utils.pb_utils as pbu
from tampura_environments.panda_utils.robot import ARM_GROUP, DEFAULT_ARM_POS

FINGER_LINKS = ('panda_leftfinger', 'panda_rightfinger')
PAD_TOLERANCE = 0.005     # m; a closed kinematic grasp leaves up to ~3 mm


def world_hold(env, tol: float = PAD_TOLERANCE):
    """(held, detail) for env.target_body in env.world, after the rollout."""
    world, state = env.world, env.state
    client, robot = world.client, world.robot
    detail = {'tolerance_m': tol}
    grasp = state.grasp
    if grasp is None:
        detail['reason'] = 'the executor holds nothing'
        return False, detail
    detail['grasp_body'] = int(grasp.body)
    if int(grasp.body) != int(env.target_body):
        detail['reason'] = 'the executor holds another body'
        return False, detail
    for name in FINGER_LINKS:
        link = pbu.link_from_name(robot.body, name, client=client)
        pts = client.getClosestPoints(bodyA=robot.body, bodyB=int(env.target_body),
                                      distance=10 * tol, linkIndexA=link, linkIndexB=-1)
        dist = min((c[8] for c in pts), default=None)
        detail[name + '_m'] = None if dist is None else round(float(dist), 5)
        if dist is None or dist > tol:
            detail['reason'] = f'{name} is not at the target'
            return False, detail
    return True, detail


def arm_at_home(env) -> bool:
    """Their at-home test (find_dice/env.py:318-321) on the world's readback."""
    world = env.world
    q = pbu.get_joint_positions(
        world.robot, world.robot.get_group_joints(ARM_GROUP, client=world.client),
        client=world.client)
    return bool(np.allclose(q, DEFAULT_ARM_POS, rtol=1e-4, atol=1e-4))


def look_log(env, history):
    """One entry per look action of the rollout: the objects its image showed
    (by scene name) and whether T was one of them.  Read from the observations
    TAMPURA's own rollout stored (history.observations[i] belongs to
    history.actions[i]); nothing is rendered or computed in the world."""
    names = {sym: env.sb_scene.objects[i].name for i, sym in enumerate(env.sim_world.objects)}
    target = names.get(env.target_symbol)
    log = []
    for step, (action, obs) in enumerate(zip(history.actions, history.observations)):
        if action is None or getattr(action, 'name', None) != 'look':
            continue
        seen = sorted(names[s] for s in (getattr(obs, 'poses', None) or {}) if s in names)
        log.append({'step': step, 'action': str(action), 'seen': seen,
                    'target_seen': target in seen})
    return log


def episode_record(env, history, spans, wall_s, max_steps):
    """One JSON-able record of the finished rollout."""
    rewards = [float(r) for r in history.rewards]
    actions = [a for a in history.actions if a is not None]
    names = [getattr(a, 'name', str(a)) for a in actions]
    executed = [n for n in names if n != 'no-op']
    hit = next((i for i, r in enumerate(rewards) if r == 1.0), None)
    held, detail = world_hold(env)
    home = arm_at_home(env)
    loop_s = float(history.time_deltas[-1]) if history.time_deltas else None
    planning_s = float(sum(s['get_action_s'] for s in spans))
    # rewards[i] is read before step i, so a first reward at index i was reached
    # by steps 0 to i-1: the loop time after step i-1 and the planning of those
    # steps.  (The rollout runs all its steps; past the goal each one is a no-op.)
    loop_hit = planning_hit = None
    if hit is not None:
        deltas = list(history.time_deltas)
        loop_hit = 0.0 if hit == 0 else (float(deltas[hit - 1]) if len(deltas) >= hit else None)
        planning_hit = float(sum(s['get_action_s'] for s in spans if s['step'] < hit))
    return {
        'tampura_reward': bool(rewards and rewards[-1] == 1.0),
        'rewards': rewards,
        'world_held': held,
        'world_held_detail': detail,
        'arm_at_home_world': home,
        'world_held_and_home': bool(held and home),
        'actions': [str(a) for a in actions],
        'looks': look_log(env, history),
        'n_actions_executed': len(executed),
        't_first_reward': hit,
        'loop_s_at_first_reward': None if loop_hit is None else round(loop_hit, 3),
        'planning_s_at_first_reward': None if planning_hit is None else round(planning_hit, 3),
        'max_steps': int(max_steps),
        'loop_s': loop_s,
        'planning_s': round(planning_s, 3),
        'spans': spans,
        'wall_s_in_process': round(float(wall_s), 3),
    }
