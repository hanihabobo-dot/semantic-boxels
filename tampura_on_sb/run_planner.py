"""Arm T on our env: TAMPURA's run_planner.py (tampura_environments/
run_planner.py), its parser and its main copied line for line, plus what the
glue needs and nothing in TAMPURA's behaviour:

  * one import that registers the env `find_dice_sb` (tampura_on_sb.sb_env);
  * our flags --sb-seed --sb-occluders --sb-target --sb-cache and the set-up
    switches (--sb-setup, or one by one --sb-camera --sb-hide-from --sb-start
    --sb-floor --sb-goal --sb-grasps; sb_env has what each does), which reach
    the env through the config dict (load_config updates the file's config
    with every flag given);
  * T-0, instrumentation only: policy.get_action is wrapped on the instance
    with a timer (spans to get_action_spans.jsonl); the planner is
    tampura_policy as the config says, rollout inherited unchanged;
  * after the rollout, tampura_on_sb_episode.json (score.py: TAMPURA's reward,
    Held(T) in the world, steps, planning and loop time, the scene).

The name is run_planner.py on purpose: tools/run_procs.sh's pattern
(`run_planner\\.py`) then lists the process for `run ps` and the busy refusal
of run.ps1, without a change to that shared tool.

Run it from a clean working directory (TAMPURA writes temp/ relative to the
cwd), in arm T's venv with its bin on PATH (SymK shells out to a bare python):

  PYTHONPATH=<sb checkout> /root/tampura-work/.venv/bin/python \\
    <sb checkout>/tampura_on_sb/run_planner.py \\
    --config /root/tampura-work/tampura_environments/env_configs/find_dice.yml \\
    --task find_dice_sb --global-seed N --sb-seed N --save-dir DIR

The comparison on our table (C2) adds `--sb-setup c2 --sb-target <the object
our own run named>`.
"""
from __future__ import annotations

import argparse
import json
import logging
import os
import pickle
import random
import time
import traceback

import numpy as np
import tampura
from tampura.config import config as tconfig

import tampura_environments

from tampura_on_sb import sb_env  # registers find_dice_sb
from tampura_on_sb import score


def create_parser():

    save_dir = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "runs",
        "run_{}".format(str(time.time())),
    )
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", help="The config file to load from")
    parser.add_argument("--task", type=str),
    parser.add_argument("--planner", type=str)
    parser.add_argument(
        "--global-seed",
        help="The global rng seed set once before planner execution",
        type=int,
    )
    parser.add_argument(
        "--vis",
        help="A flag enabling visualization of the pybullet execution",
        type=bool,
    )
    parser.add_argument(
        "--vis-graph",
        help="A flag enabling visualization of the learned transition graphs",
        type=bool,
    )
    parser.add_argument(
        "--print-options",
        help="Specifies what to print at each step of execution",
    )

    parser.add_argument("--save-dir", help="File to load from", default=save_dir)
    parser.add_argument("--max-steps", help="Maximum number of steps allowed", type=int)

    parser.add_argument(
        "--batch-size",
        help="Number of samples from effect model before replanning.",
        type=int,
    )
    parser.add_argument(
        "--num-skeletons",
        help="Number of symbolic skeletons to extract from symk",
        type=int,
    )
    parser.add_argument(
        "--flat-sample",
        help="Sample all continuous controller input params once at the beginning.",
        type=bool,
    )
    parser.add_argument("--flat-width", help="Width when flat sampling", type=int)
    parser.add_argument(
        "--pwa", help="Progressive widening alpha parameter", type=float
    )
    parser.add_argument("--pwk", help="Progressive widening k parameter", type=float)
    parser.add_argument("--gamma", help="POMDP decay parameter", type=float)
    parser.add_argument(
        "--envelope-threshold",
        help="Number of samples from effect model before replanning.",
        type=float,
    )
    parser.add_argument(
        "--num-samples", help="Maximum number of steps allowed", type=int
    )
    parser.add_argument(
        "--learning-strategy",
        choices=["bayes_optimistic", "monte_carlo", "mdp_guided", "none"],
    )
    parser.add_argument(
        "--decision-strategy", choices=["prob", "wao", "ao", "mlo", "none"]
    )

    parser.add_argument("--symk-selection", choices=["unordered", "top_k"])

    parser.add_argument("--symk-direction", choices=["fw", "bw", "bd"])
    parser.add_argument("--symk-simple", type=bool)
    parser.add_argument("--from-scratch", type=bool)

    parser.add_argument(
        "--load",
        help="Location of the save folder to load from when visualizing",
    )
    # ---- ours (the glue); none of them is a TAMPURA setting ----
    parser.add_argument("--sb-seed", type=int,
                        help="the seed of `run boxels -Seed N`'s scene")
    parser.add_argument("--sb-occluders", default="1-4",
                        help="`run boxels -Occluders`: a count N or a range LO-HI, drawn "
                             "per seed as our driver draws it (world_scenes.occluder_count)")
    parser.add_argument("--sb-target",
                        help="the goal object (SB's draw for this seed); default: "
                             "the scene's only hidden target")
    parser.add_argument("--sb-cache",
                        help="where the box meshes and grasp library are written "
                             "(default <save-dir>/models)")
    # The set-up switches.  None when not given: sb_env.resolve_setup then takes
    # the named set-up's value, else the switch's default (the first choice).
    parser.add_argument("--sb-setup", choices=sorted(sb_env.SETUPS),
                        help="a named set-up that fixes all six switches below: c2 = Hani's "
                             "picks for the comparison on our table (hand camera, scene hidden "
                             "from the arm camera, our start pose, clipped floor, reward = "
                             "target held, 28 grasps); a switch that contradicts it is refused")
    parser.add_argument("--sb-camera", choices=["fixed", "hand", "hand_looks"],
                        help="fixed (default): every image from our env's own camera; "
                             "hand: TAMPURA's own hand camera for every image, as find_dice "
                             "runs (Hani's pick D2 a for the comparison on our table); "
                             "hand_looks: a variant, our camera at the "
                             "home conf and the hand camera at every other conf")
    parser.add_argument("--sb-hide-from", choices=["fixed", "arm"],
                        help="the scene family (`run boxels --hide-from`): fixed (default) "
                             "hides each hidden target from our env's own camera; arm hides it "
                             "from the arm camera's start view, as our own runs do")
    parser.add_argument("--sb-start", choices=["home", "ours"],
                        help="where TAMPURA's arm starts: home (default) its home conf; ours "
                             "the start joints of our arm on our table (needs --sb-hide-from arm)")
    parser.add_argument("--sb-floor", choices=["table", "clip"],
                        help="find_dice's floor (belief grid, placements): table (default) our "
                             "whole table top; clip its part inside their own table's outline")
    parser.add_argument("--sb-goal", choices=["shipped", "held"],
                        help="the reward: shipped (default) target held and arm at home; held "
                             "the target held alone")
    parser.add_argument("--sb-grasps", choices=["top", "tilted"],
                        help="saved grasps per box: top (default) four from above; tilted 28")
    return parser


def time_get_action(policy, span_log):
    """T-0: time policy.get_action on the instance; nothing else changes."""
    original = policy.get_action
    state = {'step': 0}
    spans = []

    def timed(belief, store):
        t0 = time.perf_counter()
        out = original(belief, store)
        span = time.perf_counter() - t0
        rec = {'step': state['step'], 'get_action_s': span, 'action': str(out[0])}
        spans.append(rec)
        with open(span_log, 'a') as f:
            f.write(json.dumps(rec) + '\n')
        state['step'] += 1
        return out

    policy.get_action = timed
    return spans


if __name__ == "__main__":
    t_start = time.perf_counter()
    parser = create_parser()
    arg_dict = {k: v for k, v in vars(parser.parse_args()).items() if v is not None}
    config = tconfig.load_config(config_file=arg_dict["config"], arg_dict=arg_dict)
    if not config.get("sb_cache"):
        config["sb_cache"] = os.path.join(config["save_dir"], "models")

    execution_data = None
    if "load" in config and config["load"] is not None:
        # TAMPURA's own replay branch, copied unchanged: it unpickles the one
        # RolloutHistory in a run folder the caller names (an earlier run of
        # ours), the same trust as their driver.  No batch of ours passes --load.
        pkl_files = [
            os.path.join(root, file)
            for root, _, files in os.walk(config["load"])
            for file in files
            if file.endswith(".pkl")
        ]
        assert len(pkl_files) == 1
        with open(pkl_files[0], "rb") as f:
            execution_data = pickle.load(f)
        new_config = execution_data.config
        new_config["planner"] = config["planner"]
        new_config["vis"] = config["vis"]
        new_config["save_dir"] = "{}_replay_{}".format(
            config["save_dir"], str(time.time())
        )
        config = new_config

    random.seed(config["global_seed"])
    np.random.seed(config["global_seed"])

    tconfig.setup_logger(config["save_dir"], log_level=logging.INFO)

    record_path = os.path.join(config["save_dir"], "tampura_on_sb_episode.json")
    record = {'seed': config.get('sb_seed'), 'global_seed': config["global_seed"],
              'task': config["task"], 'planner': config["planner"],
              'max_steps': config.get("max_steps")}
    env = None
    try:
        # the six switches, resolved before the env is built (a contradiction
        # of the named set-up ends the run here, with its record)
        record['setup'] = dict(sb_env.resolve_setup(config), sb_setup=config.get('sb_setup'))
        record['camera'] = config['sb_camera']
        env = tconfig.get_env(config["task"])(config=config)
        b0, store = env.initialize()
        record['scene'] = env.sb_info
        if execution_data is not None:
            store = execution_data.stores[-1]

        policy = tconfig.get_planner(config["planner"])(
            config, env.problem_spec, execution_data=execution_data
        )
        spans = time_get_action(
            policy, os.path.join(config["save_dir"], "get_action_spans.jsonl"))
        # what ran in this process before TAMPURA's loop: the config, our scene read in a
        # throwaway client, the two worlds, the first image and belief, the planner object
        record['setup_s'] = round(time.perf_counter() - t_start, 3)
        (history, store) = policy.rollout(env, b0, store)
        # the report's picture is always our fixed camera's, whatever the arm's conf
        env.save_view(env.world.robot.fixed_camera.get_image(client=env.world.client),
                      'final_view.png')
        record.update(score.episode_record(
            env, history, spans, time.perf_counter() - t_start, config["max_steps"]))
        record['status'] = 'done'
    except BaseException as e:   # a crash is a record, not a failure of the planner
        record['status'] = 'crashed'
        record['crash'] = ''.join(traceback.format_exception(type(e), e, e.__traceback__))[-4000:]
        raise
    finally:
        record['wall_s_in_process'] = round(time.perf_counter() - t_start, 3)
        with open(record_path, 'w') as f:
            json.dump(record, f, indent=1)
        logging.info("episode record: %s", record_path)
