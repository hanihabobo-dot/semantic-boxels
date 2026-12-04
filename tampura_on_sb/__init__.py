"""Path 5 (dev tracks, BF#68): TAMPURA's planner, find_dice task model and
config, run unchanged on the scenes `run boxels` builds.

The only new code is the glue that puts our world where find_dice builds its
own (sb_scene, box_models, sb_robot, sb_env); every other change to TAMPURA is
a numbered tweak T-n listed in archive/tampura_bridge_plan_2026-10-25/tracks/
reverse/PLAN.md (T-0 is timed_policy: instrumentation only).

TAMPURA is imported from its own installed packages (arm T's venv,
/root/tampura-work/.venv); /root/tampura-work is never edited.
"""
