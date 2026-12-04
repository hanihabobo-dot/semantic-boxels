"""The TAMPURA planner on our table: its planner, its find_dice task model and
its config, run on the scenes `run boxels` builds.

The code here is the glue that puts our world where find_dice builds its own
(sb_scene, box_models, sb_robot, sb_env), a copy of its driver with a timer
around policy.get_action (run_planner), the record and the world test (score)
and the harness with its tables (batch, memguard, analysis).  Each deviation
from find_dice as shipped is a named switch of sb_env; the set-up `c2` fixes
them to Hani's picks for the comparison on our table (card C2; the picks and
the rules of the comparison are in the project's records, tracks/paper_jobs/
C2_SETUP.md and C2_DECLARATION.md).

TAMPURA is imported from its own installed packages (arm T's venv,
/root/tampura-work/.venv); /root/tampura-work is never edited.
"""
