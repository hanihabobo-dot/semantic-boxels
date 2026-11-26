"""Plan B, step 4 of the build brief: path A's step-0 probe through the FF
seam.  The probe beside this file is an unchanged copy of path A's
build/step0/probe_step0.py (its SHA-256 is checked first and printed); its two
domain files beside it are unchanged copies too.  This driver binds
PDDLStream's two names to planning/ff_seam.py's stand-ins (value 'ff', the run
folder given: the seam's record ff_calls.jsonl and its first files go there)
through planning.pddlstream_planner._bind_task_search, sends the seam's log
lines to stderr (the line before it waits on FF among them, which shows
whether FF had started when a hard stop comes), and then calls the probe's
main() with the probe's own arguments.  The probe calls
pddlstream.algorithms.meta.solve itself (its :604), so the bound names are on
its path.  Run by run_probe_ff.sh, one case per process.

usage: drive_probe.py <run folder> <form> <solver> <out.jsonl> <case>
"""
import hashlib
import logging
import os
import runpy
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROBE = os.path.join(HERE, 'probe_step0.py')
# The second line of path A's build/step0/expectations_run3.sha256: the
# expectations are pinned to these bytes, so the copy is never edited.
PROBE_SHA256 = '9360122f0d1bcf6bb55e70384fee5017d3543fd16b17319977e30aa50e48e5e2'
TASK_SEARCH = 'ff'


def main():
    if len(sys.argv) != 6:
        sys.exit('usage: drive_probe.py <run folder> <form> <solver> <out.jsonl> <case>')
    run_dir = os.path.abspath(sys.argv[1])
    with open(PROBE, 'rb') as f:
        digest = hashlib.sha256(f.read()).hexdigest()
    print('driver pid %d; probe copy sha256 %s (%s)'
          % (os.getpid(), digest, 'the pinned bytes' if digest == PROBE_SHA256 else 'NOT the pinned bytes'),
          flush=True)
    if digest != PROBE_SHA256:
        sys.exit(2)
    handler = logging.StreamHandler(sys.stderr)
    handler.setFormatter(logging.Formatter('%(asctime)s %(name)s %(levelname)s %(message)s'))
    seam_log = logging.getLogger('planning.ff_seam')
    seam_log.setLevel(logging.INFO)
    seam_log.addHandler(handler)
    os.makedirs(run_dir, exist_ok=True)
    from planning.pddlstream_planner import _bind_task_search
    _bind_task_search(TASK_SEARCH, run_dir)
    from pddlstream.algorithms.scheduling import plan_streams
    from planning import ff_seam
    print('bound: sas_from_instantiated %s, solve_from_task %s; the run folder %s'
          % (ff_seam.bound_value(plan_streams.sas_from_instantiated),
             ff_seam.bound_value(plan_streams.solve_from_task), run_dir), flush=True)
    probe = runpy.run_path(PROBE, run_name='probe_step0')
    sys.argv = [PROBE] + sys.argv[2:]
    probe['main']()


if __name__ == '__main__':
    main()
