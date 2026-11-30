#!/bin/bash
# Paper jobs 2026-11-19, job D: our arm on Doors states first..last of one size, one process and one
# pipeline-lock hold per state (as doors_batch.sh holds it per LW1 call), rows in OUT/results.jsonl.
#   wsl -e bash doors/sb_batch.sh <size> <first> <last> [out]
set -u
SIZE=${1:?size}; FIRST=${2:?first}; LAST=${3:?last}
W=$(cd "$(dirname "$0")/.." && pwd)
OUT=${4:-/root/lw1-work/runs/sb_doors_p$SIZE}
export PYTHONHASHSEED=0 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=$W:$W/../pddlstream_lib
for k in $(seq "$FIRST" "$LAST"); do
  flock -w 7200 /root/sb_pipeline.lock timeout 900 /root/armO-venvA/bin/python $W/doors/run_doors.py \
    --size "$SIZE" --ids "$k" --out "$OUT" 2>&1 | grep -v 'pybullet build time'
done
echo "done $(date -Is)"
