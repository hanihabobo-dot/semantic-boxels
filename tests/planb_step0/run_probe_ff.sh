#!/bin/bash
# Plan B step 4 of the build brief: ONE case of path A's step-0 probe through
# the FF seam (drive_probe.py beside this script), run as path A's
# build/step0/run_probe.sh runs a call: hash seed 0, nice 10, a hard stop, 8 GB
# of address space at most, one log per call.  Results, logs and the seam's
# run folders go into planb_build/step4/ (ignored by git), never into path A's
# results.jsonl.  The caller takes the pipeline lock where the brief asks for
# it (flock /root/sb_pipeline.lock bash run_probe_ff.sh ...).  After a hard
# stop, what the probe leaves under /root/lw1boxels_step0 is deleted by its
# path (the driver prints its PID first).
# usage: run_probe_ff.sh <hard stop s> <form> <solver> <case>
S=/mnt/c/Users/someone/git/sb-lw1ff
T=$S/tests/planb_step0
O=$S/planb_build/step4
stop=$1; form=$2; solver=$3; case=$4
tag=${form}_${solver}_${case//@/_on_}
LOG=$O/logs/$tag.log
mkdir -p "$O/logs" "$O/runs" || exit 4
if [ -e "$LOG" ] || [ -e "$O/runs/$tag" ]; then
  echo "$tag was run already: a case runs once"
  exit 3
fi
cd /root || exit 4
ulimit -v 8000000
t0=$(date +%s.%N)
TW=/root/tampura-work
PYTHONHASHSEED=0 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=$S:$TW/tampura:$TW/tampura_environments \
  nice -n 10 timeout -k 5 "$stop" \
  /root/armO-venvA/bin/python "$T/drive_probe.py" "$O/runs/$tag" "$form" "$solver" "$O/results.jsonl" "$case" \
  > "$LOG" 2>&1
rc=$?
t1=$(date +%s.%N)
echo "$tag exit=$rc seconds=$(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }')"
if [ $rc -eq 124 ] || [ $rc -eq 137 ]; then
  echo "{\"run\": \"planB-step4\", \"form\": \"$form\", \"solver\": \"$solver\", \"case\": \"$case\", \"killed_by_hard_stop\": true, \"hard_stop_s\": $stop, \"as_expected\": false}" >> "$O/results.jsonl"
  echo "STOPPED at the hard stop of $stop s in case $case"
  pid=$(sed -n 's/^driver pid \([0-9]*\);.*/\1/p' "$LOG" | head -n 1)
  left=/root/lw1boxels_step0/${form}_${solver}_$pid
  if [ -n "$pid" ] && [ -d "$left" ]; then
    du -sk "$left"
    rm -rf -- "$left" && echo "deleted $left"
    rmdir /root/lw1boxels_step0 2>/dev/null && echo "deleted the empty /root/lw1boxels_step0"
  fi
fi
grep -E '^(ok  |DIFF|probe sha256|driver pid|bound:) ' "$LOG"
grep -E 'Plan B: FF search call' "$LOG" | tail -n 1 | cut -c1-200
echo "--- last lines of the log"
tail -n 4 "$LOG" | cut -c1-200
