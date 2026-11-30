#!/bin/bash
# Paper jobs 2026-11-19, job D (Doors): LW1 alone (their simulator, their hidden
# states, their domain d.pddl) with FF, as in their sge-scripts/experiment.sh and
# path 4's gw1_batch.sh, on the hidden states first..last of one Doors size.
#
#   wsl -e bash doors/lw1/doors_batch.sh <size 05|07|09|11|13|15|17|19> [first last] [max_time]
#
# One output file per hidden state in /root/lw1-work/runs/doors_p<size>/hNNNN.txt
# and one line per state in summary.txt there.  Unlike gw1_batch.sh, the pipeline
# lock is taken per hidden state (flock around one LW1 call), so a timed eval of
# another job interleaves between states instead of waiting for the whole batch.
# Hidden-state files are hNN.pddl for p05, hNNN.pddl for p07 and hNNNN.pddl above.
set -u
SIZE=${1:?size}; FIRST=${2:-1}; LAST=${3:-25}; MAXT=${4:-10800}
W=/root/lw1-work
B=$W/cp2fsc-and-replanner/benchmarks/lw1/doors
OUT=$W/runs/doors_p$SIZE
mkdir -p "$OUT" "$W/tmp"
echo "start $(date -Is): doors p$SIZE h$FIRST..h$LAST, max time $MAXT s" | tee -a "$OUT/summary.txt"
for k in $(seq "$FIRST" "$LAST"); do
  case $SIZE in 05) h=$(printf "h%02d" "$k");; 07) h=$(printf "h%03d" "$k");; *) h=$(printf "h%04d" "$k");; esac
  [ -f "$B/p$SIZE/broken-hidden/$h.pddl" ] || { echo "$h missing: stopped" | tee -a "$OUT/summary.txt"; break; }
  t0=$(date +%s%N)
  flock -w 7200 /root/sb_pipeline.lock timeout $((MAXT + 60)) $W/cp2fsc-and-replanner/src/lw1 --max-time "$MAXT" \
    --planner-path $W/ff/FF-v2.3 --tmpfile-path $W/tmp \
    --options=lw1:strict \
    "$B/d.pddl" "$B/p$SIZE/p.pddl" "$B/p$SIZE/broken-hidden/$h.pddl" > "$OUT/$h.txt" 2>&1
  rc=$?
  t1=$(date +%s%N)
  echo "$h rc=$rc wall_ms=$(( (t1 - t0) / 1000000 )) $(grep -m1 '^stats:' "$OUT/$h.txt")" | tee -a "$OUT/summary.txt"
done
echo "done $(date -Is)" | tee -a "$OUT/summary.txt"
