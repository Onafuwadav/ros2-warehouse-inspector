#!/usr/bin/env bash

# Record N patrol laps as eval/runs/<prefix>01..<prefix>NN, exits 1 if any lap did not finish
# An unfinished lap is kept as eval/runs/unfinished_<name>, where no results script counts it
# Needs sim, Nav2 and inspection nodes already running

# Usage from the repo root:
#   bash eval/run_laps.sh [laps] [prefix]
set -euo pipefail

N=${1:-10}
PREFIX=${2:-lap}
if ! [[ "$N" =~ ^[1-9][0-9]*$ ]]; then
  echo "laps must be a whole number above 0, got '${N}'" >&2
  exit 1
fi

failed=0
for ((lap = 1; lap <= N; lap++)); do
  run_id=$(printf '%s%02d' "$PREFIX" "$lap")
  echo "=== ${run_id} ==="
  python3 eval/record_run.py --run-id "$run_id" &
  REC=$!
  # Give the recorder time to subscribe before the first result
  sleep 3
  if ! kill -0 "$REC" 2>/dev/null; then
    echo "${run_id}: recorder did not start, is the workspace sourced?" >&2
    exit 1
  fi
  finished=1
  # send_goal exits 0 even when the goal is rejected or aborted, so check what it prints as well
  # The time limit (s) ends the wait if mission_node is gone
  reply=$(timeout -s INT 1800 ros2 action send_goal /inspect_shelves inspector_interfaces/action/InspectShelves \
    "{shelves: [], laps: 1}" 2>&1) || true
  if [[ "$reply" != *"Goal finished with status: SUCCEEDED"* ]]; then
    echo "${run_id}: lap did not finish: ${reply}" >&2
    finished=0
  fi
  if ! kill -0 "$REC" 2>/dev/null; then
    echo "${run_id}: recorder stopped during the lap" >&2
    finished=0
  fi
  kill -INT "$REC" 2>/dev/null || true
  for _ in 1 2 3 4 5; do kill -0 "$REC" 2>/dev/null || break; sleep 1; done
  kill -KILL "$REC" 2>/dev/null || true
  wait "$REC" 2>/dev/null || true
  # From an earlier try at the same lap
  rm -rf "eval/runs/unfinished_${run_id}"
  if [ "$finished" -eq 0 ]; then
    failed=1
    mv "eval/runs/${run_id}" "eval/runs/unfinished_${run_id}"
  fi
done
exit "$failed"
