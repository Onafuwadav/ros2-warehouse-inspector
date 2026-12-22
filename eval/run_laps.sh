#!/usr/bin/env bash

# Record N patrol laps as eval/runs/<prefix>01..<prefix>NN, exits 1 if any lap did not finish
# An unfinished lap is kept as eval/runs/unfinished_<name>, only compare_controllers.py counts it

# Stops with exit code 2 if a lap cannot start, and above 128 on Ctrl+C or a request to end
# Either way the lap it was on leaves nothing behind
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

# Processes and folder of the current lap, and what its client printed
REC=''
CLIENT=''
UNFINISHED=''
REPLY_FILE=$(mktemp)

# process id -> asks it to end like Ctrl+C does, and ends it by force after 5 s
stop() {
  kill -INT "$1" 2>/dev/null || true
  for _ in 1 2 3 4 5; do kill -0 "$1" 2>/dev/null || break; sleep 1; done
  kill -KILL "$1" 2>/dev/null || true
  wait "$1" 2>/dev/null || true
}

# The client goes first, because it cancels the patrol and the robot would drive on without that
clean_up() {
  # A second Ctrl+C would leave the recorder running
  trap '' INT TERM HUP
  if [ -n "$CLIENT" ]; then stop "$CLIENT"; fi
  if [ -n "$REC" ]; then stop "$REC"; fi
  if [ -n "$UNFINISHED" ]; then rm -rf "$UNFINISHED"; fi
  rm -f "$REPLY_FILE"
}
trap clean_up EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

failed=0
for ((lap = 1; lap <= N; lap++)); do
  run_id=$(printf '%s%02d' "$PREFIX" "$lap")
  echo "=== ${run_id} ==="
  UNFINISHED="eval/runs/unfinished_${run_id}"
  rm -rf "$UNFINISHED"
  # Under this name until the end, so a lap that is cut off never counts as finished
  python3 eval/record_run.py --run-id "unfinished_${run_id}" &
  REC=$!
  # Give the recorder time to subscribe before the first result
  sleep 3
  if ! kill -0 "$REC" 2>/dev/null; then
    echo "${run_id}: recorder did not start, is the workspace sourced?" >&2
    exit 2
  fi
  # The time limit (s) ends the wait if mission_node is gone
  # Job control keeps the terminal's Ctrl+C from the client, so it gets only the one from stop
  set -m
  timeout --foreground -s INT 1800 ros2 action send_goal /inspect_shelves \
    inspector_interfaces/action/InspectShelves "{shelves: [], laps: 1}" > "$REPLY_FILE" 2>&1 &
  CLIENT=$!
  set +m
  wait "$CLIENT" || true
  CLIENT=''
  reply=$(< "$REPLY_FILE")
  finished=1
  if ! kill -0 "$REC" 2>/dev/null; then
    echo "${run_id}: recorder stopped during the lap" >&2
    finished=0
  fi
  stop "$REC"
  REC=''
  if [[ "$reply" != *"Goal accepted"* ]]; then
    # Nothing was driven, so an earlier lap with this name stays
    echo "${run_id}: the patrol did not start: ${reply}" >&2
    exit 2
  fi
  rm -rf "eval/runs/${run_id}"
  # send_goal exits 0 even when the patrol is aborted, so check what it prints
  if [[ "$reply" != *"Goal finished with status: SUCCEEDED"* ]]; then
    echo "${run_id}: lap did not finish: ${reply}" >&2
    finished=0
  fi
  if [ "$finished" -eq 1 ]; then
    mv "$UNFINISHED" "eval/runs/${run_id}"
  else
    failed=1
  fi
  UNFINISHED=''
done
exit "$failed"
