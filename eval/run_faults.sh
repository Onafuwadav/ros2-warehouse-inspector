#!/usr/bin/env bash

# Record runs in simulation with staged faults, and normal ones, for backend/measure_incidents.py

# Runs: patrol trained deliveries are normal, push wall_in crowd load have a fault
# Writes eval/runs/faults/<run>_<number>/, with the recording and staged.json if there is a fault

# Usage from the repo root, with the workspace sourced and no simulation running:
#   bash eval/run_faults.sh [run ...]
set -euo pipefail

RUNS=("$@")
if [ "${#RUNS[@]}" -eq 0 ]; then
  RUNS=(patrol trained deliveries push wall_in crowd load)
fi
# How often each is recorded
TIMES=3
TRIALS=2
FOLDER=eval/runs/faults

source "$(dirname "$0")/robot.sh"

# folder and arguments of navigation.launch.py -> a new robot, with everything it does recorded
start_recorded() {
  local folder=$1
  shift
  start_robot "$@"
  start inspector_recorder recorder.launch.py "folder:=$folder"
  wait_for /recorder_node ros2 node list
}

patrol() {
  start_recorded "$1"
  measure python3 eval/run_with_fault.py "$1"
}

trained() {
  start_recorded "$1" controller:=policy
  measure python3 eval/run_with_fault.py "$1"
}

deliveries() {
  start_recorded "$1" arm:=true
  start_arm
  measure python3 eval/run_deliveries.py --run-id "recorded_$(date +%Y%m%d-%H%M%S)" \
    --trials "$TRIALS"
  # The recording goes on for 3 s after the run
  sleep 5
}

# The drive to this shelf is the longest one along the aisle
with_fault() {
  start_recorded "$2"
  measure python3 eval/run_with_fault.py "$2" --fault "$1" --shelves shelf_B4
}

for run in "${RUNS[@]}"; do
  case "$run" in
    patrol | trained | deliveries | push | wall_in | crowd | load) ;;
    *) echo "unknown run '${run}'" >&2; exit 1 ;;
  esac
done
check_ready

for run in "${RUNS[@]}"; do
  for ((number = 1; number <= TIMES; number++)); do
    folder="$FOLDER/${run}_${number}"
    echo "##### ${run} ${number} #####"
    rm -rf "${folder:?}"
    mkdir -p "$folder"
    case "$run" in
      patrol | trained | deliveries) "$run" "$folder" ;;
      *) with_fault "$run" "$folder" ;;
    esac
  done
done
