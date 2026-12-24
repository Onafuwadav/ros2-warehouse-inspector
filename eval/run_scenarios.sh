#!/usr/bin/env bash

# Test the robot in simulation: drive each scenario, then hold its results against eval/limits.yaml

# Scenarios: patrol trained blocked astray blurred boxes
# Writes eval/runs/scenarios/<scenario>.json, and .png with the paths of a patrol

# Exits 1 if a scenario breaks a limit, after the others. Stops at one that cannot be driven

# Usage from the repo root, with the workspace sourced and no simulation running:
#   bash eval/run_scenarios.sh [scenario ...]
set -euo pipefail

SCENARIOS=("$@")
if [ "${#SCENARIOS[@]}" -eq 0 ]; then
  SCENARIOS=(patrol trained blocked astray blurred boxes)
fi
RESULTS=eval/runs/scenarios

# Limits only hold for the number of laps and trials that they were set for
LAPS=3
TRIALS=5

# Where the robot really starts while it believes to be at the usual place: x, y (m), yaw (rad)
ASTRAY_STARTS=('-5.7 0.3 0.25' '-6.2 -0.4 -0.25' '-5.6 -0.3 0.3')
# Not even a clear marker is sharp enough with this much, though most can still be read
BLUR_SIGMA_PX=4.0

source "$(dirname "$0")/robot.sh"

# Puts a crate across the aisle between the first two pairs of shelves, higher than the laser
# It is not on the map, and leaves no room to pass
block_aisle() {
  local box='<box><size>0.3 1.6 0.5</size></box>' crate
  crate="<sdf version='1.9'><model name='crate'><static>true</static><link name='link'>
    <collision name='body'><geometry>${box}</geometry></collision>
    <visual name='body'><geometry>${box}</geometry></visual></link></model></sdf>"
  timeout 30 ros2 run ros_gz_sim create -world warehouse -string "$crate" \
    -x -1.9 -y 0 -z 0.25 > "$WORK_DIR/crate.log" 2>&1
  # The command also succeeds when Gazebo then drops the model
  wait_for crate timeout 10 gz model --list
}

patrol() {
  start_robot
  drive eval/run_laps.sh "$LAPS" patrol_
}

trained() {
  start_robot controller:=policy
  drive eval/run_laps.sh "$LAPS" trained_
}

# A new robot for each lap, or it would know of the crate from the lap before
blocked() {
  local lap
  for ((lap = 1; lap <= LAPS; lap++)); do
    start_robot
    block_aisle
    drive eval/run_laps.sh 1 "blocked_${lap}"
  done
}

astray() {
  local lap x y yaw
  for ((lap = 1; lap <= LAPS; lap++)); do
    read -r x y yaw <<< "${ASTRAY_STARTS[lap - 1]}"
    start_robot "x_pose:=$x" "y_pose:=$y" "yaw:=$yaw"
    drive eval/run_laps.sh 1 "astray_${lap}"
  done
}

blurred() {
  INSPECTION_ARGS=("blur_sigma_px:=$BLUR_SIGMA_PX")
  start_robot
  # shellcheck disable=SC2034
  INSPECTION_ARGS=()
  drive eval/run_laps.sh "$LAPS" blurred_
}

boxes() {
  start_robot arm:=true
  start_arm
  # A name that is not taken, judge_scenario.py goes by the newest run
  measure python3 eval/run_deliveries.py --run-id "boxes_$(date +%Y%m%d-%H%M%S)" \
    --trials "$TRIALS"
}

for scenario in "${SCENARIOS[@]}"; do
  case "$scenario" in
    patrol | trained | blocked | astray | blurred | boxes) ;;
    *) echo "unknown scenario '${scenario}'" >&2; exit 1 ;;
  esac
done
check_ready
# A typing error there should not only show once everything has been driven
python3 eval/limits.py

# Results of an earlier test must not stand in for a scenario that cannot be driven now
for scenario in "${SCENARIOS[@]}"; do
  rm -f "${RESULTS:?}/${scenario:?}.json" "${RESULTS:?}/${scenario:?}.png"
done

broken=0
for scenario in "${SCENARIOS[@]}"; do
  echo "##### ${scenario} #####"
  NAV2_RESTARTS=0
  "$scenario"
  code=0
  python3 eval/judge_scenario.py "$scenario" --restarts "$NAV2_RESTARTS" || code=$?
  case "$code" in
    0) ;;
    3) broken=1 ;;
    *) exit "$code" ;;
  esac
done
exit "$broken"
