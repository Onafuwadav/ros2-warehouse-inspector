#!/usr/bin/env bash

# Measure how the robot drives, sees and moves boxes again, and fill in those tables of the README

# Steps: patrols focus localisation controllers deliveries
# Each can be run on its own and only touches its own tables, all of them take most of a day
# Starts every simulation it needs without windows, and stops at the first step that fails

# Usage from the repo root, with the workspace sourced and no simulation running:
#   bash eval/run_all.sh [step ...]
set -euo pipefail

STEPS=("$@")
if [ "${#STEPS[@]}" -eq 0 ]; then
  STEPS=(patrols focus localisation controllers deliveries)
fi

# The last commit before the EKF and the tuned AMCL
UNTUNED_COMMIT=987c0bb
PARAMS=ros2_ws/src/inspector_bringup/config/nav2_params.yaml
MODELS=ros2_ws/src/inspector_learning/models

source "$(dirname "$0")/robot.sh"

patrols() {
  start_robot
  drive eval/run_blur_sweep.sh 10 0
  drive eval/run_blur_sweep.sh 2 2 4 6 8
  python3 eval/nav_success.py blur0 --runs 10
  python3 eval/detection_rate.py
  python3 eval/perception_latency.py --runs 10 --prefix blur0_
}

# Moves the robot itself, so nothing else may drive
focus() {
  stop_launched
  start inspector_bringup warehouse.launch.py headless:=true
  # The topic is there before the robot is, so wait for an image
  wait_for stamp timeout 10 ros2 topic echo --once --field header /inspection_camera/image_raw
  measure python3 eval/capture_frames.py
  python3 eval/focus_vs_blur.py
}

localisation() {
  git show "${UNTUNED_COMMIT}:${PARAMS}" > "$WORK_DIR/untuned.yaml"
  start_robot camera:=false ekf:=false "params_file:=$WORK_DIR/untuned.yaml"
  drive eval/run_laps.sh 5 untuned_
  start_robot camera:=false ekf:=false
  drive eval/run_laps.sh 5 wheels_
  start_robot camera:=false
  drive eval/run_laps.sh 5 tuned_
  start_robot camera:=false controller:=policy
  drive eval/run_laps.sh 5 network_
  python3 eval/localization_error.py untuned wheels tuned network --runs 5
}

controllers() {
  start_robot camera:=false
  drive eval/run_laps.sh 10 nav2_
  start_robot camera:=false controller:=policy "model:=$MODELS/imitation.onnx"
  drive eval/run_laps.sh 10 imitation_
  start_robot camera:=false controller:=policy
  drive eval/run_laps.sh 10 reinforcement_
  python3 eval/compare_controllers.py nav2 imitation reinforcement --runs 10
}

deliveries() {
  start_robot arm:=true
  start_arm
  # A name that is not taken, delivery_success.py goes by the newest run
  measure python3 eval/run_deliveries.py --run-id "deliveries_$(date +%Y%m%d-%H%M%S)" --trials 30
  python3 eval/delivery_success.py
}

# Checked before the first step, which may take hours
for step in "${STEPS[@]}"; do
  case "$step" in
    patrols | focus | localisation | controllers | deliveries) ;;
    *) echo "unknown step '${step}'" >&2; exit 1 ;;
  esac
  if [ "$step" = localisation ] && ! git cat-file -e "${UNTUNED_COMMIT}:${PARAMS}"; then
    echo "the old settings are in commit ${UNTUNED_COMMIT}, fetch the whole history first" >&2
    exit 1
  fi
done
check_ready

for step in "${STEPS[@]}"; do
  echo "##### ${step} #####"
  "$step"
  python3 eval/update_readme.py
done
