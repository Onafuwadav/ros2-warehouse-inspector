#!/usr/bin/env bash

# Measure every table of the README again, from recording the runs to filling in the tables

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

# How often to look for a node that is starting, with 1 s between
TRIES=120

# What runs now: process ids of the launch files, and of the script that measures
LAUNCHED=()
MEASURING=''
WORK_DIR=$(mktemp -d)

# Last started first, by force after 40 s, though ros2 launch only needs about 10 s for its nodes
stop_launched() {
  local index pid i
  for ((index = ${#LAUNCHED[@]} - 1; index >= 0; index--)); do
    pid=${LAUNCHED[index]}
    kill -INT "$pid" 2>/dev/null || true
    for ((i = 0; i < 40; i++)); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
    # The whole process group, since a launch that is killed leaves its nodes behind
    kill -KILL -- "-$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
  LAUNCHED=()
  rm -f "$WORK_DIR"/*.log
}

# The end of what the robot said, without the name and the folders of this computer
show_logs() {
  local log text
  for log in "$WORK_DIR"/*.log; do
    if [ ! -e "$log" ]; then continue; fi
    text=$(grep -v 'All log files can be found below' "$log" | tail -n 20) || true
    text=${text//"$PWD/"/}
    if [ -n "${HOME:-}" ]; then text=${text//"$HOME"/"~"}; fi
    printf -- '--- end of %s\n%s\n' "$(basename "$log")" "$text"
  done >&2
}

clean_up() {
  local code=$?
  trap '' INT TERM HUP
  if [ -n "$MEASURING" ]; then
    kill -TERM "$MEASURING" 2>/dev/null || true
    wait "$MEASURING" || true
  fi
  # Before the nodes write how they stop. With 130 and 143 someone asked it to end
  case "$code" in
    0 | 130 | 143) ;;
    *) show_logs ;;
  esac
  stop_launched
  rm -rf "$WORK_DIR"
}
trap clean_up EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

# package, launch file and arguments -> started in the background, with its output in a log
start() {
  # Job control gives it a process group of its own
  set -m
  ros2 launch "$@" > "$WORK_DIR/$2.log" 2>&1 &
  LAUNCHED+=($!)
  set +m
}

# a script that records and its arguments -> returns its exit code once it is done
# In the background, because the shell acts on a signal only when nothing runs in front of it
measure() {
  local code=0
  "$@" &
  MEASURING=$!
  wait "$MEASURING" || code=$?
  MEASURING=''
  return "$code"
}

# lap script and its arguments -> returns once it is done
# Exit code 1 means that a lap did not finish, which the results show as well
drive() {
  local code=0
  measure bash "$@" || code=$?
  if [ "$code" -gt 1 ]; then exit "$code"; fi
}

# text and a command -> returns once the command's output has the text in it
# Exits 1 after TRIES
wait_for() {
  local text=$1 i
  shift
  for ((i = 0; i < TRIES; i++)); do
    if [[ "$("$@" 2>&1 || true)" == *"$text"* ]]; then return; fi
    sleep 1
  done
  echo "gave up waiting for '${text}' from: $*" >&2
  exit 1
}

# arguments of navigation.launch.py -> a new simulation, with Nav2 and the inspection nodes running
start_robot() {
  stop_launched
  start inspector_bringup navigation.launch.py headless:=true rviz:=false "$@"
  wait_for 'success=True' timeout 10 ros2 service call \
    /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger
  start inspector_bringup inspection.launch.py
  wait_for /inspect_shelves ros2 action list
  wait_for /blur_injector ros2 node list
}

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
  start inspector_manipulation manipulation.launch.py
  wait_for /move_box ros2 action list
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
if ! ros2 pkg prefix inspector_bringup > /dev/null; then
  echo 'build and source the workspace first' >&2
  exit 1
fi
# Without the daemon, which remembers a simulation for a while after it ended
topics=$(ros2 topic list --no-daemon --spin-time 5)
if grep -qx /clock <<< "$topics"; then
  echo 'a simulation is running already, stop it first' >&2
  exit 1
fi

for step in "${STEPS[@]}"; do
  echo "##### ${step} #####"
  "$step"
  python3 eval/update_readme.py
done
