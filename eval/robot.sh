# Starts and stops the simulated robot for run_all.sh and run_scenarios.sh, which source this file

# shellcheck shell=bash

# Sourcing it sets the traps that stop everything when the script ends, for whatever reason
# Needs set -euo pipefail, and the repo root as the working folder

# How often to look for a node that is starting, with 1 s between
TRIES=120
# The same for Nav2, where a try takes up to 10 s until its first nodes are up, then about 2 s
NAV2_TRIES=60
# Sometimes Nav2 stops halfway while it starts, and never goes on
NAV2_STARTS=3
NAV2_RESTARTS=0

# What runs now: process ids of the launch files, and of the script that measures
LAUNCHED=()
MEASURING=''
WORK_DIR=$(mktemp -d)
# Arguments of inspection.launch.py for start_robot
INSPECTION_ARGS=()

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

# text and a command -> returns once the command's output has the text in it, or 1 after TRIES
wait_for() {
  local text=$1 i
  shift
  for ((i = 0; i < TRIES; i++)); do
    if [[ "$("$@" 2>&1 || true)" == *"$text"* ]]; then return; fi
    sleep 1
  done
  echo "gave up waiting for '${text}' from: $*" >&2
  return 1
}

# arguments of navigation.launch.py -> a new simulation with Nav2 running
# Counts the starts after the first in NAV2_RESTARTS, returns 1 if none of NAV2_STARTS worked
start_navigation() {
  local i
  for ((i = 0; i < NAV2_STARTS; i++)); do
    if [ "$i" -gt 0 ]; then
      echo 'Nav2 did not start, so the simulation starts again' >&2
      show_logs
      NAV2_RESTARTS=$((NAV2_RESTARTS + 1))
    fi
    stop_launched
    start inspector_bringup navigation.launch.py headless:=true rviz:=false "$@"
    if TRIES=$NAV2_TRIES wait_for 'success=True' timeout 10 ros2 service call \
      /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger; then return; fi
  done
  return 1
}

# arguments of navigation.launch.py -> a new simulation, with Nav2 and the inspection nodes running
start_robot() {
  start_navigation "$@"
  start inspector_bringup inspection.launch.py "${INSPECTION_ARGS[@]}"
  wait_for /inspect_shelves ros2 action list
  wait_for /blur_injector ros2 node list
}

# After start_robot arm:=true -> the arm's nodes running, returns 1 if they do not start
start_arm() {
  start inspector_manipulation manipulation.launch.py
  wait_for /move_box ros2 action list
  # Offered last, once the arm is ready. A list also has it when a node only waits for it
  wait_for /pick_place_node ros2 action info /fold_arm
}

# Exits 1 unless the workspace is sourced and no simulation is running
check_ready() {
  local topics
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
}
