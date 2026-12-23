#!/usr/bin/env bash

# Record patrol laps at each camera blur level as eval/runs/blur<sigma_px>_<lap>
# Exits 1 if any lap did not finish, and 2 if a lap cannot start or the blur cannot be set
# Replaces earlier laps of the same levels, one by one, so a sweep that stops leaves some of them
# Needs sim, Nav2 and inspection nodes already running

# Usage from the repo root:
#   bash eval/run_blur_sweep.sh [laps per level] [sigma_px ...]
set -euo pipefail
# printf would refuse 2.5 in a locale with decimal commas
export LC_ALL=C

LAPS=${1:-1}
shift || true
SIGMAS=("$@")
if [ "${#SIGMAS[@]}" -eq 0 ]; then
  SIGMAS=(0 2 4 6 8)
fi

# Everything is checked before the first lap, so a bad value cannot waste hours of recording
if ! [[ "$LAPS" =~ ^[1-9][0-9]*$ ]]; then
  echo "laps per level must be a whole number above 0, got '${LAPS}'" >&2
  exit 1
fi
for sigma in "${SIGMAS[@]}"; do
  if ! [[ "$sigma" =~ ^[0-9]+([.][0-9]{1,2})?$ ]] || ! awk -v s="$sigma" 'BEGIN { exit !(s <= 50) }'
  then
    echo "sigma_px must be a number from 0 to 50 with at most 2 decimals, got '${sigma}'" >&2
    exit 1
  fi
done

# ros2 param set exits 0 even when the node refuses the value, so check the reply as well
set_blur() {
  local reply
  # Ctrl+C also ends the ros2 daemon, and a new one needs some seconds to find the node
  for _ in 1 2 3 4 5; do
    reply=$(ros2 param set /blur_injector sigma_px "$(printf '%.2f' "$1")" 2>&1) || true
    if [[ "$reply" != *"Node not found"* ]]; then break; fi
  done
  if [[ "$reply" != *successful* ]]; then
    echo "could not set blur to $1 px: ${reply}" >&2
    return 1
  fi
}

LAPS_SCRIPT=''

# Later laps would be blurred without a warning if the sweep stopped halfway
clean_up() {
  local code=$?
  trap '' INT TERM HUP
  # Cancels the patrol, the robot would drive on without that
  if [ -n "$LAPS_SCRIPT" ]; then
    kill -TERM "$LAPS_SCRIPT" 2>/dev/null || true
    wait "$LAPS_SCRIPT" || true
  fi
  # Left blurred is worse than an unfinished lap, but an exit code above 1 already tells more
  if ! set_blur 0 && [ "$code" -le 1 ]; then exit 2; fi
  exit "$code"
}
trap clean_up EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

failed=0
for sigma in "${SIGMAS[@]}"; do
  # 2.0 and 2 are the same level, so they must share a name
  sigma=$(awk -v s="$sigma" 'BEGIN { print s + 0 }')
  set_blur "$sigma" || exit 2
  # In the background, because the shell acts on a signal only when nothing runs in front of it
  bash eval/run_laps.sh "$LAPS" "blur${sigma}_" &
  LAPS_SCRIPT=$!
  code=0
  wait "$LAPS_SCRIPT" || code=$?
  LAPS_SCRIPT=''
  if [ "$code" -gt 1 ]; then exit "$code"; fi
  if [ "$code" -eq 1 ]; then failed=1; fi
  # An earlier sweep may have driven more laps
  for lap in eval/runs/"blur${sigma}_"*; do
    number=${lap##*_}
    if [[ "$number" =~ ^[0-9]+$ ]] && ((10#$number > LAPS)); then rm -rf "$lap"; fi
  done
done
exit "$failed"
