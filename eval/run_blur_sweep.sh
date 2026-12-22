#!/usr/bin/env bash

# Record patrol laps at each camera blur level as eval/runs/blur<sigma_px>_<lap>
# Replaces earlier recordings of the same levels, exits 1 if any lap did not finish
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
  reply=$(ros2 param set /blur_injector sigma_px "$(printf '%.2f' "$1")" 2>&1) || true
  if [[ "$reply" != *successful* ]]; then
    echo "could not set blur to $1 px: ${reply}" >&2
    return 1
  fi
}

# Later laps would be blurred without a warning if the sweep stopped halfway
trap 'set_blur 0' EXIT

failed=0
for sigma in "${SIGMAS[@]}"; do
  # 2.0 and 2 are the same level, so they must share a name
  sigma=$(awk -v s="$sigma" 'BEGIN { print s + 0 }')
  set_blur "$sigma"
  rm -rf eval/runs/"blur${sigma}_"*
  bash eval/run_laps.sh "$LAPS" "blur${sigma}_" || failed=1
done
exit "$failed"
