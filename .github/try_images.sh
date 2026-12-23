#!/usr/bin/env bash
# Sends the pretend robot to a place through the started containers, fails if it does not get there

# Usage from the root of the repo, on a database without users and robots:
#   docker compose up -d --build --wait && bash .github/try_images.sh

set -euo pipefail

backend=http://localhost:8000
dashboard=http://localhost:5173
robot=inspector-pretend-robot
email=ci@example.com
password=$(openssl rand -hex 16)

# curl that fails if the answer is a refusal or takes too long
get() {
  curl --silent --show-error --fail-with-body --max-time 20 "$@"
}

# method, path and optional JSON body -> the answer as JSON
# Fails if the backend refuses
call() {
  get --request "$1" "$backend$2" \
    --header "Authorization: Bearer ${token:-}" --header "Content-Type: application/json" \
    ${3:+--data "$3"}
}

# The script of the page has to know the backend, and the backend has to let the page in
script=$(get "$dashboard" | sed -n 's/.*<script[^>]* src="\([^"]*\)".*/\1/p')
if [[ $(get "$dashboard$script") != *"$backend"* ]]; then
  echo "The dashboard does not know the address of the backend" >&2
  exit 1
fi
get --request OPTIONS "$backend/auth/login" --output /dev/null \
  --header "Origin: $dashboard" --header "Access-Control-Request-Method: POST" \
  --header "Access-Control-Request-Headers: content-type"

printf '%s\n%s\n' "$password" "$password" |
  docker compose exec -T backend python manage.py add-user "$email"
key=$(docker compose exec -T backend python manage.py add-robot waffle_1 | sed 's/.*: //')
token=$(call POST /auth/login "{\"email\": \"$email\", \"password\": \"$password\"}" |
  jq --raw-output .access_token)

trap 'docker logs "$robot"; docker rm --force "$robot" > /dev/null' EXIT
ROBOT_KEY=$key docker compose run --detach --no-deps --name "$robot" -e ROBOT_KEY backend \
  python pretend_robot.py --url ws://backend:8000/ws/robot --speed-up 10

task=$(call POST /robots/1/tasks '{"kind": "drive", "x": 4.8, "y": 0.0, "yaw": 0.0}' | jq .id)
state=pending
for _ in $(seq 60); do
  state=$(call GET /robots/1/tasks | jq --raw-output ".[] | select(.id == $task) | .status")
  case $state in
    succeeded) echo "The robot got there"; exit ;;
    failed | cancelled) break ;;
  esac
  sleep 1
done
echo "The task did not succeed, it is $state" >&2
exit 1
