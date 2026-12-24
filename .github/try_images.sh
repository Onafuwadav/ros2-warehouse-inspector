#!/usr/bin/env bash
# Fails unless a pretend robot gets to a place and a model answers, both in the started containers

# Usage from the root of the repo, on a database without users and robots, and with the address and
# name of a model for Docker in backend/.env:
#   docker compose --profile assistant up -d --build --wait && bash .github/try_images.sh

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

# path of a list, id in it, number of tries -> once the item has ended, with its status in $state
wait_for_end() {
  state=pending
  for _ in $(seq "$3"); do
    state=$(call GET "$1" | jq --raw-output ".[] | select(.id == $2) | .status")
    case $state in pending | sent | waiting | running) sleep 1 ;; *) return ;; esac
  done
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

pull_log=$(mktemp)
trap 'docker logs "$robot"; docker rm --force "$robot" > /dev/null; rm "$pull_log"' EXIT
ROBOT_KEY=$key docker compose run --detach --no-deps --name "$robot" -e ROBOT_KEY backend \
  python pretend_robot.py --url ws://backend:8000/ws/robot --speed-up 10

task=$(call POST /robots/1/tasks '{"kind": "drive", "x": 4.8, "y": 0.0, "yaw": 0.0}' | jq .id)
wait_for_end /robots/1/tasks "$task" 60
if [ "$state" != succeeded ]; then
  echo "The task did not succeed, it is $state" >&2
  exit 1
fi
echo "The robot got there"

model=$(call GET /assistant | jq --raw-output .model)
# Its progress bar would fill the log
docker compose exec -T model ollama pull "$model" 2> "$pull_log" ||
  { cat "$pull_log" >&2; exit 1; }
question=$(call POST /questions '{"text": "Did the last run succeed?"}' | jq .id)
wait_for_end /questions "$question" 300
call GET /questions | jq '.[] | {text, status, detail, answer, doubts, lookups: [.lookups[].tool]}'
# Whether a model this small is right is not the point here
if [ "$state" != answered ]; then
  echo "The question was not answered, it is $state" >&2
  exit 1
fi
