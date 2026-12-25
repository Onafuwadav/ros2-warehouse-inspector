<div align="center">
  <img src="docs/images/warehouse_overview.png" alt="" width="420" height="auto" />
  <h1>ROS 2 Warehouse Inspector</h1>
  <p>
    Simulated warehouse inspection robot automating inventory audits, built with ROS 2 Jazzy, Nav2 and Gazebo.
  </p>
<p>
  <a href="LICENSE">
    <img src="https://img.shields.io/badge/License-MIT-yellow.svg" alt="License: MIT" />
  </a>
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/ros.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/ros.yml/badge.svg" alt="ROS" />
  </a>
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/backend.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/backend.yml/badge.svg" alt="Backend" />
  </a>
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/dashboard.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/dashboard.yml/badge.svg" alt="Dashboard" />
  </a>
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/docker.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/docker.yml/badge.svg" alt="Docker" />
  </a>
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/simulation.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/simulation.yml/badge.svg" alt="Simulation" />
  </a>
</p>

<h4>
    <a href="https://onafuwadav.github.io/ros2-warehouse-inspector/">Live dashboard demo</a>
  <!-- Demo video
  <span> · </span>
    <a href="docs/images/demo.mp4">Demo video</a>
  -->
</h4>
</div>

## About The Project
Shelf audits done by hand are slow, so they are rare and inventory records drift away from what is on the shelves. This robot audits the shelves on its patrols, checks their markers and reports to a live web dashboard, with a grounded AI assistant for querying inspection data to speed up fault diagnosis

With its robot arm fitted it also gets boxes from the shelves and stocks new ones

Everything runs in simulation, and each number comes from a script in this repo:

<!-- results:summary:start -->
| What was measured | Result |
|---|---|
| Stops at shelves that were reached | 160 of 160 in 10 patrols |
| Markers with a blur of 4 px or more wrongly passed as OK | 0 of 96 |
| Error of the robot's position (RMS) | 1.9 cm, before tuning 7.7 cm |
| Mean time from the first to the last shelf, steered by the trained network | 237.9 s, with Nav2's own controller 374.1 s |
| Boxes that the arm put in the right place | 30 of 30, on average 0.8 cm from their slot |
| Questions answered correctly, with the assistant tuned on the same ones | 23 of 25 with qwen3.5:4b |
| Staged faults found in the recordings | 12 of 12, and 0 incidents in 45.7 minutes without a fault |
<!-- results:summary:end -->

[Results](#results) has the full tables, and how each was measured

<details>
  <summary>System Architecture</summary>

```mermaid
flowchart TB
  subgraph robot["Robot, ROS 2"]
    sim[Gazebo] -->|front camera| per[ArUco, focus]
    sim <-->|laser, wheels, gyro, speed commands| nav[EKF, AMCL, Nav2]
    sim <-->|wrist camera, joints| arm[MoveIt 2, box detection]
    policy[Trained network] <-->|topics| nav
    per -->|topics| mis[Patrols, deliveries]
    mis <-->|actions| nav
    mis <-->|actions| arm
    mis <-->|actions, topics| br[Bridge]
    nav <-->|actions, topics| br
    nav -->|topics| rec[Flight recorder]
    mis -->|topics| rec
    sim -->|cameras, laser| rec
    sim -->|cameras| br
  end
  subgraph server["Server, Docker"]
    api[FastAPI] <-->|SQL| db[(PostgreSQL)]
    api <-->|HTTP| llm[Language model]
  end
  br <-->|WebSocket: reports, tasks| api
  rec -->|MCAP files, import script| db
  ui[React dashboard] <-->|HTTP, WebSocket| api
```

</details>

<details>
  <summary>Design Notes</summary>
  
- Parameter speed limits match real TurtleBot3 Waffle specifications (0.26 m/s, 1.82 rad/s)
- Robot footprint (0.22 m radius) matches the real TurtleBot3 Waffle
- An EKF joins the speed of the wheels with the turning rate of the gyro, because the wheels slip when the robot turns. AMCL then corrects the rest with the laser and the saved map. With `ekf:=false` the odometry comes from the wheels alone, and AMCL still corrects it
- Gazebo's true pose of the robot is recorded for the results only. No part of the robot uses it
- The arm is an OpenMANIPULATOR-X on a raised plate, since from its usual place it cannot reach the 0.4 m high cabinet tops
- Boxes are held by friction between the fingers, not attached to the gripper by the simulator
- Nav2 drives to about 1 m from a shelf, then its docking server steers in by the ArUco marker
- With the arm on, drives may end up to 20 cm from their goal instead of 5 cm, since docking corrects the rest
- A failed grasp is tried again, and a box that does not fit at its destination goes back where it came from
- A trained network can take over the steering from Nav2's local controller. Nav2 still plans the path, checks the goal and handles recoveries
- The network sees the laser scan, the next 1.5 m of the path and the goal. It runs in OpenCV, so the robot needs no machine learning library
- It learned from Nav2's own drives, then from drives where it steered itself while Nav2 showed what it would have done. Two simple rules teach it where Nav2 hesitates: before narrow gaps, and on the last 30 cm to a goal
- That network then learned on by trial and error (PPO), in a fast flat copy of the warehouse made from the Gazebo world file. It is rewarded for getting closer to its goal, and pays for time and for coming close to things. Its position error and the delay of its commands vary from drive to drive, so that what it learns also works in Gazebo
- A rule checks every command of the network against the laser scan. If it would leave less than 4 cm of room around the robot's body, or to where Nav2's collision monitor blocks all motion, the nearest command that keeps clear is used instead, or the one that keeps the most room
- The backend answers each message of the robot once it is stored. After a lost connection the robot can send again what was not answered, and since messages are numbered, one that arrives twice is stored once
- Tasks wait in the database and the robot gets one at a time, so they also survive a restart of the backend. Where to drive is checked against the robot's own saved map
- A bridge node connects the robot to the backend once it knows what the robot is already doing. It watches the robot's actions, so patrols and deliveries that were started on the robot itself are recorded too. Without a connection the robot goes on, and up to 10,000 reports wait to be sent. If there are more, positions are dropped first
- A task that comes while the robot is busy with something started on the robot itself waits until that has ended. If the program that carries out a run crashes, the run is reported as failed within half a minute, and the next task can start
- The live page shows what the robot's front or wrist camera sees. The robot sends small pictures, by default at most 5 a second of each camera, and only while somebody watches. The next one is sent when the last has arrived, so a slow connection gets fewer pictures and the robot's other messages still get through, though a little later. None are stored
- The images hold the backend and the built web page. GitHub starts them together on every change to the backend, dashboard or map, and lets the pretend robot do a task and a small language model answer a question about it, before they are published
- The public demo needs no server. Visitors drive a robot that is simulated in their own browser, or replay runs recorded in Gazebo with the pictures of the robot's cameras. Two patrols come from the flight recorder. In one of them the faults were staged: the robot is pushed back, walled in for a while, and its computer kept busy
- The simulation in the browser is the flat copy of the warehouse that the network was trained in, translated to TypeScript, and the same network steers the robot. Tests compare both versions. It leaves out what Gazebo and the full robot add: wheels that slip, errors in the robot's position, Nav2's recoveries when the robot is stuck, the camera's marker detection and the motions of the arm. A box on board of a cancelled delivery is put straight back in its slot
- The assistant never sees the database. It can ask for eight fixed lookups, in transactions that Postgres itself keeps read only. Each row they find has a number, and the answer names the numbers it is based on
- Every answer is checked before it is shown. Sources that do not exist, and numbers and shelves that were not in what was looked up, send it back to the model once. What is still wrong then is marked on the page. The check takes numbers from the question as known, does not read numbers in words, and cannot tell whether right numbers were put together in a wrong way. If there is no such shelf, the model is told which there are, so all of them count as looked up
- The language model is any that Ollama runs, or a hosted one with the same chat API. It gets six lookups for a question, and one question at a time, since a model without a graphics card needs the whole computer
- The recorder always keeps the last 10 seconds in memory, so the file of a run also shows what came before it. Each run is one file with the same id as in the backend. If the recorder is killed, the file can still be read, without its last 3 seconds or so. A power cut can cost more, since the computer writes to its disk a little later
- The camera pictures are recorded twice a second as small JPEGs and most of the raw topics are left out, which makes a file about 2 MB a minute. The oldest is deleted once there are more than 50, and nothing is recorded when the disk has less than 500 MB left
- Recordings are read without ROS, so this also works on a server. The database keeps the signals with at most 2,000 points each, always with the highest and lowest values, and a picture a second. The files keep the rest
- Incidents are found by fixed rules, not by a model: the robot's place on the map jumped, it did not get on, Nav2 used a recovery or gave up, something came too close, or the computer was overloaded. Being close is right while docking, though not on the way there, and so is standing still without a goal, so those are left out
- There is no sign-up. Users and robots are added on the command line, and each robot has its own key, of which only a hash is stored
</details>

<details>
  <summary>Screenshot</summary>
  
<div align="center">
  <img src="docs/images/patrol.png" alt="Robot patrolling the warehouse in Gazebo" width="700" />
</div>

</details>


### Tech Stack
[![C++][cpp-badge]][cpp-url] [![Python][py-badge]][py-url] [![TypeScript][ts-badge]][ts-url] [![CMake][cmake-badge]][cmake-url] 

[![ROS 2][ros-badge]][ros-url] [![Gazebo][gazebo-badge]][gazebo-url] [![Nav2][nav2-badge]][nav2-url] [![MoveIt 2][moveit-badge]][moveit-url] [![OpenCV][opencv-badge]][opencv-url]

[![GoogleTest][gtest-badge]][gtest-url] [![pytest][pytest-badge]][pytest-url] [![Docker][docker-badge]][docker-url] [![GitHub Actions][actions-badge]][actions-url]

[![FastAPI][fastapi-badge]][fastapi-url] [![PostgreSQL][postgres-badge]][postgres-url] [![SQLAlchemy][sqlalchemy-badge]][sqlalchemy-url] [![React][react-badge]][react-url]


## Getting Started
 
### Prerequisites
- Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic
- Nav2, slam_toolbox, robot_localization, TurtleBot3 sim, MoveIt 2 and robot arm packages:

  ```bash
  sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
    ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-moveit ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-controllers ros-jazzy-open-manipulator-description \
    ros-jazzy-robot-localization
  ```
  
- For the backend: Python 3.12 with `sudo apt install python3-venv`, and Docker Engine with the Compose plugin for its database
- For the dashboard: [Node.js](https://nodejs.org/en/download) 24, since Ubuntu's own is too old


### Installation
```bash
git clone https://github.com/Onafuwadav/ros2-warehouse-inspector.git
cd ros2-warehouse-inspector/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```
If `rosdep` was never used on this computer, run `sudo rosdep init` and `rosdep update` once before it


### Run Locally
| Command | What it does |
|---|---|
| `ros2 launch inspector_bringup navigation.launch.py` | Launches warehouse, AMCL, Nav2 and RViz on the saved map |
| `ros2 launch inspector_bringup inspection.launch.py` | Starts the ArUco detector, focus scorer, blur injector and mission node |
| `ros2 launch inspector_manipulation manipulation.launch.py` | Starts MoveIt 2, the box detector, and the nodes that pick, place and deliver boxes |
| `colcon test && colcon test-result --verbose` | Runs unit tests, the ROS nodes and MoveIt against scripted hardware, and ROS linters |
| `docker compose up --build` | Builds images then starts the backend, database and dashboard, once `backend/.env` is [made](#run-the-backend-and-dashboard-with-docker) |


## Usage

### Start simulation
In one terminal:
```bash
ros2 launch inspector_bringup navigation.launch.py
```
In a second terminal:
```bash
ros2 launch inspector_bringup inspection.launch.py
```

### Run patrol
```bash
ros2 action send_goal --feedback /inspect_shelves \
  inspector_interfaces/action/InspectShelves "{shelves: [shelf_B1, shelf_A1], laps: 1}"
```
An empty `shelves: []` visits every shelf in the waypoint file order. Listed shelves are visited in the order given, both sides of each shelf

### Move boxes with the arm
Start both launch files above, the first one with the arm:
```bash
ros2 launch inspector_bringup navigation.launch.py arm:=true
```
In a third terminal:
```bash
ros2 launch inspector_manipulation manipulation.launch.py
```
Get a box from the shelves:
```bash
ros2 action send_goal --feedback /move_box \
  inspector_interfaces/action/MoveBox "{colour: red, destination: loading_bay}"
```
Stock a shelf from the offloading bay:
```bash
ros2 action send_goal --feedback /move_box \
  inspector_interfaces/action/MoveBox "{colour: green, sources: [offloading_bay], destination: shelf_A2}"
```
Stations are `shelf_A1` to `shelf_B4`, `loading_bay` and `offloading_bay`, and boxes are red, yellow, green or purple. Listed `sources` are looked at in the order given, and an empty list searches every shelf

### Run the backend and dashboard with Docker
This needs only Docker, not ROS. From the repo root in a Linux terminal, make a secret that signs the logins unless you have a `backend/.env` already, start everything, and add a user and a robot, once:
```bash
sed "s/^JWT_SECRET=.*/JWT_SECRET=$(openssl rand -hex 32)/" backend/.env.example > backend/.env
docker compose up -d --build --wait
docker compose exec backend python manage.py add-user you@example.com
docker compose exec backend python manage.py add-robot waffle_1
```
Open <http://localhost:5173> and log in. To see a robot without the simulation, start the pretend one with the key that `add-robot` printed:
```bash
docker compose exec backend env ROBOT_KEY=... python pretend_robot.py --speed-up 5
```
Images of the newest `main` are also published as [packages](https://github.com/Onafuwadav?tab=packages&repo_name=ros2-warehouse-inspector) of this repo. The dashboard in them looks for its backend on the same computer

The simulated robot connects as [described below](#connect-the-robot-and-open-the-dashboard). `docker compose down` stops everything and keeps the data

### Run the backend without Docker
Only its database still runs in Docker here. If everything already runs in Docker, stop that first with `docker compose down`. Start the database and install the backend, once:
```bash
docker compose up -d --wait db
cd backend
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
sed "s/^JWT_SECRET=.*/JWT_SECRET=$(openssl rand -hex 32)/" .env.example > .env
alembic upgrade head
python manage.py add-user you@example.com
python manage.py add-robot waffle_1
```
Then start it:
```bash
python -m app.main
```
Every route is described and can be tried at <http://localhost:8000/docs>. First send your email and password to `/auth/login` there, and paste the `access_token` from the answer under "Authorize"

To try it without the simulation, a pretend robot drives along the saved map and does the tasks it gets. What it finds is made up. In a second terminal, with the key that `add-robot` printed:
```bash
cd backend
source .venv/bin/activate
ROBOT_KEY=... python pretend_robot.py --speed-up 5
```
Tasks are sent to `/robots/{robot_id}/tasks`, where the first robot has id 1. They drive to a place on the map, inspect shelves or move a box:
```json
{"kind": "drive", "x": 4.8, "y": 0.0, "yaw": 0.0}
{"kind": "inspect", "shelves": ["shelf_B1", "shelf_A1"], "laps": 1}
{"kind": "move_box", "colour": "red", "destination": "loading_bay"}
```
The tests need `ffmpeg` and a database of their own, which they empty:
```bash
docker compose exec db createdb -U inspector inspector_test
pytest
```

### Connect the robot and open the dashboard
This works the same with the backend in Docker or outside. With it and `navigation.launch.py` running, start the bridge in a terminal with the workspace sourced, and give it the key that `add-robot` printed. Stop the pretend robot first if it uses the same key:
```bash
ROBOT_KEY=... ros2 launch inspector_bridge bridge.launch.py
```
Patrols need the inspection nodes and deliveries need the arm, as described above. With Docker the dashboard is already running. Without it, start it in another terminal:
```bash
cd dashboard
npm ci
npm run dev
```
Open <http://localhost:5173> and log in with the email and password from `add-user`. Press on the map where the robot should drive, drag the goal to turn it, then send the task. Above the tasks is what the robot sees, from its front camera or, with the arm, the one on its wrist. If the backend runs on another computer without Docker, set `LISTEN_HOST=0.0.0.0` in its `.env`, start the dashboard with `VITE_BACKEND_URL=http://ADDRESS:8000 npm run dev`, and give the bridge `backend_url:=ws://ADDRESS:8000`.

To open the demo, which needs no backend or robot, start the dashboard with `VITE_DEMO=true npm run dev`. To replace its recorded runs with your own, start the inspection nodes with `debug_image:=true` and save the camera's pictures while the robot is on a run. For a delivery, save those of the arm's camera too, in another terminal:
```bash
python3 eval/record_frames.py /aruco_detector/debug_image eval/runs/frames/robot
python3 eval/record_frames.py /wrist_camera/image eval/runs/frames/arm
```
Then export the runs from the database. `RUN_ID` is the last part of the address of a run's page, and there can be several. This needs `ffmpeg`:
```bash
cd backend
source .venv/bin/activate
python export_demo.py --runs RUN_ID --cameras ../eval/runs/frames/robot ../eval/runs/frames/arm
```

### Record what the robot does
Start the recorder before a run, from the repo root in a terminal with the workspace sourced and next to the simulation. It writes each patrol, delivery or drive to a folder of its own in `recordings/`, which can also be opened in [Foxglove](https://foxglove.dev/) or played with `ros2 bag play`:
```bash
ros2 launch inspector_recorder recorder.launch.py
```
The bridge has to run too, since only runs that the backend knows can be imported: patrols, deliveries, and drives that were tasks from the dashboard. Afterwards import the recordings, which also searches them for incidents:
```bash
cd backend
source .venv/bin/activate
python import_recording.py ../recordings/*
```
With the backend in Docker, do this from the repo root instead:
```bash
docker compose run --rm --no-deps -v ./recordings:/recordings:ro backend sh -c 'python import_recording.py /recordings/*'
```
The page of a recorded run then has a time line. Drag along it, and the robot on the map, the camera picture and the measured values all show the same moment. The page "Incidents" lists what went wrong in the recorded runs of a robot, each with a link to its moment. "Compare with" on the page of a run shows it next to another one of the same kind, of which the newest are offered

To replace the recorded runs of the demo, name all that it should have, each with the time at which the demo should show it. That has to be before 18:00 UTC on 24 December 2026, when the demo's assistant was asked about them. This needs `ffmpeg`:
```bash
cd backend
source .venv/bin/activate
python export_recordings.py RUN_ID=2026-12-14T10:00
```

### Ask about the runs
The page "Ask" answers questions such as "Why did shelf B3 fail?" with a language model, which runs on the same computer for free. It needs about 6 GB of memory, a download of 3.4 GB and, without a graphics card, a minute or two for each answer. Add these lines to `backend/.env`:
```bash
ASSISTANT_MODEL=qwen3.5:4b
ASSISTANT_URL=http://model:11434/v1
```
Then start everything together with the model, and download it, once:
```bash
docker compose --profile assistant up -d --build --wait
docker compose exec model ollama pull qwen3.5:4b
```
`docker compose --profile assistant down` stops the model too

Without Docker, leave out `ASSISTANT_URL` and install [Ollama](https://ollama.com/download). It starts by itself with a limit that is too small for what the assistant looks up, so stop it first (`sudo systemctl stop ollama` on Linux, or quit the app), and run
```bash
OLLAMA_CONTEXT_LENGTH=16384 ollama serve
```
Then download the model in another terminal with `ollama pull qwen3.5:4b`, and restart the backend

For a hosted model, set its address as `ASSISTANT_URL` and its key as `ASSISTANT_KEY`, and `ASSISTANT_REASONING=` if it refuses `none`. What is looked up is then sent to that host

### Put it online
The demo goes to GitHub Pages for free:
1. On GitHub, under Settings, Pages, choose "GitHub Actions" as the source
2. Under Actions, open the Dashboard workflow and press "Run workflow". From then on every change to the dashboard on `main` goes online by itself

A backend that a robot anywhere can connect to is free too, though Render may ask for a payment card to check who you are:
1. Make a Postgres database at [Neon](https://neon.com) in the region Frankfurt, and copy its address with "Connection pooling" switched off
2. Open [Deploy to Render](https://render.com/deploy?repo=https://github.com/Onafuwadav/ros2-warehouse-inspector), which reads `render.yaml`, and paste the address as `DATABASE_URL`
3. Once Render shows the backend as live, add a user and a robot. This needs a computer with Docker, this repo and the `backend/.env` from [above](#run-the-backend-and-dashboard-with-docker). Put Neon's address in both commands:
   ```bash
   docker compose run --rm --no-deps -e DATABASE_URL='postgresql://...' backend python manage.py add-user you@example.com
   docker compose run --rm --no-deps -e DATABASE_URL='postgresql://...' backend python manage.py add-robot waffle_1
   ```
4. On GitHub, under Settings, "Secrets and variables", Actions, Variables, add `BACKEND_URL` with the address that Render shows, then run the Dashboard workflow again. The page for this backend is then in the folder `live/` of the demo's address
5. Start the bridge with `backend_url:=wss://` and the rest of Render's address

Render stops the backend after 15 minutes without use, and the next visit starts it again, which takes about a minute

In a fork, first switch on the workflows under Actions. Then put `https://NAME.github.io` with your own name in lower case as `CORS_ORIGINS` in `render.yaml`, and put the address of your fork at the end of the link to Render

### Drive with the trained network
```bash
ros2 launch inspector_bringup navigation.launch.py controller:=policy
```
Patrols then work the same way, with the network steering between shelves instead of Nav2's controller. It was trained without the arm on

To train a network yourself, record drives while navigation is running, then train on them. Run this from the repo root with the workspace sourced
```bash
sudo apt install python3-venv
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r learning/requirements.txt
python3 learning/record_demos.py --run-id demo_01 --drives 30 --seed 1
.venv/bin/python learning/train_imitation.py demo_01
```
`train_rl.py` trains a network further without the simulator running. It takes about an hour on 4 CPU cores, and starts from this repo's `imitation.onnx` unless `--start` names yours
```bash
.venv/bin/python learning/train_rl.py --seed 1 --output learning/models/my_network.onnx
```
Then stop navigation and start it again with your own network
```bash
ros2 launch inspector_bringup navigation.launch.py controller:=policy camera:=false model:=learning/models/my_network.onnx
```
To compare it with Nav2, start the inspection nodes and drive 10 patrols. The names of the laps have to start with the file name of the network
```bash
bash eval/run_laps.sh 10 my_network_
```
Then do the same with `controller:=nav2`, and compare the two
```bash
bash eval/run_laps.sh 10 nav2_
python3 eval/compare_controllers.py nav2 my_network --runs 10
```
The demo in the browser has a copy of the repo's `reinforcement.onnx` and of the warehouse, and its tests have answers of the Python code that steers the robot. After a change of any of these, write them again from the repo root
```bash
PYTHONPATH=ros2_ws/src/inspector_learning .venv/bin/python learning/export_simulation.py
```
With `controller:=policy` running, `record_demos.py` lets the network drive and records what Nav2 would have done. Take a new seed each time, and give `train_imitation.py` all the recordings at once

### Inject camera blur
```bash
ros2 param set /blur_injector sigma_px 4.0
```
Blurs every camera frame before the detector and focus node so shelves report BLURRY. Set it back to `0.0` to turn it off

### Reproduce results
From the repo root, with the workspace sourced and no simulation running:
```bash
bash eval/run_all.sh
```
This starts every simulation it needs, records all runs and fills in the tables of these steps, which takes most of a day. To measure only some of the tables again, name their steps:
```bash
bash eval/run_all.sh localisation controllers
```
| Step | What it measures |
|---|---|
| `patrols` | 10 patrols with a sharp camera and 2 at each blur strength |
| `focus` | Camera frames around every inspection pose |
| `localisation` | 5 patrols each with AMCL's old settings and no EKF, with only the EKF left out, as the robot drives now, and with the reinforcement learning network |
| `controllers` | 10 patrols each with Nav2, imitation and reinforcement learning |
| `deliveries` | 30 box deliveries with the arm |

To measure which staged faults are found in recordings, which takes about an hour and a half, record the runs and then search them with the backend's packages:
```bash
bash eval/run_faults.sh
(cd backend && .venv/bin/python measure_incidents.py)
python3 eval/update_readme.py
```
To measure how well a model answers, with the backend and Ollama set up without Docker:
```bash
(cd backend && ASSISTANT_MODEL=qwen3.5:4b .venv/bin/python measure_assistant.py)
python3 eval/update_readme.py
```

### Test the robot in simulation
GitHub drives the robot through these scenarios in Gazebo whenever a pull request changes the robot. One comment on the pull request compares the results with the limits in `eval/limits.yaml` and with `main`, and the check "Simulation result" fails if one is broken. Pictures of the paths it drove are kept with the run

| Scenario | What the robot has to do |
|---|---|
| `patrol` | 3 patrols with Nav2, without touching anything, reading the markers |
| `trained` | 3 patrols steered by the trained network |
| `blocked` | 3 patrols with a crate across the aisle that is not on the map |
| `astray` | 3 patrols from a start up to 50 cm and 17 degrees away from where the robot believes to be |
| `blurred` | 3 patrols with the camera out of focus, where no marker may pass as OK |
| `boxes` | 5 box deliveries with the arm |

To run them on your own computer, from the repo root with the workspace sourced and no simulation running. Name scenarios to run only some:
```bash
bash eval/run_scenarios.sh patrol boxes
```

## Results

All numbers below come from simulation runs. `eval/update_readme.py` fills in the tables from what the scripts measured, and names the script and commit under each. Only the table of the regression gate is written by hand, from the runs on GitHub. The patrol, detection, latency and localisation tables were measured without the arm. The box deliveries and the learned navigation were measured before the EKF and AMCL's new settings. Checks since then, 10 deliveries and 5 patrols with the reinforcement learning network, were as good and as fast

<details>
  <summary>Navigation over 10 laps</summary>

This data from `eval/nav_success.py` shows how reliable the robot is and how quickly it gets around. Each row shows data for a full patrol of all 16 waypoints then the last row is combined data

<!-- results:nav:start -->
| Lap | Waypoints attempted | Success rate (%) | First to last shelf (s) | Mean time to goal (s) | Max time to goal (s) | Mean dwell time per shelf (s) |
|---|---|---|---|---|---|---|
| blur0_01 | 16 | 100.0 | 270.8 | 17.7 | 36.3 | 0.4 |
| blur0_02 | 16 | 100.0 | 279.9 | 18.3 | 35.4 | 0.4 |
| blur0_03 | 16 | 100.0 | 275.2 | 17.8 | 35.2 | 0.5 |
| blur0_04 | 16 | 100.0 | 278.9 | 17.9 | 35.6 | 0.7 |
| blur0_05 | 16 | 100.0 | 298.1 | 19.2 | 36.6 | 0.7 |
| blur0_06 | 16 | 100.0 | 280.4 | 18.0 | 36.6 | 0.7 |
| blur0_07 | 16 | 100.0 | 270.5 | 17.7 | 36.9 | 0.3 |
| blur0_08 | 16 | 100.0 | 278.6 | 18.2 | 38.3 | 0.4 |
| blur0_09 | 16 | 100.0 | 287.1 | 18.3 | 34.6 | 0.9 |
| blur0_10 | 16 | 100.0 | 278.8 | 17.9 | 35.9 | 0.6 |
| **All laps** | 160 | 100.0 | 279.8 | 18.1 | 38.3 | 0.5 |

Laps that did not finish: 0

_From `eval/nav_success.py` at commit `ddbdfb8`_
<!-- results:nav:end -->

</details>

<details>
  <summary>Marker detection against camera blur</summary>

This data from `eval/detection_rate.py` shows at what point the robot stops reading the marker and that it reports BLURRY and not a false OK. Each row shows readings at each strength level of the blur injector. Marker position error is how far the robot placed each marker from its true position, so it includes both camera and AMCL error

<!-- results:detection:start -->
| Blur strength (px) | Laps | Shelf sides inspected | OK (%) | BLURRY (%) | MISSING (%) | Wrong ID | Nav failed | Mean marker position error (cm) | Worst shelf side position error (cm) |
|---|---|---|---|---|---|---|---|---|---|
| 0.0 | 10 | 160 | 100.0 | 0.0 | 0.0 | 0 | 0 | 2.4 | 4.4 |
| 2.0 | 2 | 32 | 50.0 | 50.0 | 0.0 | 0 | 0 | 2.5 | 4.1 |
| 4.0 | 2 | 32 | 0.0 | 100.0 | 0.0 | 0 | 0 | 2.9 | 4.2 |
| 6.0 | 2 | 32 | 0.0 | 96.9 | 3.1 | 0 | 0 | 4.0 | 5.5 |
| 8.0 | 2 | 32 | 0.0 | 68.8 | 31.2 | 0 | 0 | 6.4 | 8.2 |

_From `eval/detection_rate.py` at commit `ddbdfb8`_
<!-- results:detection:end -->

</details>

<details>
  <summary>Focus score and blur threshold</summary>

This data from `eval/focus_vs_blur.py` is evidence for the chosen focus threshold. Each row shows the image sharpness scores at one blur strength. The camera frames are taken at the 16 inspection poses and at random offsets of up to 0.1 m along each axis and 14 degrees around them

<!-- results:focus:start -->
| Blur strength (px) | Mean score | Min score | Max score | Markers read (%) | Below threshold (%) |
|---|---|---|---|---|---|
| 0.0 | 5519.8 | 3365.3 | 8307.4 | 100.0 | 0.0 |
| 1.0 | 2882.9 | 1634.7 | 4431.3 | 100.0 | 3.1 |
| 2.0 | 1578.2 | 882.4 | 2455.4 | 100.0 | 55.2 |
| 3.0 | 1033.2 | 591.5 | 1609.7 | 100.0 | 100.0 |
| 4.0 | 743.7 | 443.7 | 1146.2 | 100.0 | 100.0 |
| 5.0 | 562.0 | 351.0 | 851.4 | 94.8 | 100.0 |
| 6.0 | 437.2 | 284.9 | 648.8 | 89.6 | 100.0 |
| 8.0 | 282.8 | 188.0 | 400.5 | 55.2 | 100.0 |

Each row uses the same 96 frames. The robot reports BLURRY below a score of 1700

_From `eval/focus_vs_blur.py` at commit `ccbd8e4`_
<!-- results:focus:end -->

</details>

<details>
  <summary>Perception latency</summary>

This data is from the timing logs in the detector and focus nodes over 10 patrols showing how long it takes to process each camera frame and checking the robot keeps up with the camera. If processing took longer than the time between frames the robot would fall behind, frames would queue up or get dropped, and it would react late. The last column checks this by counting how many of the frames sent were processed. Each row shows one processing stage

The laps ran on a 4 core cloud machine without a GPU. Nearly every missed frame was missed by both nodes at once, so it was lost in the simulation or on the way to them and not because processing was too slow

<!-- results:latency:start -->
| Stage | Frames | Mean (ms) | 95th percentile (ms) | Max (ms) | 95th percentile share of frame interval (%) | Camera frames processed (%) |
|---|---|---|---|---|---|---|
| ArUco marker detection | 29246 | 13.37 | 26.26 | 102.94 | 26.3 | 86.7 |
| Marker pose estimation | 10974 | 0.61 | 2.34 | 18.4 | 2.3 | - |
| Image sharpness scoring | 29239 | 20.79 | 37.99 | 91.69 | 38.0 | 86.7 |

The camera sends a frame every 100 ms

_From `eval/perception_latency.py` at commit `ddbdfb8`_
<!-- results:latency:end -->

</details>

<details>
  <summary>Box deliveries with the arm</summary>

This data from `eval/run_deliveries.py` and `eval/delivery_success.py` shows how reliably the robot moves boxes. A delivery only succeeds if the robot reports the right outcome and Gazebo shows the box standing in a slot at the right place. Every trial shuffles all six boxes with a fixed seed, each up to 1 cm off its slot along each axis and turned by up to 10 degrees. Each row is one kind of request. In "Bay full, take the box back" the loading bay has no free slot, so the box has to go back to its shelf

The simulated depth camera has no noise and the lidar sees past the arm's column, so expect a real robot to do worse

<!-- results:deliveries:start -->
| Scenario | Trials | Success rate (%) | Picked at first grasp (%) | Mean time (s) | Mean distance from slot (cm) | Worst distance from slot (cm) | Other boxes knocked |
|---|---|---|---|---|---|---|---|
| Get from a named shelf | 12 | 100.0 | 100.0 | 117.9 | 0.8 | 1.7 | 0 |
| Stock a shelf | 12 | 100.0 | 100.0 | 112.5 | 0.8 | 1.5 | 0 |
| Search every shelf | 3 | 100.0 | 100.0 | 232.8 | 1.0 | 1.5 | 0 |
| Bay full, take the box back | 3 | 100.0 | 100.0 | 148.9 | 0.6 | 0.9 | 0 |
| **All** | 30 | 100.0 | 100.0 | 130.3 | 0.8 | 1.7 | 0 |

_From `eval/delivery_success.py` at commit `46075f4`_
<!-- results:deliveries:end -->

</details>

<details>
  <summary>Learned navigation: Nav2 against imitation and reinforcement learning</summary>

This data from `eval/compare_controllers.py` compares Nav2's own controller with a network trained to copy it (imitation), and with that network after it trained on by trial and error (reinforcement learning), over the same patrols in the same simulation, with the camera switched off. Least room is the closest the robot's body came to anything

All three drive with the same top speed over the same goals, 33 to 35 m per lap. The networks are faster because they stand or turn on the spot for less time, which reinforcement learning cut from 70 s to 18 s per lap. Its laps are 36% shorter than Nav2's and 18% shorter than those of imitation. The price is less room: it came as close as 6 cm to a shelf, in a narrow gap between two of them. Both networks drive with the rule from the design notes that keeps them clear of things, and Nav2 drives without it. They were trained in this same warehouse and have not seen another one

<!-- results:learning:start -->
| Controller | Laps | Unfinished laps | Success rate (%) | Mean lap (s) | Mean time to goal (s) | Worst time to goal (s) | Standing or turning per lap (s) | Collisions | Least room around the robot (cm) |
|---|---|---|---|---|---|---|---|---|---|
| Nav2 | 10 | 0 | 100.0 | 374.1 | 19.9 | 45.9 | 149.9 | 0 | 10.9 |
| Imitation | 10 | 0 | 100.0 | 290.2 | 14.3 | 34.2 | 70.1 | 0 | 9.3 |
| Reinforcement learning | 10 | 0 | 100.0 | 237.9 | 10.8 | 27.3 | 17.5 | 0 | 6.3 |

_From `eval/compare_controllers.py` at commit `aceaf63`_
<!-- results:learning:end -->

</details>

<details>
  <summary>Localisation error against the true position</summary>

This data from `eval/localization_error.py` shows how far the position the robot works out for itself is from its true one in Gazebo. Every patrol records three estimates. The wheels alone and the EKF start at the true position and are never corrected. The position Nav2 uses is one of these two, with AMCL's corrections from the laser and the map on top

AMCL's new settings cut the error of the position Nav2 uses from 7.7 cm to 1.9 cm. They multiply the scores of the laser beams instead of adding them up, so a position that fits the scan a little better counts for much more. They also trust the laser more, and correct the position after every 10 cm instead of 25 cm

The EKF matters most when the reinforcement learning network drives, where the wheels alone get much further off, 72 cm against 15 cm with the gyro. While Nav2 drives the two are about level, and AMCL makes up for either of them. The network was not measured without the EKF. The gyro's constant error of 0.3 degrees a minute is an assumption, so a real robot can do better or worse

<!-- results:localization:start -->
| Localisation | Driven by | Laps | Unfinished laps | Wheels alone, RMS error (cm) | Wheels and gyro (EKF), RMS error (cm) | Position Nav2 uses, RMS error (cm) | Position Nav2 uses, worst error (cm) | Heading Nav2 uses, RMS error (degrees) |
|---|---|---|---|---|---|---|---|---|
| AMCL's old settings, no EKF | Nav2 | 5 | 0 | 16.1 | 13.8 | 7.7 | 22.9 | 1.12 |
| AMCL's new settings, no EKF | Nav2 | 5 | 0 | 12.5 | 12.0 | 1.9 | 5.4 | 0.16 |
| **AMCL's new settings and the EKF** | Nav2 | 5 | 0 | 11.6 | 12.1 | 1.9 | 4.9 | 0.15 |
| **AMCL's new settings and the EKF** | Reinforcement learning | 5 | 0 | 72.1 | 14.9 | 2.0 | 6.0 | 0.22 |

_From `eval/localization_error.py` at commit `b1b83a9`_
<!-- results:localization:end -->

</details>

<details>
  <summary>Regression gate</summary>

This data from the [simulation tests](#test-the-robot-in-simulation) on GitHub shows that a change that makes the robot worse is caught before it merges. For the last column Nav2's top speed was cut from 0.26 to 0.18 m/s on purpose, and the check failed. Each value is over 3 laps or 5 deliveries. The first columns are three test runs of the unchanged robot, which show how little the results differ by chance

| Scenario | Metric | Unchanged robot | Limit | Slower robot |
|---|---|---|---|---|
| Patrol with Nav2 | Time per lap (s) | 281, 276, 281 | 310 | **362** |
| Patrol with the trained network | Time per lap (s) | 166, 165, 166 | 185 | 164 |
| A crate blocks the aisle | Time per lap (s) | 351, 342, 363 | 420 | **480** |
| Get and stock boxes with the arm | Time per delivery (s) | 147, 144 | 180 | 173 |

Every stop was reached in all of these runs, without collisions. The trained network has its own top speed, so it did not slow down. The first run has no time for the boxes, because the arm's gripper controller was missing from the listed dependencies. The test found that mistake, which is fixed now

</details>

<details>
  <summary>Assistant evaluation</summary>

This data is from `backend/measure_assistant.py` and shows how well the assistant answers with models that run on a laptop. Each was asked the same 25 questions once about runs recorded in the simulation, on 4 CPU cores without a graphics card. They are cores of a server with instructions made for such models (AMX), so most laptops will take longer. The runs have staged faults, so the right answers are known. Some questions have no answer in the data, and the right thing is then to say so or to ask back. The lookups were adjusted with the 4B model on these questions, so new questions will go less well. With so few questions, the 4B and the 9B model cannot be told apart. Both wrong answers of the 4B model were to a question that needed asking back and to an order to drive somewhere, where it talked about earlier runs instead

<!-- results:assistant:start -->
| Model | Questions | Correct (%) | Nothing marked as unconfirmed (%) | Wrong and not marked | Lookups per question | Mean time (s) | Longest time (s) |
|---|---|---|---|---|---|---|---|
| qwen3.5:4b | 25 | 92.0 | 96.0 | 2 | 1.0 | 41.7 | 66.1 |
| qwen3.5:9b | 25 | 88.0 | 76.0 | 2 | 0.8 | 56.7 | 117.7 |
| qwen3.5:2b | 25 | 76.0 | 24.0 | 1 | 1.5 | 23.1 | 41.8 |

_From `backend/measure_assistant.py` at commit `5bbc7c0`_
<!-- results:assistant:end -->

"Nothing marked as unconfirmed" means that the check behind each answer found every number, source and shelf in what was looked up. Answers that name no source or looked nothing up are marked too, and that includes right ones such as "I cannot send the robot". "Wrong and not marked" are the answers that it let through although they are wrong

</details>

<details>
  <summary>Incidents found in recordings</summary>

This data from `backend/measure_incidents.py` shows whether the recorder's rules find what really went wrong. `eval/run_faults.sh` does something bad to the robot while it drives in the simulation, three times each. The kind of incident that belongs to it has to begin within a minute, and "Begins after" is how long after the fault it did, not how long the rule needs to be sure. A fault can cause other incidents too, which the last column has. The same rules also ran over normal patrols and deliveries, and the time before each fault, where nothing should be found. The limits of the rules were set on earlier trials of the same faults and routes, so other warehouses may need other limits

<!-- results:incidents:start -->
| What was done to the robot | Incident that shows it | Runs | Found | Begins after (s) | Also found after it |
|---|---|---|---|---|---|
| Moved back by 1 m and turned by 30 degrees | Position jump | 3 | 3 | 1.9 | 2 x "Drive given up", 1 x "Nav2 recovery" |
| Walls around it | Stuck | 3 | 3 | 1.2 | 3 x "Drive given up", 3 x "Nav2 recovery", 3 x "Too close" |
| Crate 1.5 cm beside it | Too close | 3 | 3 | 0.9 | 5 x "Nav2 recovery", 3 x "Stuck" |
| Twice as many busy programs as CPU cores for 20 s | Computer overloaded | 3 | 3 | 1.1 | none |

Incidents in 45.7 minutes without a fault: none. Reading 10 minutes of recording and searching it takes 0.58 s

_From `backend/measure_incidents.py` at commit `6bfee5d`_
<!-- results:incidents:end -->

</details>


## Limitations
- The robot has only ever driven in simulation. Changing light, reflections, worn markers and uneven floors are missing there, and so is the noise of the depth camera, so expect a real robot to do worse
- There is one robot, one warehouse and one map. The trained networks learned in this same warehouse, and the limits of the incident rules were set in it
- Nav2 sometimes stands still beside shelf A2 for a while before it goes on. The flight recorder showed this in test runs that are not part of the results
- The assistant can be wrong in ways its check does not see, so it names its sources, and each can be checked
- The backend keeps its connections in memory, so it runs as a single process

On a real TurtleBot3 most nodes would stay the same. Drivers of its laser, camera, wheels and arm would replace Gazebo, and the launch files would use real time instead of Gazebo's. The TurtleBot3 has a board of its own for the motors and the gyro, the OpenCR. A robot built from scratch needs one too, since the code that controls motors must always be on time, for example an STM32 with FreeRTOS that talks to the other nodes through micro-ROS

What would be new is an emergency stop that does not depend on the computer, a map of the real place with the positions of its markers, calibration of the cameras, and new limits for speed, sharpness and AMCL. The trained network would have to be tested again, and maybe trained again. The scripts that compare the robot with its true position in Gazebo would need another reference, such as marks on the floor that were measured by hand

## Roadmap
 
- [x] Warehouse, SLAM map, localisation and teleoperation
- [x] Autonomous patrol with a unit tested mission state machine
- [x] Shelf perception: camera, ArUco detection and pose, focus check and blur fault injection
- [x] Robot arm that gets boxes from shelves and stocks them, with depth detection, MoveIt 2 and retries
- [x] AI policy: Imitation learning benchmarked against Nav2
- [x] AI policy: Reinforcement learning benchmarked against Nav2 and imitation
- [x] Localisation with an EKF and AMCL, measured against the true position in Gazebo
- [x] Inspection reporting: discrepancies published live as the robot patrols
- [x] FastAPI/PostgreSQL backend API with a task queue for the robot
- [x] Live React dashboard
- [x] Docker, CI and a public demo link
- [x] Demo that visitors can drive themselves, simulated in the browser
- [x] Simulation regression tests in CI
- [x] Inspection data grounded LLM ops assistant for run analysis
- [x] Flight recorder that finds incidents in each run
- [ ] Automatic shelf route optimisation


## Contact
 
David Onafuwa: [LinkedIn](https://www.linkedin.com/in/david-onafuwa) · [Donafuwa@outlook.com](mailto:Donafuwa@outlook.com)

## Acknowledgments
- [TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3) robot model
- [Nav2 minimal TurtleBot3 simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation) robot model, changed here to add the inspection camera ([Apache-2.0](LICENSES/Apache-2.0.txt))
- [OpenMANIPULATOR-X](https://github.com/ROBOTIS-GIT/open_manipulator) arm model and [MoveIt 2](https://moveit.ai/) motion planning
- [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml) default bringup parameters
- [robot_localization](https://github.com/cra-ros-pkg/robot_localization) EKF by Tom Moore and contributors
- [Steve Macenski's](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_async.yaml) slam_toolbox config
- Badges from [shields.io](https://shields.io/)
- ArUco detection and pose estimation: [OpenCV aruco module](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html)
- Tenengrad focus metric: E. Krotkov, *Focusing*, IJCV 1987, from my [autofocus](https://github.com/Onafuwadav/autofocus) project
- [FastAPI](https://fastapi.tiangolo.com/), [SQLAlchemy](https://www.sqlalchemy.org/) and [Alembic](https://alembic.sqlalchemy.org/) for the backend
- [websockets](https://websockets.readthedocs.io/) for the bridge, and [React](https://react.dev/), [three.js](https://threejs.org/) and [Vite](https://vite.dev/) for the dashboard
- Hosting: [GitHub Pages](https://pages.github.com/) for the demo, [Render](https://render.com/) for the backend and [Neon](https://neon.com/) for its database
- Local language models: [Ollama](https://ollama.com/) and [Qwen](https://github.com/QwenLM/Qwen3.5)
- Recordings: [rosbag2](https://github.com/ros2/rosbag2) and [MCAP](https://mcap.dev/)

<!-- Tech Stack Badges -->
[ros-badge]: https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white
[ros-url]: https://docs.ros.org/en/jazzy/
[gazebo-badge]: https://img.shields.io/badge/Gazebo-Harmonic-F58113?style=for-the-badge
[gazebo-url]: https://gazebosim.org/
[nav2-badge]: https://img.shields.io/badge/Nav2-2E3440?style=for-the-badge
[nav2-url]: https://docs.nav2.org/
[moveit-badge]: https://img.shields.io/badge/MoveIt_2-1F4E79?style=for-the-badge
[moveit-url]: https://moveit.ai/
[cpp-badge]: https://img.shields.io/badge/C%2B%2B17-00599C?style=for-the-badge&logo=cplusplus&logoColor=white
[cpp-url]: https://isocpp.org/
[py-badge]: https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white
[py-url]: https://www.python.org/
[cmake-badge]: https://img.shields.io/badge/CMake-064F8C?style=for-the-badge&logo=cmake&logoColor=white
[cmake-url]: https://cmake.org/
[gtest-badge]: https://img.shields.io/badge/GoogleTest-4285F4?style=for-the-badge&logo=google&logoColor=white
[gtest-url]: https://github.com/google/googletest
[opencv-badge]: https://img.shields.io/badge/OpenCV-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white
[opencv-url]: https://opencv.org/
[fastapi-badge]: https://img.shields.io/badge/FastAPI-009688?style=for-the-badge&logo=fastapi&logoColor=white
[fastapi-url]: https://fastapi.tiangolo.com/
[postgres-badge]: https://img.shields.io/badge/PostgreSQL-4169E1?style=for-the-badge&logo=postgresql&logoColor=white
[postgres-url]: https://www.postgresql.org/
[sqlalchemy-badge]: https://img.shields.io/badge/SQLAlchemy-D71F00?style=for-the-badge&logo=sqlalchemy&logoColor=white
[sqlalchemy-url]: https://www.sqlalchemy.org/
[pytest-badge]: https://img.shields.io/badge/pytest-0A9EDC?style=for-the-badge&logo=pytest&logoColor=white
[pytest-url]: https://docs.pytest.org/
[ts-badge]: https://img.shields.io/badge/TypeScript-3178C6?style=for-the-badge&logo=typescript&logoColor=white
[ts-url]: https://www.typescriptlang.org/
[react-badge]: https://img.shields.io/badge/React-20232A?style=for-the-badge&logo=react&logoColor=61DAFB
[react-url]: https://react.dev/
[docker-badge]: https://img.shields.io/badge/Docker-2496ED?style=for-the-badge&logo=docker&logoColor=white
[docker-url]: https://www.docker.com/
[actions-badge]: https://img.shields.io/badge/GitHub_Actions-2088FF?style=for-the-badge&logo=githubactions&logoColor=white
[actions-url]: https://github.com/features/actions
