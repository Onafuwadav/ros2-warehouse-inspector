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
  <!-- Backend tests
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/backend.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/backend.yml/badge.svg" alt="Backend" />
  </a>
  -->
  <!-- Dashboard build 
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/dashboard.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/dashboard.yml/badge.svg" alt="Dashboard" />
  </a>
  -->
  <!-- Docker 
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/docker.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/docker.yml/badge.svg" alt="Docker" />
  </a>
  -->
  <!-- Sim regression CI
  <a href="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/regression.yml">
    <img src="https://github.com/Onafuwadav/ros2-warehouse-inspector/actions/workflows/regression.yml/badge.svg" alt="Sim regression" />
  </a>
  -->
</p>

<!-- Live link
<h4>
    <a href="https://onafuwadav.github.io/ros2-warehouse-inspector/">Live dashboard demo</a>
  <span> · </span>
    <a href="docs/images/demo.mp4">Demo video</a>
</h4>
-->
</div>

## About The Project
Shelf audits done by hand are slow making them rare and causing inventory records to become inaccurate drift between them. This robot audits shelves on patrols and checks their markers and reports to a live web dashboard, with a grounded AI assistant for querying inspection data to speed up fault diagnosis

With its robot arm fitted it also gets boxes from the shelves and stocks new ones


<details>
  <summary>System Architecture</summary>
  
This is the planned system architecture. See the Roadmap for what is built so far:

```mermaid
flowchart LR
  subgraph Robot["Simulated Robot"]
    sim[Warehouse sim] --> nav[SLAM, EKF, AMCL, Nav2]
    sim --> per[ArUco + focus]
    nav --> mis[Mission nodes]
    per --> mis
    mis <--> arm[Arm: box detection, MoveIt 2]
    mis --> br[Bridge node]
  end
  br -->|WebSocket + REST API| api[FastAPI]
  api --> db[(PostgreSQL)]
  api <-->|WebSocket| ui[Dashboard]
  ui -->|Questions| ast[LLM assistant]
  ast -->|Read only tools| api
  ui -->|Click map| api
  api -->|Nav goal| br
```

</details>

<details>
  <summary>Design Notes</summary>
  
- Parameter speed limits match real TurtleBot3 Waffle specifications (0.26 m/s, 1.82 rad/s)
- Robot footprint (0.22 m radius) matches the real TurtleBot3 Waffle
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
</details>

<details>
  <summary>Screenshot</summary>
  
<div align="center">
  <img src="docs/images/patrol.png" alt="Robot patrolling the warehouse in Gazebo and RViz" width="700" />
</div>

</details>


### Tech Stack
[![C++][cpp-badge]][cpp-url] [![Python][py-badge]][py-url] <!-- M7 [![TypeScript][ts-badge]][ts-url] -->[![CMake][cmake-badge]][cmake-url] 

[![ROS 2][ros-badge]][ros-url] [![Gazebo][gazebo-badge]][gazebo-url] [![Nav2][nav2-badge]][nav2-url] [![MoveIt 2][moveit-badge]][moveit-url] [![OpenCV][opencv-badge]][opencv-url]

[![GoogleTest][gtest-badge]][gtest-url] [![pytest][pytest-badge]][pytest-url] <!-- M8: [![Docker][docker-badge]][docker-url] [![GitHub Actions][actions-badge]][actions-url] -->

<!-- M6: [![FastAPI][fastapi-badge]][fastapi-url] [![PostgreSQL][postgres-badge]][postgres-url] [![SQLAlchemy][sqlalchemy-badge]][sqlalchemy-url]  --> <!-- M7: [![React][react-badge]][react-url] -->


## Getting Started
 
### Prerequisites
- Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic
- Nav2, slam_toolbox, TurtleBot3 sim, MoveIt 2 and robot arm packages:

  ```bash
  sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
    ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-moveit ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-controllers ros-jazzy-open-manipulator-description
  ```
  
<!-- M6 onwards:
- Docker Engine with the Compose plugin
- Node.js 20+ and Python 3.12 to run backend or dashboard outside of Docker
-->


### Installation
```bash
git clone https://github.com/Onafuwadav/ros2-warehouse-inspector.git
cd ros2-warehouse-inspector/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```


### Run Locally
| Command | What it does |
|---|---|
| `ros2 launch inspector_bringup navigation.launch.py` | Launches warehouse, AMCL, Nav2 and RViz on the saved map |
| `ros2 launch inspector_bringup inspection.launch.py` | Starts the ArUco detector, focus scorer, blur injector and mission node |
| `ros2 launch inspector_manipulation manipulation.launch.py` | Starts MoveIt 2, the box detector, and the nodes that pick, place and deliver boxes |
| `colcon test && colcon test-result --verbose` | Runs unit tests, the ROS nodes and MoveIt against scripted hardware, and ROS linters |
<!--
| `docker compose up --build` | Builds images then starts the backend, database and dashboard |
-->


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
Then stop navigation and start it again with your own network. To compare it with the others, start the names of its laps with its file name, here `my_network_`
```bash
ros2 launch inspector_bringup navigation.launch.py controller:=policy model:=learning/models/my_network.onnx
```
With `controller:=policy` running, `record_demos.py` lets the network drive and records what Nav2 would have done. Take a new seed each time, and give `train_imitation.py` all the recordings at once

### Inject camera blur
```bash
ros2 param set /blur_injector sigma_px 4.0
```
Blurs every camera frame before the detector and focus node so shelves report BLURRY. Set it back to `0.0` to turn it off

### Reproduce results
From the repo root, with the workspace sourced:
```bash
bash eval/run_laps.sh 10
python3 eval/nav_success.py --runs 10 --prefix lap
bash eval/run_blur_sweep.sh 10 0
bash eval/run_blur_sweep.sh 2 2 4 6 8
python3 eval/detection_rate.py
python3 eval/perception_latency.py --runs 10 --prefix blur0_
python3 eval/capture_frames.py
python3 eval/focus_vs_blur.py
python3 eval/run_deliveries.py --run-id deliveries_01 --trials 30
python3 eval/delivery_success.py
bash eval/run_laps.sh 10 nav2_
bash eval/run_laps.sh 10 imitation_
bash eval/run_laps.sh 10 reinforcement_
python3 eval/compare_controllers.py nav2 imitation reinforcement --runs 10
python3 eval/update_readme.py
```
The laps and sweeps need the simulation, Nav2 and the inspection nodes running. Start navigation with `camera:=false` and without the arm for the last three sets of laps: as it is for `nav2_`, with `controller:=policy model:=ros2_ws/src/inspector_learning/models/imitation.onnx` for `imitation_`, and with `controller:=policy` for `reinforcement_`. `capture_frames.py` moves the robot itself, so stop everything and start only `warehouse.launch.py` for it. The deliveries need the robot started with its arm, as in [Move boxes with the arm](#move-boxes-with-the-arm)

## Results

All numbers below come from simulation runs of the scripts in `eval/`, then `eval/update_readme.py` updates the tables with each table ending with the commit SHA it came from. The patrol, detection and latency tables were measured without the arm and before the warehouse had its two bays

<details>
  <summary>Navigation over 10 laps</summary>

This data from `eval/nav_success.py` shows how reliable the robot is and how quickly it gets around. Each row shows data for a full patrol of all 16 waypoints then the last row is combined data

<!-- results:nav:start -->
| Lap | Waypoints attempted | Success rate (%) | First to last shelf (s) | Mean time to goal (s) | Max time to goal (s) | Mean dwell time per shelf (s) |
|---|---|---|---|---|---|---|
| tuned01 | 16 | 93.8 | 358.6 | 19.8 | 34.2 | 5.1 |
| tuned02 | 16 | 93.8 | 408.5 | 22.2 | 52.3 | 5.1 |
| tuned03 | 16 | 100.0 | 363.9 | 19.2 | 35.9 | 5.0 |
| tuned04 | 16 | 100.0 | 393.9 | 21.2 | 42.9 | 5.0 |
| tuned05 | 16 | 100.0 | 387.4 | 20.8 | 36.8 | 5.1 |
| tuned06 | 16 | 100.0 | 353.5 | 18.5 | 36.4 | 5.1 |
| tuned07 | 16 | 100.0 | 365.6 | 19.3 | 40.4 | 5.1 |
| tuned08 | 16 | 100.0 | 341.8 | 17.7 | 35.0 | 5.1 |
| tuned09 | 16 | 100.0 | 354.9 | 18.6 | 39.2 | 5.1 |
| tuned10 | 16 | 100.0 | 369.2 | 19.5 | 40.5 | 5.1 |
| **All laps** | 160 | 98.8 | 369.7 | 19.7 | 52.3 | 5.1 |

_From `eval/nav_success.py` at commit `69b8ee9`_
<!-- results:nav:end -->

</details>

<details>
  <summary>Marker detection against camera blur</summary>

This data from `eval/detection_rate.py` shows at what point the robot stops reading the marker and that it reports BLURRY and not a false OK. Each row shows readings at each strength level of the blur injector. Marker position error is how far the robot placed each marker from its true position, so it includes both camera and AMCL error

<!-- results:detection:start -->
| Blur strength (px) | Laps | Shelf sides inspected | OK (%) | BLURRY (%) | MISSING (%) | Wrong ID | Nav failed | Mean marker position error (cm) | Worst shelf side position error (cm) |
|---|---|---|---|---|---|---|---|---|---|
| 0.0 | 10 | 160 | 100.0 | 0.0 | 0.0 | 0 | 0 | 6.3 | 17.2 |
| 2.0 | 2 | 31 | 48.4 | 51.6 | 0.0 | 0 | 1 | 6.4 | 11.3 |
| 4.0 | 2 | 32 | 0.0 | 100.0 | 0.0 | 0 | 0 | 7.2 | 14.0 |
| 6.0 | 2 | 30 | 0.0 | 93.3 | 6.7 | 0 | 2 | 8.7 | 15.7 |
| 8.0 | 2 | 32 | 0.0 | 59.4 | 40.6 | 0 | 0 | 8.5 | 12.8 |

_From `eval/detection_rate.py` at commit `e84fc58`_
<!-- results:detection:end -->

</details>

<details>
  <summary>Focus score and blur threshold</summary>

This data from `eval/focus_vs_blur.py` is evidence for the chosen focus threshold. Each row shows the image sharpness scores at one blur strength. The camera frames are taken at the 16 inspection poses and at random offsets of up to 0.1 m along each axis and 14 degrees around them

<!-- results:focus:start -->
| Blur strength (px) | Mean score | Min score | Max score | Markers read (%) | Below threshold (%) |
|---|---|---|---|---|---|
| 0.0 | 5517.5 | 3345.5 | 8292.8 | 100.0 | 0.0 |
| 1.0 | 2882.4 | 1628.0 | 4426.8 | 100.0 | 3.1 |
| 2.0 | 1578.1 | 880.2 | 2454.9 | 100.0 | 55.2 |
| 3.0 | 1033.2 | 591.2 | 1609.6 | 100.0 | 100.0 |
| 4.0 | 743.7 | 443.9 | 1146.5 | 100.0 | 100.0 |
| 5.0 | 562.0 | 351.2 | 851.7 | 97.9 | 100.0 |
| 6.0 | 437.2 | 285.0 | 649.0 | 89.6 | 100.0 |
| 8.0 | 282.8 | 188.2 | 400.6 | 64.6 | 100.0 |

Each row uses the same 96 frames. The robot reports BLURRY below a score of 1700

_From `eval/focus_vs_blur.py` at commit `e84fc58`_
<!-- results:focus:end -->

</details>

<details>
  <summary>Perception latency</summary>

This data is from the timing logs in the detector and focus nodes over 10 patrols showing how long it takes to process each camera frame and checking the robot keeps up with the camera. If processing took longer than the time between frames the robot would fall behind, frames would queue up or get dropped, and it would react late. The last column checks this by counting how many of the frames sent were processed. Each row shows one processing stage

The laps ran on a 4 core cloud machine without a GPU. Nearly every missed frame was missed by both nodes at once, so it was lost in the simulation or on the way to them and not because processing was too slow

<!-- results:latency:start -->
| Stage | Frames | Mean (ms) | 95th percentile (ms) | Max (ms) | 95th percentile share of frame interval (%) | Camera frames processed (%) |
|---|---|---|---|---|---|---|
| ArUco marker detection | 32270 | 9.81 | 19.09 | 74.51 | 19.1 | 89.8 |
| Marker pose estimation | 8572 | 0.13 | 0.36 | 13.47 | 0.4 | - |
| Image sharpness scoring | 32281 | 15.65 | 26.5 | 71.41 | 26.5 | 89.9 |

The camera sends a frame every 100 ms

_From `eval/perception_latency.py` at commit `e84fc58`_
<!-- results:latency:end -->

</details>

<details>
  <summary>Box deliveries with the arm</summary>

This data from `eval/run_deliveries.py` and `eval/delivery_success.py` shows how reliably the robot moves boxes. A delivery only succeeds if the robot reports the right outcome and Gazebo shows the box standing in a slot at the right place. Every trial shuffles all six boxes with a fixed seed, each up to 1 cm off its slot along each axis and turned by up to 10 degrees. Each row is one kind of request. In "Bay full, take the box back" the loading bay has no free slot, so the box has to go back to its shelf

The simulated depth camera has no noise and the lidar sees past the arm's column, so expect a real robot to do worse

<!-- results:deliveries:start -->
| Scenario | Trials | Success rate (%) | Picked at first grasp (%) | Mean time (s) | Mean distance from slot (cm) | Worst distance from slot (cm) | Other boxes knocked |
|---|---|---|---|---|---|---|---|
| Get from a named shelf | 12 | 100.0 | 100.0 | 121.3 | 0.7 | 1.5 | 0 |
| Stock a shelf | 12 | 100.0 | 100.0 | 114.2 | 1.1 | 2.3 | 0 |
| Search every shelf | 3 | 100.0 | 100.0 | 244.3 | 1.4 | 1.6 | 0 |
| Bay full, take the box back | 3 | 100.0 | 100.0 | 151.7 | 1.2 | 1.5 | 0 |
| **All** | 30 | 100.0 | 100.0 | 133.8 | 1.0 | 2.3 | 0 |

_From `eval/delivery_success.py` at commit `ea04951`_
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

<!-- M5
<details>
  <summary>Localisation error vs ground truth</summary>

This data is from `eval/localization_error.py` showing what is added to the raw odometry by EKF and AMCL. Each row compares one pose source against Gazebo's true pose over the same patrol
-->

<!-- results:localization:start -->
<!-- results:localization:end -->

<!-- M5
</details>
-->

<!-- Part E
<details>
  <summary>Regression gate</summary>

This data from `scenarios/` shows that a change making the robot worse is blocked before it merges. Each row is a scenario run on every PR and a screenshot showing the gate blocking a worse Nav2 change
-->

<!-- results:regression:start -->
<!-- results:regression:end -->

<!-- Part E
</details>
-->

<!-- Part D
<details>
  <summary>Assistant evaluation</summary>

This data is from `eval/assistant_eval.py` and shows that the assistant's answers are grounded in the data. Each row is a model asked 20 fixed questions about recorded runs
-->

<!-- results:assistant:start -->
<!-- results:assistant:end -->

<!-- Part D
</details>
-->


## Roadmap
 
- [x] Warehouse, SLAM map, localisation and teleoperation
- [x] Autonomous patrol with a unit tested mission state machine
- [x] Shelf perception: camera, ArUco detection and pose, focus check and blur fault injection
- [x] Robot arm that gets boxes from shelves and stocks them, with depth detection, MoveIt 2 and retries
- [x] AI policy: Imitation learning benchmarked against Nav2
- [x] AI policy: Reinforcement learning benchmarked against Nav2 and imitation
- [ ] Inspection reporting: discrepancies published live as the robot patrols
- [ ] FastAPI/PostgreSQL backend API and live React dashboard
- [ ] Docker, CI and a public demo link
- [ ] Inspection data grounded LLM ops assistant for run analysis
- [ ] Simulation regression tests in CI
- [ ] Automatic shelf route optimisation


## Contact
 
David Onafuwa: [LinkedIn](https://www.linkedin.com/in/david-onafuwa) · [Donafuwa@outlook.com](mailto:Donafuwa@outlook.com)

## Acknowledgments
- [TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3) robot model
- [Nav2 minimal TurtleBot3 simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation) robot model, changed here to add the inspection camera ([Apache-2.0](LICENSES/Apache-2.0.txt))
- [OpenMANIPULATOR-X](https://github.com/ROBOTIS-GIT/open_manipulator) arm model and [MoveIt 2](https://moveit.ai/) motion planning
- [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml) default bringup parameters
- [Steve Macenski's](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_async.yaml) slam_toolbox config
- Badges from [shields.io](https://shields.io/)
- ArUco detection and pose estimation: [OpenCV aruco module](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html)
- Tenengrad focus metric: E. Krotkov, *Focusing*, IJCV 1987, from my [autofocus](https://github.com/Onafuwadav/autofocus) project
<!-- 

M5 
- EKF: [robot_localization](https://github.com/cra-ros-pkg/robot_localization) by Tom Moore and contributors.

M6-M7
- [FastAPI](https://fastapi.tiangolo.com/), [SQLAlchemy](https://www.sqlalchemy.org/) and [Alembic](https://alembic.sqlalchemy.org/) for the backend.
- [React](https://react.dev/) and [Vite](https://vite.dev/) for the dashboard.

M8
- Hosting: [Render](https://render.com/) (API), [Neon](https://neon.tech/) (Postgres), [GitHub Pages](https://pages.github.com/) (dashboard).

Part D
- Local model serving: [Ollama](https://ollama.com/).

Part F
- Recording and replay: [rosbag2](https://github.com/ros2/rosbag2)
-->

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
