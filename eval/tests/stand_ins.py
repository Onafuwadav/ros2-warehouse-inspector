# Stand-ins for the robot and its recordings that several test files use

import csv
import os
import pathlib
import subprocess

import common


# folder, table name and rows as dicts -> CSV like record_run.py writes, header only for no rows
def write_table(run, name, fields, rows=()):
    run.mkdir(exist_ok=True)
    with open(run / f'{name}.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


# (stamp, x, y, yaw) of each pose -> rows as read from a pose table
def pose_rows(*rows):
    return [dict(zip(('stamp', 'x', 'y', 'yaw'), map(str, row))) for row in rows]


# folder, how far Nav2 thinks it is off to the side (m) and who drives -> lap 2 m ahead of spawn
# The wheels say 1.9 m and the filter 2 m
def write_poses(run, offset, controller='nav2'):
    fields = ('stamp', 'x', 'y', 'yaw')
    spawn = common.load_spawn_pose()
    for name, x, y, way in (('ground_truth', spawn['x'], spawn['y'], 2), ('ekf_odom', 7, 0, 2),
                            ('wheel_odom', 7, 0, 1.9), ('nav2_pose', 0, offset, 2)):
        write_table(run, name, fields, pose_rows((0, x, y, 0), (10, x + way, y, 0)))
    rows = [{'stamp': 5, 'controller': controller}]
    write_table(run, 'controller', ('stamp', 'controller'), rows)


# folder and shell text of each command -> scripts in it that can be run
def write_commands(folder: pathlib.Path, commands: dict):
    for name, text in commands.items():
        (folder / name).write_text(f'#!/bin/bash\n{text}\n')
        (folder / name).chmod(0o755)


# folder, and name and arguments of a script in eval/ -> its exit code, run from that folder
# Commands in the folder come before the real ones, and its process id is in the file called script
def run_script(folder: pathlib.Path, *script: str) -> int:
    return subprocess.run(
        ['bash', '-c', 'echo $$ > script; exec bash "$@"', 'bash',
         str(common.REPO_ROOT / 'eval' / script[0]), *script[1:]], cwd=folder,
        env={**os.environ, 'PATH': f"{folder}:{os.environ['PATH']}", 'TMPDIR': str(folder)},
        timeout=60, check=False).returncode


# ros2 without a robot: notes what is launched and stopped, and only answers for what is up
# A file called hangs holds how many starts of Nav2 hang
ROS2 = """up() { [ -e "up_$1.launch.py" ]; }
case "$1 $2" in
  launch*)
    /usr/bin/sleep 300 & child=$!
    trap 'rm "up_$3"; echo "stop $3" >> log; kill "$child"; seq 100; exit' INT
    if [ -e deaf ]; then echo "$child" > deaf; trap '' INT; fi
    echo "$*" >> log
    echo "All log files can be found below $HOME/.ros/log/2026-this_computer-1"
    echo "$3 loaded $PWD/warehouse.yaml"
    touch "up_$3"
    while :; do /usr/bin/sleep 0.01; done ;;
  pkg*) [ ! -e unsourced ] ;;
  service*)
    echo x >> asked
    starts=$(grep -c 'launch.* navigation' log)
    if up navigation && { [ ! -e hangs ] || [ "$starts" -gt "$(< hangs)" ]; }
    then echo "success=True"; fi ;;
  run*) echo "${*//$'\n'/ }" >> log ;;
  "action list")
    if up inspection && [ ! -e silent ]; then echo /inspect_shelves; fi
    if up manipulation; then echo /move_box /fold_arm; fi ;;
  "action info")
    # The node that uses the arm is up before the one that moves it
    echo "$3"; echo /delivery_node
    if [ -e arm_asked ]; then echo /pick_place_node | tee arm_ready; fi
    if up manipulation; then touch arm_asked; fi ;;
  node*)
    if up inspection; then echo /blur_injector; fi
    if up recorder; then echo /recorder_node; fi ;;
  "topic echo") if up warehouse; then echo "stamp:"; fi ;;
  "topic list")
    if [ -e other_robot ]; then echo /clock; fi
    [ ! -e no_network ] ;;
esac"""


# gz that lists the crate among the models, unless there is a file called no_crate
GZ = 'echo "$*" >> gz_log; echo "    - ground"; if [ ! -e no_crate ]; then echo "    - crate"; fi'


# A script in eval/, and what its lap scripts, python and git do -> runs it without a robot
# Returns its exit code, and what it launched, ran and stopped in order
def run_without_robot(folder: pathlib.Path, name: str, *args: str, script: str = '',
                      python: str = '',
                      git: str = 'echo "git $*" >> log; echo old_params') -> tuple:
    (folder / 'eval').mkdir(exist_ok=True)
    laps = f'echo "$0 $*" >> log; {script}'
    write_commands(folder, {
        'ros2': ROS2, 'gz': GZ, 'sleep': '/usr/bin/sleep 0.01', 'git': git,
        'python3': f'echo "$*" >> log; {python}',
        'eval/run_laps.sh': laps, 'eval/run_blur_sweep.sh': laps})
    code = run_script(folder, name, *args)
    log = folder / 'log'
    # Nothing is left of its own folder for logs
    assert not list(folder.glob('tmp.*'))
    return code, log.read_text().splitlines() if log.exists() else []


ROBOT = 'launch inspector_bringup navigation.launch.py headless:=true rviz:=false'
INSPECTION = 'launch inspector_bringup inspection.launch.py'
STOPPED = ['stop inspection.launch.py', 'stop navigation.launch.py']
