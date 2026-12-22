# Run seeded box deliveries and log each one, with where Gazebo says the box ended up
# Writes eval/runs/<run-id>/deliveries.csv, a row per trial

# Start from root with the workspace sourced and the robot with its arm running (see README):
#   python3 eval/run_deliveries.py --run-id deliveries_01 --trials 10

# Trial n puts the boxes in the same places every time for the same seed
# The simulation itself is not repeatable to the last digit, so results still vary a little

import argparse
import csv
import json
import math
import random
import re
import subprocess
import time

from common import load_slots, load_stock, rel, RUNS_DIR
from inspector_interfaces.action import MoveBox
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions

WORLD = 'warehouse'
GET_BAY = 'loading_bay'
STOCK_BAY = 'offloading_bay'

# Repeats through the trials; search is a get that leaves out which shelf the box is on,
# and full a get while the loading bay has no free slot, so the box has to go back
SCENARIOS = ['get', 'stock', 'get', 'stock', 'search', 'get', 'stock', 'get', 'stock', 'full']

# Boxes start up to this far from the middle of their slot, and turned by up to this much
MAX_OFFSET_M = 0.01
MAX_TURN_RAD = math.radians(10)

# A box stands in a slot if it is this close to it, and this close to upright
SLOT_RADIUS_M = 0.06
SLOT_HEIGHT_M = 0.02
MAX_TILT_RAD = math.radians(10)

# Further than this and a box that was not asked for has been knocked
KNOCKED_M = 0.01

# Longest delivery before it is cancelled, and longest wait for any other answer (wall time)
DELIVERY_TIMEOUT_S = 900.0
REPLY_TIMEOUT_S = 20.0
# A cancelled pick or place still folds the arm first (wall time)
CANCEL_TIMEOUT_S = 90.0
WAIT_STEP_S = 0.5

FIELDS = ['trial', 'scenario', 'colour', 'source', 'destination', 'expected', 'outcome',
          'ended_at', 'succeeded', 'slot_error_m', 'knocked', 'picked', 'pick_attempts',
          'duration_s', 'message']

OUTCOMES = {getattr(MoveBox.Result, name): name for name in (
    'DELIVERED', 'NOT_FOUND', 'PICK_FAILED', 'RETURNED', 'PLACE_FAILED', 'DOCK_FAILED',
    'CANCELED', 'ARM_FAILED')}


# trial number from 1, seed, stock.yaml and box_slots.yaml -> what to ask for and where each box is
# layout maps the box's name in Gazebo to its (x, y, z, yaw) in the world
def plan_trial(trial: int, seed: int, stock: dict, slots: dict) -> dict:
    # A string, so that seed 1 trial 11 and seed 11 trial 1 differ
    rng = random.Random(f'{seed}-{trial}')
    scenario = SCENARIOS[(trial - 1) % len(SCENARIOS)]
    colours = [box['colour'] for box in stock['boxes']]
    names = [f'box_{i}_{colour}' for i, colour in enumerate(colours)]
    shelves = [station for station in slots if station.startswith('shelf_')]

    # Only a colour with one box says for certain which box a search should find
    wanted = [i for i, c in enumerate(colours) if scenario != 'search' or colours.count(c) == 1]
    target = rng.choice(wanted)
    source, destination = rng.choice(shelves), GET_BAY
    if scenario == 'stock':
        source, destination = STOCK_BAY, source
    others = [i for i in range(len(names)) if i != target]
    rng.shuffle(others)

    # Other boxes fill the destination, or leave at least one of its slots free
    in_destination = (len(slots[destination]) if scenario == 'full'
                      else rng.randrange(len(slots[destination])))
    placed = {target: (source, rng.randrange(len(slots[source])))}
    for i, slot in zip(others, rng.sample(range(len(slots[destination])), in_destination)):
        placed[i] = (destination, slot)
    for i in others[in_destination:]:
        # The source holds no second box of the wanted colour
        free = [(station, slot) for station in slots if station != destination
                for slot in range(len(slots[station]))
                if (station, slot) not in placed.values()
                and not (station == source and colours[i] == colours[target])]
        placed[i] = rng.choice(free)

    layout = {}
    for i, (station, slot) in placed.items():
        x, y, z = slots[station][slot]
        layout[names[i]] = (
            x + rng.uniform(-MAX_OFFSET_M, MAX_OFFSET_M),
            y + rng.uniform(-MAX_OFFSET_M, MAX_OFFSET_M), z,
            rng.uniform(-MAX_TURN_RAD, MAX_TURN_RAD))
    return {
        'trial': trial, 'scenario': scenario, 'colour': colours[target], 'box': names[target],
        'source': source, 'destination': destination,
        'sources': [] if scenario == 'search' else [source],
        'expected': 'RETURNED' if scenario == 'full' else 'DELIVERED',
        'layout': layout,
    }


# box (x, y, z, tilt) and slots by station -> station it stands at and distance to the slot's
# middle (m), or ('', None) if it lies down or is in no slot
def standing_at(pose: tuple, slots: dict) -> tuple:
    x, y, z, tilt = pose
    distance, station = min(
        (math.hypot(x - slot[0], y - slot[1]), station)
        for station, places in slots.items() for slot in places)
    height = slots[station][0][2]
    if distance > SLOT_RADIUS_M or abs(z - height) > SLOT_HEIGHT_M or tilt > MAX_TILT_RAD:
        return '', None
    return station, distance


# plan, outcome name and box poses after the delivery -> the part of the row Gazebo decides
def judge(plan: dict, outcome: str, poses: dict, slots: dict) -> dict:
    station, error = standing_at(poses[plan['box']], slots)
    wanted = plan['source'] if plan['expected'] == 'RETURNED' else plan['destination']
    knocked = sum(
        math.dist(poses[name][:3], start[:3]) > KNOCKED_M or poses[name][3] > MAX_TILT_RAD
        for name, start in plan['layout'].items() if name != plan['box'])
    return {
        'ended_at': station,
        # What the robot reports and where the box is both have to be right
        'succeeded': int(outcome == plan['expected'] and station == wanted),
        'slot_error_m': '' if error is None else round(error, 4),
        'knocked': knocked,
    }


# Runs a gz command and returns what it prints
# Raises RuntimeError if it fails or does not answer
def gz(*args: str) -> str:
    try:
        return subprocess.run(['gz', *args], capture_output=True, text=True, check=True,
                              timeout=REPLY_TIMEOUT_S).stdout
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as e:
        raise RuntimeError(f'gz {args[0]} failed, is the simulation running?') from e


def set_layout(layout: dict):
    poses = ', '.join(
        f'pose: {{name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
        f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}}}'
        for name, (x, y, z, yaw) in layout.items())
    reply = gz('service', '-s', f'/world/{WORLD}/set_pose_vector', '--reqtype', 'gz.msgs.Pose_V',
               '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', poses)
    if 'true' not in reply:
        raise RuntimeError('Gazebo did not move the boxes')


# one dynamic_pose message as JSON -> box name to (x, y, z, tilt)
def parse_poses(message: str) -> dict:
    poses = {}
    for model in json.loads(message)['pose']:
        if model['name'].startswith('box_'):
            # Values that are 0 are left out of the message
            p, q = model.get('position', {}), model.get('orientation', {})
            up = 1 - 2 * (q.get('x', 0) ** 2 + q.get('y', 0) ** 2)
            poses[model['name']] = (
                p.get('x', 0), p.get('y', 0), p.get('z', 0), math.acos(max(-1, min(1, up))))
    return poses


def box_poses() -> dict:
    printed = gz('topic', '-e', '-n', '1', '--json-output', '-t',
                 f'/world/{WORLD}/dynamic_pose/info')
    # gz can end without an error and without a message
    if not printed.strip():
        raise RuntimeError('Gazebo did not say where the boxes are')
    return parse_poses(printed.splitlines()[0])


class Operator:

    def __init__(self):
        self.node = rclpy.create_node('delivery_eval')
        self.client = ActionClient(self.node, MoveBox, '/move_box')
        if not self.client.wait_for_server(REPLY_TIMEOUT_S):
            raise RuntimeError('no /move_box server, is manipulation.launch.py running?')

    # future -> its result, or None if there is none in time
    def wait(self, future, timeout_s: float):
        deadline = time.monotonic() + timeout_s
        # In short steps, because Ctrl+C only shows between them if the robot has gone silent
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=WAIT_STEP_S)
        return future.result() if future.done() else None

    # plan -> MoveBox result, raises RuntimeError if the robot does not take or finish the order
    def deliver(self, plan: dict):
        sent = self.client.send_goal_async(MoveBox.Goal(
            colour=plan['colour'], sources=plan['sources'], destination=plan['destination']))
        try:
            handle = self.wait(sent, REPLY_TIMEOUT_S)
            if handle is not None and not handle.accepted:
                raise RuntimeError('the order was not accepted')
            reply = handle and self.wait(handle.get_result_async(), DELIVERY_TIMEOUT_S)
        except KeyboardInterrupt:
            print('cancelling the delivery', flush=True)
            ended = self.call_off(sent) is not None
            refused = sent.done() and not sent.result().accepted
            if not (ended or refused):
                print('the robot did not confirm it, so it may still be moving', flush=True)
            raise
        reply = reply or self.call_off(sent)
        if reply is None:
            raise RuntimeError('the delivery did not start, or did not end after it was cancelled')
        return reply.result

    # Cancels an order, even if the robot only accepts it now, so that it does not drive on alone
    # Returns the robot's reply, or None if there is none
    def call_off(self, sent):
        handle = self.wait(sent, REPLY_TIMEOUT_S)
        if handle is None or not handle.accepted:
            return None
        handle.cancel_goal_async()
        return self.wait(handle.get_result_async(), CANCEL_TIMEOUT_S)


# plan and MoveBox result -> its row, once Gazebo has said where the boxes are
def result_row(plan: dict, result, slots: dict) -> dict:
    outcome = OUTCOMES[result.outcome]
    return {
        **plan, 'outcome': outcome, 'message': result.message,
        # The robot only names a source once it has the box
        'picked': int(bool(result.source)), 'pick_attempts': result.pick_attempts,
        'duration_s': round(result.duration_s, 1), **judge(plan, outcome, box_poses(), slots)}


# Runs the trials with these numbers and writes a row for each to f as it ends
# Raises RuntimeError if the simulation or the robot stops answering, after a row that says so
def run_trials(numbers: range, seed: int, f):
    stock, slots = load_stock(), load_slots()
    operator = Operator()
    writer = csv.DictWriter(f, fieldnames=FIELDS, extrasaction='ignore')
    writer.writeheader()
    for trial in numbers:
        plan = plan_trial(trial, seed, stock, slots)
        try:
            set_layout(plan['layout'])
            row = result_row(plan, operator.deliver(plan), slots)
        except RuntimeError as e:
            writer.writerow({**plan, 'outcome': 'NO_RESULT', 'succeeded': 0, 'message': e})
            raise
        writer.writerow(row)
        f.flush()
        print(f"{trial} {plan['scenario']}: {plan['colour']} from {plan['source']} to "
              f"{plan['destination']}, {row['outcome']}, box at {row['ended_at'] or 'no slot'}, "
              f"{row['duration_s']} s", flush=True)


# Name for a run folder -> the same, raises ValueError if it could lead anywhere else
def run_name(text: str) -> str:
    if not re.fullmatch(r'[A-Za-z0-9_-][A-Za-z0-9_.-]*', text):
        raise ValueError
    return text


def main():
    parser = argparse.ArgumentParser(description='Seeded box deliveries')
    parser.add_argument('--run-id', type=run_name, required=True,
                        help='letters, digits, _, - and . (not first)')
    parser.add_argument('--trials', type=int, default=len(SCENARIOS))
    parser.add_argument('--first', type=int, default=1, help='number of the first trial')
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args()
    if args.trials < 1 or args.first < 1:
        parser.error('--trials and --first must be at least 1')

    run_dir = RUNS_DIR / args.run_id
    # delivery_success.py skips folders with this name, so half a run never counts as a whole one
    unfinished = RUNS_DIR / f'unfinished_{args.run_id}'
    if run_dir.exists() or unfinished.exists():
        parser.error(f'there is already a run called {args.run_id}')
    unfinished.mkdir(parents=True)
    # Ctrl+C must not close the connection that the running delivery is cancelled over
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        with open(unfinished / 'deliveries.csv', 'w', newline='') as f:
            run_trials(range(args.first, args.first + args.trials), args.seed, f)
    except RuntimeError as e:
        raise SystemExit(f'{e}, see {rel(unfinished)}') from e
    except KeyboardInterrupt:
        raise SystemExit(f'stopped, see {rel(unfinished)}') from None
    finally:
        rclpy.shutdown()
    unfinished.rename(run_dir)
    print(f'wrote {rel(run_dir)}')


if __name__ == '__main__':
    main()
