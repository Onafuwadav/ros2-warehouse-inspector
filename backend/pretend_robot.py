# Stands in for the robot, to try the backend and the dashboard without the simulation

# It drives along the saved map and does its tasks, but everything it finds is made up

# Usage from backend/, with the key that manage.py add-robot printed:
#   ROBOT_KEY=... python pretend_robot.py --speed-up 5

import argparse
import asyncio
import datetime as dt
import heapq
import itertools
import json
import math
import os
import random
import urllib.parse
import uuid
from typing import Any

from websockets.asyncio.client import ClientConnection, connect
from websockets.exceptions import ConnectionClosed, InvalidHandshake, InvalidURI

from app.config import BACKEND_DIR
from app.warehouse import Warehouse, load_warehouse

# Top speed of the real robot (m/s, rad/s)
SPEED = 0.26
TURN_SPEED = 1.82
# Time between two positions (s), and how long an inspection and a grasp take
STEP_S = 0.2
INSPECT_S = 2.0
GRASP_S = 20.0
# Distance between the points of a planned path (m)
GRID_M = 0.1


# start and goal in the map (m) -> points along a shortest path that the robot fits through
# Raises ValueError if there is none
def plan(warehouse: Warehouse, start: tuple, goal: tuple) -> list[tuple]:
    def place(cell: tuple) -> tuple:
        return start[0] + cell[0] * GRID_M, start[1] + cell[1] * GRID_M

    came_from = {(0, 0): None}
    costs = {(0, 0): 0.0}
    waiting = [(math.dist(start, goal), (0, 0))]
    while waiting:
        _, cell = heapq.heappop(waiting)
        if math.dist(place(cell), goal) < GRID_M:
            path = [goal]
            while cell is not None:
                path.append(place(cell))
                cell = came_from[cell]
            return path[::-1]
        for step in itertools.product((-1, 0, 1), repeat=2):
            neighbour = (cell[0] + step[0], cell[1] + step[1])
            cost = costs[cell] + math.hypot(*step)
            if cost < costs.get(neighbour, math.inf) and warehouse.fits(*place(neighbour)):
                costs[neighbour] = cost
                came_from[neighbour] = cell
                left = math.dist(place(neighbour), goal) / GRID_M
                heapq.heappush(waiting, (cost + left, neighbour))
    raise ValueError(f'No path to ({goal[0]:.2f}, {goal[1]:.2f})')


class PretendRobot:
    def __init__(self, socket: ClientConnection, warehouse: Warehouse, speed_up: float) -> None:
        self._socket = socket
        self._warehouse = warehouse
        self._speed_up = speed_up
        self._seq = itertools.count()
        # The map starts where the robot does (m, rad)
        self._x, self._y, self._yaw = 0.0, 0.0, 0.0
        self._linear, self._angular = 0.0, 0.0
        self._run_id: str | None = None
        # Task it is on, and what carries it out
        self._task_id: int | None = None
        self._work: asyncio.Task | None = None

    # Reports the position and takes tasks until the connection ends
    async def run(self) -> None:
        await self._send('ready', run_id=None, task_id=None)
        async with asyncio.TaskGroup() as group:
            group.create_task(self._keep_reporting_pose())
            async for text in self._socket:
                message = json.loads(text)
                match message['type']:
                    case 'task':
                        await self._start(message['task'])
                        self._work = asyncio.create_task(self._carry_out(message['task']))
                        group.create_task(self._finish(self._task_id, self._work))
                    case 'cancel_task' if message['task_id'] == self._task_id:
                        self._work.cancel()
                    case 'error':
                        print('The backend refused a message:', message['detail'])

    async def _send(self, message_type: str, **fields: Any) -> None:
        await self._socket.send(
            json.dumps({'type': message_type, 'seq': next(self._seq), **fields})
        )

    # type of report and its data -> sent as part of the current run
    async def _report(self, kind: str, **data: Any) -> None:
        await self._send(kind, run_id=self._run_id, data={'stamp': now(), **data})

    async def _report_pose(self) -> None:
        await self._report(
            'pose',
            x=self._x,
            y=self._y,
            yaw=self._yaw,
            linear=self._linear,
            angular=self._angular,
        )

    async def _keep_reporting_pose(self) -> None:
        while True:
            await self._report_pose()
            await asyncio.sleep(STEP_S)

    # Starts a run for a task, before a message to cancel the task can be read
    async def _start(self, task: dict[str, Any]) -> None:
        print(f'Task {task["id"]}: {task["kind"]} {task["params"]}')
        self._run_id = str(uuid.uuid4())
        self._task_id = task['id']
        await self._send(
            'run_start',
            run_id=self._run_id,
            kind=task['kind'],
            task_id=task['id'],
            stamp=now(),
        )
        await self._send('task_status', task_id=task['id'], status='running')
        await self._report_pose()

    async def _carry_out(self, task: dict[str, Any]) -> None:
        match task['kind']:
            case 'drive':
                await self._drive(**task['params'])
            case 'inspect':
                await self._inspect(**task['params'])
            case 'move_box':
                await self._move_box(**task['params'])

    # Waits for the work on a task and reports how it went
    async def _finish(self, task_id: int, work: asyncio.Task) -> None:
        status, detail = 'succeeded', ''
        try:
            await work
        except asyncio.CancelledError:
            if asyncio.current_task().cancelling():
                # This program is ending, and not only the task
                raise
            status = 'cancelled'
        except ValueError as e:
            status, detail = 'failed', str(e)
        self._linear = self._angular = 0.0
        await self._report_pose()
        await self._send('run_end', run_id=self._run_id, status=status, stamp=now())
        self._run_id = self._task_id = None
        await self._send('task_status', task_id=task_id, status=status, detail=detail)
        print(f'Task {task_id} {status} {detail}')

    async def _drive(self, x: float, y: float, yaw: float) -> None:
        for point in plan(self._warehouse, (self._x, self._y), (x, y))[1:]:
            await self._turn(math.atan2(point[1] - self._y, point[0] - self._x))
            while left := math.dist((self._x, self._y), point):
                step = min(left, SPEED * STEP_S * self._speed_up)
                self._x += (point[0] - self._x) * step / left
                self._y += (point[1] - self._y) * step / left
                self._linear = SPEED
                await asyncio.sleep(STEP_S * step / (SPEED * STEP_S * self._speed_up))
        self._linear = 0.0
        await self._turn(yaw)

    async def _turn(self, yaw: float) -> None:
        left = math.remainder(yaw - self._yaw, math.tau)
        self._yaw = yaw
        self._angular = math.copysign(TURN_SPEED, left)
        await asyncio.sleep(abs(left) / TURN_SPEED / self._speed_up)
        self._angular = 0.0

    async def _inspect(self, shelves: list[str], laps: int) -> None:
        route = [
            waypoint
            for shelf in shelves or [None]
            for waypoint in self._warehouse.waypoints
            if shelf in (None, waypoint['shelf'])
        ]
        for waypoint in route * laps:
            await self._drive(waypoint['x'], waypoint['y'], waypoint['yaw'])
            await asyncio.sleep(INSPECT_S / self._speed_up)
            status = random.choices(('ok', 'blurry', 'missing'), (18, 1, 1))[0]
            seen = status != 'missing'
            await self._report(
                'inspection',
                shelf=waypoint['shelf'],
                expected_marker=waypoint['marker_id'],
                observed_marker=waypoint['marker_id'] if seen else None,
                status=status,
                focus_score=random.uniform(3000, 6000) if status == 'ok' else 900.0 * seen,
                marker_error_m=random.uniform(0.01, 0.04) if seen else None,
                dwell_s=INSPECT_S,
            )

    async def _move_box(self, colour: str, sources: list[str], destination: str) -> None:
        start = asyncio.get_running_loop().time()
        source = random.choice(
            sources or [shelf for shelf in self._warehouse.shelves if shelf != destination]
        )
        for station in (source, destination):
            await self._drive(*self._warehouse.stations[station])
            await asyncio.sleep(GRASP_S / self._speed_up)
            await self._report(
                'event',
                level='info',
                source='pretend_robot',
                code='BOX_PICKED' if station == source else 'BOX_PLACED',
                message=f'{colour} box at {station}',
            )
        await self._report(
            'delivery',
            colour=colour,
            source=source,
            destination=destination,
            outcome='delivered',
            message='',
            pick_attempts=1,
            duration_s=(asyncio.get_running_loop().time() - start) * self._speed_up,
        )


def now() -> str:
    return dt.datetime.now(dt.UTC).isoformat()


# Raises SystemExit when the connection ends, or if there is none
async def connect_and_run(url: str, key: str, speed_up: float) -> None:
    bringup = BACKEND_DIR.parent / 'ros2_ws' / 'src' / 'inspector_bringup'
    warehouse = load_warehouse(bringup)
    try:
        async with connect(url, additional_headers={'X-Robot-Key': key}) as socket:
            print('Connected, waiting for tasks')
            await PretendRobot(socket, warehouse, speed_up).run()
    except* (OSError, UnicodeError, InvalidHandshake, InvalidURI) as e:
        raise SystemExit(f'Cannot connect to {url}: {e.exceptions[0]}') from e
    except* ConnectionClosed as e:
        raise SystemExit('The backend closed the connection') from e


def main() -> None:
    parser = argparse.ArgumentParser(description='Stand in for the robot')
    parser.add_argument('--url', default='ws://localhost:8000/ws/robot')
    parser.add_argument('--speed-up', type=float, default=1.0)
    args = parser.parse_args()
    if args.speed_up <= 0:
        parser.error('--speed-up must be more than 0')
    try:
        # Reading the port checks it
        _ = urllib.parse.urlsplit(args.url).port
    except ValueError as e:
        parser.error(f'--url: {e}')
    key = os.environ.get('ROBOT_KEY')
    if not key:
        raise SystemExit('Set ROBOT_KEY to the key of the robot')
    try:
        asyncio.run(connect_and_run(args.url, key, args.speed_up))
    except KeyboardInterrupt:
        print('Stopped')


if __name__ == '__main__':
    main()
