// What the robot senses -> its next command, as in the ROS package inspector_learning

// tests/steering.json holds what the Python code answers, and the tests compare the two
// Commands and speeds are forward (m/s) and turning (rad/s), places x, y (m) and yaw (rad)

import type { Point } from '../geometry'
import type { Place } from '../types'

export type Speed = [forward: number, turning: number]

// Limits that Nav2 drives with too
export const MAX_SPEED: Speed = [0.26, 1.82]

// The laser's beams start straight ahead, and the last one ends just short of a full turn (rad)
const BEAMS = 360
const LAST_BEAM = 6.28
export const ANGLES = Array.from({ length: BEAMS }, (_, i) => (i * LAST_BEAM) / (BEAMS - 1))
// Where the laser is, ahead of the robot's middle (m)
export const LASER_AHEAD_M = -0.064

const SCAN_BINS = 36
// Obstacles further away than this do not matter to the steering (m)
const SCAN_LIMIT_M = 3.5
// Points of the path ahead that the network sees, as distances along it (m)
const SEEN_M = [0, 0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 1, 1.5]
const PATH_LENGTH_M = 1.5
// An obstacle at this distance reads as 1, and one twice as far as 0.5 (m)
const CLOSE_M = 0.2
// Inside this the network steers to the goal itself, and turns to the goal's heading (m)
const NEAR_GOAL_M = 0.3

// Nav2's collision monitor blocks the robot with this many laser points in this circle (m)
const MONITOR_POINTS = 6
const MONITOR_RADIUS_M = 0.23
// How far ahead it looks, and in what steps (s)
const MONITOR_AHEAD_S = 1.2
const MONITOR_STEP_S = 0.1
// Middle of the robot's body behind its turning point, half its length and half its width (m)
const BODY_BEHIND_M = 0.064
const HALF_BODY_M = [0.1325, 0.153] as const
// Least room to keep around circle and body, and a difference in room that does not matter (m)
const KEEP_M = 0.04
const SAME_ROOM_M = 0.005
// Time until a command reaches the wheels, for how long its way is followed then, in steps (s)
const DELAY_S = 0.2
const AHEAD_S = 0.8
const WAY_STEP_S = 0.1

export const clamp = (value: number, low: number, high: number) =>
  Math.min(high, Math.max(low, value))

// angle -> the same angle from -pi to pi
export const wrap = (angle: number) => angle - 2 * Math.PI * Math.round(angle / (2 * Math.PI))

// point in the map -> the point as a robot in this place sees it
export function seenFrom({ x, y, yaw }: Place, point: Point): Point {
  const [cos, sin] = [Math.cos(yaw), Math.sin(yaw)]
  const [dx, dy] = [point.x - x, point.y - y]
  return { x: cos * dx + sin * dy, y: cos * dy - sin * dx }
}

// place in the map -> the place as a robot in the other one sees it
export const placeSeenFrom = (robot: Place, place: Place): Place => ({
  ...seenFrom(robot, place),
  yaw: wrap(place.yaw - robot.yaw),
})

// ranges of the beams (m) -> their points as the robot sees them, moved is its way since the scan
export function laserPoints(ranges: number[], moved: Place): Point[] {
  return ranges.map((range, i) => {
    const angle = ANGLES[i] ?? 0
    const [x, y] = [range * Math.cos(angle) + LASER_AHEAD_M, range * Math.sin(angle)]
    return seenFrom(moved, { x, y })
  })
}

// ranges (m) -> nearest in each sector, all sectors have as many beams
function binScan(ranges: number[]): number[] {
  const size = BEAMS / SCAN_BINS
  return Array.from({ length: SCAN_BINS }, (_, i) =>
    clamp(Math.min(...ranges.slice(i * size, (i + 1) * size)), 0, SCAN_LIMIT_M),
  )
}

// path in the map and the robot -> the points of it at SEEN_M, as the robot sees them
// Past the end of the path they stay on its last point; the path must not be empty
function pathAhead(path: Point[], robot: Place): Point[] {
  const points = path.map((point) => seenFrom(robot, point))
  const distances = points.map(({ x, y }) => Math.hypot(x, y))
  let at = distances.indexOf(Math.min(...distances))
  // Way along the path up to points[at]
  let along = 0
  return SEEN_M.map((wanted) => {
    for (;;) {
      const [from, to] = [points[at] as Point, points[at + 1]]
      if (!to) return from
      const length = Math.hypot(to.x - from.x, to.y - from.y)
      if (length > 0 && along + length >= wanted) {
        const share = (wanted - along) / length
        return { x: from.x + share * (to.x - from.x), y: from.y + share * (to.y - from.y) }
      }
      along += length
      at += 1
    }
  })
}

// ranges (m), path and goal in the map, and the robot -> the numbers the network sees
export function observe(ranges: number[], path: Point[], goal: Place, robot: Place): number[] {
  const { x, y, yaw } = placeSeenFrom(robot, goal)
  const distance = Math.hypot(x, y)
  const reach = Math.max(distance, NEAR_GOAL_M)
  // The goal's heading only matters on the last stretch
  const nearness = Math.max(0, 1 - distance / NEAR_GOAL_M)
  return [
    ...binScan(ranges).map((range) => CLOSE_M / Math.max(range, CLOSE_M / 2)),
    ...pathAhead(path, robot).flatMap((point) => [point.x / PATH_LENGTH_M, point.y / PATH_LENGTH_M]),
    x / reach,
    y / reach,
    nearness * Math.sin(yaw),
    nearness * Math.cos(yaw),
  ]
}

// wanted and last speed, largest change of each per second, time since the last one (s) -> speed
export function limitChange(wanted: Speed, last: Speed, maxAccel: Speed, elapsed: number): Speed {
  const limit = (i: 0 | 1) =>
    last[i] + clamp(wanted[i] - last[i], -maxAccel[i] * elapsed, maxAccel[i] * elapsed)
  return [limit(0), limit(1)]
}

// speed and time (s) -> the place reached with it
export function move(place: Place, [forward, turning]: Speed, elapsed: number): Place {
  const middle = place.yaw + (turning * elapsed) / 2
  return {
    x: place.x + elapsed * forward * Math.cos(middle),
    y: place.y + elapsed * forward * Math.sin(middle),
    yaw: place.yaw + turning * elapsed,
  }
}

// Commands to choose from instead of the wanted one
const CHOICES = [1, 0.5, 0, -0.5].flatMap((forward) =>
  Array.from({ length: 17 }, (_, i): Speed => [
    forward * MAX_SPEED[0],
    (i / 8 - 1) * MAX_SPEED[1],
  ]),
)

// Laser points and a place of the robot, as it sees both now -> room around it there (m)
function roomAt(points: Point[], place: Place): number {
  // Fewer points than that can be noise, and do not block the robot
  const nearest = Array<number>(MONITOR_POINTS).fill(Number.POSITIVE_INFINITY)
  for (const point of points) {
    const { x, y } = seenFrom(place, point)
    const beyond = Math.max(Math.abs(x + BODY_BEHIND_M) - HALF_BODY_M[0], 0)
    const beside = Math.max(Math.abs(y) - HALF_BODY_M[1], 0)
    const room = Math.min(Math.hypot(beyond, beside), Math.hypot(x, y) - MONITOR_RADIUS_M)
    // Kept in order, the last one is what counts
    let at = MONITOR_POINTS - 1
    if (room >= (nearest[at] as number)) continue
    for (; at > 0 && (nearest[at - 1] as number) > room; at--) {
      nearest[at] = nearest[at - 1] as number
    }
    nearest[at] = room
  }
  return nearest[MONITOR_POINTS - 1] as number
}

// -> least room on the way of a command, and room at its end (m)
function roomKept(points: Point[], command: Speed, last: Speed, maxAccel: Speed): Speed {
  let place: Place = { x: 0, y: 0, yaw: 0 }
  let speed = last
  let least = Number.POSITIVE_INFINITY
  let room = least
  const steps = Math.round((DELAY_S + AHEAD_S) / WAY_STEP_S)
  for (let step = 0; step < steps; step++) {
    const before = speed
    if (step >= Math.round(DELAY_S / WAY_STEP_S)) {
      speed = limitChange(command, before, maxAccel, WAY_STEP_S)
    }
    place = move(place, [(before[0] + speed[0]) / 2, (before[1] + speed[1]) / 2], WAY_STEP_S)
    // Every other step is close enough
    if (step % 2 === 0) continue
    room = roomAt(points, place)
    least = Math.min(least, room)
  }
  return [least, room]
}

// laser points as the robot sees them now, wanted and last command, largest change per second
// -> the command nearest to the wanted one that keeps KEEP_M of room, or about the most there is
export function keepClear(points: Point[], wanted: Speed, last: Speed, maxAccel: Speed): Speed {
  // Anything beyond the reach of the rear corners does not matter
  const corner = Math.hypot(BODY_BEHIND_M + HALF_BODY_M[0], HALF_BODY_M[1])
  const reach = MAX_SPEED[0] * (DELAY_S + AHEAD_S) + corner + KEEP_M
  const near = points.filter(({ x, y }) => Math.hypot(x, y) < reach)
  if (Math.min(...roomKept(near, wanted, last, maxAccel)) >= KEEP_M) return wanted
  let choices = [wanted, ...CHOICES].map((command) => ({
    command,
    rooms: roomKept(near, command, last, maxAccel),
    change: Math.hypot(
      (command[0] - wanted[0]) / MAX_SPEED[0],
      (command[1] - wanted[1]) / MAX_SPEED[1],
    ),
  }))
  // The way comes first, but a robot that is too close already can only improve where it ends
  for (const i of [0, 1] as const) {
    const most = Math.max(...choices.map(({ rooms }) => rooms[i]))
    choices = choices.filter(({ rooms }) => rooms[i] >= Math.min(KEEP_M, most - SAME_ROOM_M))
  }
  return choices.reduce((best, choice) => (choice.change < best.change ? choice : best)).command
}

// laser points as the robot sees them now, and its speed -> the speed that Nav2 allows
// With something closer than MONITOR_RADIUS_M all motion is blocked, also away from it
export function slowDown(points: Point[], speed: Speed): Speed {
  // Points further away than the robot gets in that time cannot matter
  const reach = MONITOR_RADIUS_M + Math.abs(speed[0]) * MONITOR_AHEAD_S
  const near = points.filter(({ x, y }) => Math.hypot(x, y) <= reach)
  let [x, y] = [0, 0]
  const steps = Math.round(MONITOR_AHEAD_S / MONITOR_STEP_S) + 2
  for (let step = 0; step < steps; step++) {
    const [ownX, ownY] = [x, y]
    const close = near.filter((point) => Math.hypot(point.x - ownX, point.y - ownY) < MONITOR_RADIUS_M)
    if (close.length >= MONITOR_POINTS) {
      // Nav2 counts the time before the step that touches
      const share = (Math.max(step - 1, 0) * MONITOR_STEP_S) / MONITOR_AHEAD_S
      return [speed[0] * share, speed[1] * share]
    }
    const yaw = step * MONITOR_STEP_S * speed[1]
    x += MONITOR_STEP_S * speed[0] * Math.cos(yaw)
    y += MONITOR_STEP_S * speed[0] * Math.sin(yaw)
  }
  return speed
}
