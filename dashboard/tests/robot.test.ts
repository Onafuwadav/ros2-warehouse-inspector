// How the simulated robot carries out what a network wants, with made-up networks and rooms

import { expect, test } from 'vitest'
import { Floor, type Obstacle } from '../src/sim/floor'
import { Robot, STEP_S, type Steps } from '../src/sim/robot'
import type { Speed } from '../src/sim/steering'
import type { Place } from '../src/types'

const ACCEL: Speed = [2.5, 3.2]
// Walls 1 m thick around 6 x 6 m, with the middle at 0, 0
const WALLS: Obstacle[] = [
  [-4, -4, -3, 4],
  [3, -4, 4, 4],
  [-4, -4, 4, -3],
  [-4, 3, 4, 4],
]
const floor = new Floor(WALLS)
// Without noise from the laser
const NO_NOISE = () => 0

// network that wants this in each step -> robot
function make(network: (inputs: number[]) => number[], random = NO_NOISE, room = floor) {
  return new Robot(room, network, ACCEL, random)
}

// -> result of the steps, how many there were, and the least room and highest speed on the way
function run<Result>(robot: Robot, steps: Steps<Result>, most = 2000, room = floor) {
  let least = Number.POSITIVE_INFINITY
  let fastest = 0
  for (let count = 0; count < most; count++) {
    const { done, value } = steps.next()
    least = Math.min(least, room.room(robot.place))
    fastest = Math.max(fastest, Math.abs(robot.speed[0]))
    if (done) return { result: value as Result, count, least, fastest }
  }
  throw new Error('The robot goes on forever')
}

const place = (x: number, y: number, yaw = 0): Place => ({ x, y, yaw })

test('a network that wants to drive into a wall is kept clear of it', () => {
  const robot = make(() => [1, 0])
  const { result, least, fastest } = run(robot, robot.drive(place(-2, 0)))
  expect(result).toBe('The robot got stuck on the way')
  expect(fastest).toBeCloseTo(0.26)
  // The rule keeps 4 cm, counted from the slightly larger circle of the collision monitor
  expect(least).toBeGreaterThan(0.05)
  expect(least).toBeLessThan(0.2)
  expect(robot.speed).toEqual([0, 0])
})

test('nothing moves with something inside the circle of the collision monitor', () => {
  const robot = make(() => [-1, 0])
  // The circle has 23 cm, and the robot itself 22 cm
  robot.place = place(3 - 0.225, 0)
  const { result, count } = run(robot, robot.drive(place(0, 0)))
  expect(result).toBe('The robot got stuck on the way')
  expect(robot.place).toEqual(place(3 - 0.225, 0))
  // After 5 s
  expect(count * STEP_S).toBeCloseTo(5, 0)
})

// The first turn of the second one is over 180 degrees
test.each([0, 0.001 - Math.PI])('a robot that only trembles is stuck, also facing %f', (yaw) => {
  let step = 0
  const robot = make(() => [0, step++ % 2 ? 0.05 : -0.05])
  robot.place = place(0, 0, yaw)
  const { result, count } = run(robot, robot.drive(place(2, 0)))
  expect(result).toBe('The robot got stuck on the way')
  expect(count * STEP_S).toBeLessThan(7)
})

test('a command reaches the wheels after two steps, and no faster than they can follow', () => {
  const robot = make(() => [1, 0])
  const steps = robot.drive(place(2, 0))
  const speeds = Array.from({ length: 4 }, () => {
    steps.next()
    return robot.speed[0]
  })
  expect(speeds).toEqual([0, 0, 0.25, 0.26])
})

test('what is still on its way to the wheels is dropped when the robot stops', () => {
  const robot = make(() => [1, 0])
  const steps = robot.drive(place(2, 0))
  for (let step = 0; step < 10; step++) steps.next()
  run(robot, robot.stop())
  const { x } = robot.place
  // The next drive starts from standing still
  robot.drive(place(-2, 0)).next()
  expect(robot.place.x).toBe(x)
  expect(robot.speed[0]).toBeCloseTo(0)
})

test('the goal has to be close and in the right direction', () => {
  const robot = make(() => [0, 0.2])
  // Turns on the spot of the goal until it faces about the right way
  expect(run(robot, robot.drive(place(0.02, 0, 1))).result).toBeNull()
  expect(robot.place.yaw).toBeGreaterThan(0.7)
  expect(robot.place.yaw).toBeLessThan(1.1)
})

test('a robot that has only passed the goal does not turn to its heading elsewhere', () => {
  let step = 0
  // Straight on for 3 s, then a turn to the left, and then nothing any more
  const robot = make(() => {
    step += 1
    if (step < 30) return [1, 0]
    return step < 60 ? [0, 0.3] : [0, 0]
  })
  const { result } = run(robot, robot.drive(place(0, 0, 1)))
  expect(robot.place.x).toBeGreaterThan(0.5)
  expect(robot.place.yaw).toBeGreaterThan(1)
  expect(result).toBe('The robot got stuck on the way')
})

test('without a way to the goal the robot stays', () => {
  const divided = new Floor([...WALLS, [-0.1, -4, 0.1, 4]])
  const robot = make(() => [1, 0], NO_NOISE, divided)
  robot.place = place(-1, 0)
  expect(run(robot, robot.drive(place(1, 0)), 10, divided)).toMatchObject({
    result: 'There is no way to the goal',
    count: 0,
  })
})

test('the network sees the noise of the laser', () => {
  const seen: number[][] = []
  const watch = (inputs: number[]) => {
    seen.push(inputs.slice(0, 36))
    return [0, 0]
  }
  for (const random of [NO_NOISE, () => 0.5]) make(watch, random).drive(place(2, 0)).next()
  expect(seen[0]).not.toEqual(seen[1])
})

test('docking ends right in front of the station, and undocking backs away from it', () => {
  const robot = make(() => [0, 0])
  robot.place = place(1.95, 0.05, 0.25)
  run(robot, robot.dock(place(2.6, 0)))
  expect(robot.place.x).toBeCloseTo(2.6, 1)
  expect(Math.abs(robot.place.y)).toBeLessThan(0.02)
  expect(Math.abs(robot.place.yaw)).toBeLessThan(0.03)
  const { driven } = robot
  expect(driven).toBeGreaterThan(0.6)
  run(robot, robot.undock(0.7))
  expect(robot.place.x).toBeLessThan(1.92)
  expect(robot.place.x).toBeGreaterThan(1.85)
  expect(robot.driven - driven).toBeCloseTo(0.7, 1)
})

test('a robot that touches a wall gets no further, but can back away', () => {
  const robot = make(() => [0, 0])
  robot.place = place(2.7, 0)
  // Nothing looks at the laser while the robot docks
  const steps = robot.dock(place(4, 0))
  for (let step = 0; step < 100; step++) steps.next()
  expect(floor.room(robot.place)).toBeGreaterThan(0)
  expect(robot.speed[0]).toBe(0)
  robot.place = place(2.79, 0)
  run(robot, robot.undock(0.2))
  expect(robot.place.x).toBeLessThan(2.6)
})
