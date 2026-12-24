// Robot that drives through the flat warehouse, steered by the trained network

// Its methods are generators that yield after each step of STEP_S, so that a drive can be stopped

import type { Point } from '../geometry'
import type { Place } from '../types'
import type { Floor } from './floor'
import type { unpackNetwork } from './network'
import {
  clamp,
  keepClear,
  laserPoints,
  limitChange,
  MAX_SPEED,
  move,
  observe,
  placeSeenFrom,
  type Speed,
  slowDown,
  wrap,
} from './steering'

export const STEP_S = 0.1
// Every so many steps there is a new laser scan, and a new path
const SCAN_STEPS = 2
const PLAN_STEPS = 10
// Steps between a command and the wheels, which stands for all that is late on the real robot
const DELAY_STEPS = 2
const LASER_NOISE_M = 0.01
// When Nav2 calls a goal reached (m, rad)
const GOAL_M = 0.05
const GOAL_RAD = 0.25
// A drive has failed when the robot stays within these for that long (m, rad, s)
const MOVED_M = 0.02
const MOVED_RAD = 0.1
const STUCK_S = 5
// How the robot goes the last bit to a station and back (m/s), and how far ahead it aims (m)
const DOCK_SPEED = 0.12
const DOCK_AIM_M = 0.25
// It has docked this close to the place (m, rad)
const DOCKED_M = 0.01
const DOCKED_RAD = 0.02

export type Steps<Result = void> = Generator<void, Result, void>

export class Robot {
  place: Place = { x: 0, y: 0, yaw: 0 }
  // What the wheels do
  speed: Speed = [0, 0]
  // Way driven so far (m)
  driven = 0
  // Last command, and the ones that have not reached the wheels yet
  private command: Speed = [0, 0]
  private waiting: Speed[] = Array.from({ length: DELAY_STEPS }, () => [0, 0])

  // random gives numbers from 0 to 1 for the noise of the laser
  constructor(
    private floor: Floor,
    private network: ReturnType<typeof unpackNetwork>,
    private maxAccel: Speed,
    private random: () => number,
  ) {}

  // Drives to a goal like policy_node, -> what went wrong, null if it got there
  *drive(goal: Place): Steps<string | null> {
    let [ranges, scannedAt] = [this.scan(), this.place]
    let path: Point[] = []
    let isThere = false
    let stoodAt = this.place
    let still = 0
    for (let step = 0; ; step++) {
      if (step % SCAN_STEPS === 0) [ranges, scannedAt] = [this.scan(), this.place]
      if (step % PLAN_STEPS === 0) {
        try {
          path = this.floor.plan(this.place, goal)
        } catch {
          return 'There is no way to the goal'
        }
        // Nav2's goal checker starts over with every new path
        isThere = false
      }
      const ahead = placeSeenFrom(this.place, goal)
      if (Math.hypot(ahead.x, ahead.y) < GOAL_M) isThere = true
      if (isThere && Math.abs(ahead.yaw) < GOAL_RAD) break

      const [forward = 0, turning = 0] = this.network(observe(ranges, path, goal, this.place))
      const wanted: Speed = [
        clamp(forward, -1, 1) * MAX_SPEED[0],
        clamp(turning, -1, 1) * MAX_SPEED[1],
      ]
      const points = laserPoints(ranges, placeSeenFrom(scannedAt, this.place))
      const command = keepClear(points, wanted, this.command, this.maxAccel)
      this.command = limitChange(command, this.command, this.maxAccel, STEP_S)
      this.waiting.push(this.command)
      this.turnWheels(slowDown(points, this.waiting.shift() ?? [0, 0]))
      yield

      const isStill =
        Math.max(Math.abs(this.place.x - stoodAt.x), Math.abs(this.place.y - stoodAt.y)) <= MOVED_M &&
        Math.abs(wrap(this.place.yaw - stoodAt.yaw)) <= MOVED_RAD
      if (!isStill) stoodAt = this.place
      still = isStill ? still + STEP_S : 0
      if (still >= STUCK_S) {
        yield* this.stop()
        return 'The robot got stuck on the way'
      }
    }
    yield* this.stop()
    return null
  }

  // Goes straight on to a place in front of a station, without the network or the laser
  *dock(goal: Place): Steps {
    for (;;) {
      const ahead = placeSeenFrom(this.place, goal)
      if (ahead.x < DOCKED_M) break
      // Steers onto the line on which the goal looks straight ahead
      const back = Math.min(ahead.x, DOCK_AIM_M)
      const aim = {
        x: ahead.x - (ahead.x - back) * Math.cos(ahead.yaw),
        y: ahead.y - (ahead.x - back) * Math.sin(ahead.yaw),
      }
      const turn = Math.atan2(aim.y, Math.max(aim.x, DOCKED_M))
      const forward = Math.min(DOCK_SPEED, Math.max(ahead.x, 0.02))
      yield* this.go([forward, clamp(2 * turn, -0.5, 0.5)])
    }
    for (;;) {
      const { yaw } = placeSeenFrom(this.place, goal)
      if (Math.abs(yaw) < DOCKED_RAD) break
      yield* this.go([0, clamp(2 * yaw, -0.5, 0.5)])
    }
    yield* this.stop()
  }

  // Backs away from a station
  *undock(distance: number): Steps {
    const from = this.place
    while (Math.hypot(this.place.x - from.x, this.place.y - from.y) < distance) {
      yield* this.go([-DOCK_SPEED, 0])
    }
    yield* this.stop()
  }

  // Brakes until the wheels stand still
  *stop(): Steps {
    this.waiting = this.waiting.map(() => [0, 0])
    while (this.speed[0] !== 0 || this.speed[1] !== 0) yield* this.go([0, 0])
    this.command = [0, 0]
  }

  // One step at a speed without delay, as far as the wheels can follow
  private *go(wanted: Speed): Steps {
    this.command = limitChange(wanted, this.speed, this.maxAccel, STEP_S)
    this.turnWheels(this.command)
    yield
  }

  private turnWheels(speed: Speed) {
    const next = move(this.place, speed, STEP_S)
    const room = this.floor.room(next)
    // A robot that touches something can only turn, or move away from it
    const isBlocked = room <= 0 && room < this.floor.room(this.place)
    this.speed = isBlocked ? [0, 0] : speed
    if (isBlocked) return
    this.place = { ...next, yaw: wrap(next.yaw) }
    this.driven += Math.abs(speed[0]) * STEP_S
  }

  private scan(): number[] {
    return this.floor.scan(this.place).map((range) => range + LASER_NOISE_M * this.noise())
  }

  // -> random number of a normal distribution, by the method of Box and Muller
  private noise(): number {
    const radius = Math.sqrt(-2 * Math.log(1 - this.random()))
    return radius * Math.cos(2 * Math.PI * this.random())
  }
}
