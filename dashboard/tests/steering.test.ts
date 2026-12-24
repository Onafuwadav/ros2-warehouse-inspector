// Steering in the browser against what the Python code of the robot answers

import { readFileSync } from 'node:fs'
import { expect, test } from 'vitest'
import { Floor } from '../src/sim/floor'
import { unpackNetwork } from '../src/sim/network'
import {
  keepClear,
  laserPoints,
  limitChange,
  MAX_SPEED,
  observe,
  type Speed,
  slowDown,
} from '../src/sim/steering'
import type { SimulationFile } from '../src/sim/Simulation'
import type { Place } from '../src/types'

const read = (path: string) => JSON.parse(readFileSync(path, 'utf8'))

// Written by learning/export_simulation.py
const file: SimulationFile = read('public/simulation.json')
interface Answer {
  pose: [number, number, number]
  goal: [number, number, number]
  moved: [number, number, number]
  last: Speed
  ranges: number[]
  path: [number, number][]
  to_go: number
  observation: number[]
  action: number[]
  kept: number[]
  kept_ahead: number[]
  limited: number[]
  slowed: number[]
}
const answers: Answer[] = read('tests/steering.json')
const floor = new Floor(file.obstacles)
const network = unpackNetwork(file.network)

const toPlace = ([x, y, yaw]: [number, number, number]): Place => ({ x, y, yaw })

function expectClose(numbers: number[], others: number[], most: number) {
  expect(numbers).toHaveLength(others.length)
  numbers.forEach((number, i) => {
    expect(Math.abs(number - (others[i] as number))).toBeLessThan(most)
  })
}

test.each(answers.map((answer, i) => [i, answer] as const))('situation %i', (_, answer) => {
  const [pose, goal, moved] = [toPlace(answer.pose), toPlace(answer.goal), toPlace(answer.moved)]
  expectClose(floor.scan(pose), answer.ranges, 1e-3)
  expectClose([floor.toGo(pose, goal)], [answer.to_go], 1e-6)

  const path = answer.path.map(([x, y]) => ({ x, y }))
  const seen = observe(answer.ranges, path, goal, pose)
  expectClose(seen, answer.observation, 1e-5)
  const action = network(seen).map(
    (share, i) => Math.min(1, Math.max(-1, share)) * (MAX_SPEED[i] as number),
  ) as Speed
  expectClose(action, answer.action, 1e-4)

  const points = laserPoints(answer.ranges, moved)
  const accel = file.max_accel
  expectClose(keepClear(points, answer.action as Speed, answer.last, accel), answer.kept, 1e-6)
  const ahead = keepClear(points, [MAX_SPEED[0], 0], answer.last, accel)
  expectClose(ahead, answer.kept_ahead, 1e-6)
  expectClose(limitChange(answer.action as Speed, answer.last, accel, 0.1), answer.limited, 1e-9)
  expectClose(slowDown(points, answer.last), answer.slowed, 1e-9)
})

test('the paths are as long as those of the Python code and touch nothing', () => {
  const lengthOf = (path: { x: number; y: number }[]) =>
    path.slice(1).reduce((sum, to, i) => {
      const from = path[i] as { x: number; y: number }
      return sum + Math.hypot(to.x - from.x, to.y - from.y)
    }, 0)
  for (const { pose, goal, path } of answers) {
    const own = floor.plan(toPlace(pose), toPlace(goal))
    const theirs = lengthOf(path.map(([x, y]) => ({ x, y })))
    expect(Math.abs(lengthOf(own) - theirs)).toBeLessThan(0.1)
    expect(own.at(-1)).toEqual({ x: goal[0], y: goal[1] })
    for (const point of own.slice(1)) expect(floor.room(point)).toBeGreaterThan(0)
  }
})
