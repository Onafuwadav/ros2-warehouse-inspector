// Robot simulated in the browser, with the real network and warehouse

import { readFileSync } from 'node:fs'
import { afterEach, expect, test, vi } from 'vitest'
import { Floor } from '../src/sim/floor'
import { Simulation, type SimulationFile } from '../src/sim/Simulation'
import type { LiveMessage, TaskRequest, Warehouse } from '../src/types'
import { stamp } from './data'

const read = (path: string) => JSON.parse(readFileSync(path, 'utf8'))
const file: SimulationFile = read('public/simulation.json')
const { warehouse }: { warehouse: Warehouse } = read('public/demo.json')
const floor = new Floor(file.obstacles)
// Longest that any task here may take (steps of 0.1 s)
const MOST_STEPS = 10000

afterEach(() => vi.useRealTimers())

// Generator of Park and Miller, for the same numbers every time
function makeRandom() {
  let seed = 12345
  return () => {
    seed = (seed * 16807) % 2147483647
    return seed / 2147483647
  }
}

const make = (changes: Partial<SimulationFile> = {}) =>
  new Simulation(warehouse, { ...file, ...changes }, Date.parse(stamp(0)), makeRandom())

const findTask = async (simulation: Simulation, id: number) =>
  (await simulation.getTasks()).find((task) => task.id === id)

// Simulates until the task has ended, -> the least room the robot had on the way (m)
async function finish(simulation: Simulation, id: number): Promise<number> {
  let least = Number.POSITIVE_INFINITY
  for (let step = 0; step < MOST_STEPS; step++) {
    simulation.step()
    least = Math.min(least, floor.room(simulation.robot.place))
    const task = await findTask(simulation, id)
    if (task && ['succeeded', 'failed', 'cancelled'].includes(task.status)) return least
  }
  throw new Error('The task did not end')
}

// Carries out a task to its end, -> the task, its run and the least room on the way (m)
async function carryOut(simulation: Simulation, request: TaskRequest) {
  const { id } = await simulation.addTask(1, request)
  const least = await finish(simulation, id)
  const run = await simulation.getRun(`simulated-${id}`)
  const reports = await simulation.getReports(run.id)
  return { task: await findTask(simulation, id), run, reports, least }
}

test('the network drives a whole patrol past every shelf without touching anything', async () => {
  const { run, reports, least } = await carryOut(make(), { kind: 'inspect', shelves: [], laps: 1 })
  expect(run).toMatchObject({ status: 'succeeded', inspections: { ok: 16 }, markers_read: 16 })
  expect(reports.inspections.map((i) => i.expected_marker)).toEqual(
    warehouse.waypoints.map((waypoint) => waypoint.marker_id),
  )
  expect(least).toBeGreaterThan(0)
  // The real robot needs about four minutes in Gazebo
  const seconds = (Date.parse(run.ended_at ?? '') - Date.parse(run.started_at)) / 1000
  expect(seconds).toBeGreaterThan(120)
  expect(seconds).toBeLessThan(300)
  expect(run.distance_m).toBeGreaterThan(25)
})

test('shelves are inspected in the order asked for, as often as asked', async () => {
  const request = { kind: 'inspect' as const, shelves: ['shelf_A2', 'shelf_A1'], laps: 2 }
  const { reports } = await carryOut(make(), request)
  const lap = [1, 9, 0, 8]
  expect(reports.inspections.map((i) => i.expected_marker)).toEqual([...lap, ...lap])
})

test('a marker that is not where the robot looks counts as missing', async () => {
  const markers = file.markers.filter(({ id }) => id !== 0)
  const request = { kind: 'inspect' as const, shelves: ['shelf_A1'], laps: 1 }
  const { run, reports } = await carryOut(make({ markers }), request)
  expect(run).toMatchObject({ inspections: { missing: 1, ok: 1 }, markers_read: 1 })
  expect(reports.inspections[0]).toMatchObject({ status: 'missing', observed_marker: null })
})

test('the robot drives to a place, or says that it does not fit there', async () => {
  const simulation = make()
  const goal = { kind: 'drive' as const, x: 6, y: 3, yaw: 1 }
  const { task } = await carryOut(simulation, goal)
  expect(task).toMatchObject({ status: 'succeeded', detail: '' })
  const { place } = simulation.robot
  expect(Math.hypot(place.x - 6, place.y - 3)).toBeLessThan(0.08)
  // Nav2 takes 0.25 as good enough, and it still turns while it brakes
  expect(Math.abs(place.yaw - 1)).toBeLessThan(0.4)
  // Inside a shelf, and outside the walls
  for (const [x, y] of [[2.4, 1.2], [30, 0]] as const) {
    await expect(simulation.addTask(1, { ...goal, x, y })).rejects.toThrow(
      `does not fit at (${x.toFixed(2)}, ${y.toFixed(2)})`,
    )
  }
})

test('a place that cannot be reached fails the task', async () => {
  // A wall from one side of the warehouse to the other
  const obstacles = [...file.obstacles, [5.9, -5, 6.1, 5] as [number, number, number, number]]
  const simulation = make({ obstacles })
  const { task, run } = await carryOut(simulation, { kind: 'drive', x: 9, y: 0, yaw: 0 })
  expect(task).toMatchObject({ status: 'failed', detail: expect.stringContaining('could not get') })
  expect(run.status).toBe('failed')
  const patrol = await carryOut(simulation, { kind: 'inspect', shelves: ['shelf_A4'], laps: 1 })
  expect(patrol.run).toMatchObject({ status: 'succeeded', inspections: { nav_failed: 2 } })
  const delivery = { kind: 'move_box' as const, colour: 'red', sources: [], destination: 'shelf_A4' }
  const moved = await carryOut(simulation, delivery)
  // The box is back on its shelf
  expect(moved.reports.deliveries[0]).toMatchObject({
    outcome: 'returned',
    message: 'could not dock at shelf_A4',
    source: 'shelf_A1',
  })
  expect(simulation.boxes).toContainEqual({ colour: 'red', station: 'shelf_A1', slot: 0 })
})

test('a box is fetched, brought, and stands in a free slot', async () => {
  const simulation = make()
  const request = { kind: 'move_box' as const, colour: 'red', destination: 'loading_bay' }
  const { task, reports, least } = await carryOut(simulation, { ...request, sources: ['shelf_A1'] })
  expect(task?.status).toBe('succeeded')
  expect(least).toBeGreaterThan(0)
  expect(reports.deliveries).toMatchObject([
    { colour: 'red', source: 'shelf_A1', destination: 'loading_bay', outcome: 'delivered' },
  ])
  expect(reports.events.map(({ code }) => code)).toEqual([
    'DELIVERY_STARTED',
    'BOX_PICKED',
    'BOX_PLACED',
    'DELIVERY_DONE',
  ])
  expect(simulation.boxes).toHaveLength(file.boxes.length)
  expect(simulation.boxes).toContainEqual({ colour: 'red', station: 'loading_bay', slot: 0 })
  expect(simulation.carried).toBeNull()

  // Now there is none on the shelves
  const again = await carryOut(simulation, { ...request, sources: ['shelf_A1', 'shelf_A2'] })
  expect(again.task).toMatchObject({
    status: 'failed',
    detail: 'no source has a box of that colour',
  })
  expect(again.reports.deliveries[0]).toMatchObject({ outcome: 'not_found', source: null })
})

test('a box goes back if its destination is full', async () => {
  const full = [0, 1, 2].map((slot) => ({ colour: 'green', station: 'shelf_B1', slot }))
  const simulation = make({ boxes: [{ colour: 'red', station: 'shelf_A1', slot: 1 }, ...full] })
  const request = { kind: 'move_box' as const, colour: 'red', sources: [], destination: 'shelf_B1' }
  const { task, reports } = await carryOut(simulation, request)
  expect(task).toMatchObject({ status: 'failed', detail: 'shelf_B1 is full' })
  expect(reports.deliveries[0]?.outcome).toBe('returned')
  expect(simulation.boxes).toHaveLength(4)
  expect(simulation.boxes).toContainEqual({ colour: 'red', station: 'shelf_A1', slot: 0 })
})

test('a box cannot be moved to where it is taken from', async () => {
  const stations = { sources: ['shelf_A1'], destination: 'shelf_A1' }
  await expect(
    make().addTask(1, { kind: 'move_box', colour: 'red', ...stations }),
  ).rejects.toThrow('both a source and the destination')
})

test('a cancelled robot brakes, and a box on board goes back to its slot', async () => {
  const simulation = make()
  const request = { kind: 'move_box' as const, colour: 'red', sources: [], destination: 'loading_bay' }
  const { id } = await simulation.addTask(1, request)
  for (let step = 0; !simulation.carried && step < MOST_STEPS; step++) simulation.step()
  expect(simulation.boxes).toHaveLength(file.boxes.length - 1)
  // Until it is on its way with the box
  for (let step = 0; step < 300; step++) simulation.step()
  expect(simulation.robot.speed).not.toEqual([0, 0])
  expect(await simulation.cancelTask(id)).toMatchObject({ status: 'cancelling' })
  await finish(simulation, id)
  expect(await findTask(simulation, id)).toMatchObject({ status: 'cancelled' })
  expect(simulation.robot.speed).toEqual([0, 0])
  expect(simulation.carried).toBeNull()
  expect(simulation.boxes).toContainEqual({ colour: 'red', station: 'shelf_A1', slot: 1 })
  const reports = await simulation.getReports(`simulated-${id}`)
  expect(reports.deliveries).toMatchObject([
    { outcome: 'canceled', message: 'canceled, the box is back in its slot' },
  ])
  await expect(simulation.cancelTask(id)).rejects.toThrow('already cancelled')
  await expect(simulation.cancelTask(99)).rejects.toThrow('not found')
})

test('tasks wait for each other, and one that waits is cancelled at once', async () => {
  const simulation = make()
  const goals = [1, 2, 3].map((x) => ({ kind: 'drive' as const, x, y: 0, yaw: 0 }))
  const tasks = []
  for (const goal of goals) tasks.push(await simulation.addTask(1, goal))
  const [first, second, third] = tasks.map(({ id }) => id) as [number, number, number]
  simulation.step()
  expect((await simulation.getTasks()).map(({ status }) => status)).toEqual([
    'pending',
    'pending',
    'running',
  ])
  expect((await simulation.cancelTask(second)).status).toBe('cancelled')
  await finish(simulation, third)
  expect((await findTask(simulation, first))?.status).toBe('succeeded')
  expect((await simulation.getRuns(1, 10)).map(({ task_id }) => task_id)).toEqual([third, first])
  await expect(simulation.getRun(`simulated-${second}`)).rejects.toThrow('not found')
})

test('the first patrol ends as soon as somebody sends a task', async () => {
  const simulation = make()
  simulation.greet()
  simulation.step()
  const { task } = await carryOut(simulation, { kind: 'drive', x: 1, y: 0, yaw: 0 })
  expect(task?.status).toBe('succeeded')
  expect((await simulation.getTasks()).map(({ status }) => status)).toEqual([
    'succeeded',
    'cancelled',
  ])
  // Only that one
  await simulation.addTask(1, { kind: 'drive', x: 2, y: 0, yaw: 0 })
  await simulation.addTask(1, { kind: 'drive', x: 3, y: 0, yaw: 0 })
  expect((await simulation.getTasks()).filter(({ status }) => status === 'pending')).toHaveLength(2)
})

test('listeners hear of a run as its clock goes on', async () => {
  vi.useFakeTimers()
  const simulation = make()
  const heard: LiveMessage[] = []
  const stop = simulation.listen((message) => heard.push(message))
  expect(heard.map(({ type }) => type)).toEqual(['logged_in', 'pose'])
  await simulation.addTask(1, { kind: 'drive', x: 0.6, y: 0, yaw: 0 })
  vi.advanceTimersByTime(5000)
  const told = heard.flatMap((message) => {
    if (message.type === 'task') return [`task ${message.task.status}`]
    return message.type === 'run' ? [`run ${message.run.status}`] : []
  })
  expect(told).toEqual(['task pending', 'task running', 'run running', 'run succeeded', 'task succeeded'])
  const poses = heard.filter((message) => message.type === 'pose')
  expect(poses.at(-1)?.data.x).toBeGreaterThan(0.5)
  expect(poses.at(-1)?.data.x).toBeCloseTo(simulation.robot.place.x)
  stop()
  const { x } = simulation.robot.place
  const time = simulation.now()
  vi.advanceTimersByTime(5000)
  expect([simulation.robot.place.x, simulation.now()]).toEqual([x, time])
})
