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
// Minutes of driving take seconds, and more on a busy computer
vi.setConfig({ testTimeout: 60000 })

afterEach(() => {
  vi.useRealTimers()
  vi.restoreAllMocks()
})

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
  expect(task).toMatchObject({ status: 'failed', detail: 'There is no way to the goal' })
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
  expect(moved.task?.detail).toBe('could not dock at shelf_A4')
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

// Cancels a delivery once this is true, -> its report and the simulation
async function cancelWhen(isTime: (simulation: Simulation) => boolean, destination: string) {
  const simulation = make()
  const request = { kind: 'move_box' as const, colour: 'red', sources: [], destination }
  const { id } = await simulation.addTask(1, request)
  for (let step = 0; !isTime(simulation) && step < MOST_STEPS; step++) simulation.step()
  await simulation.cancelTask(id)
  await finish(simulation, id)
  const { deliveries } = await simulation.getReports(`simulated-${id}`)
  expect(deliveries).toHaveLength(1)
  expect(simulation.boxes).toHaveLength(file.boxes.length)
  expect((await findTask(simulation, id))?.status).toBe('cancelled')
  return { delivery: deliveries[0], simulation }
}

test('a delivery that is cancelled before the box is picked leaves it there', async () => {
  const { delivery, simulation } = await cancelWhen(({ robot }) => robot.driven > 1, 'loading_bay')
  expect(delivery).toMatchObject({ outcome: 'canceled', message: 'canceled', pick_attempts: 0 })
  expect(simulation.boxes).toEqual(file.boxes)
})

test('a delivery that is cancelled after the box was placed still counts', async () => {
  const isPlaced = ({ boxes }: Simulation) => boxes.some((box) => box.station === 'loading_bay')
  const { delivery, simulation } = await cancelWhen(isPlaced, 'loading_bay')
  expect(delivery).toMatchObject({ outcome: 'delivered', message: 'delivered to loading_bay' })
  expect(simulation.boxes).toContainEqual({ colour: 'red', station: 'loading_bay', slot: 0 })
  // The next task starts right in front of the bay
  const { task } = await carryOut(simulation, { kind: 'drive', x: 2, y: 0, yaw: 0 })
  expect(task?.status).toBe('succeeded')
})

test('a box that was brought back stays there if the task is cancelled then', async () => {
  const full = [0, 1, 2].map((slot) => ({ colour: 'green', station: 'shelf_B1', slot }))
  const simulation = make({ boxes: [{ colour: 'red', station: 'shelf_A1', slot: 1 }, ...full] })
  const request = { kind: 'move_box' as const, colour: 'red', sources: [], destination: 'shelf_B1' }
  const { id } = await simulation.addTask(1, request)
  const until = (isTime: () => boolean) => {
    for (let step = 0; !isTime() && step < MOST_STEPS; step++) simulation.step()
  }
  until(() => simulation.carried !== null)
  until(() => simulation.carried === null)
  await simulation.cancelTask(id)
  await finish(simulation, id)
  const { deliveries } = await simulation.getReports(`simulated-${id}`)
  expect(deliveries).toMatchObject([{ outcome: 'returned', message: 'shelf_B1 is full' }])
  expect(simulation.boxes).toHaveLength(4)
})

test('a robot that gets stuck with a box says so, and the box is not lost', async () => {
  const simulation = make()
  const { robot } = simulation
  const drive = robot.drive.bind(robot)
  let drives = 0
  // Only gets to the shelf
  robot.drive = function* (goal) {
    drives += 1
    return drives === 1 ? yield* drive(goal) : 'The robot got stuck on the way'
  }
  const request = { kind: 'move_box' as const, colour: 'red', sources: [], destination: 'loading_bay' }
  const { reports } = await carryOut(simulation, request)
  expect(reports.deliveries).toMatchObject([
    {
      outcome: 'dock_failed',
      message: 'could not dock at loading_bay, then could not dock at shelf_A1',
    },
  ])
  expect(reports.events.map(({ message }) => message)).toContain(
    'loading_bay: The robot got stuck on the way',
  )
  expect(simulation.boxes).toContainEqual({ colour: 'red', station: 'shelf_A1', slot: 1 })
  const patrol = await carryOut(simulation, { kind: 'inspect', shelves: ['shelf_A1'], laps: 1 })
  expect(patrol.reports.events.find(({ code }) => code === 'NAV_FAILED')?.message).toBe(
    'The robot got stuck on the way',
  )
})

test('a paused simulation goes on for a new task, and to stop a running one', async () => {
  const simulation = make()
  const goal = { kind: 'drive' as const, x: 2, y: 0, yaw: 0 }
  const isPlaying = () => simulation.clock.read().isPlaying
  const pause = () => simulation.clock.change({ isPlaying: false })
  pause()
  const running = await simulation.addTask(1, goal)
  expect(isPlaying()).toBe(true)
  const waiting = await simulation.addTask(1, goal)
  simulation.step()
  pause()
  await simulation.cancelTask(waiting.id)
  expect(isPlaying()).toBe(false)
  await simulation.cancelTask(running.id)
  expect(isPlaying()).toBe(true)
})

test('a patrol that is cancelled says so', async () => {
  const simulation = make()
  const { id } = await simulation.addTask(1, { kind: 'inspect', shelves: [], laps: 1 })
  for (let step = 0; step < 100; step++) simulation.step()
  await simulation.cancelTask(id)
  await finish(simulation, id)
  const { events } = await simulation.getReports(`simulated-${id}`)
  expect(events.at(-1)).toMatchObject({ code: 'MISSION_CANCELED', level: 'warn' })
})

test('a source that cannot be reached is told, and the destination is not searched', async () => {
  const obstacles = [...file.obstacles, [5.9, -5, 6.1, 5] as [number, number, number, number]]
  const boxes = [{ colour: 'red', station: 'shelf_A1', slot: 0 }]
  const simulation = make({ obstacles, boxes })
  const request = { kind: 'move_box' as const, colour: 'red', sources: [], destination: 'shelf_A1' }
  const { reports } = await carryOut(simulation, request)
  expect(reports.deliveries[0]).toMatchObject({
    outcome: 'dock_failed',
    message: 'could not dock at shelf_B4',
    source: null,
  })
  expect(simulation.boxes).toEqual(boxes)
})

test('reports tell how long and how far', async () => {
  const simulation = make()
  await carryOut(simulation, { kind: 'drive', x: 2, y: 0, yaw: 0 })
  const { run } = await carryOut(simulation, { kind: 'drive', x: 3, y: 0, yaw: 0 })
  // Only this run
  expect(run.distance_m).toBeGreaterThan(0.8)
  expect(run.distance_m).toBeLessThan(1.4)
  const request = { kind: 'move_box' as const, colour: 'red', sources: [], destination: 'loading_bay' }
  const moved = await carryOut(simulation, request)
  const seconds = (Date.parse(moved.run.ended_at ?? '') - Date.parse(moved.run.started_at)) / 1000
  expect(moved.reports.deliveries[0]).toMatchObject({ pick_attempts: 1 })
  expect(moved.reports.deliveries[0]?.duration_s).toBeCloseTo(seconds, 0)
  // A position for each 0.2 s
  expect(moved.reports.poses.length / seconds).toBeCloseTo(5, 0)
  const inspected = await carryOut(simulation, { kind: 'inspect', shelves: ['shelf_A1'], laps: 1 })
  expect(inspected.reports.inspections[0]).toMatchObject({ dwell_s: 0.5, focus_score: null })
  expect(await simulation.getRuns(1, 2)).toHaveLength(2)
})

test.each([
  ['too far away', 0, 0.8],
  ['too far to the side', 0.7, 0],
])('a marker %s is not read', async (_, aside, behind) => {
  const markers = file.markers.map((marker) => {
    const [x, y, z] = marker.at
    const at: [number, number, number] = [x + aside, y + behind, z]
    return marker.id === 0 ? { ...marker, at } : marker
  })
  const request = { kind: 'inspect' as const, shelves: ['shelf_A1'], laps: 1 }
  const { reports } = await carryOut(make({ markers }), request)
  expect(reports.inspections.map(({ status }) => status)).toEqual(['missing', 'ok'])
})

test('reports that were handed out do not change any more', async () => {
  const simulation = make()
  const { id } = await simulation.addTask(1, { kind: 'inspect', shelves: ['shelf_A1'], laps: 1 })
  for (let step = 0; step < 10; step++) simulation.step()
  const early = await simulation.getReports(`simulated-${id}`)
  const counts = () => Object.values(early).map((list) => list.length)
  const before = counts()
  await finish(simulation, id)
  expect(counts()).toEqual(before)
})

test('a slow computer falls behind instead of freezing the page', async () => {
  vi.useFakeTimers()
  const simulation = make()
  // Each look at the clock costs 20 ms, so only a few steps fit into a tick
  let now = 0
  vi.spyOn(performance, 'now').mockImplementation(() => (now += 20))
  simulation.clock.change({ speed: 16 })
  await simulation.addTask(1, { kind: 'drive', x: 6, y: 0, yaw: 0 })
  const stop = simulation.listen(() => undefined)
  const start = simulation.now()
  vi.advanceTimersByTime(500)
  const simulated = (simulation.now() - start) / 1000
  expect(simulated).toBeGreaterThan(0)
  expect(simulated).toBeLessThan(5)
  expect(simulation.clock.read().time).toBeCloseTo(simulated)
  stop()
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
