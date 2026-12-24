// Data source that simulates the robot in the browser, for people without a backend or robot

// The robot drives with the trained network in a flat copy of the warehouse. It reads each marker
// it gets in front of, and the arm needs a fixed time and never misses

import { Clock } from '../clock'
import type { Recording } from '../replay'
import type {
  DeliveryOutcome,
  EventLevel,
  InspectionStatus,
  LiveMessage,
  Place,
  Reports,
  Run,
  RunSummary,
  Source,
  Station,
  Task,
  TaskRequest,
  Warehouse,
  Waypoint,
} from '../types'
import { Floor, type Obstacle } from './floor'
import { type PackedNetwork, unpackNetwork } from './network'
import { Robot, STEP_S, type Steps } from './robot'
import { type Speed, seenFrom } from './steering'

type Position = [x: number, y: number, z: number]
type Colour = [red: number, green: number, blue: number]

export interface StockedBox {
  colour: string
  station: string
  // Index into the slots of the station
  slot: number
}

// public/simulation.json, made by learning/export_simulation.py; places are in the map frame (m)
export interface SimulationFile {
  obstacles: Obstacle[]
  // What can be seen, for the drawing: middle, size and colour of boxes and upright cylinders
  solids: { round: boolean; size: Position; at: Position; colour: Colour }[]
  // yaw is where a marker faces, squares its picture from the top left, 1 is white
  markers: { id: number; at: Position; yaw: number; squares: string }[]
  box_size: Position
  colours: Record<string, Colour>
  boxes: StockedBox[]
  slots: Record<string, Position[]>
  max_accel: Speed
  network: PackedNetwork
}

const ROBOT_ID = 1
const START_SPEED = 4
// Longest that the simulation computes at a time, then it falls behind its clock (ms)
const BUDGET_MS = 30
// Steps between two recorded positions
const POSE_STEPS = 2
// Time to read a marker, and for the arm to look for a box, or to pick or place one (s)
const READ_S = 0.5
const LOOK_S = 4
const ARM_S = 24
// How far before a station the robot begins to dock, as in nav2_params.yaml (m)
const STAGING_M = 0.7
// The camera reads a marker from this far (m) and this far off its middle (rad)
const READ_DISTANCE_M = 1.2
const READ_ANGLE = 0.45
// Tasks that are listed
const TASKS_LISTED = 20

type Ending = Pick<Task, 'detail'> & { status: 'succeeded' | 'failed' | 'cancelled' }
type Delivering = {
  colour: string
  destination: string
  // Slot that the box was taken from
  from: StockedBox | null
  start: number
  // Set once the box stands where it stays, after which a cancel changes nothing about it
  decided: [DeliveryOutcome, message: string] | null
}

const OPEN: Task['status'][] = ['pending', 'running', 'cancelling']

export class Simulation implements Source {
  readOnly = false
  readonly clock = new Clock(START_SPEED)
  readonly robot: Robot
  readonly floor: Floor
  // Where every box is, without the one on board
  boxes: StockedBox[]
  // Colour of the box in the gripper
  carried: string | null = null
  private steps = 0
  private tasks: Task[] = []
  private runs: Recording[] = []
  private listeners = new Set<(message: LiveMessage) => void>()
  // What the robot is doing, null while it waits for a task
  private work: { taskId: number; steps: Steps<Ending>; isStopping: boolean } | null = null
  private delivering: Delivering | null = null
  // Task that shows visitors a moving robot, until they send one of their own
  private greeting: number | null = null
  private drivenBefore = 0

  // start is when the simulated time begins (ms since 1970)
  constructor(
    private warehouse: Warehouse,
    readonly file: SimulationFile,
    private start = Date.now(),
    random: () => number = Math.random,
  ) {
    this.floor = new Floor(file.obstacles)
    this.robot = new Robot(this.floor, unpackNetwork(file.network), file.max_accel, random)
    this.boxes = [...file.boxes]
  }

  // Starts with a patrol, which ends as soon as somebody sends a task
  greet() {
    this.greeting = this.queue({ kind: 'inspect', shelves: [], laps: 1 }).id
  }

  now = () => this.start + 1000 * STEP_S * this.steps

  getWarehouse = async () => this.warehouse
  getRobots = async () => [
    { id: ROBOT_ID, name: `waffle_${ROBOT_ID}`, online: true, last_seen_at: null },
  ]
  getTasks = async () => {
    const ended = this.tasks.filter(({ status }) => !OPEN.includes(status)).slice(0, TASKS_LISTED)
    return [...this.tasks.filter(({ status }) => OPEN.includes(status)), ...ended]
  }
  getRuns = async (_robotId: number, limit: number) => this.runs.slice(0, limit).map(({ run }) => run)
  getRun = async (runId: string) => this.find(runId).run
  // Copies, since the lists of a run that goes on still grow
  getReports = async (runId: string): Promise<Reports> => {
    const { poses, inspections, deliveries, events } = this.find(runId)
    return {
      poses: [...poses],
      inspections: [...inspections],
      deliveries: [...deliveries],
      events: [...events],
    }
  }

  addTask = async (_robotId: number, request: TaskRequest) => {
    const problem = this.findProblem(request)
    if (problem) throw new Error(problem)
    const task = this.queue(request)
    const greeting = this.tasks.find(({ id }) => id === this.greeting)
    if (greeting && OPEN.includes(greeting.status)) await this.cancelTask(greeting.id)
    this.greeting = null
    this.clock.change({ isPlaying: true })
    return task
  }

  cancelTask = async (taskId: number) => {
    const task = this.tasks.find(({ id }) => id === taskId)
    if (!task) throw new Error('Task not found')
    if (!OPEN.includes(task.status)) throw new Error(`The task has already ${task.status}`)
    if (task.status === 'pending') return this.changeTask(task, { status: 'cancelled' })
    // A robot that is paused could not stop
    this.clock.change({ isPlaying: true })
    return this.changeTask(task, { status: 'cancelling' })
  }

  // The time stands still while nobody listens
  listen = (onMessage: (message: LiveMessage) => void) => {
    this.listeners.add(onMessage)
    onMessage({ type: 'logged_in' })
    this.sendPose()
    const stop = this.clock.run(() => this.catchUp())
    return () => {
      this.listeners.delete(onMessage)
      stop()
    }
  }

  // Simulates up to the time of the clock
  private catchUp() {
    const begin = performance.now()
    while (this.steps * STEP_S < this.clock.read().time) {
      this.step()
      if (performance.now() - begin > BUDGET_MS) {
        this.clock.change({ time: this.steps * STEP_S })
        break
      }
    }
    this.sendPose()
  }

  // One step of STEP_S
  step() {
    this.steps += 1
    this.work ??= this.begin()
    if (!this.work) return
    const task = this.tasks.find(({ id }) => id === this.work?.taskId) as Task
    if (task.status === 'cancelling' && !this.work.isStopping) {
      this.work = { taskId: task.id, steps: this.breakOff(), isStopping: true }
    }
    const { done, value } = this.work.steps.next()
    if (this.steps % POSE_STEPS === 0 || done) this.runs[0]?.poses.push(this.pose())
    if (done) this.end(task, value)
  }

  private begin(): Simulation['work'] {
    const task = this.tasks.findLast(({ status }) => status === 'pending')
    if (!task) return null
    this.changeTask(task, { status: 'running' })
    const run: Run = {
      id: `simulated-${task.id}`,
      robot_id: ROBOT_ID,
      task_id: task.id,
      kind: task.kind,
      status: 'running',
      started_at: this.stamp(),
      ended_at: null,
    }
    const markers = this.warehouse.waypoints.length
    const summary = { distance_m: 0, inspections: {}, markers_read: 0, markers_total: markers }
    this.drivenBefore = this.robot.driven
    this.runs.unshift({
      run: { ...run, ...summary },
      poses: [this.pose()],
      inspections: [],
      deliveries: [],
      events: [],
    })
    this.emit({ type: 'run', run })
    // As findProblem let it through, the parameters are those of a request
    const request = { kind: task.kind, ...task.params } as TaskRequest
    return { taskId: task.id, steps: this.carryOut(request), isStopping: false }
  }

  private end(task: Task, { status, detail }: Ending) {
    this.work = null
    const run = this.updateRun({ status, ended_at: this.stamp() })
    this.emit({ type: 'run', run })
    this.changeTask(task, { status, detail })
  }

  private carryOut(request: TaskRequest): Steps<Ending> {
    if (request.kind === 'drive') return this.driveTo(request)
    if (request.kind === 'inspect') return this.inspect(request.shelves, request.laps)
    return this.moveBox(request.colour, request.sources, request.destination)
  }

  private *driveTo(goal: Place): Steps<Ending> {
    const problem = yield* this.robot.drive(goal)
    return problem ? { status: 'failed', detail: problem } : { status: 'succeeded', detail: '' }
  }

  private *inspect(shelves: string[], laps: number): Steps<Ending> {
    this.reportEvent('info', 'mission_node', 'MISSION_STARTED', 'Mission started')
    const { waypoints } = this.warehouse
    // In the order asked for, or else in that of the waypoints
    const route = shelves.length
      ? shelves.flatMap((name) => waypoints.filter(({ shelf }) => shelf === name))
      : waypoints
    for (let lap = 0; lap < laps; lap++) {
      for (const waypoint of route) yield* this.inspectOne(waypoint)
    }
    this.reportEvent('info', 'mission_node', 'MISSION_DONE', 'Mission finished')
    return { status: 'succeeded', detail: '' }
  }

  private *inspectOne(waypoint: Waypoint): Steps {
    let status: InspectionStatus = 'nav_failed'
    const problem = yield* this.robot.drive(waypoint)
    if (problem) {
      this.reportEvent('warn', 'mission_node', 'NAV_FAILED', problem)
    } else {
      this.reportEvent('info', 'mission_node', 'WAYPOINT_REACHED', 'Reached waypoint')
      yield* wait(READ_S)
      status = this.reads(waypoint.marker_id) ? 'ok' : 'missing'
    }
    const isRead = status === 'ok'
    const data = {
      stamp: this.stamp(),
      shelf: waypoint.shelf,
      expected_marker: waypoint.marker_id,
      observed_marker: isRead ? waypoint.marker_id : null,
      status,
      // Without a camera picture there is nothing to measure
      focus_score: null,
      marker_error_m: null,
      dwell_s: status === 'nav_failed' ? 0 : READ_S,
    }
    this.runs[0]?.inspections.push(data)
    this.updateRun({})
    this.emit({ type: 'inspection', ...this.name(), data })
    this.reportEvent(
      isRead ? 'info' : 'warn',
      'mission_node',
      isRead ? 'MARKER_OK' : 'MARKER_FAILED',
      `${waypoint.shelf} marker ${waypoint.marker_id}`,
    )
  }

  private *moveBox(colour: string, sources: string[], destination: string): Steps<Ending> {
    this.delivering = { colour, destination, from: null, start: this.now(), decided: null }
    this.reportEvent('info', 'delivery_node', 'DELIVERY_STARTED', `${colour} box to ${destination}`)
    // Like the robot, which does not know where the boxes are
    const stations = sources.length
      ? sources
      : this.warehouse.shelves.filter((shelf) => shelf !== destination)
    let unreached = ''
    for (const station of stations) {
      if (!(yield* this.dockAt(station))) {
        unreached = station
        continue
      }
      const isPicked = yield* this.pick(station)
      yield* this.robot.undock(STAGING_M)
      if (isPicked) return yield* this.bring(station)
    }
    return unreached
      ? this.finishDelivery('dock_failed', `could not dock at ${unreached}`)
      : this.finishDelivery('not_found', 'no source has a box of that colour')
  }

  // Takes the box in the gripper to its destination, or else back to where it came from
  private *bring(source: string): Steps<Ending> {
    const { destination } = this.delivering as Delivering
    let problem = `could not dock at ${destination}`
    if (yield* this.dockAt(destination)) {
      const message = `delivered to ${destination}`
      const isPlaced = yield* this.place(destination, 'delivered', message)
      yield* this.robot.undock(STAGING_M)
      if (isPlaced) return this.finishDelivery('delivered', message)
      problem = `${destination} is full`
    }
    if (!(yield* this.dockAt(source))) {
      this.putBack()
      return this.finishDelivery('dock_failed', `${problem}, then could not dock at ${source}`)
    }
    yield* this.place(source, 'returned', problem)
    yield* this.robot.undock(STAGING_M)
    return this.finishDelivery('returned', problem)
  }

  // -> whether the robot stands in front of the station
  private *dockAt(name: string): Steps<boolean> {
    const station = this.warehouse.stations.find((other) => other.name === name) as Station
    const staging = {
      x: station.x - STAGING_M * Math.cos(station.yaw),
      y: station.y - STAGING_M * Math.sin(station.yaw),
      yaw: station.yaw,
    }
    const problem = yield* this.robot.drive(staging)
    if (problem) {
      this.reportEvent('warn', 'delivery_node', 'DOCK_FAILED', `${name}: ${problem}`)
      return false
    }
    yield* this.robot.dock(station)
    return true
  }

  // -> whether there was a box to pick
  private *pick(station: string): Steps<boolean> {
    const delivering = this.delivering as Delivering
    const { colour } = delivering
    yield* wait(LOOK_S)
    const box = this.boxes.find((other) => other.station === station && other.colour === colour)
    if (!box) {
      const text = `${station}: no ${colour} box within reach`
      this.reportEvent('warn', 'delivery_node', 'BOX_NOT_PICKED', text)
      return false
    }
    yield* wait(ARM_S / 2)
    this.boxes = this.boxes.filter((other) => other !== box)
    this.carried = colour
    delivering.from = box
    yield* wait(ARM_S / 2)
    this.reportEvent(
      'info',
      'delivery_node',
      'BOX_PICKED',
      `${station}: picked the ${colour} box`,
    )
    return true
  }

  // Station, and how the delivery ends once the box stands there
  // -> whether there was a free slot for the box in the gripper
  private *place(station: string, outcome: DeliveryOutcome, message: string): Steps<boolean> {
    yield* wait(LOOK_S)
    const taken = this.boxes.filter((box) => box.station === station).map(({ slot }) => slot)
    const slot = (this.file.slots[station] ?? []).findIndex((_, i) => !taken.includes(i))
    if (slot < 0) {
      this.reportEvent('warn', 'delivery_node', 'BOX_NOT_PLACED', `${station}: every slot is taken`)
      return false
    }
    yield* wait(ARM_S / 2)
    this.boxes = [...this.boxes, { colour: this.carried as string, station, slot }]
    this.carried = null
    const delivering = this.delivering as Delivering
    delivering.decided = [outcome, message]
    yield* wait(ARM_S / 2)
    this.reportEvent('info', 'delivery_node', 'BOX_PLACED', `${station}: placed the box`)
    return true
  }

  // A box still in the gripper goes back to its slot at once, so that no later task finds it there
  private putBack() {
    const { from } = this.delivering as Delivering
    if (this.carried && from) this.boxes = [...this.boxes, from]
    this.carried = null
  }

  private finishDelivery(outcome: DeliveryOutcome, message: string): Ending {
    const { colour, destination, from, start } = this.delivering as Delivering
    this.delivering = null
    const data = {
      stamp: this.stamp(),
      colour,
      source: from?.station ?? null,
      destination,
      outcome,
      message,
      pick_attempts: from ? 1 : 0,
      duration_s: (this.now() - start) / 1000,
    }
    this.runs[0]?.deliveries.push(data)
    this.emit({ type: 'delivery', ...this.name(), data })
    const isDone = outcome === 'delivered'
    this.reportEvent(
      isDone ? 'info' : 'warn',
      'delivery_node',
      isDone ? 'DELIVERY_DONE' : 'DELIVERY_FAILED',
      message,
    )
    return { status: isDone ? 'succeeded' : 'failed', detail: isDone ? '' : message }
  }

  // What the robot does instead of the rest of a cancelled task
  private *breakOff(): Steps<Ending> {
    yield* this.robot.stop()
    if (this.delivering?.decided) {
      this.finishDelivery(...this.delivering.decided)
    } else if (this.delivering) {
      const isBack = this.carried !== null
      this.putBack()
      this.finishDelivery('canceled', isBack ? 'canceled, the box is back in its slot' : 'canceled')
    } else if (this.runs[0]?.run.kind === 'inspect') {
      this.reportEvent('warn', 'mission_node', 'MISSION_CANCELED', 'Mission canceled')
    }
    return { status: 'cancelled', detail: '' }
  }

  // -> whether the camera has this marker in view, close enough to read it
  private reads(marker: number): boolean {
    const found = this.file.markers.find(({ id }) => id === marker)
    if (!found) return false
    const { x, y } = seenFrom(this.robot.place, { x: found.at[0], y: found.at[1] })
    return Math.hypot(x, y) < READ_DISTANCE_M && Math.abs(Math.atan2(y, x)) < READ_ANGLE
  }

  // -> why the robot could never do a task, null if it could
  // Names are not checked, since the page only offers those of the warehouse
  private findProblem(request: TaskRequest): string | null {
    if (request.kind === 'drive') {
      const { x, y } = request
      return this.floor.fits(request)
        ? null
        : `The robot does not fit at (${x.toFixed(2)}, ${y.toFixed(2)})`
    }
    if (request.kind === 'move_box' && request.sources.includes(request.destination)) {
      return `'${request.destination}' is both a source and the destination`
    }
    return null
  }

  private queue({ kind, ...params }: TaskRequest): Task {
    const stamp = this.stamp()
    const task: Task = {
      id: this.tasks.length + 1,
      robot_id: ROBOT_ID,
      created_by: null,
      kind,
      params,
      status: 'pending',
      detail: '',
      created_at: stamp,
      updated_at: stamp,
    }
    this.tasks.unshift(task)
    this.emit({ type: 'task', task })
    return task
  }

  private changeTask(task: Task, part: Partial<Task>): Task {
    const next = { ...task, ...part, updated_at: this.stamp() }
    this.tasks = this.tasks.map((other) => (other.id === task.id ? next : other))
    this.emit({ type: 'task', task: next })
    return next
  }

  // Changes the current run, and counts what it has done so far
  private updateRun(part: Partial<Run>): RunSummary {
    const current = this.runs[0] as Recording
    const inspections: RunSummary['inspections'] = {}
    for (const { status } of current.inspections) inspections[status] = (inspections[status] ?? 0) + 1
    const read = current.inspections.filter(({ status }) => status === 'ok')
    current.run = {
      ...current.run,
      ...part,
      inspections,
      markers_read: new Set(read.map(({ expected_marker }) => expected_marker)).size,
      distance_m: this.robot.driven - this.drivenBefore,
    }
    return current.run
  }

  private reportEvent(level: EventLevel, source: string, code: string, message: string) {
    const data = { stamp: this.stamp(), level, source, code, message }
    this.runs[0]?.events.push(data)
    this.emit({ type: 'event', ...this.name(), data })
  }

  // Robot and run that a report belongs to
  private name() {
    return { robot_id: ROBOT_ID, run_id: this.work ? (this.runs[0]?.run.id ?? null) : null }
  }

  private pose() {
    const [linear, angular] = this.robot.speed
    return { stamp: this.stamp(), ...this.robot.place, linear, angular }
  }

  private sendPose() {
    this.emit({ type: 'pose', ...this.name(), data: this.pose() })
  }

  private emit(message: LiveMessage) {
    for (const listener of this.listeners) listener(message)
  }

  private stamp = () => new Date(this.now()).toISOString()

  private find(runId: string): Recording {
    const found = this.runs.find(({ run }) => run.id === runId)
    if (!found) throw new Error('Run not found')
    return found
  }
}

function* wait(seconds: number): Steps {
  for (let step = 0; step < Math.round(seconds / STEP_S); step++) yield
}
