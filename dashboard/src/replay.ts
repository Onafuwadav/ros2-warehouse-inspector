// Data source that replays one recorded run, as if the robot were on it now

import { Clock } from './clock'
import type { LiveMessage, Reports, Run, RunSummary, Source, Warehouse } from './types'

const START_SPEED = 4

export interface Recording extends Reports {
  run: RunSummary
}

interface Moment {
  // Since the run began (s)
  at: number
  message: LiveMessage
}

// recorded run -> its messages in the order they came
export function planReplay({ run, poses, inspections, deliveries, events }: Recording): Moment[] {
  const moments: Moment[] = []
  const begin = Date.parse(run.started_at)
  // The robot can report an event a moment before the run that it belongs to
  const add = (stamp: string, message: LiveMessage) =>
    moments.push({ at: Math.max(0, Date.parse(stamp) - begin) / 1000, message })
  const name = { robot_id: run.robot_id, run_id: run.id }
  for (const data of poses) add(data.stamp, { type: 'pose', ...name, data })
  for (const data of inspections) add(data.stamp, { type: 'inspection', ...name, data })
  for (const data of deliveries) add(data.stamp, { type: 'delivery', ...name, data })
  for (const data of events) add(data.stamp, { type: 'event', ...name, data })
  // Sorting keeps the order of messages with the same time
  moments.sort((a, b) => a.at - b.at)
  const length = lengthOf(run)
  // The end comes last, even if a report is stamped later
  return [
    ...moments.map((moment) => ({ ...moment, at: Math.min(moment.at, length) })),
    { at: length, message: { type: 'run', run } },
  ]
}

const lengthOf = ({ started_at, ended_at }: Run) =>
  (Date.parse(ended_at ?? started_at) - Date.parse(started_at)) / 1000

export class Replay implements Source {
  readOnly = true
  readonly clock: Clock
  private moments: Moment[]
  // Messages up to here have been sent
  private next = 0
  private listeners = new Set<(message: LiveMessage) => void>()

  constructor(
    private warehouse: Warehouse,
    private recording: Recording,
  ) {
    this.moments = planReplay(recording)
    this.clock = new Clock(START_SPEED, lengthOf(recording.run))
  }

  get robotId() {
    return this.recording.run.robot_id
  }

  now = () => Date.parse(this.recording.run.started_at) + 1000 * this.clock.read().time

  getWarehouse = async () => this.warehouse
  getRobots = async () => {
    const id = this.robotId
    return [{ id, name: `waffle_${id}`, online: true, last_seen_at: null }]
  }
  getTasks = async () => []
  getRuns = async () => [this.runSoFar()]
  getRun = async () => ({ ...this.recording.run, ...this.runSoFar() })
  getReports = async () => {
    const reports: Reports = { poses: [], inspections: [], deliveries: [], events: [] }
    for (const { message } of this.moments.slice(0, this.next)) {
      if (message.type === 'pose') reports.poses.push(message.data)
      else if (message.type === 'inspection') reports.inspections.push(message.data)
      else if (message.type === 'delivery') reports.deliveries.push(message.data)
      else if (message.type === 'event') reports.events.push(message.data)
    }
    return reports
  }
  addTask = async () => {
    throw new Error('A recorded run takes no tasks')
  }
  cancelTask = this.addTask

  // The time stands still while nobody listens
  listen = (onMessage: (message: LiveMessage) => void) => {
    this.listeners.add(onMessage)
    this.startAgain()
    const stop = this.clock.run(() => this.catchUp())
    return () => {
      this.listeners.delete(onMessage)
      stop()
    }
  }

  // Jumps to a time since the start (s)
  seek = (time: number) => {
    this.clock.change({ time })
    this.startAgain()
  }

  // Lets listeners load the run as it was at this time, instead of telling them all that led there
  private startAgain() {
    const { time } = this.clock.read()
    const next = this.moments.findIndex(({ at }) => at > time)
    this.next = next < 0 ? this.moments.length : next
    this.emit({ type: 'logged_in' })
    const isPose = ({ message }: Moment) => message.type === 'pose'
    // Before the first position is reported, the robot stands there already
    const pose = this.moments.slice(0, this.next).findLast(isPose) ?? this.moments.find(isPose)
    if (pose) this.emit(pose.message)
  }

  private catchUp() {
    const { time } = this.clock.read()
    for (let m = this.moments[this.next]; m && m.at <= time; m = this.moments[this.next]) {
      this.next += 1
      this.emit(m.message)
    }
  }

  private runSoFar(): Run {
    const { run } = this.recording
    const hasEnded = this.next === this.moments.length
    return hasEnded ? run : { ...run, status: 'running', ended_at: null }
  }

  private emit(message: LiveMessage) {
    for (const listener of this.listeners) listener(message)
  }
}
