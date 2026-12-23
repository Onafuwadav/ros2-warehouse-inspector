// Data from public/demo.json, whose runs are replayed over and over as if they were live

// The file is made by backend/export_demo.py

import type { LiveMessage, Reports, RunSummary, Source, Warehouse } from './types'

export const SPEED_UP = 4
// Pause between two runs, as watched (ms)
const PAUSE_MS = 2000
const STEP_MS = 50

export interface Recording extends Reports {
  run: RunSummary
}

export interface DemoFile {
  warehouse: Warehouse
  runs: Recording[]
}

interface Moment {
  // Since the replay began, as watched (ms)
  at: number
  message: LiveMessage
}

// recorded runs -> messages in the order they came, and how long all of it takes to watch (ms)
export function planReplay(recordings: Recording[]): { moments: Moment[]; length: number } {
  const moments: Moment[] = []
  let start = 0
  for (const { run, poses, inspections, deliveries, events } of recordings) {
    const begin = Date.parse(run.started_at)
    // The robot can report an event a moment before the run that it belongs to
    const add = (stamp: string, message: LiveMessage) =>
      moments.push({ at: start + Math.max(0, Date.parse(stamp) - begin) / SPEED_UP, message })
    const name = { robot_id: run.robot_id, run_id: run.id }
    add(run.started_at, { type: 'run', run: { ...run, status: 'running', ended_at: null } })
    for (const data of poses) add(data.stamp, { type: 'pose', ...name, data })
    for (const data of inspections) add(data.stamp, { type: 'inspection', ...name, data })
    for (const data of deliveries) add(data.stamp, { type: 'delivery', ...name, data })
    for (const data of events) add(data.stamp, { type: 'event', ...name, data })
    const end = run.ended_at ?? run.started_at
    add(end, { type: 'run', run })
    start += (Date.parse(end) - begin) / SPEED_UP + PAUSE_MS
  }
  // Sorting keeps the order of messages with the same time
  return { moments: moments.sort((a, b) => a.at - b.at), length: start }
}

export class Demo implements Source {
  readOnly = 'This demo replays recorded runs, so it takes no tasks.'

  constructor(private file: DemoFile) {}

  getWarehouse = async () => this.file.warehouse
  getRobots = async () => {
    const ids = [...new Set(this.file.runs.map(({ run }) => run.robot_id))]
    return ids.map((id) => ({ id, name: `waffle_${id}`, online: true, last_seen_at: null }))
  }
  getTasks = async () => []
  getRuns = async (robotId: number, limit: number) =>
    this.file.runs
      .map(({ run }) => run)
      .filter((run) => run.robot_id === robotId)
      .sort((a, b) => b.started_at.localeCompare(a.started_at))
      .slice(0, limit)
  getRun = async (runId: string) => this.find(runId).run
  getReports = async (runId: string) => this.find(runId)
  addTask = async () => {
    throw new Error(this.readOnly)
  }
  cancelTask = this.addTask

  listen(onMessage: (message: LiveMessage) => void): () => void {
    const { moments, length } = planReplay(this.file.runs)
    let begin = Date.now()
    let next = 0
    onMessage({ type: 'logged_in' })
    const timer = setInterval(() => {
      const now = Date.now() - begin
      for (let m = moments[next]; m && m.at <= now; m = moments[next]) {
        onMessage(m.message)
        next += 1
      }
      if (now >= length) {
        begin = Date.now()
        next = 0
      }
    }, STEP_MS)
    return () => clearInterval(timer)
  }

  private find(runId: string): Recording {
    const found = this.file.runs.find(({ run }) => run.id === runId)
    if (!found) throw new Error('Run not found')
    return found
  }
}
