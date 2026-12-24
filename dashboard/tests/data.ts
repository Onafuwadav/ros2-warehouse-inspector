// Made-up warehouse, runs and data source for the tests

import { vi } from 'vitest'
import type { Recording } from '../src/replay'
import type { Incident, LiveMessage, Pose, Question, Run, RunSummary, Source, Task, Warehouse } from '../src/types'

// Rows of pixels from the top, # is a wall and . is free
export function encode(rows: string[]): string {
  return btoa(rows.join('').replaceAll('#', '\0').replaceAll('.', '\xfe'))
}

// 6 x 4 m with walls all around, whose lower left corner is at -1, -2
export const warehouse: Warehouse = {
  map: {
    width: 6,
    height: 4,
    resolution: 1,
    x: -1,
    y: -2,
    pixels: encode(['######', '#....#', '#....#', '######']),
  },
  shelves: ['shelf_A1', 'shelf_B1'],
  waypoints: [
    { shelf: 'shelf_A1', side: 'aisle', marker_id: 0, x: 1, y: 0, yaw: Math.PI / 2 },
    { shelf: 'shelf_B1', side: 'aisle', marker_id: 4, x: 1, y: 0, yaw: -Math.PI / 2 },
  ],
  stations: [
    { name: 'shelf_A1', x: 1, y: 0.5, yaw: Math.PI / 2 },
    { name: 'loading_bay', x: 0, y: 0, yaw: Math.PI },
  ],
  colours: ['red', 'green'],
}

// Seconds after noon -> stamp
export const stamp = (seconds: number) =>
  new Date(Date.UTC(2026, 0, 1, 12, 0, 0) + 1000 * seconds).toISOString()

export const makePose = (seconds: number, x: number): Pose => ({
  stamp: stamp(seconds),
  x,
  y: 0,
  yaw: 0,
  linear: 0.2,
  angular: 0,
})

export const makeRun = (fields: Partial<Run> = {}): Run => ({
  id: 'run-1',
  robot_id: 1,
  task_id: null,
  kind: 'inspect',
  status: 'running',
  started_at: stamp(0),
  ended_at: null,
  ...fields,
})

export const makeTask = (fields: Partial<Task> = {}): Task => ({
  id: 1,
  robot_id: 1,
  kind: 'inspect',
  params: { shelves: [], laps: 1 },
  status: 'pending',
  detail: '',
  created_by: 1,
  created_at: stamp(0),
  updated_at: stamp(0),
  ...fields,
})

export const makeInspection = (seconds: number, marker: number) => ({
  stamp: stamp(seconds),
  shelf: marker < 4 ? 'shelf_A1' : 'shelf_B1',
  expected_marker: marker,
  observed_marker: marker,
  status: 'ok' as const,
  focus_score: 4000,
  marker_error_m: 0.021,
  dwell_s: 1,
})

export function makeRecording(id: string, start: number, seconds: number): Recording {
  const run: RunSummary = {
    ...makeRun({ id, status: 'succeeded', started_at: stamp(start), ended_at: stamp(start + seconds) }),
    distance_m: 12.34,
    inspections: { ok: 1 },
    markers_read: 1,
    markers_total: 2,
  }
  return {
    run,
    poses: [makePose(start + 1, 1), makePose(start + 3, 3)],
    inspections: [makeInspection(start + 2, 0)],
    deliveries: [],
    events: [
      {
        stamp: stamp(start),
        level: 'info',
        source: 'mission_node',
        code: 'MISSION_STARTED',
        message: 'Go',
      },
    ],
  }
}

export const makeQuestion = (fields: Partial<Question> = {}): Question => ({
  id: 1,
  follows: null,
  text: 'Which shelf failed?',
  status: 'answered',
  answer: 'Shelf B1 was blurry [2][1].',
  doubts: [],
  sources: [
    { number: 1, label: 'shelf B1: 1 of 2 failed', run_id: null, shelf: 'shelf_B1', at: null },
    { number: 2, label: 'shelf B1, marker 4: blurry', run_id: 'run-1', shelf: 'shelf_B1', at: null },
    { number: 3, label: 'shelf A1: 0 of 2 failed', run_id: null, shelf: 'shelf_A1', at: null },
  ],
  lookups: [
    {
      tool: 'compare_shelves',
      arguments: { period: 'last_7_days' },
      result: {
        most_failures_first: [
          { source: '[1]', shelf: 'shelf_B1', by_result: { blurry: 1 } },
          { source: '[3]', shelf: 'shelf_A1', mean_focus_score: null },
        ],
        not_inspected: [],
      },
    },
  ],
  detail: '',
  model: 'small:4b',
  asked_at: stamp(0),
  ended_at: stamp(65),
  ...fields,
})

// Source whose messages the test sends itself
export function makeSource(fields: Partial<Source> = {}) {
  const listeners = new Set<(message: LiveMessage) => void>()
  const losers = new Set<() => void>()
  const source: Source = {
    readOnly: false,
    now: Date.now,
    getWarehouse: async () => warehouse,
    getRobots: async () => [{ id: 1, name: 'waffle_1', online: true, last_seen_at: null }],
    getTasks: async () => [],
    getRuns: async () => [],
    getRun: async () => makeRecording('run-1', 0, 4).run,
    getReports: async () => makeRecording('run-1', 0, 4),
    addTask: vi.fn(async () => makeTask()),
    cancelTask: vi.fn(async () => makeTask({ status: 'cancelled' })),
    listen: (onMessage, onLost) => {
      listeners.add(onMessage)
      losers.add(onLost)
      return () => {
        listeners.delete(onMessage)
        losers.delete(onLost)
      }
    },
    ...fields,
  }
  return {
    source,
    listeners,
    send: (message: LiveMessage) => listeners.forEach((listener) => listener(message)),
    lose: () => losers.forEach((loser) => loser()),
  }
}

interface Recorded {
  // Recorded before the run began, and altogether (s)
  lead: number
  length: number
  incidents?: Incident[]
}

// A run that began at noon, in which the signals rise by 0.01 a second, asked_speed by 0.02
export function makeRecorded({ lead, length, incidents = [] }: Recorded) {
  const stamps = Array.from({ length: length + 1 }, (_, i) => i)
  const signal = (factor: number) => ({ stamps, values: stamps.map((s) => factor * s) })
  return {
    began: Date.parse(stamp(0)),
    incidents,
    recording: {
      started_at: stamp(-lead),
      length_s: length,
      is_cut_off: false,
      signals: { speed: signal(0.01), asked_speed: signal(0.02), room: signal(0.01) },
      pictures: { front: [0, 5, 10] },
    },
  }
}

export const makeIncident = (number: number, start: number, fields: Partial<Incident> = {}) => ({
  run_id: 'run-1',
  number,
  kind: 'stuck' as const,
  started_at: stamp(start),
  ended_at: stamp(start + 2),
  x: 1,
  y: 0.5,
  shelf: 'shelf_A1',
  detail: 'The robot did not get on for 12 s',
  ...fields,
})
