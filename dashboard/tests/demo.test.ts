// Replay of recorded runs

import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { Demo, planReplay, SPEED_UP } from '../src/demo'
import type { LiveMessage } from '../src/types'
import { makeRecording, stamp, warehouse } from './data'

const runs = [makeRecording('run-1', 0, 4), makeRecording('run-2', 1000, 8)]

beforeEach(() => vi.useFakeTimers())
afterEach(() => vi.useRealTimers())

const describe = (message: LiveMessage) =>
  message.type === 'run' ? `${message.run.id} ${message.run.status}` : message.type

test('runs are replayed one after the other in the order of their reports', () => {
  const { moments, length } = planReplay(runs)
  const one = (id: string) => [
    `${id} running`,
    'event',
    'pose',
    'inspection',
    'pose',
    `${id} succeeded`,
  ]
  expect(moments.map(({ message }) => describe(message))).toEqual([...one('run-1'), ...one('run-2')])
  expect(moments[2]?.at).toBe(1000 / SPEED_UP)
  // Both runs, and the pause of 2 s after each of them
  expect(length).toBe(12000 / SPEED_UP + 4000)
})

test('runs start as running, even if an event was stamped before', () => {
  const recording = makeRecording('run-1', 0, 4)
  const events = recording.events.map((event) => ({ ...event, stamp: stamp(-1) }))
  const { moments } = planReplay([{ ...recording, events }])
  expect(moments.slice(0, 2).map(({ message }) => describe(message))).toEqual([
    'run-1 running',
    'event',
  ])
  expect(moments[0]?.message).toMatchObject({ run: { ended_at: null } })
})

test('replay starts over at its end, until nobody listens', () => {
  const heard: string[] = []
  const stop = new Demo({ warehouse, runs: runs.slice(0, 1) }).listen((m) => heard.push(describe(m)))
  expect(heard).toEqual(['logged_in'])
  vi.advanceTimersByTime(4000 / SPEED_UP + 100)
  expect(heard.slice(1)).toHaveLength(6)
  vi.advanceTimersByTime(2000)
  expect(heard.filter((what) => what === 'run-1 running')).toHaveLength(2)
  stop()
  const count = heard.length
  vi.advanceTimersByTime(60000)
  expect(heard).toHaveLength(count)
})

test('demo lists its runs, newest first, and takes no tasks', async () => {
  const demo = new Demo({ warehouse, runs })
  expect((await demo.getRobots()).map(({ id }) => id)).toEqual([1])
  expect((await demo.getRuns(1, 10)).map(({ id }) => id)).toEqual(['run-2', 'run-1'])
  expect(await demo.getRuns(1, 1)).toHaveLength(1)
  expect((await demo.getReports('run-1')).poses).toHaveLength(2)
  await expect(demo.getRun('run-3')).rejects.toThrow('not found')
  await expect(demo.addTask()).rejects.toThrow('takes no tasks')
})
