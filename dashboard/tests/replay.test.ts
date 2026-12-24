// Replay of a recorded run

import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { planReplay, Replay } from '../src/replay'
import type { LiveMessage } from '../src/types'
import { makeRecording, stamp, warehouse } from './data'

beforeEach(() => vi.useFakeTimers())
afterEach(() => vi.useRealTimers())

const describe = (message: LiveMessage) =>
  message.type === 'run' ? `${message.run.id} ${message.run.status}` : message.type

// Replay of a run of 4 s at its real speed, and what it tells
function listen() {
  const replay = new Replay(warehouse, makeRecording('run-1', 100, 4))
  replay.clock.change({ speed: 1 })
  const heard: string[] = []
  const stop = replay.listen((message) => heard.push(describe(message)))
  return { replay, heard, stop }
}

test('reports come in the order of their times, and the end comes last', () => {
  const recording = makeRecording('run-1', 0, 4)
  const early = recording.events.map((event) => ({ ...event, stamp: stamp(-1) }))
  const late = recording.inspections.map((data) => ({ ...data, stamp: stamp(4.5) }))
  const moments = planReplay({ ...recording, events: early, inspections: late })
  expect(moments.map(({ at, message }) => [at, describe(message)])).toEqual([
    [0, 'event'],
    [1, 'pose'],
    [3, 'pose'],
    [4, 'inspection'],
    [4, 'run-1 succeeded'],
  ])
})

test('a run is told as it goes on, up to its end', async () => {
  const { replay, heard, stop } = listen()
  // What has happened by then is loaded
  expect(heard).toEqual(['logged_in', 'pose'])
  expect((await replay.getReports()).events).toHaveLength(1)
  expect((await replay.getRuns())[0]).toMatchObject({ status: 'running', ended_at: null })
  vi.advanceTimersByTime(2500)
  expect(heard.slice(2)).toEqual(['pose', 'inspection'])
  expect(replay.now()).toBeCloseTo(Date.parse(stamp(102.5)), -1)
  vi.advanceTimersByTime(5000)
  expect(heard.slice(4)).toEqual(['pose', 'run-1 succeeded'])
  expect((await replay.getRuns())[0]).toMatchObject({ status: 'succeeded', ended_at: stamp(104) })
  expect(replay.clock.read()).toMatchObject({ isPlaying: false, time: 4 })
  stop()
})

test('a jump back lets the page load the run as it was then', async () => {
  const { replay, heard, stop } = listen()
  vi.advanceTimersByTime(5000)
  heard.length = 0
  replay.seek(1.5)
  expect(heard).toEqual(['logged_in', 'pose'])
  const reports = await replay.getReports()
  expect(reports.poses).toHaveLength(1)
  expect(reports.inspections).toHaveLength(0)
  expect((await replay.getRuns())[0]?.status).toBe('running')
  // It had stopped at its end
  vi.advanceTimersByTime(1000)
  expect(heard).toHaveLength(2)
  replay.clock.change({ isPlaying: true })
  vi.advanceTimersByTime(1000)
  expect(heard.slice(2)).toEqual(['inspection'])
  stop()
})

test('at its start the robot stands where it was first seen', () => {
  const { replay, stop } = listen()
  stop()
  const heard: LiveMessage[] = []
  const stopAgain = replay.listen((message) => heard.push(message))
  replay.seek(4)
  replay.seek(0)
  const poses = heard.flatMap((message) => (message.type === 'pose' ? [message.data.x] : []))
  // The first position is reported after 1 s, and the last one is at 3
  expect(poses).toEqual([1, 3, 1])
  stopAgain()
})

test('nothing goes on after the page is left, and it goes on from there later', () => {
  const { replay, heard, stop } = listen()
  vi.advanceTimersByTime(1500)
  stop()
  const count = heard.length
  vi.advanceTimersByTime(5000)
  expect(heard).toHaveLength(count)
  const stopAgain = replay.listen((message) => heard.push(describe(message)))
  expect(heard.slice(count)).toEqual(['logged_in', 'pose'])
  expect(replay.clock.read().time).toBeCloseTo(1.5)
  stopAgain()
})

test('a recording takes no tasks', async () => {
  const { replay, stop } = listen()
  expect(replay.readOnly).toBe(true)
  expect((await replay.getRobots()).map(({ id }) => id)).toEqual([1])
  await expect(replay.addTask()).rejects.toThrow('takes no tasks')
  stop()
})
