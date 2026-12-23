// State of the robot from the live messages

import { act, renderHook, waitFor } from '@testing-library/react'
import { afterEach, expect, test, vi } from 'vitest'
import { listTasks, type Live, NO_REPORTS, update, useLive } from '../src/live'
import type { LiveMessage } from '../src/types'
import { makeInspection, makePose, makeRun, makeSource, makeTask } from './data'

const EMPTY: Live = {
  isLoaded: true,
  online: true,
  pose: null,
  run: null,
  reports: NO_REPORTS,
  tasks: [],
}

afterEach(() => vi.useRealTimers())

const pose = (x: number, run_id: string | null = 'run-1', robot_id = 1): LiveMessage => ({
  type: 'pose',
  robot_id,
  run_id,
  data: makePose(x, x),
})
const inspection = (marker: number, run_id = 'run-1'): LiveMessage => ({
  type: 'inspection',
  robot_id: 1,
  run_id,
  data: makeInspection(marker, marker),
})

const play = (messages: LiveMessage[], start = EMPTY) =>
  messages.reduce((live, message) => update(live, 1, message), start)

test('reports are added to the current run', () => {
  const live = play([{ type: 'run', run: makeRun() }, pose(1), pose(2), inspection(0)])
  expect(live.pose?.x).toBe(2)
  expect(live.reports.poses.map(({ x }) => x)).toEqual([1, 2])
  expect(live.reports.inspections).toHaveLength(1)
})

test('position between runs moves the robot but is no part of its path', () => {
  const live = play([{ type: 'run', run: makeRun() }, pose(1), pose(5, null)])
  expect(live.pose?.x).toBe(5)
  expect(live.reports.poses).toHaveLength(1)
})

test('new run starts without reports, and the late end of an earlier one changes nothing', () => {
  const live = play([
    { type: 'run', run: makeRun() },
    pose(1),
    inspection(0),
    { type: 'run', run: makeRun({ id: 'run-2' }) },
    { type: 'run', run: makeRun({ status: 'lost' }) },
    inspection(4, 'run-1'),
  ])
  expect(live.run?.id).toBe('run-2')
  expect(live.run?.status).toBe('running')
  expect(live.reports).toEqual(NO_REPORTS)
})

test('end of the run keeps its reports, and the same run can be replayed', () => {
  const ended = play([
    { type: 'run', run: makeRun() },
    pose(1),
    { type: 'run', run: makeRun({ status: 'succeeded' }) },
  ])
  expect(ended.run?.status).toBe('succeeded')
  expect(ended.reports.poses).toHaveLength(1)
  expect(play([{ type: 'run', run: makeRun() }], ended).reports.poses).toEqual([])
})

test('run that was given up can still end', () => {
  const live = play([
    { type: 'run', run: makeRun() },
    pose(1),
    { type: 'run', run: makeRun({ status: 'lost' }) },
    { type: 'run', run: makeRun({ status: 'succeeded' }) },
  ])
  expect(live.run?.status).toBe('succeeded')
  expect(live.reports.poses).toHaveLength(1)
})

test('report that is known already is not added again', () => {
  const live = play([{ type: 'run', run: makeRun() }, inspection(0), inspection(0), inspection(4)])
  expect(live.reports.inspections.map((i) => i.expected_marker)).toEqual([0, 4])
})

test('path has no point twice, and none that is as good as the last', () => {
  const run: LiveMessage = { type: 'run', run: makeRun() }
  const near: LiveMessage = {
    type: 'pose',
    robot_id: 1,
    run_id: 'run-1',
    data: { ...makePose(4, 3.01) },
  }
  const live = play([run, pose(1), pose(3), pose(1), pose(3), near])
  expect(live.reports.poses.map(({ x }) => x)).toEqual([1, 3])
  expect(live.pose?.x).toBe(3.01)
})

test('open tasks are listed first, as the robot gets them', () => {
  const ended = Array.from({ length: 10 }, (_, i) => makeTask({ id: 50 - i, status: 'succeeded' }))
  const waiting = Array.from({ length: 9 }, (_, i) => makeTask({ id: 40 - i }))
  const tasks = [...ended, ...waiting, makeTask({ id: 2, status: 'running' })]
  expect(listTasks(tasks).map(({ id }) => id)).toEqual([
    2, 32, 33, 34, 35, 36, 37, 38, 39, 40, 50, 49, 48, 47, 46, 45, 44, 43,
  ])
})

test('tasks are replaced by their newest state, newest first', () => {
  const live = play([
    { type: 'task', task: makeTask({ id: 1 }) },
    { type: 'task', task: makeTask({ id: 2 }) },
    { type: 'task', task: makeTask({ id: 1, status: 'running' }) },
  ])
  expect(live.tasks.map(({ id, status }) => [id, status])).toEqual([
    [2, 'pending'],
    [1, 'running'],
  ])
})

test('other robots change nothing', () => {
  const messages: LiveMessage[] = [
    { type: 'robot', robot_id: 2, online: false },
    { type: 'run', run: makeRun({ robot_id: 2 }) },
    { type: 'task', task: makeTask({ robot_id: 2 }) },
    pose(1, 'run-1', 2),
  ]
  expect(play(messages)).toEqual(EMPTY)
})

test('robot that is offline has no position', () => {
  const live = play([pose(1, null), { type: 'robot', robot_id: 1, online: false }])
  expect([live.online, live.pose]).toEqual([false, null])
})

test('messages that come while the rest is loaded are not lost', async () => {
  let finish = () => {}
  const loading = new Promise<void>((resolve) => {
    finish = resolve
  })
  const { source, send } = makeSource({
    getRuns: async () => {
      await loading
      return [makeRun()]
    },
  })
  const { result } = renderHook(() => useLive(source, 1))
  act(() => send({ type: 'logged_in' }))
  act(() => send(pose(7)))
  expect(result.current.live.pose).toBeNull()
  await act(async () => finish())
  await waitFor(() => expect(result.current.live.reports.poses.map(({ x }) => x)).toEqual([1, 3, 7]))
  expect(result.current.live.pose?.x).toBe(7)
  expect(result.current.live.isLoaded).toBe(true)
})

test('what was asked for or came before the connection was lost is dropped', async () => {
  const finish: ((id: string) => void)[] = []
  const { source, send, lose } = makeSource({
    getRuns: () =>
      new Promise((resolve) => finish.push((id) => resolve([makeRun({ id })]))),
  })
  const { result } = renderHook(() => useLive(source, 1))
  act(() => send({ type: 'logged_in' }))
  act(() => send(pose(7, 'run-2')))
  act(() => lose())
  act(() => send({ type: 'logged_in' }))
  await act(async () => finish[0]?.('run-1'))
  expect(result.current.live.isLoaded).toBe(false)
  await act(async () => finish[1]?.('run-2'))
  await waitFor(() => expect(result.current.live.run?.id).toBe('run-2'))
  expect(result.current.live.reports.poses.map(({ x }) => x)).toEqual([1, 3])
})

test('everything is loaded again after a lost connection', async () => {
  const getRuns = vi.fn(async () => [makeRun()])
  const reports = { ...NO_REPORTS, poses: [makePose(1, 1), makePose(2, 1.01), makePose(3, 3)] }
  const getReports = async () => reports
  const { source, send, lose, listeners } = makeSource({ getRuns, getReports })
  const { result, unmount } = renderHook(() => useLive(source, 1))
  act(() => send({ type: 'logged_in' }))
  await waitFor(() => expect(result.current.live.run?.id).toBe('run-1'))
  expect(result.current.live.reports.poses.map(({ x }) => x)).toEqual([1, 3])
  act(() => send(pose(7)))
  expect(result.current.live.pose?.x).toBe(7)
  act(() => lose())
  expect([result.current.connected, result.current.live.online]).toEqual([false, false])
  expect(result.current.live.pose).toBeNull()
  getRuns.mockResolvedValue([makeRun({ id: 'run-2' })])
  act(() => send({ type: 'logged_in' }))
  await waitFor(() => expect(result.current.live.run?.id).toBe('run-2'))
  expect(result.current.connected).toBe(true)
  unmount()
  expect(listeners.size).toBe(0)
})

test('failure to load is told, and it is tried again', async () => {
  vi.useFakeTimers()
  const getRuns = vi.fn(async () => [makeRun()])
  getRuns.mockRejectedValueOnce(new Error('The backend cannot be reached'))
  const { source, send, lose } = makeSource({ getRuns })
  const { result } = renderHook(() => useLive(source, 1))
  await act(async () => send({ type: 'logged_in' }))
  expect(result.current.error).toBe('The backend cannot be reached')
  expect(result.current.live.isLoaded).toBe(false)
  act(() => send(pose(7)))
  await act(async () => vi.advanceTimersByTime(5000))
  expect(result.current.live.pose?.x).toBe(7)
  expect(result.current.error).toBe('')
  expect(result.current.live.run?.id).toBe('run-1')
  // Not while there is no connection
  getRuns.mockRejectedValueOnce(new Error('Off'))
  await act(async () => send({ type: 'logged_in' }))
  act(() => lose())
  await act(async () => vi.advanceTimersByTime(60000))
  expect(getRuns).toHaveBeenCalledTimes(3)
})

