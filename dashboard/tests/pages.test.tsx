// The pages as someone uses them

import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import userEvent from '@testing-library/user-event'
import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { App, Pages } from '../src/App'
import type { RunSummary, Source, Task } from '../src/types'
import {
  makeInspection,
  makePose,
  makeRecording,
  makeRun,
  makeSource,
  makeTask,
  warehouse,
} from './data'

beforeEach(() => {
  window.location.hash = ''
  sessionStorage.clear()
})
afterEach(() => {
  cleanup()
  vi.useRealTimers()
  vi.unstubAllGlobals()
})

// Shows the dashboard with this source, logged in and connected
async function open(fields: Partial<Source> = {}, address = '') {
  window.location.hash = address
  const made = makeSource(fields)
  render(<Pages source={made.source} />)
  await screen.findByRole('navigation')
  if (!address) {
    await screen.findByText('Connecting to the backend')
    act(() => made.send({ type: 'logged_in' }))
    await screen.findByText('Robot online')
  }
  return { ...made, user: userEvent.setup() }
}

// The drawing is 6.6 x 4.6 m from -1.3, 2.3, so 100 pixels are 1 m
function findMap() {
  const map = screen.getByRole('group', { name: 'Map of the warehouse' })
  map.getBoundingClientRect = () => new DOMRect(0, 0, 660, 460)
  // Only takes pointers of a real mouse or finger
  map.setPointerCapture = vi.fn()
  return map
}

// Texts of the number fields
const readNumbers = () =>
  screen.getAllByRole<HTMLInputElement>('spinbutton').map(({ value }) => value)

const at = (x: number, y: number) => ({ clientX: 100 * (x + 1.3), clientY: 100 * (2.3 - y), button: 0, isPrimary: true })

test('press and drag on the map sends the robot there', async () => {
  const { source, user } = await open()
  const map = findMap()
  fireEvent.pointerDown(map, at(2, 1))
  // So that the drag may leave the map
  expect(map.setPointerCapture).toHaveBeenCalledOnce()
  fireEvent.pointerMove(map, at(2, 0))
  fireEvent.pointerUp(map, at(2, 0))
  // Moves without pressing do not count
  fireEvent.pointerMove(map, at(4, 1))
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  const [robotId, task] = vi.mocked(source.addTask).mock.calls[0] ?? []
  expect(robotId).toBe(1)
  expect(task).toMatchObject({ kind: 'drive' })
  const { x, y, yaw } = task as { x: number; y: number; yaw: number }
  expect(x).toBeCloseTo(2)
  expect(y).toBeCloseTo(1)
  expect(yaw).toBeCloseTo(-Math.PI / 2)
  await waitFor(() => expect(readNumbers()).toEqual(['', '', '']))
  // Numbers are asked for by the browser
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect(source.addTask).toHaveBeenCalledOnce()
})

test('place to drive to can be typed', async () => {
  const { source, user } = await open()
  await user.type(screen.getByLabelText('x (m)'), '2.375')
  await user.clear(screen.getByLabelText('y (m)'))
  await user.type(screen.getByLabelText('y (m)'), '-1.5')
  await user.clear(screen.getByLabelText('Heading (°)'))
  await user.type(screen.getByLabelText('Heading (°)'), '90')
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect(source.addTask).toHaveBeenCalledWith(1, {
    kind: 'drive',
    x: 2.375,
    y: -1.5,
    yaw: Math.PI / 2,
  })
  await waitFor(() => expect(readNumbers()).toEqual(['', '', '']))
})

test('numbers are sent as they are shown, or not at all', async () => {
  const { source, user } = await open()
  const send = () => user.click(screen.getByRole('button', { name: 'Send task' }))
  fireEvent.pointerDown(findMap(), at(2, 1))
  expect(readNumbers()).toEqual(['2', '1', '0'])
  await user.clear(screen.getByLabelText('x (m)'))
  await send()
  expect(source.addTask).not.toHaveBeenCalled()
  expect(screen.getByLabelText<HTMLInputElement>('x (m)').validity.valueMissing).toBe(true)
  await user.type(screen.getByLabelText('x (m)'), '3')
  await user.clear(screen.getByLabelText('Heading (°)'))
  await user.type(screen.getByLabelText('Heading (°)'), '45.52')
  expect(readNumbers()).toEqual(['3', '1', '45.52'])
  await send()
  const [, task] = vi.mocked(source.addTask).mock.calls[0] ?? []
  expect(task).toMatchObject({ x: 3 })
  expect((task as { yaw: number }).yaw).toBeCloseTo((45.52 * Math.PI) / 180, 9)
  await user.click(screen.getByLabelText('Inspect'))
  for (const laps of ['', '0', '101', '1.5']) {
    await user.clear(screen.getByLabelText('Laps'))
    if (laps) await user.type(screen.getByLabelText('Laps'), laps)
    await send()
  }
  expect(source.addTask).toHaveBeenCalledOnce()
})

test('place that is picked while a task is sent is kept', async () => {
  let finish = () => {}
  const { user } = await open({
    addTask: () =>
      new Promise((resolve) => {
        finish = () => resolve(makeTask())
      }),
  })
  const map = findMap()
  fireEvent.pointerDown(map, at(2, 1))
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Send task' }).disabled).toBe(true)
  fireEvent.pointerDown(map, at(3, 0))
  await act(async () => finish())
  expect(readNumbers()).toEqual(['3', '0', '0'])
})

test('refusal is told even if another place was picked before it came', async () => {
  let refuse = () => {}
  const addTask = () =>
    new Promise<Task>((_, reject) => {
      refuse = () => reject(new Error('The robot does not fit'))
    })
  const { user } = await open({ addTask })
  const map = findMap()
  fireEvent.pointerDown(map, at(2, 1))
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  fireEvent.pointerDown(map, at(3, 0))
  await act(async () => refuse())
  expect(screen.getByRole('alert').textContent).toContain('does not fit')
})

test('only the left button and a real drag count', async () => {
  await open()
  const map = findMap()
  fireEvent.pointerDown(map, { ...at(2, 1), button: 2 })
  expect(readNumbers()).toEqual(['', '', ''])
  fireEvent.pointerDown(map, at(2, 1))
  fireEvent.pointerMove(map, at(2, 1.1))
  expect(readNumbers()).toEqual(['2', '1', '0'])
  fireEvent.pointerMove(map, at(2, 1.3))
  expect(readNumbers()).toEqual(['2', '1', '90'])
})

test('finger sets the goal by a tap, turns it there, and can scroll', async () => {
  await open()
  const map = findMap()
  const touch = (x: number, y: number) => ({ ...at(x, y), pointerType: 'touch' })
  fireEvent.pointerDown(map, touch(2, 1))
  fireEvent.pointerMove(map, touch(2, 0))
  // The browser takes over to scroll
  fireEvent.pointerCancel(map, touch(2, 0))
  fireEvent.pointerUp(map, touch(2, 0))
  expect(readNumbers()).toEqual(['', '', ''])
  fireEvent.pointerDown(map, touch(2, 1))
  fireEvent.pointerUp(map, touch(2, 1))
  expect(readNumbers()).toEqual(['2', '1', '0'])
  const handle = map.querySelector('.handle') as Element
  // Beside the middle of the goal, but it turns around its middle
  fireEvent.pointerDown(handle, touch(2.3, 1))
  fireEvent.pointerMove(handle, touch(2.3, 1.1))
  expect(readNumbers()).toEqual(['2', '1', '0'])
  fireEvent.pointerMove(handle, touch(2, 0))
  // A second finger changes nothing
  const second = { ...touch(4, 1), isPrimary: false }
  fireEvent.pointerDown(map, second)
  fireEvent.pointerMove(map, second)
  fireEvent.pointerUp(map, second)
  fireEvent.pointerUp(handle, touch(2, 0))
  expect(readNumbers()).toEqual(['2', '1', '-90'])
  // Without a drag it moves the goal
  fireEvent.pointerDown(handle, touch(2.5, 1))
  fireEvent.pointerUp(handle, touch(2.5, 1))
  expect(readNumbers()).toEqual(['2.5', '1', '-90'])
})

test('page is scrolled from the map but not from the goal', async () => {
  await open()
  const map = findMap()
  // False if the browser is not to scroll
  const mayScroll = (from: Element) => fireEvent.touchStart(from)
  fireEvent.pointerDown(map, at(2, 1))
  expect(mayScroll(map)).toBe(true)
  expect(mayScroll(map.querySelector('.handle') as Element)).toBe(false)
})

test('inspections and deliveries can be sent', async () => {
  const { source, user } = await open()
  await user.click(screen.getByLabelText('Inspect'))
  fireEvent.pointerDown(findMap(), at(2, 1))
  await user.selectOptions(screen.getByLabelText('Shelf'), 'shelf B1')
  await user.clear(screen.getByLabelText('Laps'))
  await user.type(screen.getByLabelText('Laps'), '3')
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect(source.addTask).toHaveBeenLastCalledWith(1, {
    kind: 'inspect',
    shelves: ['shelf_B1'],
    laps: 3,
  })
  // The goal is gone with the form that showed it
  await user.click(screen.getByLabelText('Drive'))
  fireEvent.pointerDown(findMap(), at(2, 1))
  await user.click(screen.getByLabelText('Move a box'))
  expect(document.querySelector('.goal')).toBeNull()
  await user.selectOptions(screen.getByLabelText('Box'), 'green')
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  const delivery = { kind: 'move_box', colour: 'green', sources: [], destination: 'loading_bay' }
  expect(source.addTask).toHaveBeenLastCalledWith(1, delivery)
  await user.selectOptions(screen.getByLabelText('From'), 'shelf A1')
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect(source.addTask).toHaveBeenLastCalledWith(1, { ...delivery, sources: ['shelf_A1'] })
})

test('refused task is explained and kept', async () => {
  const addTask = vi.fn(async () => makeTask())
  addTask.mockRejectedValueOnce(new Error('The robot does not fit at (9.00, 9.00)'))
  addTask.mockRejectedValueOnce(new Error('No'))
  const { user } = await open({ addTask })
  fireEvent.pointerDown(findMap(), at(9, 9))
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect((await screen.findByRole('alert')).textContent).toContain('does not fit')
  expect(screen.getByLabelText<HTMLInputElement>('x (m)').value).toBe('9')
  // It says nothing about another goal
  fireEvent.pointerDown(findMap(), at(2, 1))
  expect(screen.queryByRole('alert')).toBeNull()
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect((await screen.findByRole('alert')).textContent).toBe('No')
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  await waitFor(() => expect(screen.queryByRole('alert')).toBeNull())
  await user.click(screen.getByLabelText('Inspect'))
  addTask.mockRejectedValueOnce(new Error('No'))
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect(await screen.findByRole('alert')).toBeTruthy()
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  await waitFor(() => expect(screen.queryByRole('alert')).toBeNull())
})

test('task can be cancelled until it is being cancelled', async () => {
  const { source, send, user } = await open({
    getTasks: async () => [makeTask({ id: 5, status: 'running' })],
  })
  await user.click(screen.getByRole('button', { name: 'Cancel' }))
  expect(source.cancelTask).toHaveBeenCalledWith(5)
  act(() => send({ type: 'task', task: makeTask({ id: 5, status: 'cancelling' }) }))
  expect(screen.queryByRole('button', { name: 'Cancel' })).toBeNull()
})

test('box goes to the first station if there is no loading bay', async () => {
  const stations = warehouse.stations.slice(0, 1)
  const { source, user } = await open({ getWarehouse: async () => ({ ...warehouse, stations }) })
  await user.click(screen.getByLabelText('Move a box'))
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect(source.addTask).toHaveBeenCalledWith(1, expect.objectContaining({ destination: 'shelf_A1' }))
})

test('goal of the running drive is on the map, and a failed cancel is explained', async () => {
  const params = { x: 2, y: 1, yaw: 0 }
  const { user } = await open({
    getTasks: async () => [makeTask({ id: 6 }), makeTask({ kind: 'drive', params, status: 'running' })],
    cancelTask: async () => {
      throw new Error('The task has ended')
    },
  })
  expect(document.querySelector('.goal g')?.getAttribute('transform')).toContain('(2.000 -1.000)')
  await user.click(screen.getAllByRole('button', { name: 'Cancel' })[0] as HTMLElement)
  expect((await screen.findByRole('alert')).textContent).toBe('The task has ended')
})

test('robot can be chosen, and its absence is told', async () => {
  const names = ['waffle_1', 'waffle_2']
  const robots = names.map((name, i) => ({ id: i + 1, name, online: true, last_seen_at: null }))
  const getRuns = vi.fn(async () => [])
  const { user } = await open({ getRobots: async () => robots, getRuns }, '#/runs')
  await user.selectOptions(await screen.findByLabelText('Robot'), 'waffle_2')
  await waitFor(() => expect(getRuns).toHaveBeenLastCalledWith(2, 51))
  cleanup()
  await open({ getRobots: async () => [] }, '#/runs')
  expect(await screen.findByText(/There is no robot yet/)).toBeTruthy()
})

test('unknown address shows the live page', async () => {
  await open({}, '#/nowhere')
  expect(await screen.findByText('Connecting to the backend')).toBeTruthy()
  expect(screen.getByRole('link', { name: 'Live' }).getAttribute('aria-current')).toBe('page')
})

test('start that failed can be tried again', async () => {
  const getWarehouse = vi.fn(async () => warehouse)
  getWarehouse.mockRejectedValueOnce(new Error('The backend cannot be reached'))
  const { user } = await open({ getWarehouse }, '#/runs')
  expect((await screen.findByRole('alert')).textContent).toContain('cannot be reached')
  await user.click(screen.getByRole('button', { name: 'Try again' }))
  expect(await screen.findByText('The robot has not reported a run yet.')).toBeTruthy()
  expect(screen.queryByRole('alert')).toBeNull()
})

test('nothing is said about the robot before it is known', async () => {
  const { source, send } = makeSource({ getTasks: () => new Promise(() => {}) })
  render(<Pages source={source} />)
  await screen.findByText('Connecting to the backend')
  act(() => send({ type: 'logged_in' }))
  expect(screen.getAllByText('Loading')).toHaveLength(2)
  expect(screen.queryByText('Robot offline')).toBeNull()
})

test('live page follows the robot', async () => {
  const { send } = await open()
  const recording = makeRecording('run-1', 0, 4)
  act(() => {
    send({ type: 'run', run: makeRun() })
    send({ type: 'pose', robot_id: 1, run_id: 'run-1', data: { ...makePose(0, 1), y: 0.5 } })
    send({ type: 'pose', robot_id: 1, run_id: 'run-1', data: makePose(1, 2.5) })
    const missed = { ...makeInspection(1, 0), status: 'missing' as const }
    send({ type: 'inspection', robot_id: 1, run_id: 'run-1', data: missed })
    for (const data of recording.inspections) {
      send({ type: 'inspection', robot_id: 1, run_id: 'run-1', data })
    }
    for (const data of recording.events) {
      send({ type: 'event', robot_id: 1, run_id: 'run-1', data })
    }
  })
  expect(screen.getByText(/x 2.50 m, y 0.00 m, heading 0°, 0.20 m\/s/)).toBeTruthy()
  expect(screen.getByText('Current run')).toBeTruthy()
  expect(screen.getByText('mission started')).toBeTruthy()
  expect(document.querySelector('.path')?.getAttribute('points')).toBe('1,-0.5 2.5,0')
  // The robot stands at 1, 0 and looks up at it, 0.5 m ahead
  const mark = screen.getByRole('img', { name: 'shelf A1, aisle side: read' })
  const circle = mark.querySelector('circle')
  expect(Number(circle?.getAttribute('cx'))).toBeCloseTo(1)
  expect(Number(circle?.getAttribute('cy'))).toBeCloseTo(-0.5)
  expect(screen.getByRole('img', { name: 'shelf B1, aisle side: not inspected' })).toBeTruthy()
  // Newest first
  const results = screen.getAllByRole('row').map((row) => row.lastElementChild?.textContent)
  expect(results).toEqual(['Result', '✓ read', '? missing'])
})

test('the live page shows the camera of the chosen robot', async () => {
  const watch = vi.fn(() => () => {})
  const robots = [1, 2].map((id) => ({ id, name: `waffle_${id}`, online: true, last_seen_at: null }))
  const { user } = await open({ watch, getRobots: async () => robots })
  expect(screen.getByText('What the robot sees')).toBeTruthy()
  expect(watch).toHaveBeenLastCalledWith(1, 'front', expect.any(Function))
  await user.selectOptions(screen.getByRole('combobox', { name: 'Robot' }), 'waffle_2')
  expect(watch).toHaveBeenLastCalledWith(2, 'front', expect.any(Function))
  // Nor is anything else of the first robot left
  expect(screen.getByText('Connecting to the backend')).toBeTruthy()
})

test('a focus score is only shown if it was measured', async () => {
  const scores = [4000, 0, null]
  const inspections = scores.map((score, i) => ({ ...makeInspection(i, i), focus_score: score }))
  const reports = { ...makeRecording('run-1', 0, 4), inspections }
  await open({ getReports: async () => reports }, '#/runs/run-1')
  await screen.findByText('Focus score')
  const cells = screen.getAllByRole('row').map((row) => row.children[4]?.textContent)
  expect(cells).toEqual(['Focus score', '4000', '', ''])
})

test('runs are listed in steps, and each one can be opened', async () => {
  const runs = Array.from({ length: 60 }, (_, i) =>
    makeRun({ id: `run-${i}`, status: 'succeeded', ended_at: '2026-01-01T12:06:05Z' }),
  )
  let finish = () => {}
  const getRuns = vi.fn(async (_: number, limit: number) => runs.slice(0, limit))
  const { user } = await open({ getRuns }, '#/runs')
  await screen.findByRole('table')
  expect(screen.getAllByRole('row')).toHaveLength(51)
  getRuns.mockImplementationOnce(
    () =>
      new Promise((resolve) => {
        finish = () => resolve(runs)
      }),
  )
  await user.click(screen.getByRole('button', { name: 'Show more' }))
  // The list stays while the longer one is fetched
  expect(screen.getAllByRole('row').length).toBeGreaterThan(50)
  await act(async () => finish())
  await waitFor(() => expect(screen.getAllByRole('row')).toHaveLength(61))
  expect(screen.queryByRole('button', { name: 'Show more' })).toBeNull()
  await user.click(within(screen.getAllByRole('row')[1] as HTMLElement).getByRole('link'))
  expect(await screen.findByText('12.3 m')).toBeTruthy()
  expect(screen.getByText('1 of 2')).toBeTruthy()
  expect(screen.getByText('2.1 cm')).toBeTruthy()
})

test('run that goes on is loaded again until it has ended', async () => {
  vi.useFakeTimers()
  const ended = makeRecording('run-1', 0, 4)
  const getRun = vi.fn(async () => ended.run)
  getRun.mockResolvedValueOnce({ ...ended.run, status: 'running', ended_at: null })
  const events = ['FIRST', 'SECOND'].flatMap((code) => ended.events.map((e) => ({ ...e, code })))
  const { source } = makeSource({ getRun, getReports: async () => ({ ...ended, events }) })
  window.location.hash = '#/runs/run-1'
  await act(async () => render(<Pages source={source} />))
  expect(screen.getByRole('link', { name: 'watch it live' })).toBeTruthy()
  expect(document.querySelector('.robot')?.getAttribute('transform')).toContain('(3.000 0.000)')
  expect(document.querySelector('.events')?.textContent).toMatch(/second.*first/)
  await act(async () => vi.advanceTimersByTime(10000))
  expect(screen.queryByRole('link', { name: 'watch it live' })).toBeNull()
  await act(async () => vi.advanceTimersByTime(60000))
  expect(getRun).toHaveBeenCalledTimes(2)
})

test('list of runs is kept up to date until it is left, also after a failure', async () => {
  vi.useFakeTimers()
  const getRuns = vi.fn(async () => [makeRun()])
  const { source } = makeSource({ getRuns })
  window.location.hash = '#/runs'
  await act(async () => render(<Pages source={source} />))
  expect(screen.getAllByRole('row')).toHaveLength(2)
  getRuns.mockRejectedValueOnce(new Error('The backend cannot be reached'))
  await act(async () => vi.advanceTimersByTime(10000))
  expect(screen.getByRole('alert')).toBeTruthy()
  expect(screen.getAllByRole('row')).toHaveLength(2)
  // Trying again too early does not end it
  getRuns.mockRejectedValueOnce(new Error('The backend cannot be reached'))
  await act(async () => fireEvent.click(screen.getByRole('button', { name: 'Try again' })))
  getRuns.mockResolvedValueOnce([makeRun(), makeRun({ id: 'run-2' })])
  await act(async () => vi.advanceTimersByTime(10000))
  expect(screen.queryByRole('alert')).toBeNull()
  expect(screen.getAllByRole('row')).toHaveLength(3)
  cleanup()
  await act(async () => vi.advanceTimersByTime(60000))
  expect(getRuns).toHaveBeenCalledTimes(4)
})

test('run stays while it is loaded again after a failure', async () => {
  vi.useFakeTimers()
  const running = { ...makeRecording('run-1', 0, 4).run, status: 'running' as const }
  const getRun = vi.fn(async () => running)
  const { source } = makeSource({ getRun })
  window.location.hash = '#/runs/run-1'
  await act(async () => render(<Pages source={source} />))
  getRun.mockRejectedValueOnce(new Error('The backend cannot be reached'))
  await act(async () => vi.advanceTimersByTime(10000))
  getRun.mockReturnValueOnce(new Promise(() => {}))
  await act(async () => fireEvent.click(screen.getByRole('button', { name: 'Try again' })))
  expect(getRun).toHaveBeenCalledTimes(3)
  expect(screen.getByText('12.3 m')).toBeTruthy()
})

test('page that is left does not come back when it has loaded', async () => {
  const finish = new Map<string, () => void>()
  const getRun = (id: string) =>
    new Promise<RunSummary>((resolve) => {
      finish.set(id, () => resolve({ ...makeRecording(id, 0, 4).run, distance_m: Number(id) }))
    })
  await open({ getRun }, '#/runs/1')
  await waitFor(() => expect(finish.has('1')).toBe(true))
  const goTo = async (id: string) => {
    act(() => {
      window.location.hash = `#/runs/${id}`
      window.dispatchEvent(new HashChangeEvent('hashchange'))
    })
    await waitFor(() => expect(finish.has(id)).toBe(true))
  }
  await goTo('2')
  await act(async () => finish.get('2')?.())
  await act(async () => finish.get('1')?.())
  expect(await screen.findByText('2.0 m')).toBeTruthy()
  await goTo('3')
  expect(screen.getByText('Loading the run')).toBeTruthy()
})

test('run that does not exist is told', async () => {
  await open(
    {
      getRun: async () => {
        throw new Error('Run not found')
      },
    },
    '#/runs/nothing',
  )
  expect((await screen.findByRole('alert')).textContent).toContain('Run not found')
})

test('login is asked for, kept, and forgotten when logging out', async () => {
  const fetched = vi.fn(async (url: string) =>
    url.endsWith('/auth/login')
      ? new Response('{"access_token": "secret"}')
      : new Response('{"detail": "No"}', { status: 500 }),
  )
  vi.stubGlobal('fetch', fetched)
  const user = userEvent.setup()
  render(<App backendUrl="http://localhost/" />)
  await user.type(screen.getByLabelText('Email'), 'me@example.com')
  await user.type(screen.getByLabelText('Password'), 'a long password')
  await user.click(screen.getByRole('button', { name: 'Log in' }))
  await screen.findByRole('navigation')
  expect(fetched.mock.calls[0]?.[0]).toBe('http://localhost/auth/login')
  expect(sessionStorage.getItem('token')).toBe('secret')
  await user.click(screen.getByRole('button', { name: 'Log out' }))
  expect(screen.getByLabelText('Email')).toBeTruthy()
  expect(sessionStorage.getItem('token')).toBeNull()
})

test('login that takes long says that the backend may be starting up', async () => {
  vi.useFakeTimers()
  let answer: (response: Response) => void = () => {}
  vi.stubGlobal('fetch', () => new Promise<Response>((resolve) => (answer = resolve)))
  render(<App backendUrl="http://localhost" />)
  const form = document.querySelector('form') as HTMLFormElement
  await act(async () => vi.advanceTimersByTime(60000))
  expect(screen.queryByRole('status')).toBeNull()
  fireEvent.submit(form)
  await act(async () => vi.advanceTimersByTime(2000))
  expect(screen.queryByRole('status')).toBeNull()
  await act(async () => vi.advanceTimersByTime(2000))
  expect(screen.getByRole('status').textContent).toContain('starting up')
  const refuse = () => answer(new Response('{"detail": "Wrong password"}', { status: 401 }))
  await act(async () => refuse())
  expect(screen.queryByRole('status')).toBeNull()
  expect(screen.getByRole('alert').textContent).toContain('Wrong password')
  // A quick answer leaves nothing behind that says it later
  fireEvent.submit(form)
  await act(async () => refuse())
  await act(async () => vi.advanceTimersByTime(60000))
  expect(screen.queryByRole('status')).toBeNull()
})

test('first page that takes long says that the backend may be starting up', async () => {
  vi.useFakeTimers()
  let answer = () => {}
  const wait = new Promise<void>((resolve) => (answer = resolve))
  const { source } = makeSource()
  const getRobots = async () => wait.then(() => source.getRobots())
  await act(async () => render(<Pages source={{ ...source, getRobots }} />))
  expect(screen.queryByText(/starting up/)).toBeNull()
  await act(async () => vi.advanceTimersByTime(4000))
  expect(screen.getByText(/starting up/)).toBeTruthy()
  await act(async () => answer())
  expect(screen.queryByText(/starting up/)).toBeNull()
})

test('login that has expired is explained, but an old one does not end a new one', async () => {
  const answers: ((response: Response) => void)[] = []
  let logins = 0
  vi.stubGlobal('fetch', async (url: string) => {
    if (url.endsWith('/auth/login')) return new Response(`{"access_token": "token ${++logins}"}`)
    return new Promise<Response>((resolve) => answers.push(resolve))
  })
  const refuse = () => new Response('{"detail": "Not logged in"}', { status: 401 })
  const user = userEvent.setup()
  render(<App backendUrl="http://localhost" />)
  const logIn = async () => {
    await user.type(screen.getByLabelText('Email'), 'me@example.com')
    await user.type(screen.getByLabelText('Password'), 'a long password')
    await user.click(screen.getByRole('button', { name: 'Log in' }))
    await user.click(await screen.findByRole('link', { name: 'Runs' }))
  }
  await logIn()
  await user.click(screen.getByRole('button', { name: 'Log out' }))
  expect(screen.queryByRole('alert')).toBeNull()
  await logIn()
  await act(async () => answers[0]?.(refuse()))
  expect(sessionStorage.getItem('token')).toBe('token 2')
  await act(async () => answers[1]?.(refuse()))
  expect((await screen.findByRole('alert')).textContent).toContain('Your login has expired')
  expect(sessionStorage.getItem('token')).toBeNull()
  // Said once, and not after the next login
  await logIn()
  await user.click(screen.getByRole('button', { name: 'Log out' }))
  expect(screen.queryByRole('alert')).toBeNull()
})
