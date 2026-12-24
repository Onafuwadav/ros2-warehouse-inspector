// The demo as a visitor uses it

import { readFileSync } from 'node:fs'
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react'
import userEvent from '@testing-library/user-event'
import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { App } from '../src/App'
import { Demo } from '../src/demo'
import { DemoRecordings } from '../src/demoRecordings'
import type { SimulationFile } from '../src/sim/Simulation'
import type { Kind } from '../src/types'
import {
  makeIncident,
  makeQuestion,
  makeRecorded,
  makeRecording,
  stamp,
  warehouse,
} from './data'

const simulationFile: SimulationFile = JSON.parse(readFileSync('public/simulation.json', 'utf8'))

const makeRun = (id: string, kind: Kind, start: number) => {
  const recording = makeRecording(id, start, 100)
  return { ...recording, run: { ...recording.run, kind } }
}

// Older than the runs with a video
const answers = {
  runs: [makeRecording('run-0', -1000, 100)],
  questions: [makeQuestion({ sources: [{ number: 1, label: 'Patrol', run_id: 'run-0', shelf: null, at: null }] })],
}

// Older still, with something that went wrong
const recordings = {
  runs: [
    {
      ...makeRecording('run-r', -5000, 100),
      recording: { ...makeRecorded({ lead: 10, length: 110 }).recording, started_at: stamp(-5010) },
      incidents: [
        makeIncident(1, -4980, { run_id: 'run-r' }),
        makeIncident(2, -4970, { run_id: 'run-r', kind: 'recovery', shelf: null }),
      ],
    },
  ],
}

const play = vi.fn(async () => undefined)
const pause = vi.fn()

beforeEach(() => {
  vi.spyOn(HTMLMediaElement.prototype, 'play').mockImplementation(play)
  vi.spyOn(HTMLMediaElement.prototype, 'pause').mockImplementation(pause)
  // The browser of the tests cannot draw, and says so on the console
  vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockReturnValue(null)
  vi.spyOn(console, 'error').mockImplementation(() => undefined)
})
afterEach(() => {
  cleanup()
  vi.unstubAllGlobals()
  vi.restoreAllMocks()
  vi.clearAllMocks()
  window.location.hash = ''
})

async function open(address = '') {
  window.location.hash = address
  const runs = [makeRun('run-1', 'inspect', 0), makeRun('run-2', 'move_box', 1000)]
  const demo = new Demo({ warehouse, runs }, simulationFile, answers, recordings, '/folder/')
  render(<App backendUrl="" demo={demo} />)
  await screen.findByText('Robot online')
  return { demo, user: userEvent.setup() }
}

const video = () => document.querySelector('video') as HTMLVideoElement
const slider = () => screen.getByRole<HTMLInputElement>('slider', { name: 'Time in the run' })

test('visitors can drive the simulated robot, and are told what it is', async () => {
  const { demo, user } = await open()
  const notice = screen.getByText(/not Gazebo/).textContent
  expect(notice).toContain('The camera picture is drawn')
  expect(notice).toContain('without its motions being simulated')
  expect(await screen.findByText(/cannot draw in 3D/)).toBeTruthy()
  expect(screen.queryByRole('slider')).toBeNull()
  await user.click(screen.getByRole('radio', { name: 'Inspect' }))
  await user.click(screen.getByRole('button', { name: 'Send task' }))
  expect(await screen.findAllByText('Inspect every shelf')).toHaveLength(2)
  expect(await screen.findByText('Current run')).toBeTruthy()

  await user.click(screen.getByRole('radio', { name: '16×' }))
  expect(demo.simulation.clock.read().speed).toBe(16)
  await user.click(screen.getByRole('button', { name: 'Pause' }))
  expect(demo.simulation.clock.read().isPlaying).toBe(false)
  // The first patrol, which gave way to the task
  expect((await demo.simulation.getTasks()).map(({ kind }) => kind)).toEqual(['inspect', 'inspect'])
  expect(screen.getByRole('button', { name: 'Play' })).toBeTruthy()
})

test('a recorded run can be chosen, with its own video and no tasks', async () => {
  const { user } = await open()
  await user.click(screen.getByRole('link', { name: 'Watch a box delivery' }))
  const what = screen.getByRole('navigation', { name: 'What to watch' })
  const current = () => within(what).getAllByRole('link').filter((link) => link.ariaCurrent)
  expect(current().map((link) => link.textContent)).toEqual(['Watch a box delivery'])
  expect(video().getAttribute('src')).toBe('/folder/run-2.mp4')
  expect(screen.queryByRole('button', { name: 'Send task' })).toBeNull()
  expect(screen.getByText(/Gazebo simulation/)).toBeTruthy()
  expect(await screen.findByRole('link', { name: 'move box' })).toBeTruthy()

  await user.click(screen.getByRole('link', { name: 'Watch a patrol' }))
  expect(current().map((link) => link.textContent)).toEqual(['Watch a patrol'])
  expect(video().getAttribute('src')).toBe('/folder/run-1.mp4')
})

test('the video follows the replay', async () => {
  const { demo, user } = await open('#/watch/run-1')
  expect(play).toHaveBeenCalled()
  expect(video().playbackRate).toBe(4)
  await user.click(screen.getByRole('button', { name: 'Pause' }))
  expect(pause).toHaveBeenCalled()

  fireEvent.change(slider(), { target: { value: '42' } })
  expect(video().currentTime).toBe(42)
  expect(screen.getByText('0:42 / 1:40')).toBeTruthy()
  expect(slider().getAttribute('aria-valuetext')).toBe('0:42 of 1:40')
  // The run as it was then
  expect(await screen.findByText('✓ read')).toBeTruthy()
  fireEvent.change(slider(), { target: { value: '0' } })
  await vi.waitFor(() => expect(screen.queryByText('✓ read')).toBeNull())

  // A little off is left alone while it plays, and more is not
  act(() => demo.replay('run-1')?.clock.change({ isPlaying: true, speed: 1, time: 10 }))
  expect(video().currentTime).toBe(10)
  act(() => demo.replay('run-1')?.clock.change({ time: 10.2 }))
  expect(video().currentTime).toBe(10)
  act(() => demo.replay('run-1')?.clock.change({ time: 10.4 }))
  expect(video().currentTime).toBe(10.4)
  // At a higher speed it takes more
  act(() => demo.replay('run-1')?.clock.change({ speed: 4, time: 11.2 }))
  expect(video().currentTime).toBe(10.4)
})

test('a jump during another one comes right after it', async () => {
  const { user } = await open('#/watch/run-1')
  await user.click(screen.getByRole('button', { name: 'Pause' }))
  fireEvent.change(slider(), { target: { value: '80' } })
  const seeking = vi.spyOn(video(), 'seeking', 'get').mockReturnValue(true)
  fireEvent.change(slider(), { target: { value: '20' } })
  expect(video().currentTime).toBe(80)
  seeking.mockReturnValue(false)
  fireEvent.seeked(video())
  expect(video().currentTime).toBe(20)
  // A video that ends up elsewhere is not sent there again and again
  const jump = vi.fn()
  vi.spyOn(video(), 'currentTime', 'get').mockReturnValue(5)
  vi.spyOn(video(), 'currentTime', 'set').mockImplementation(jump)
  fireEvent.seeked(video())
  expect(jump).not.toHaveBeenCalled()
})

test('no goal can be picked during a recorded run', async () => {
  await open('#/watch/run-1')
  const map = screen.getByRole('group', { name: 'Map of the warehouse' })
  map.setPointerCapture = vi.fn()
  fireEvent.pointerDown(map, { clientX: 100, clientY: 100, button: 0, isPrimary: true })
  expect(document.querySelector('.goal')).toBeNull()
})

test('the duration goes by the time of the recording', async () => {
  const { demo } = await open('#/watch/run-1')
  await screen.findByText('Current run')
  // From the start, and when it is counted on after a second
  expect(screen.getByText(/^\d s$/)).toBeTruthy()
  act(() => demo.replay('run-1')?.clock.change({ isPlaying: false, time: 42 }))
  expect(await screen.findByText('42 s', {}, { timeout: 3000 })).toBeTruthy()
})

test('play starts a run over that has ended', async () => {
  const { demo, user } = await open('#/watch/run-1')
  act(() => demo.replay('run-1')?.seek(100))
  expect(await screen.findByText('Last run')).toBeTruthy()
  await user.click(screen.getByRole('button', { name: 'Play' }))
  expect(demo.replay('run-1')?.clock.read()).toMatchObject({ isPlaying: true })
  expect(Number(slider().value)).toBeLessThan(10)
  expect(await screen.findByText('Current run')).toBeTruthy()
})

test('a video that is missing, and a run that was not recorded, are told', async () => {
  await open('#/watch/run-1')
  fireEvent.error(video())
  expect(screen.getByText('The video could not be loaded')).toBeTruthy()
  // Which says nothing about the video of another run
  act(() => {
    window.location.hash = '#/watch/run-2'
    window.dispatchEvent(new HashChangeEvent('hashchange'))
  })
  expect(video().getAttribute('src')).toBe('/folder/run-2.mp4')
  act(() => {
    window.location.hash = '#/watch/run-9'
    window.dispatchEvent(new HashChangeEvent('hashchange'))
  })
  expect(await screen.findByText('There is no recording of this run')).toBeTruthy()
  expect(document.querySelector('video')).toBeNull()
  // Nothing here belongs to the simulation
  expect(screen.queryByText(/not Gazebo/)).toBeNull()
  expect(screen.queryByRole('button', { name: 'Pause' })).toBeNull()
  const what = screen.getByRole('navigation', { name: 'What to watch' })
  expect(within(what).getAllByRole('link').filter((link) => link.ariaCurrent)).toEqual([])
})

test('several recorded runs of a kind can be told apart', async () => {
  const runs = [makeRun('run-1', 'inspect', 0), makeRun('run-2', 'inspect', 1000)]
  const demo = new Demo({ warehouse, runs }, simulationFile, answers, recordings, '/')
  render(<App backendUrl="" demo={demo} />)
  const link = await screen.findByRole('link', { name: 'Watch a patrol (2)' })
  expect(link.getAttribute('href')).toBe('#/watch/run-1')
})

test('own runs and recorded ones are listed, and a recorded one links to its replay', async () => {
  const { demo, user } = await open()
  demo.simulation.step()
  await user.click(screen.getByRole('link', { name: 'Runs' }))
  await screen.findAllByRole('row')
  const kinds = screen.getAllByRole('row').map((row) => row.children[1]?.textContent)
  expect(kinds).toEqual(['What', 'inspect', 'move box', 'inspect', 'inspect', 'inspect'])
  await user.click(screen.getAllByRole('link').at(-3) as HTMLElement)
  const link = await screen.findByRole('link', { name: 'Watch it again' })
  expect(link.getAttribute('href')).toBe('#/watch/run-1')
  expect(await demo.source.getRuns(1, 2)).toHaveLength(2)
  expect((await demo.source.getReports('simulated-1')).poses).not.toHaveLength(0)
  expect((await demo.source.getRun('run-1')).ended_at).toBe(stamp(100))
})

test('questions with recorded answers can be asked, which lead to runs without a video', async () => {
  const { user } = await open()
  await user.click(screen.getByRole('link', { name: 'Ask' }))
  // The bar with what to watch belongs to the other pages
  expect(screen.queryByRole('navigation', { name: 'What to watch' })).toBeNull()
  expect(await screen.findByText(/no language model behind this page/)).toBeTruthy()
  expect(screen.queryByRole('textbox')).toBeNull()
  await user.click(await screen.findByRole('button', { name: 'Which shelf failed?' }))
  expect(await screen.findByText('running')).toBeTruthy()
  const source = await screen.findByRole('link', { name: 'Patrol' }, { timeout: 3000 })
  expect(screen.queryByRole('button', { name: 'Ask more about this' })).toBeNull()
  await user.click(source)
  expect(await screen.findByText('12.3 m')).toBeTruthy()
  expect(screen.queryByRole('link', { name: 'Watch it again' })).toBeNull()
})

test('nothing is told any more once nobody listens', async () => {
  const { demo } = await open()
  const told = vi.fn()
  demo.source.listen(told, () => undefined)()
  told.mockClear()
  await demo.source.assistant?.ask('Which shelf failed?', null)
  await demo.source.addTask(1, { kind: 'drive', x: 1, y: 0, yaw: 0 })
  expect(told).not.toHaveBeenCalled()
})

test('what went wrong in a recorded run can be looked at, with pictures loaded once', async () => {
  URL.createObjectURL = vi.fn((picture: Blob) => `blob:${picture.size}`)
  URL.revokeObjectURL = vi.fn()
  const pictures = { front: ['', 'eA==', 'eHg='] }
  const fetched = vi.fn(async () => new Response(JSON.stringify(pictures)))
  vi.stubGlobal('fetch', fetched)
  const { user } = await open()
  await user.click(screen.getByRole('link', { name: 'Find out what went wrong' }))
  const picture = await screen.findByRole('img', { name: 'Picture of the front camera' })
  expect(slider().value).toBe('20')
  expect(picture.getAttribute('src')).toBe('blob:2')
  fireEvent.change(slider(), { target: { value: '-3' } })
  await vi.waitFor(() => expect(picture.getAttribute('src')).toBe('blob:1'))
  expect(fetched).toHaveBeenCalledExactlyOnceWith('/folder/run-r.json')
})

test('incidents of the demo can be searched', async () => {
  const { demo } = await open()
  const search = async (fields: object, limit = 9) =>
    (await demo.source.recordings!.search({ robotId: 1, ...fields }, limit)).map((one) => one.number)
  expect(await search({})).toEqual([2, 1])
  expect(await search({}, 1)).toEqual([2])
  expect(await search({ kind: 'stuck' })).toEqual([1])
  expect(await search({ shelf: 'shelf_A1' })).toEqual([1])
  expect(await search({ robotId: 2 })).toEqual([])
  // Half a second later, though its text is sorted before the other, and then two at once
  const recordings = new DemoRecordings(
    [
      {
        ...makeRecording('run-r', 0, 60),
        recording: makeRecorded({ lead: 0, length: 9 }).recording,
        incidents: [
          makeIncident(1, 0, { started_at: '2026-12-14T10:00:20Z' }),
          makeIncident(2, 0, { started_at: '2026-12-14T10:00:20.5Z' }),
          makeIncident(3, 0, { started_at: '2026-12-14T10:00:20.5Z' }),
        ],
      },
    ],
    '/',
  )
  expect((await recordings.search({ robotId: 1 }, 9)).map((one) => one.number)).toEqual([3, 2, 1])
  expect(await demo.source.recordings!.get('run-1')).toBeNull()
  expect(await demo.source.recordings!.getIncidents('run-1')).toEqual([])
})

test('pictures that could not be loaded are asked for again', async () => {
  const { demo } = await open()
  const fetched = vi.fn(async () => new Response('', { status: 404 }))
  vi.stubGlobal('fetch', fetched)
  const get = (number: number) => demo.source.recordings!.getPicture('run-r', 'front', number)
  await expect(get(0)).rejects.toThrow('The pictures could not be loaded')
  fetched.mockImplementation(async () => new Response('{"front": ["eA=="]}'))
  expect((await get(0)).size).toBe(1)
  await expect(get(1)).rejects.toThrow('There is no such picture')
})
