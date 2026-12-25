// The pages about recorded runs and their incidents, as someone uses them

import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import userEvent from '@testing-library/user-event'
import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { Pages } from '../src/App'
import type { Recordings } from '../src/types'
import {
  makeIncident,
  makeRecorded,
  makeRecording,
  makeRun,
  makeSource,
  stamp,
} from './data'

beforeEach(() => {
  URL.createObjectURL = vi.fn((picture: Blob) => `blob:${picture.size}`)
  URL.revokeObjectURL = vi.fn()
})
afterEach(cleanup)

const incidents = [
  makeIncident(1, 20),
  makeIncident(2, 30, { kind: 'recovery', shelf: null, x: null, y: null, detail: 'It turned' }),
]
const recorded = makeRecorded({ lead: 10, length: 50, incidents })

const makeRecordings = (fields: Partial<Recordings> = {}): Recordings => ({
  get: async () => recorded.recording,
  // As many bytes as its number
  getPicture: vi.fn(async (_run, _camera, number) => new Blob(['x'.repeat(number)])),
  getIncidents: async () => incidents,
  search: vi.fn(async () => incidents),
  ...fields,
})

function open(address: string, recordings = makeRecordings(), fields = {}) {
  window.location.hash = address
  const { source } = makeSource({ recordings, ...fields })
  render(<Pages source={source} />)
  return { recordings, user: userEvent.setup() }
}

// Where the robot is on the map, from its transform
const robotX = () =>
  Number(/translate\((\S+)/.exec(document.querySelector('.robot')?.getAttribute('transform') ?? '')?.[1])

const slider = () => screen.getByRole<HTMLInputElement>('slider', { name: 'Time in the run' })
const findSlider = () => screen.findByRole<HTMLInputElement>('slider', { name: 'Time in the run' })

test('a recorded run opens at its first incident, and shows map, values and picture of it', async () => {
  const { recordings } = open('#/runs/run-1')
  const slider = await findSlider()
  expect([slider.min, slider.max, slider.value]).toEqual(['-10', '40', '20'])
  // The recording is 30 s old then, and its values are 0.01 times that
  expect(screen.getByText('driven').textContent).toBe('driven 0.30 m/s')
  expect(screen.getByText('asked for').textContent).toBe('asked for 0.60 m/s')
  expect(screen.getByText('30 cm')).toBeTruthy()
  // Never measured
  expect(screen.queryByText('Load of the computer')).toBeNull()
  const picture = await screen.findByRole('img', { name: 'Picture of the front camera' })
  expect(picture.getAttribute('src')).toBe('blob:2')
  expect(recordings.getPicture).toHaveBeenCalledWith('run-1', 'front', 2)
  expect(robotX()).toBe(3)
})

test('one slider moves the robot, the values and the picture', async () => {
  open('#/runs/run-1')
  fireEvent.change(await findSlider(), { target: { value: '-3' } })
  expect(screen.getByText('driven').textContent).toBe('driven 0.07 m/s')
  // Before its first position was reported
  expect(robotX()).toBe(1)
  const picture = await screen.findByRole('img', { name: 'Picture of the front camera' })
  await waitFor(() => expect(picture.getAttribute('src')).toBe('blob:1'))
  // Pictures that are no longer shown give back their memory
  fireEvent.change(slider(), { target: { value: '9' } })
  await waitFor(() => expect(picture.getAttribute('src')).toBe('blob:2'))
  expect(URL.revokeObjectURL).toHaveBeenCalledWith('blob:1')
  cleanup()
  expect(URL.revokeObjectURL).toHaveBeenLastCalledWith('blob:2')
})

test.each([
  ['{ArrowRight}', '20.5'],
  ['{ArrowDown}', '19.5'],
  ['{PageUp}', '30'],
  ['{End}', '40'],
  ['{Home}', '-10'],
  ['{Home}{ArrowLeft}', '-10'],
  ['x', '20'],
])('the keys %s move the moment', async (keys, value) => {
  const { user } = open('#/runs/run-1')
  const input = await findSlider()
  act(() => input.focus())
  await user.keyboard(keys)
  expect(input.value).toBe(value)
})

test('a press on the plots goes to that moment', async () => {
  open('#/runs/run-1')
  const slider = await findSlider()
  const plots = document.querySelector<HTMLElement>('.plots')!
  plots.getBoundingClientRect = () => new DOMRect(100, 0, 500, 300)
  plots.setPointerCapture = vi.fn()
  fireEvent.pointerDown(plots, { clientX: 150, buttons: 1 })
  expect(slider.value).toBe('-5')
  fireEvent.pointerMove(plots, { clientX: 300, buttons: 1 })
  expect(slider.value).toBe('10')
  // Only while it is pressed, and not beyond the end
  fireEvent.pointerMove(plots, { clientX: 200, buttons: 0 })
  expect(slider.value).toBe('10')
  fireEvent.pointerMove(plots, { clientX: 900, buttons: 1 })
  expect(slider.value).toBe('40')
})

test('the incidents lead to their moments', async () => {
  const { user } = open('#/runs/run-1')
  const slider = await findSlider()
  await user.click(screen.getByRole('button', { name: '0:30' }))
  expect(slider.value).toBe('30')
  await user.click(screen.getByRole('button', { name: 'Stuck at 0:20' }))
  expect(slider.value).toBe('20')
  // Only the one whose place is known is on the map
  expect(screen.getByRole('img', { name: 'Stuck' })).toBeTruthy()
  expect(screen.queryByRole('img', { name: 'Recovery' })).toBeNull()
})

test.each([
  [stamp(25), '25'],
  // Not in the recording, or not a time
  [stamp(4000), '40'],
  ['soon', '0'],
  // Empty, so at the first incident
  ['', '20'],
])('the address can name the moment %s', async (at, value) => {
  open(`#/runs/run-1?at=${encodeURIComponent(at)}`)
  expect((await findSlider()).value).toBe(value)
})

test('a run without a recording or incidents says nothing of them', async () => {
  open('#/runs/run-1', makeRecordings({ get: async () => null, getIncidents: async () => [] }))
  await screen.findByText('Shelves')
  expect(screen.queryByRole('slider')).toBeNull()
  cleanup()
  open('#/runs/run-1', makeRecordings({ getIncidents: async () => [] }))
  expect((await findSlider()).value).toBe('0')
  expect(screen.getByText('No incident was found in the recording.')).toBeTruthy()
})

test('a picture that cannot be loaded says why', async () => {
  open(
    '#/runs/run-1',
    makeRecordings({ getPicture: () => Promise.reject(new Error('The backend cannot be reached')) }),
  )
  await screen.findByText('The backend cannot be reached')
})

test('incidents are searched by kind and shelf', async () => {
  const { recordings, user } = open('#/incidents')
  const row = (await screen.findByText('The robot did not get on for 12 s')).closest('tr')!
  expect(within(row).getByText('shelf A1')).toBeTruthy()
  expect(within(row).getByRole('link').getAttribute('href')).toBe(
    `#/runs/run-1?at=${encodeURIComponent(stamp(20))}`,
  )
  await user.selectOptions(screen.getByLabelText('What'), 'Too close')
  await user.selectOptions(screen.getByLabelText('Near'), 'shelf B1')
  await waitFor(() =>
    expect(recordings.search).toHaveBeenLastCalledWith(
      { robotId: 1, kind: 'too_close', shelf: 'shelf_B1' },
      51,
    ),
  )
})

test('more incidents are shown when asked for', async () => {
  const many = Array.from({ length: 80 }, (_, i) => makeIncident(i + 1, i))
  const search = vi.fn(async (_filter, limit: number) => many.slice(0, limit))
  const { user } = open('#/incidents', makeRecordings({ search }))
  await screen.findAllByText('shelf A1')
  // Finding rows by their role takes too long for this many on a busy computer
  const rows = () => document.querySelectorAll('tbody tr')
  expect(rows()).toHaveLength(50)
  await user.click(screen.getByText('Show more'))
  await waitFor(() => expect(rows()).toHaveLength(80))
  expect(screen.queryByText('Show more')).toBeNull()
})

test('incidents of another kind are not shown while the wanted ones are loaded', async () => {
  let answer: (found: typeof incidents) => void = () => undefined
  const search = vi.fn(async ({ kind }) => {
    if (kind === 'stuck') return []
    if (kind === 'too_close') throw new Error('The backend cannot be reached')
    return new Promise<typeof incidents>((resolve) => {
      answer = resolve
    })
  })
  const { user } = open('#/incidents', makeRecordings({ search }))
  const what = await screen.findByLabelText('What')
  await waitFor(() => expect(search).toHaveBeenCalled())
  await act(async () => answer(incidents))
  await screen.findByText('It turned')
  await user.selectOptions(what, 'Too close')
  await screen.findByText('The backend cannot be reached')
  expect(screen.queryByText('It turned')).toBeNull()
  await user.selectOptions(what, 'Stuck')
  await screen.findByText('There is no such incident.')
  await user.selectOptions(what, 'Everything')
  expect(screen.queryByText(/No incident was found/)).toBeNull()
  await screen.findByText('Loading the incidents')
})

test('without incidents the page says so', async () => {
  const { user } = open('#/incidents', makeRecordings({ search: async () => [] }))
  await screen.findByText(/No incident was found in a recorded run yet/)
  await user.selectOptions(screen.getByLabelText('What'), 'Stuck')
  await screen.findByText('There is no such incident.')
})

test('a run is compared with another one of the same kind', async () => {
  const runs = [
    makeRun({ id: 'run-1', status: 'succeeded' }),
    makeRun({ id: 'run-2', status: 'failed', started_at: stamp(3600) }),
    makeRun({ id: 'run-3', status: 'succeeded', kind: 'drive' }),
    makeRun({ id: 'run-4', status: 'running' }),
  ]
  const { user } = open('#/runs/run-1', makeRecordings(), { getRuns: async () => runs })
  const choice = await screen.findByLabelText('Compare with')
  expect(within(choice).getAllByRole('option')).toHaveLength(2)
  const go = screen.getByRole<HTMLButtonElement>('button', { name: 'Compare' })
  expect(go.disabled).toBe(true)
  await user.selectOptions(choice, 'run-2')
  expect(window.location.hash).toBe('#/runs/run-1')
  await user.click(go)
  expect(window.location.hash).toBe('#/compare/run-1/run-2')
})

test('the page says why there is nothing to compare with', async () => {
  const getRuns = () => Promise.reject(new Error('The backend cannot be reached'))
  open('#/runs/run-1', makeRecordings(), { getRuns })
  await screen.findByText('The backend cannot be reached')
})

test('two runs are shown next to each other', async () => {
  const first = makeRecording('run-1', 0, 65)
  const second = makeRecording('run-2', 3600, 125)
  second.inspections[0] = { ...second.inspections[0]!, observed_marker: null, status: 'missing' as const }
  second.inspections.push({ ...first.inspections[0]!, shelf: 'shelf_B1', expected_marker: 4 })
  const find = (id: string) => (id === 'run-1' ? first : second)
  const late = makeRecorded({ lead: 5, length: 20 })
  open(
    '#/compare/run-1/run-2',
    makeRecordings({
      get: async (id) =>
        id === 'run-1' ? recorded.recording : { ...late.recording, started_at: stamp(3595) },
      getIncidents: async (id) => (id === 'run-1' ? incidents : []),
    }),
    { getRun: async (id: string) => find(id).run, getReports: async (id: string) => find(id) },
  )
  const row = async (name: string) =>
    within((await screen.findByRole('rowheader', { name })).closest('tr')!)
      .getAllByRole('cell')
      .map((cell) => cell.textContent)
  expect(await row('Duration')).toEqual(['1 min 05 s', '2 min 05 s'])
  expect(await row('Incidents')).toEqual(['1 stuck, 1 recovery', 'none'])
  const shelves = screen.getByText('Same').closest('table')!
  const cells = within(shelves)
    .getAllByRole('row')
    .slice(1)
    .map((line) => within(line).getAllByRole('cell').map((cell) => cell.textContent))
  expect(cells).toEqual([
    ['shelf A1', '0', '✓ read', '? missing', 'no'],
    ['shelf B1', '4', 'not inspected', '✓ read', 'no'],
  ])
  expect(screen.getByText('Incidents of run A')).toBeTruthy()
  expect(screen.getByText('No incidents of run B')).toBeTruthy()
  // Both begin at the same place, though their recordings do not
  expect(screen.getAllByText('run A')[0]?.textContent).toBe('run A 0.10 m/s')
  expect(screen.getAllByText('run B')[0]?.textContent).toBe('run B 0.05 m/s')
})

test('runs that were not both recorded are compared without measured values', async () => {
  open(
    '#/compare/run-1/run-2',
    makeRecordings({ get: async (id) => (id === 'run-1' ? recorded.recording : null) }),
  )
  await screen.findByText('Two runs compared')
  expect(screen.getByText('not recorded')).toBeTruthy()
  expect(screen.queryByRole('slider')).toBeNull()
})
