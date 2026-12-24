// The panels with the live pictures and the 3D drawing, with a stand-in for the drawing itself

import { readFileSync } from 'node:fs'
import { act, cleanup, render, screen } from '@testing-library/react'
import userEvent from '@testing-library/user-event'
import { StrictMode } from 'react'
import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { DrawnCamera, LiveCamera } from '../src/Camera'
import { Simulation } from '../src/sim/Simulation'
import { warehouse } from './data'

const drawings = vi.hoisted(() => [] as { view: string; isGone: boolean }[])

vi.mock('../src/sim/drawing', () => ({
  Drawing: class {
    view = 'robot'
    isGone = false
    constructor() {
      drawings.push(this)
    }
    dispose = () => {
      this.isGone = true
    }
  },
}))

// Addresses of pictures that were made and not given back
const addresses = new Set<string>()
beforeEach(() => {
  let count = 0
  URL.createObjectURL = () => {
    count += 1
    addresses.add(`blob:${count}`)
    return `blob:${count}`
  }
  URL.revokeObjectURL = (address) => void addresses.delete(address)
})
afterEach(() => {
  cleanup()
  vi.useRealTimers()
  vi.restoreAllMocks()
  drawings.length = 0
  addresses.clear()
})

const simulation = new Simulation(
  warehouse,
  JSON.parse(readFileSync('public/simulation.json', 'utf8')),
)

test('there is one drawing at a time, which goes with the panel', async () => {
  // React starts everything twice in this mode
  const { unmount } = render(<DrawnCamera simulation={simulation} />, { wrapper: StrictMode })
  await vi.waitFor(() => expect(drawings).toHaveLength(1))
  expect(drawings[0]?.isGone).toBe(false)
  unmount()
  expect(drawings[0]?.isGone).toBe(true)
})

test('the chosen view is drawn, also if it was chosen before the drawing was loaded', async () => {
  render(<DrawnCamera simulation={simulation} />)
  // Not a click by a user, during which the drawing would load
  act(() => screen.getByRole('radio', { name: 'Behind the robot' }).click())
  expect(drawings).toHaveLength(0)
  await vi.waitFor(() => expect(drawings[0]?.view).toBe('behind'))
  await userEvent.click(screen.getByRole('radio', { name: "Robot's camera" }))
  expect(drawings[0]?.view).toBe('robot')
})

// The panel with a source that keeps who watches what
function openLive() {
  vi.useFakeTimers()
  const watched: { robotId: number; camera: string; send: () => void }[] = []
  const watch = (robotId: number, camera: string, onPicture: (jpeg: Blob) => void) => {
    const viewer = { robotId, camera, send: () => act(() => onPicture(new Blob(['jpeg']))) }
    watched.push(viewer)
    return () => void watched.splice(watched.indexOf(viewer), 1)
  }
  const { unmount } = render(<LiveCamera robotId={3} watch={watch} />)
  return { watched, unmount }
}

// Shows or hides the whole page
function turn(isHidden: boolean) {
  vi.spyOn(document, 'hidden', 'get').mockReturnValue(isHidden)
  act(() => void document.dispatchEvent(new Event('visibilitychange')))
}

const pictureShown = () => screen.queryByRole('img')?.getAttribute('src')
const pass = (ms: number) => act(() => vi.advanceTimersByTime(ms))

test('the newest picture is shown, and only its address is kept', () => {
  const { watched, unmount } = openLive()
  expect(screen.getByText('Waiting for a picture')).toBeTruthy()
  expect(watched).toMatchObject([{ robotId: 3, camera: 'front' }])
  watched[0]?.send()
  expect(pictureShown()).toBe('blob:1')
  watched[0]?.send()
  expect(pictureShown()).toBe('blob:2')
  expect([...addresses]).toEqual(['blob:2'])
  unmount()
  expect(addresses.size).toBe(0)
  expect(watched).toEqual([])
})

test('an old picture is not taken for what the robot sees now', () => {
  const { watched } = openLive()
  pass(4999)
  expect(screen.getByText('Waiting for a picture')).toBeTruthy()
  pass(1)
  expect(screen.getByText('There is no picture of the front camera.')).toBeTruthy()
  watched[0]?.send()
  pass(3000)
  watched[0]?.send()
  pass(3000)
  expect(pictureShown()).toBe('blob:2')
  pass(2000)
  expect(pictureShown()).toBeUndefined()
  expect(addresses.size).toBe(0)
  expect(screen.getByText('There is no picture of the front camera.')).toBeTruthy()
})

test('the other camera can be chosen', () => {
  const { watched } = openLive()
  watched[0]?.send()
  act(() => screen.getByRole('radio', { name: 'Wrist' }).click())
  expect(watched).toMatchObject([{ camera: 'wrist' }])
  // Not the last picture of the front camera
  expect(pictureShown()).toBeUndefined()
  expect(addresses.size).toBe(0)
  watched[0]?.send()
  expect(screen.getByRole('img', { name: 'Newest picture of the wrist camera' })).toBeTruthy()
})

test('nothing is watched while the page is hidden', () => {
  // As when the page is opened in the background
  turn(true)
  const { watched, unmount } = openLive()
  expect(watched).toEqual([])
  turn(false)
  expect(watched).toHaveLength(1)
  turn(true)
  expect(watched).toEqual([])
  pass(60000)
  turn(false)
  expect(watched).toHaveLength(1)
  expect(screen.getByText('Waiting for a picture')).toBeTruthy()
  watched[0]?.send()
  expect(pictureShown()).toBe('blob:1')
  unmount()
  turn(false)
  expect(watched).toEqual([])
  expect(vi.getTimerCount()).toBe(0)
})
