// The panel with the 3D drawing, with a stand-in for the drawing itself

import { readFileSync } from 'node:fs'
import { act, cleanup, render, screen } from '@testing-library/react'
import userEvent from '@testing-library/user-event'
import { StrictMode } from 'react'
import { afterEach, expect, test, vi } from 'vitest'
import { DrawnCamera } from '../src/Camera'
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

afterEach(() => {
  cleanup()
  drawings.length = 0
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
