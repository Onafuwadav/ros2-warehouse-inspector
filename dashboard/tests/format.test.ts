// Numbers and names as shown

import { expect, test } from 'vitest'
import { degrees, describeTask, duration, fixed, radians, toneOf } from '../src/format'
import { stamp } from './data'

test.each([
  [0, '0 s'],
  [59.4, '59 s'],
  [59.6, '1 min 00 s'],
  [365, '6 min 05 s'],
  // The clocks of the robot and the browser may differ
  [-3, '0 s'],
])('%d s is shown as %s', (seconds, text) => {
  expect(duration(stamp(0), stamp(seconds))).toBe(text)
})

test('run that goes on lasts until now', () => {
  expect(duration(stamp(0), null, Date.parse(stamp(10)))).toBe('10 s')
})

test('tasks are described in words', () => {
  expect(describeTask({ kind: 'drive', params: { x: 1.25, y: -2, yaw: 0 } })).toBe(
    'Drive to 1.3, -2.0',
  )
  expect(describeTask({ kind: 'inspect', params: { shelves: [], laps: 1 } })).toBe(
    'Inspect every shelf',
  )
  expect(
    describeTask({ kind: 'inspect', params: { shelves: ['shelf_A1', 'shelf_B2'], laps: 3 } }),
  ).toBe('Inspect shelf A1, shelf B2, 3 times')
  expect(
    describeTask({
      kind: 'move_box',
      params: { colour: 'red', sources: [], destination: 'loading_bay' },
    }),
  ).toBe('Move a red box to loading bay')
})

test('angles and colours', () => {
  expect(degrees(-Math.PI / 2)).toBe(-90)
  expect(radians(degrees(1.234))).toBeCloseTo(1.234, 12)
  expect([fixed(-0.02, 1), fixed(-0.06, 1)]).toEqual(['0.0', '-0.1'])
  const statuses = ['succeeded', 'sent', 'waiting', 'pending', 'returned', 'lost', 'dock_failed']
  expect(statuses.map(toneOf)).toEqual([
    'good',
    'active',
    'quiet',
    'quiet',
    'warning',
    'critical',
    'critical',
  ])
})
