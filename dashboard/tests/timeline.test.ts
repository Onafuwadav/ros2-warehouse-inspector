// Values, places and drawings of a recording over time

import { expect, test } from 'vitest'
import { rangeOf } from '../src/recorded'
import {
  chooseMarks,
  chooseRows,
  clockTime,
  drawLine,
  lastUpTo,
  poseAt,
  valueAt,
} from '../src/timeline'
import { makePose, makeRecorded } from './data'

test('last number up to a limit is found', () => {
  const numbers = [1, 3, 3, 7]
  expect([0, 1, 2, 3, 6, 7, 9].map((limit) => lastUpTo(numbers, limit))).toEqual([
    -1, 0, 0, 2, 2, 3, 3,
  ])
  expect(lastUpTo([], 5)).toBe(-1)
})

test('a value counts until the next one, but not for long', () => {
  const signal = { stamps: [1, 2, 10], values: [0.1, 0.2, 0.3] }
  expect([0.9, 1, 1.9, 4.5, 4.6, 9.9, 12].map((time) => valueAt(signal, time))).toEqual([
    undefined,
    0.1,
    0.1,
    0.2,
    undefined,
    undefined,
    0.3,
  ])
})

// Stamps lose what is below a millisecond when they are read
test('a value counts from the moment that it was measured', () => {
  const signal = { stamps: [1, 2.0009], values: [0.1, 0.2] }
  expect([1.99, 2].map((time) => valueAt(signal, time))).toEqual([0.1, 0.2])
})

test('the robot stands at its first place before that was reported', () => {
  const poses = [makePose(10, 1), makePose(20, 2)]
  const stamps = poses.map(({ stamp }) => Date.parse(stamp))
  const at = (seconds: number) => poseAt(poses, stamps, stamps[0]! + 1000 * (seconds - 10))?.x
  expect([0, 10, 19, 20, 99].map(at)).toEqual([1, 1, 1, 2, 2])
  expect(poseAt([], [], 0)).toBeUndefined()
})

test('a line fills the drawing and breaks where nothing was measured', () => {
  const signal = { stamps: [-1, 0, 1, 2, 9, 10, 11], values: [5, 0, 1, 2, 4, -1, 5] }
  expect(drawLine(signal, 2, { start: 0, end: 10 })).toBe(
    'M0.0 100.0L100.0 50.0L200.0 0.0M900.0 0.0L1000.0 50.0',
  )
})

test('marks are at round times', () => {
  expect(chooseMarks({ start: -10, end: 60 })).toEqual([-10, 0, 10, 20, 30, 40, 50, 60])
  expect(chooseMarks({ start: -10, end: 300 }).map(clockTime)).toEqual([
    '0:00',
    '1:00',
    '2:00',
    '3:00',
    '4:00',
    '5:00',
  ])
  // Never more than 8
  expect(chooseMarks({ start: 0, end: 80 })).toEqual([0, 15, 30, 45, 60, 75])
  // Longer than any step is meant for
  expect(chooseMarks({ start: 1, end: 36_000 })).toHaveLength(10)
})

test('incidents at the same time go into different rows', () => {
  const parts = [
    { start: 0, end: 100 },
    { start: 5, end: 10 },
    { start: 10, end: 10 },
    { start: 11, end: 20 },
    { start: 100, end: 110 },
  ]
  expect(chooseRows(parts, 3)).toEqual([0, 1, 1, 2, 0])
  expect(chooseRows([], 3)).toEqual([])
})

test('times count from the start of the run', () => {
  expect([0, 65.9, 600, -0.4, -7].map(clockTime)).toEqual(['0:00', '1:05', '10:00', '0:00', '-0:07'])
})

test('two runs are shown from the first moment to the last', () => {
  const [short, long] = [makeRecorded({ lead: 10, length: 20 }), makeRecorded({ lead: 2, length: 50 })]
  expect(rangeOf([short])).toEqual({ start: -10, end: 10 })
  expect(rangeOf([short, long])).toEqual({ start: -10, end: 48 })
})
