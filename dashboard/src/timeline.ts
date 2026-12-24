// Values, places and pictures of a recording at one moment, and how they are drawn over time

import type { Pose, Signal } from './types'

// A value older than this says nothing about the moment (s)
const OLDEST_S = 2.5
// Stamps are read as whole milliseconds, so a moment can be just before the value that began it (s)
const ROUNDING_S = 0.002
// Most marks below the time axis
const MOST_MARKS = 8
const MARK_STEPS_S = [5, 10, 15, 30, 60, 120, 300, 600, 1800, 3600]

// numbers in rising order -> index of the last one up to the limit, -1 if there is none
export function lastUpTo(numbers: number[], limit: number): number {
  let [low, high] = [0, numbers.length]
  while (low < high) {
    const middle = (low + high) >> 1
    if (numbers[middle]! <= limit) low = middle + 1
    else high = middle
  }
  return low - 1
}

// stamps in rising order and a time (s) -> index of the last one at that time, -1 if there is none
export const lastAt = (stamps: number[], time: number) => lastUpTo(stamps, time + ROUNDING_S)

// time (s) -> value measured last, undefined if that is too long ago
export function valueAt({ stamps, values }: Signal, time: number): number | undefined {
  const index = lastAt(stamps, time)
  return index >= 0 && time - stamps[index]! <= OLDEST_S ? values[index] : undefined
}

// Positions in rising order, and a moment (ms since 1970) -> where the robot was
// Before the first one the robot stood there already
export function poseAt(poses: Pose[], stamps: number[], moment: number): Pose | undefined {
  return poses[Math.max(0, lastUpTo(stamps, moment))]
}

// Part of a run that is shown, from left to right (s)
export interface Range {
  start: number
  end: number
}

// time (s) -> the same, or the nearest one that is shown
export const clamp = ({ start, end }: Range, time: number) => Math.min(Math.max(time, start), end)

// The drawing is this large, whatever its size on the screen
export const DRAWING = { width: 1000, height: 100 }

// signal, value at the top, and what of its own time is shown -> line for an SVG path
// It is broken where nothing was measured for a while, and driving back goes up like driving on
export function drawLine({ stamps, values }: Signal, highest: number, { start, end }: Range) {
  let last = Number.NEGATIVE_INFINITY
  const parts: string[] = []
  for (const [i, stamp] of stamps.entries()) {
    if (stamp < start || stamp > end) continue
    const x = ((stamp - start) / (end - start)) * DRAWING.width
    const height = Math.min(Math.abs(values[i]!) / highest, 1)
    parts.push(
      `${stamp - last > OLDEST_S ? 'M' : 'L'}${x.toFixed(1)} ${((1 - height) * DRAWING.height).toFixed(1)}`,
    )
    last = stamp
  }
  return parts.join('')
}

// -> round times for the marks below it (s)
export function chooseMarks({ start, end }: Range): number[] {
  const step =
    MARK_STEPS_S.find((choice) => (end - start) / choice < MOST_MARKS) ?? MARK_STEPS_S.at(-1)!
  const marks: number[] = []
  for (let mark = Math.ceil(start / step) * step; mark <= end; mark += step) marks.push(mark)
  return marks
}

// seconds -> 1:05, or -0:07 before the run began
export function clockTime(seconds: number): string {
  const whole = Math.floor(Math.abs(seconds))
  const text = `${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, '0')}`
  return seconds < 0 && whole > 0 ? `-${text}` : text
}

// parts of a run (s) -> the row that each goes into, so that none covers another
// Each takes at least gap, which leaves room for a short one
export function chooseRows(parts: Range[], gap: number): number[] {
  const ends: number[] = []
  return parts.map(({ start, end }) => {
    const free = ends.findIndex((last) => last <= start)
    const row = free < 0 ? ends.length : free
    ends[row] = Math.max(end, start + gap)
    return row
  })
}
