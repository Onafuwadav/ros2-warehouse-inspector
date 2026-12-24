// Clock of a replay or simulation

import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { Clock } from '../src/clock'

beforeEach(() => vi.useFakeTimers())
afterEach(() => vi.useRealTimers())

test('time moves on at its speed until it pauses, and only while it runs', () => {
  const clock = new Clock(4)
  const onTick = vi.fn()
  vi.advanceTimersByTime(1000)
  expect(clock.read().time).toBe(0)
  const stop = clock.run(onTick)
  vi.advanceTimersByTime(1000)
  expect(clock.read().time).toBeCloseTo(4)
  clock.change({ speed: 1 })
  vi.advanceTimersByTime(1000)
  expect(clock.read().time).toBeCloseTo(5)
  clock.change({ isPlaying: false })
  const count = onTick.mock.calls.length
  vi.advanceTimersByTime(1000)
  expect(clock.read().time).toBeCloseTo(5)
  expect(onTick).toHaveBeenCalledTimes(count)
  clock.change({ isPlaying: true })
  // The pause itself is not caught up
  vi.advanceTimersByTime(100)
  expect(clock.read().time).toBeCloseTo(5.1)
  stop()
  vi.advanceTimersByTime(1000)
  expect(clock.read().time).toBeCloseTo(5.1)
})

test('it stops at its end, and tells of every change until nobody watches', () => {
  const clock = new Clock(1, 2)
  const onChange = vi.fn()
  const unwatch = clock.watch(onChange)
  const stop = clock.run(() => undefined)
  vi.advanceTimersByTime(3000)
  expect(clock.read()).toEqual({ isPlaying: false, speed: 1, time: 2 })
  expect(onChange).toHaveBeenCalled()
  unwatch()
  onChange.mockClear()
  clock.change({ time: 1 })
  expect(onChange).not.toHaveBeenCalled()
  expect(clock.read()).toEqual({ isPlaying: false, speed: 1, time: 1 })
  stop()
})

test('a page that was not called for long goes on where it was', () => {
  const clock = new Clock(1)
  const now = vi.spyOn(performance, 'now').mockReturnValue(0)
  const stop = clock.run(() => undefined)
  now.mockReturnValue(60000)
  vi.advanceTimersByTime(50)
  expect(clock.read().time).toBeCloseTo(0.25)
  stop()
  now.mockRestore()
})
