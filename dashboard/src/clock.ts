// Time of a replay or simulation, which can pause, go faster and jump

import { useSyncExternalStore } from 'react'

// How often a clock moves on while somebody watches (ms)
const TICK_MS = 50
// A browser tab in the background is called less often, and must not catch up all at once (ms)
const LONGEST_TICK_MS = 250

interface State {
  isPlaying: boolean
  // Times as fast as the robot
  speed: number
  // Since the start, as the robot saw it (s)
  time: number
}

export class Clock {
  private state: State
  private watchers = new Set<() => void>()

  // length in seconds, null for something without an end
  constructor(
    speed: number,
    readonly length: number | null = null,
  ) {
    this.state = { isPlaying: true, speed, time: 0 }
  }

  read = () => this.state

  // Calls back after each change, until the returned function is called
  watch = (onChange: () => void) => {
    this.watchers.add(onChange)
    return () => {
      this.watchers.delete(onChange)
    }
  }

  // It stops by itself at the end
  change(part: Partial<State>) {
    const next = { ...this.state, ...part }
    if (this.length !== null && next.time >= this.length) {
      next.time = this.length
      next.isPlaying = false
    }
    this.state = next
    for (const watcher of this.watchers) watcher()
  }

  // Moves on for as long as it plays, and calls back each time, until the returned function is called
  run(onTick: () => void): () => void {
    let last = performance.now()
    const timer = setInterval(() => {
      const now = performance.now()
      const elapsed = Math.min(now - last, LONGEST_TICK_MS)
      last = now
      const { isPlaying, speed, time } = this.state
      if (!isPlaying) return
      this.change({ time: time + (speed * elapsed) / 1000 })
      onTick()
    }, TICK_MS)
    return () => clearInterval(timer)
  }
}

export const useClock = (clock: Clock) => useSyncExternalStore(clock.watch, clock.read)
