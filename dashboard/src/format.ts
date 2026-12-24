// Numbers, times and names as the pages show them

import type { IncidentKind, InspectionStatus, Task } from './types'

// shelf_A1 -> shelf A1
export const words = (name: string) => name.replaceAll('_', ' ')

// Made once, since that takes much longer than using it
const CLOCK = new Intl.DateTimeFormat([], { timeStyle: 'medium', hour12: false })

export const time = (stamp: string) => CLOCK.format(new Date(stamp))

export const date = (stamp: string) =>
  new Date(stamp).toLocaleString([], { dateStyle: 'medium', timeStyle: 'short' })

// start and end, or now if it has not ended -> 6 min 05 s
export function duration(start: string, end: string | null, now = Date.now()): string {
  const total = Math.max(0, Math.round(((end ? Date.parse(end) : now) - Date.parse(start)) / 1000))
  const seconds = String(total % 60).padStart(2, '0')
  return total < 60 ? `${total} s` : `${Math.floor(total / 60)} min ${seconds} s`
}

// As toFixed, but without -0.0
export const fixed = (value: number, digits: number) =>
  (Number(value.toFixed(digits)) || 0).toFixed(digits)

export const degrees = (radians: number) => (radians * 180) / Math.PI

export const radians = (degrees: number) => (degrees * Math.PI) / 180

// Sign and words for each status, so that it is never told by the colour alone
export const INSPECTIONS: Record<InspectionStatus, { sign: string; label: string; tone: Tone }> = {
  ok: { sign: '✓', label: 'read', tone: 'good' },
  blurry: { sign: '~', label: 'blurry', tone: 'warning' },
  missing: { sign: '?', label: 'missing', tone: 'critical' },
  wrong_id: { sign: '!', label: 'wrong marker', tone: 'critical' },
  nav_failed: { sign: '×', label: 'not reached', tone: 'serious' },
}

export const INCIDENTS: Record<IncidentKind, string> = {
  position_jump: 'Position jump',
  stuck: 'Stuck',
  recovery: 'Recovery',
  too_close: 'Too close',
  gave_up: 'Drive given up',
  overloaded: 'Computer overloaded',
}

export type Tone = 'good' | 'warning' | 'serious' | 'critical' | 'active' | 'quiet'

// Status of a task or run, or outcome of a delivery -> its colour
export function toneOf(status: string): Tone {
  if (['succeeded', 'delivered'].includes(status)) return 'good'
  if (['running', 'sent', 'cancelling'].includes(status)) return 'active'
  if (['pending', 'waiting', 'cancelled', 'canceled'].includes(status)) return 'quiet'
  return status === 'returned' ? 'warning' : 'critical'
}

export function describeTask({ kind, params }: Pick<Task, 'kind' | 'params'>): string {
  if (kind === 'drive') {
    return `Drive to ${fixed(params.x as number, 1)}, ${fixed(params.y as number, 1)}`
  }
  if (kind === 'move_box') {
    return `Move a ${params.colour as string} box to ${words(params.destination as string)}`
  }
  const shelves = params.shelves as string[]
  const laps = params.laps as number
  const what = shelves.length ? shelves.map(words).join(', ') : 'every shelf'
  return `Inspect ${what}${laps > 1 ? `, ${laps} times` : ''}`
}
