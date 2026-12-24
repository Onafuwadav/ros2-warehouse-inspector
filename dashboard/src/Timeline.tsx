// What was measured during one run, or during two next to each other, and the moment looked at

// Times count from the start of a run (s), and are negative for what was recorded before it

import { type KeyboardEvent, memo, type PointerEvent, useMemo } from 'react'
import { fixed, INCIDENTS } from './format'
import { leadOf, type Recorded, rangeOf, timeOf } from './recorded'
import {
  chooseMarks,
  chooseRows,
  clamp,
  clockTime,
  DRAWING,
  drawLine,
  type Range,
  valueAt,
} from './timeline'
import type { Signal, SignalName } from './types'

interface Plot {
  title: string
  signal: SignalName
  // Only drawn for a single run, behind the signal
  behind?: { signal: SignalName; label: string }
  label?: string
  unit: string
  digits: number
  // Shown value of one as it was measured
  factor: number
  // Measured value at the top, null for the highest one there is
  highest: number | null
}

const PLOTS: Plot[] = [
  {
    title: 'Speed',
    signal: 'speed',
    label: 'driven',
    behind: { signal: 'asked_speed', label: 'asked for' },
    unit: ' m/s',
    digits: 2,
    factor: 1,
    highest: 0.3,
  },
  {
    title: 'Room around the robot',
    signal: 'room',
    unit: ' cm',
    digits: 0,
    factor: 100,
    highest: 1,
  },
  {
    title: 'Sharpness of the camera picture',
    signal: 'focus',
    unit: '',
    digits: 0,
    factor: 1,
    highest: null,
  },
  {
    title: 'Load of the computer',
    signal: 'load',
    unit: ' %',
    digits: 0,
    factor: 1,
    highest: 100,
  },
]

// Height of a row of incidents, and the least part of the whole width that one takes on a phone
const ROW_REM = 1.4
const LEAST_SHARE = 0.03
// One that takes less of it has no room for its name
const NAMED_SHARE = 0.06

// How far each key moves the moment (s)
const KEYS: Record<string, number> = {
  ArrowLeft: -0.5,
  ArrowDown: -0.5,
  ArrowRight: 0.5,
  ArrowUp: 0.5,
  PageDown: -10,
  PageUp: 10,
  Home: Number.NEGATIVE_INFINITY,
  End: Number.POSITIVE_INFINITY,
}

const placeIn = ({ start, end }: Range, time: number) => `${(100 * (time - start)) / (end - start)}%`

interface Props {
  runs: Recorded[]
  time: number
  onTime: (time: number) => void
}

export function Timeline({ runs, time: wanted, onTime }: Props) {
  const range = useMemo(() => rangeOf(runs), [runs])
  const { start, end } = range
  const time = clamp(range, wanted)
  const pick = (event: PointerEvent<HTMLDivElement>) => {
    const { left, width } = event.currentTarget.getBoundingClientRect()
    onTime(clamp(range, start + ((event.clientX - left) / width) * (end - start)))
  }
  const move = (event: KeyboardEvent) => {
    const by = KEYS[event.key]
    if (by === undefined || event.ctrlKey || event.metaKey || event.altKey) return
    event.preventDefault()
    onTime(clamp(range, time + by))
  }
  return (
    <div className="timeline">
      <input
        type="range"
        aria-label="Time in the run"
        aria-valuetext={clockTime(time)}
        min={start}
        max={end}
        // Any moment, since with steps the end could not be reached
        step="any"
        value={time}
        onKeyDown={move}
        onChange={(e) => onTime(Number(e.target.value))}
      />
      {runs.map((run, i) => (
        <Strip
          key={i}
          run={run}
          look={i === 0 ? 'first' : 'second'}
          range={range}
          onTime={onTime}
        />
      ))}
      <div
        className="plots"
        onPointerDown={(event) => {
          event.currentTarget.setPointerCapture(event.pointerId)
          pick(event)
        }}
        onPointerMove={(event) => event.buttons > 0 && pick(event)}
      >
        {PLOTS.map((plot) => (
          <PlotFigure key={plot.signal} plot={plot} runs={runs} range={range} time={time} />
        ))}
      </div>
      <div className="marks" aria-hidden="true">
        {chooseMarks(range).map((mark) => (
          <span key={mark} style={{ left: placeIn(range, mark) }}>
            {clockTime(mark)}
          </span>
        ))}
      </div>
    </div>
  )
}

interface StripProps {
  run: Recorded
  look: string
  range: Range
  onTime: (time: number) => void
}

// The incidents of a run, each as long as it took
function Strip({ run, look, range, onTime }: StripProps) {
  const isEmpty = run.incidents.length === 0
  const owner = run.name && (
    <span className={`owner ${look}`}>
      {isEmpty ? 'No incidents' : 'Incidents'} of {run.name}
    </span>
  )
  if (isEmpty) return owner
  const parts = run.incidents.map(({ started_at, ended_at }) => ({
    start: timeOf(run, started_at),
    end: timeOf(run, ended_at),
  }))
  const length = range.end - range.start
  const rows = chooseRows(parts, LEAST_SHARE * length)
  const strip = (
    <div
      className="strip"
      role="group"
      aria-label={`Incidents${run.name ? ` of ${run.name}` : ''}`}
      style={{ height: `${ROW_REM * (Math.max(...rows) + 1)}rem` }}
    >
      {run.incidents.map(({ number, kind }, i) => {
        const { start, end } = parts[i]!
        const label = `${INCIDENTS[kind]} at ${clockTime(start)}`
        return (
          <button
            key={number}
            type="button"
            title={label}
            aria-label={label}
            style={{
              left: placeIn(range, start),
              top: `${ROW_REM * rows[i]!}rem`,
              width: `${(100 * (end - start)) / length}%`,
            }}
            onClick={() => onTime(start)}
          >
            {end - start >= NAMED_SHARE * length && INCIDENTS[kind]}
          </button>
        )
      })}
    </div>
  )
  return (
    <>
      {owner}
      {strip}
    </>
  )
}

interface PlotFigureProps {
  plot: Plot
  runs: Recorded[]
  range: Range
  time: number
}

function PlotFigure({ plot, runs, range, time }: PlotFigureProps) {
  const lines = runs.flatMap((run, i) => {
    const { signals } = run.recording
    const own = { run, signal: signals[plot.signal], look: i === 0 ? 'first' : 'second' }
    const label = run.name ?? plot.label
    if (runs.length > 1 || !plot.behind) return [{ ...own, label }]
    const behind = { run, signal: signals[plot.behind.signal], look: 'behind' }
    return [{ ...behind, label: plot.behind.label }, { ...own, label }]
  })
  const drawn = lines.flatMap(({ signal, ...line }) =>
    signal && signal.stamps.length > 0 ? [{ ...line, signal }] : [],
  )
  if (drawn.length === 0) return null
  const highest =
    plot.highest ??
    drawn.reduce((most, { signal }) => signal.values.reduce((a, b) => Math.max(a, b), most), 1)
  const cursor = ((time - range.start) / (range.end - range.start)) * DRAWING.width
  const show = (value: number) => `${fixed(value * plot.factor, plot.digits)}${plot.unit}`
  return (
    <figure>
      <figcaption>
        <span>{plot.title}</span>
        {drawn.map(({ run, signal, look, label }) => {
          const value = valueAt(signal, time + leadOf(run))
          return (
            <span key={look} className={look}>
              {label && `${label} `}
              <b>{value === undefined ? 'not measured' : show(value)}</b>
            </span>
          )
        })}
        <span className="highest">to {show(highest)}</span>
      </figcaption>
      <svg viewBox={`0 0 ${DRAWING.width} ${DRAWING.height}`} preserveAspectRatio="none">
        <title>{plot.title}</title>
        {drawn.map(({ run, signal, look }) => (
          <Line
            key={look}
            look={look}
            signal={signal}
            lead={leadOf(run)}
            range={range}
            highest={highest}
          />
        ))}
        <line className="cursor" x1={cursor} x2={cursor} y2={DRAWING.height} />
      </svg>
    </figure>
  )
}

interface LineProps {
  look: string
  signal: Signal
  lead: number
  range: Range
  highest: number
}

// Thousands of points, which stay the same while the cursor moves
const Line = memo(({ look, signal, lead, range, highest }: LineProps) => {
  const shown = { start: range.start + lead, end: range.end + lead }
  return <path className={look} d={drawLine(signal, highest, shown)} />
})
