// Small pieces that more than one page uses

import { memo, type ReactNode, useCallback, useEffect, useRef, useState } from 'react'
import { INSPECTIONS, type Tone, time, toneOf, words } from './format'
import type { Delivery, Inspection, InspectionStatus, RobotEvent } from './types'

export const Pill = ({ tone, children }: { tone: Tone; children: ReactNode }) => (
  <span className={`pill ${tone}`}>{children}</span>
)

export const StatusPill = ({ status }: { status: string }) => (
  <Pill tone={toneOf(status)}>{words(status)}</Pill>
)

export const InspectionPill = ({ status }: { status: InspectionStatus }) => {
  const { sign, label, tone } = INSPECTIONS[status]
  return (
    <Pill tone={tone}>
      {sign} {label}
    </Pill>
  )
}

// Shows nothing if there is no problem
export const Problem = ({ children, onRetry }: { children: ReactNode; onRetry?: () => void }) =>
  children ? (
    <div className="problem" role="alert">
      <p>{children}</p>
      {onRetry && (
        <button type="button" onClick={onRetry}>
          Try again
        </button>
      )}
    </div>
  ) : null

// Wait before saying that the backend may be starting up (ms)
const SLOW_MS = 3000

// Shown while the first answer is awaited, since a free host stops the backend when nobody uses it
export function SlowStart() {
  const [isSlow, setSlow] = useState(false)
  useEffect(() => {
    const timer = setTimeout(() => setSlow(true), SLOW_MS)
    return () => clearTimeout(timer)
  }, [])
  if (!isSlow) return null
  return (
    <p className="quiet" role="status">
      The backend may be starting up, which takes about a minute
    </p>
  )
}

export const Legend = () => (
  <ul className="legend">
    {Object.values(INSPECTIONS).map(({ sign, label, tone }) => (
      <li key={label}>
        <span className={`sign ${tone}`}>{sign}</span> {label}
      </li>
    ))}
  </ul>
)

// What changes on its own is loaded again this often (ms)
const REFRESH_MS = 10000

interface Loading<Value> {
  // Whether what was loaded may still change, by default it does not
  changes?: (value: Value) => boolean
  // Show the last value while deps have changed and the next one is loaded
  keeps?: boolean
}

// Function that loads something, and what it depends on
// -> what it loaded, why it could not, and a function to try again
export function useLoaded<Value>(
  load: () => Promise<Value>,
  deps: unknown[],
  { changes, keeps = false }: Loading<Value> = {},
) {
  const [state, setState] = useState<{ value?: Value; error?: string }>({})
  const [tries, setTries] = useState(0)
  // Whether what was loaded last may change
  const mayChange = useRef(false)
  useEffect(() => {
    mayChange.current = false
    if (!keeps) setState({})
  }, deps)
  useEffect(() => {
    let isCurrent = true
    let timer: ReturnType<typeof setTimeout> | undefined
    const run = async () => {
      let next: { value?: Value; error?: string }
      try {
        next = { value: await load(), error: undefined }
      } catch (e) {
        next = { error: (e as Error).message }
      }
      if (!isCurrent) return
      setState((last) => ({ ...last, ...next }))
      if (next.value !== undefined) mayChange.current = changes?.(next.value) ?? false
      if (mayChange.current) timer = setTimeout(run, REFRESH_MS)
    }
    void run()
    return () => {
      isCurrent = false
      clearTimeout(timer)
    }
  }, [...deps, tries])
  const retry = useCallback(() => setTries((count) => count + 1), [])
  return { ...state, retry }
}

interface InspectionsProps {
  inspections: Inspection[]
  // Leaves out the measurements, and puts the newest first
  isShort?: boolean
}

export const Inspections = memo(({ inspections, isShort = false }: InspectionsProps) => (
  <table>
    <thead>
      <tr>
        <th>Time</th>
        <th>Shelf</th>
        <th>Marker</th>
        <th>Result</th>
        {!isShort && (
          <>
            <th className="number">Focus score</th>
            <th className="number">Position error</th>
          </>
        )}
      </tr>
    </thead>
    <tbody>
      {(isShort ? inspections.toReversed() : inspections).map((i) => (
        <tr key={i.stamp + i.expected_marker}>
          <td>{time(i.stamp)}</td>
          <td>{words(i.shelf)}</td>
          <td>{i.expected_marker}</td>
          <td>
            <InspectionPill status={i.status} />
          </td>
          {!isShort && (
            <>
              <td className="number">
                {i.observed_marker === null || i.focus_score === null
                  ? ''
                  : Math.round(i.focus_score)}
              </td>
              <td className="number">
                {i.marker_error_m === null ? '' : `${(100 * i.marker_error_m).toFixed(1)} cm`}
              </td>
            </>
          )}
        </tr>
      ))}
    </tbody>
  </table>
))

export const Deliveries = memo(({ deliveries }: { deliveries: Delivery[] }) => (
  <table>
    <thead>
      <tr>
        <th>Box</th>
        <th>From</th>
        <th>To</th>
        <th>Outcome</th>
        <th className="number">Grasps</th>
        <th>Message</th>
      </tr>
    </thead>
    <tbody>
      {deliveries.map((d) => (
        <tr key={d.stamp}>
          <td>{d.colour}</td>
          <td>{d.source ? words(d.source) : ''}</td>
          <td>{words(d.destination)}</td>
          <td>
            <StatusPill status={d.outcome} />
          </td>
          <td className="number">{d.pick_attempts}</td>
          <td>{d.message}</td>
        </tr>
      ))}
    </tbody>
  </table>
))

// Newest first
export const Events = memo(({ events }: { events: RobotEvent[] }) => (
  <ol className="events">
    {events.toReversed().map((event, i) => (
      <li key={events.length - i} className={event.level}>
        <time>{time(event.stamp)}</time>
        <span>
          <b>{words(event.code).toLowerCase()}</b> {words(event.message)}
        </span>
      </li>
    ))}
  </ol>
))
