// Two runs next to each other: how they went, where they drove and what they found

import { useMemo, useState } from 'react'
import { date, duration, INCIDENTS, words } from '../format'
import { thin } from '../geometry'
import { InspectionPill, Problem, StatusPill, useLoaded } from '../parts'
import { type LoadedRun, loadRun, type Recorded } from '../recorded'
import { Timeline } from '../Timeline'
import type { Inspection, Source, Warehouse } from '../types'
import { WarehouseMap } from '../WarehouseMap'

interface Props {
  source: Source
  warehouse: Warehouse
  // Runs to compare, the first one is the one that others are held against
  runIds: [string, string]
}

const NAMES = ['A', 'B'] as const

export function ComparePage({ source, warehouse, runIds: [first, second] }: Props) {
  const { value, error, retry } = useLoaded(
    () => Promise.all([loadRun(source, first), loadRun(source, second)]),
    [source, first, second],
  )
  const [time, setTime] = useState(0)
  const paths = useMemo(() => value?.map(({ reports }) => thin(reports.poses)), [value])
  const recorded = useMemo(
    () =>
      value?.flatMap((run, i): Recorded[] =>
        run.recorded ? [{ ...run.recorded, name: `run ${NAMES[i]}` }] : [],
      ) ?? [],
    [value],
  )
  if (error) return <Problem onRetry={retry}>{error}</Problem>
  if (!value) return <p className="quiet">Loading the runs</p>
  return (
    <div className="run">
      <section className="panel compared">
        <h2>Two runs compared</h2>
        <Figures runs={value} />
        <WarehouseMap warehouse={warehouse} path={paths?.[0]} otherPath={paths?.[1]} />
      </section>
      {recorded.length === 2 && (
        <section className="panel">
          <h2>What was measured</h2>
          <Timeline runs={recorded} time={time} onTime={setTime} />
        </section>
      )}
      <Shelves runs={value} />
    </div>
  )
}

// One line for each thing that can be compared, with the values of both runs
function Figures({ runs }: { runs: LoadedRun[] }) {
  const lines: [string, (run: LoadedRun) => React.ReactNode][] = [
    ['Run', ({ run }) => <a href={`#/runs/${run.id}`}>{`${words(run.kind)}, ${date(run.started_at)}`}</a>],
    ['Result', ({ run }) => <StatusPill status={run.status} />],
    ['Duration', ({ run }) => (run.ended_at ? duration(run.started_at, run.ended_at) : '')],
    ['Driven', ({ run }) => `${run.distance_m.toFixed(1)} m`],
  ]
  if (runs.some(({ run }) => run.kind === 'inspect')) {
    lines.push(['Markers read', ({ run }) => `${run.markers_read} of ${run.markers_total}`])
  }
  if (runs.some(({ recorded }) => recorded)) {
    lines.push(['Incidents', ({ recorded }) => (recorded ? countIncidents(recorded) : 'not recorded')])
  }
  return (
    <table>
      <thead>
        <tr>
          <th />
          {NAMES.map((name, i) => (
            <th key={name}>
              <span className={i === 0 ? 'first' : 'second'}>Run {name}</span>
            </th>
          ))}
        </tr>
      </thead>
      <tbody>
        {lines.map(([name, show]) => (
          <tr key={name}>
            <th scope="row">{name}</th>
            {runs.map((run, i) => (
              <td key={NAMES[i]}>{show(run)}</td>
            ))}
          </tr>
        ))}
      </tbody>
    </table>
  )
}

// -> such as "2 stuck, 1 recovery"
function countIncidents({ incidents }: Recorded): string {
  const counts = new Map<string, number>()
  for (const { kind } of incidents) counts.set(kind, (counts.get(kind) ?? 0) + 1)
  const parts = [...counts].map(
    ([kind, count]) => `${count} ${INCIDENTS[kind as keyof typeof INCIDENTS].toLowerCase()}`,
  )
  return parts.join(', ') || 'none'
}

// What each run found at each marker, if they inspected any
function Shelves({ runs }: { runs: LoadedRun[] }) {
  // The last inspection of each marker counts
  const found = runs.map(
    ({ reports }) => new Map(reports.inspections.map((one) => [one.expected_marker, one])),
  )
  const markers = new Map<number, Inspection>(found.flatMap((inspections) => [...inspections]))
  if (markers.size === 0) return null
  const sorted = [...markers.values()].sort((a, b) => a.expected_marker - b.expected_marker)
  return (
    <section className="panel">
      <h2>Shelves</h2>
      <table>
        <thead>
          <tr>
            <th>Shelf</th>
            <th>Marker</th>
            <th>Run A</th>
            <th>Run B</th>
            <th>Same</th>
          </tr>
        </thead>
        <tbody>
          {sorted.map(({ shelf, expected_marker: marker }) => {
            const [a, b] = found.map((inspections) => inspections.get(marker)?.status)
            return (
              <tr key={marker}>
                <td>{words(shelf)}</td>
                <td>{marker}</td>
                {[a, b].map((status, i) => (
                  <td key={NAMES[i]}>
                    {status ? <InspectionPill status={status} /> : 'not inspected'}
                  </td>
                ))}
                <td>{a === b ? 'yes' : <b>no</b>}</td>
              </tr>
            )
          })}
        </tbody>
      </table>
    </section>
  )
}
