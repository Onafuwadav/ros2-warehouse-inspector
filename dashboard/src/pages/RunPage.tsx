// One run: how it went, where the robot drove and what it found

import { useMemo, useState } from 'react'
import { date, duration, INCIDENTS, words } from '../format'
import { thin } from '../geometry'
import {
  Deliveries,
  Events,
  Inspections,
  Legend,
  Problem,
  StatusPill,
  useLoaded,
} from '../parts'
import { RecordedPicture } from '../RecordedPicture'
import { leadOf, loadRun, type Recorded, rangeOf, timeOf } from '../recorded'
import { Timeline } from '../Timeline'
import { clamp, clockTime, poseAt } from '../timeline'
import type { CameraName, Place, Reports, RunSummary, Source, Warehouse } from '../types'
import { WarehouseMap } from '../WarehouseMap'

interface Props {
  source: Source
  warehouse: Warehouse
  runId: string
  // Moment to look at first, a stamp, if the run was recorded
  at?: string
  // Address of the page that replays it, if there is a video of it
  replay?: string
}

export function RunPage({ source, warehouse, runId, at, replay }: Props) {
  const { value, error, retry } = useLoaded(() => loadRun(source, runId), [source, runId], {
    changes: ({ run }) => run.status === 'running',
  })
  const path = useMemo(() => thin(value?.reports.poses ?? []), [value])
  const problem = <Problem onRetry={retry}>{error}</Problem>
  if (!value) return error ? problem : <p className="quiet">Loading the run</p>
  const { run, reports, recorded } = value
  return (
    <div className="run">
      {problem}
      <section className="panel">
        <h2>
          {words(run.kind)}, {date(run.started_at)}
        </h2>
        <dl className="figures">
          <div>
            <dt>Result</dt>
            <dd>
              <StatusPill status={run.status} />
            </dd>
          </div>
          {run.ended_at && (
            <div>
              <dt>Duration</dt>
              <dd>{duration(run.started_at, run.ended_at)}</dd>
            </div>
          )}
          <div>
            <dt>Driven</dt>
            <dd>{run.distance_m.toFixed(1)} m</dd>
          </div>
          {run.kind === 'inspect' && (
            <div>
              <dt>Markers read</dt>
              <dd>
                {run.markers_read} of {run.markers_total}
              </dd>
            </div>
          )}
        </dl>
        {run.status === 'running' && (
          <p>
            The robot is still on this run, <a href="#/">watch it live</a>.
          </p>
        )}
        {replay && (
          <p>
            <a href={replay}>Watch it again</a> with the pictures of the robot's cameras.
          </p>
        )}
        {run.status !== 'running' && <CompareWith source={source} run={run} />}
        {recorded && source.recordings ? (
          <RecordedRun
            recordings={source.recordings}
            warehouse={warehouse}
            runId={run.id}
            recorded={recorded}
            reports={reports}
            path={path}
            at={at}
          />
        ) : (
          <WarehouseMap
            warehouse={warehouse}
            robot={reports.poses.at(-1)}
            path={path}
            inspections={reports.inspections}
          />
        )}
        {reports.inspections.length > 0 && <Legend />}
      </section>
      {reports.inspections.length > 0 && (
        <section className="panel">
          <h2>Shelves</h2>
          <Inspections inspections={reports.inspections} />
        </section>
      )}
      {reports.deliveries.length > 0 && (
        <section className="panel">
          <h2>Delivery</h2>
          <Deliveries deliveries={reports.deliveries} />
        </section>
      )}
      {reports.events.length > 0 && (
        <section className="panel">
          <h2>Events</h2>
          <Events events={reports.events} />
        </section>
      )}
    </div>
  )
}

// Runs to choose from
const MOST_RUNS = 50

// Goes to the page that compares this run with another one of the same kind
function CompareWith({ source, run }: { source: Source; run: RunSummary }) {
  const [other, setOther] = useState('')
  const { value: runs, error, retry } = useLoaded(
    () => source.getRuns(run.robot_id, MOST_RUNS),
    [source, run.robot_id],
  )
  const others = runs?.filter(
    ({ id, kind, status }) => id !== run.id && kind === run.kind && status !== 'running',
  )
  if (error) return <Problem onRetry={retry}>{error}</Problem>
  if (!others?.length) return null
  // Not as soon as one is chosen, since arrow keys choose one after the other
  return (
    <form
      className="compare"
      onSubmit={(e) => {
        e.preventDefault()
        window.location.hash = `#/compare/${run.id}/${other}`
      }}
    >
      <label>
        Compare with
        <select value={other} onChange={(e) => setOther(e.target.value)}>
          <option value="">Choose another run</option>
          {others.map(({ id, started_at, status }) => (
            <option key={id} value={id}>
              {date(started_at)}, {words(status)}
            </option>
          ))}
        </select>
      </label>
      <button type="submit" disabled={!other}>
        Compare
      </button>
    </form>
  )
}

interface RecordedRunProps {
  recordings: NonNullable<Source['recordings']>
  warehouse: Warehouse
  runId: string
  recorded: Recorded
  reports: Reports
  path: Place[]
  at?: string
}

// Map, camera picture and measured values of the same moment, which can be chosen
function RecordedRun({
  recordings,
  warehouse,
  runId,
  recorded,
  reports,
  path,
  at,
}: RecordedRunProps) {
  const { recording, incidents, began } = recorded
  const [time, setTime] = useState(() => {
    const first = at || incidents[0]?.started_at
    const wanted = first ? timeOf(recorded, first) : 0
    return Number.isFinite(wanted) ? clamp(rangeOf([recorded]), wanted) : 0
  })
  const runs = useMemo(() => [recorded], [recorded])
  const stamps = useMemo(() => reports.poses.map(({ stamp }) => Date.parse(stamp)), [reports])
  const cameras = Object.entries(recording.pictures) as [CameraName, number[]][]
  return (
    <>
      <div className="moment">
        <WarehouseMap
          warehouse={warehouse}
          robot={poseAt(reports.poses, stamps, began + 1000 * time)}
          path={path}
          inspections={reports.inspections}
          incidents={incidents}
        />
        <div className="camera">
          {cameras.map(([camera, taken]) => (
            <RecordedPicture
              key={camera}
              recordings={recordings}
              runId={runId}
              camera={camera}
              stamps={taken}
              time={time + leadOf(recorded)}
            />
          ))}
          {cameras.length === 0 && <p className="no-picture quiet">No camera was recorded</p>}
        </div>
      </div>
      <Timeline runs={runs} time={time} onTime={setTime} />
      {recording.is_cut_off && (
        <p className="notice">The recording ends in the middle, because the robot was switched off.</p>
      )}
      <h3>What went wrong</h3>
      {incidents.length === 0 ? (
        <p className="quiet">No incident was found in the recording.</p>
      ) : (
        <ol className="incidents">
          {incidents.map((incident) => (
            <li key={incident.number}>
              <button type="button" onClick={() => setTime(timeOf(recorded, incident.started_at))}>
                {clockTime(timeOf(recorded, incident.started_at))}
              </button>
              <span>
                <b>{INCIDENTS[incident.kind]}</b> {incident.detail}
                {incident.shelf && `, near ${words(incident.shelf)}`}
              </span>
            </li>
          ))}
        </ol>
      )}
    </>
  )
}
