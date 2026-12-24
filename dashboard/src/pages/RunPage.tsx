// One run: how it went, where the robot drove and what it found

import { useMemo } from 'react'
import { date, duration, words } from '../format'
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
import type { Source, Warehouse } from '../types'
import { WarehouseMap } from '../WarehouseMap'

interface Props {
  source: Source
  warehouse: Warehouse
  runId: string
  // Address of the page that replays it, if it was recorded
  recording?: string
}

export function RunPage({ source, warehouse, runId, recording }: Props) {
  const { value, error, retry } = useLoaded(
    async () => ({ run: await source.getRun(runId), reports: await source.getReports(runId) }),
    [source, runId],
    { changes: ({ run }) => run.status === 'running' },
  )
  const path = useMemo(() => thin(value?.reports.poses ?? []), [value])
  const problem = <Problem onRetry={retry}>{error}</Problem>
  if (!value) return error ? problem : <p className="quiet">Loading the run</p>
  const { run, reports } = value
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
        {recording && (
          <p>
            <a href={recording}>Watch it again</a> with the pictures of the robot's cameras.
          </p>
        )}
        <WarehouseMap
          warehouse={warehouse}
          robot={reports.poses.at(-1)}
          path={path}
          inspections={reports.inspections}
        />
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
