// Every run of the robot, newest first

import { useState } from 'react'
import { date, duration, words } from '../format'
import { Problem, StatusPill, useLoaded } from '../parts'
import type { Source } from '../types'

const STEP = 50

export function RunsPage({ source, robotId }: { source: Source; robotId: number }) {
  const [limit, setLimit] = useState(STEP)
  // One more shows whether there are more
  const { value: runs, error, retry } = useLoaded(
    () => source.getRuns(robotId, limit + 1),
    [source, robotId, limit],
    { changes: () => true, keeps: true },
  )
  return (
    <section className="panel">
      <h2>Runs</h2>
      <Problem onRetry={retry}>{error}</Problem>
      {!runs && !error && <p className="quiet">Loading the runs</p>}
      {runs?.length === 0 && <p className="quiet">The robot has not reported a run yet.</p>}
      {runs && runs.length > 0 && (
        <table>
          <thead>
            <tr>
              <th>Started</th>
              <th>What</th>
              <th>Result</th>
              <th className="number">Duration</th>
            </tr>
          </thead>
          <tbody>
            {runs.slice(0, limit).map((run) => (
              <tr key={run.id}>
                <td>
                  <a href={`#/runs/${run.id}`}>{date(run.started_at)}</a>
                </td>
                <td>{words(run.kind)}</td>
                <td>
                  <StatusPill status={run.status} />
                </td>
                <td className="number">
                  {run.ended_at ? duration(run.started_at, run.ended_at) : ''}
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      {runs && runs.length > limit && (
        <button type="button" onClick={() => setLimit(limit + STEP)}>
          Show more
        </button>
      )}
    </section>
  )
}
