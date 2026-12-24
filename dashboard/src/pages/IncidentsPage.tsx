// What went wrong in recorded runs, by kind and shelf, newest first

import { useState } from 'react'
import { date, INCIDENTS, words } from '../format'
import { Problem, useLoaded } from '../parts'
import { addressOf } from '../recorded'
import type { IncidentKind, Recordings } from '../types'

const STEP = 50

interface Props {
  recordings: Recordings
  robotId: number
  shelves: string[]
}

export function IncidentsPage({ recordings, robotId, shelves }: Props) {
  const [kind, setKind] = useState<IncidentKind | ''>('')
  const [shelf, setShelf] = useState('')
  const [limit, setLimit] = useState(STEP)
  // One more shows whether there are more
  const { value, error, retry } = useLoaded(
    async () => {
      const filter = { robotId, kind: kind || undefined, shelf: shelf || undefined }
      return { kind, shelf, incidents: await recordings.search(filter, limit + 1) }
    },
    [recordings, robotId, kind, shelf, limit],
    // While more of the same ones are loaded
    { keeps: true },
  )
  const isWanted = value?.kind === kind && value.shelf === shelf
  const incidents = isWanted ? value.incidents : undefined
  return (
    <section className="panel">
      <h2>Incidents</h2>
      <div className="fields filters">
        <label>
          What
          <select value={kind} onChange={(e) => setKind(e.target.value as IncidentKind | '')}>
            <option value="">Everything</option>
            {Object.entries(INCIDENTS).map(([value, label]) => (
              <option key={value} value={value}>
                {label}
              </option>
            ))}
          </select>
        </label>
        <label>
          Near
          <select value={shelf} onChange={(e) => setShelf(e.target.value)}>
            <option value="">Any place</option>
            {shelves.map((name) => (
              <option key={name} value={name}>
                {words(name)}
              </option>
            ))}
          </select>
        </label>
      </div>
      <Problem onRetry={retry}>{error}</Problem>
      {!incidents && !error && <p className="quiet">Loading the incidents</p>}
      {incidents?.length === 0 && (
        <p className="quiet">
          {kind || shelf
            ? 'There is no such incident.'
            : 'No incident was found in a recorded run yet. The README says how to record runs.'}
        </p>
      )}
      {incidents && incidents.length > 0 && (
        <table>
          <thead>
            <tr>
              <th>When</th>
              <th>What</th>
              <th>Near</th>
              <th>Details</th>
            </tr>
          </thead>
          <tbody>
            {incidents.slice(0, limit).map((incident) => (
              <tr key={`${incident.run_id} ${incident.number}`}>
                <td>
                  <a href={addressOf(incident.run_id, incident.started_at)}>
                    {date(incident.started_at)}
                  </a>
                </td>
                <td>{INCIDENTS[incident.kind]}</td>
                <td>{incident.shelf ? words(incident.shelf) : ''}</td>
                <td>{incident.detail}</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      {incidents && incidents.length > limit && (
        <button type="button" onClick={() => setLimit(limit + STEP)}>
          Show more
        </button>
      )}
    </section>
  )
}
