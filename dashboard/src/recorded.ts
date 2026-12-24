// A run with everything that is known of it, and what was recorded with the times of its recording

import type { Range } from './timeline'
import type { Incident, Reports, RunRecording, RunSummary, Source } from './types'

export interface Recorded {
  // What the run is called, if there are two
  name?: string
  recording: RunRecording
  incidents: Incident[]
  // When the run began (ms since 1970), a little after its recording
  began: number
}

export interface LoadedRun {
  run: RunSummary
  reports: Reports
  // null if it was not recorded
  recorded: Recorded | null
}

export async function loadRun(source: Source, runId: string): Promise<LoadedRun> {
  const [run, reports, recording, incidents] = await Promise.all([
    source.getRun(runId),
    source.getReports(runId),
    source.recordings?.get(runId) ?? null,
    source.recordings?.getIncidents(runId) ?? [],
  ])
  const began = Date.parse(run.started_at)
  return { run, reports, recorded: recording && { recording, incidents, began } }
}

// How far into its recording a run began (s)
export const leadOf = ({ began, recording }: Recorded) =>
  (began - Date.parse(recording.started_at)) / 1000

// stamp -> time since the run began (s)
export const timeOf = ({ began }: Recorded, stamp: string) => (Date.parse(stamp) - began) / 1000

// runs -> first and last moment that any of their recordings has, since the run began (s)
export function rangeOf(runs: Recorded[]): Range {
  return {
    start: Math.min(...runs.map((run) => -leadOf(run))),
    end: Math.max(...runs.map((run) => run.recording.length_s - leadOf(run))),
  }
}

// run, and a stamp in it if there is one -> address of the page that shows it
export const addressOf = (runId: string, at?: string | null) =>
  `#/runs/${runId}${at ? `?at=${encodeURIComponent(at)}` : ''}`
