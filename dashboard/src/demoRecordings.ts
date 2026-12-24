// Recordings of the demo, of which the pictures are only loaded when somebody looks at them

import type { Recording } from './replay'
import type { CameraName, Incident, IncidentFilter, Recordings, RunRecording } from './types'

export interface RecordedRun extends Recording {
  recording: RunRecording
  incidents: Incident[]
}

// public/recordings.json, made by backend/export_recordings.py
export interface RecordingsFile {
  // Each with its pictures in public/<id of the run>.json
  runs: RecordedRun[]
}

// JPEGs in base64, in the order in which they were taken
type Pictures = Partial<Record<CameraName, string[]>>

export class DemoRecordings implements Recordings {
  private pictures = new Map<string, Promise<Pictures>>()

  constructor(
    private runs: RecordedRun[],
    // Address of the folder with the pictures
    private folder: string,
  ) {}

  get = async (runId: string) => this.find(runId)?.recording ?? null
  getIncidents = async (runId: string) => this.find(runId)?.incidents ?? []

  // In the same order as the backend
  search = async ({ robotId, kind, shelf }: IncidentFilter, limit: number) =>
    this.runs
      .filter(({ run }) => run.robot_id === robotId)
      .flatMap(({ incidents }) => incidents)
      .filter((one) => (!kind || one.kind === kind) && (!shelf || one.shelf === shelf))
      .sort(
        (a, b) =>
          Date.parse(b.started_at) - Date.parse(a.started_at) ||
          a.run_id.localeCompare(b.run_id) ||
          b.number - a.number,
      )
      .slice(0, limit)

  getPicture = async (runId: string, camera: CameraName, number: number) => {
    const loading = this.pictures.get(runId) ?? this.load(runId)
    this.pictures.set(runId, loading)
    try {
      const jpeg = (await loading)[camera]?.[number]
      if (jpeg === undefined) throw new Error('There is no such picture')
      return new Blob([Uint8Array.from(atob(jpeg), (c) => c.charCodeAt(0))], { type: 'image/jpeg' })
    } catch (e) {
      // The next one tries again
      this.pictures.delete(runId)
      throw e
    }
  }

  private async load(runId: string): Promise<Pictures> {
    const response = await fetch(`${this.folder}${runId}.json`)
    if (!response.ok) throw new Error('The pictures could not be loaded')
    return (await response.json()) as Pictures
  }

  private find = (runId: string) => this.runs.find(({ run }) => run.id === runId)
}
