// Data of the page without a backend: recorded runs and answers, and a simulated robot

import { type AnswersFile, RecordedAnswers } from './recordedAnswers'
import { type Recording, Replay } from './replay'
import { Simulation, type SimulationFile } from './sim/Simulation'
import type { Source, Warehouse } from './types'

// public/demo.json, made by backend/export_demo.py
export interface DemoFile {
  warehouse: Warehouse
  // Each with a video of the robot's cameras, public/<id of the run>.mp4
  runs: Recording[]
}

export class Demo {
  readonly simulation: Simulation
  // Runs of the simulation first, then the recorded ones
  readonly source: Source
  private replays = new Map<string, Replay>()

  constructor(
    private file: DemoFile,
    simulationFile: SimulationFile,
    private answers: AnswersFile,
    // Address of the folder with the videos
    private folder: string,
  ) {
    const simulation = new Simulation(file.warehouse, simulationFile)
    this.simulation = simulation
    simulation.greet()
    const assistant = new RecordedAnswers(answers.questions)
    this.source = {
      readOnly: false,
      now: simulation.now,
      getWarehouse: simulation.getWarehouse,
      getRobots: simulation.getRobots,
      getTasks: simulation.getTasks,
      addTask: simulation.addTask,
      cancelTask: simulation.cancelTask,
      listen: (onMessage) => {
        const stops = [assistant.listen(onMessage), simulation.listen(onMessage)]
        return () => {
          for (const stop of stops) stop()
        }
      },
      assistant,
      getRuns: async (robotId, limit) => {
        const own = await simulation.getRuns(robotId, limit)
        const recorded = this.listNewest([...this.file.runs, ...this.answers.runs])
        return [...own, ...recorded].slice(0, limit)
      },
      getRun: async (runId) => this.find(runId)?.run ?? simulation.getRun(runId),
      getReports: async (runId) => this.find(runId) ?? simulation.getReports(runId),
    }
  }

  // Those with a video, newest first
  get recordings() {
    return this.listNewest(this.file.runs)
  }

  // -> replay of a run with a video, undefined if there is none
  // It is kept, so that it goes on where somebody left it
  replay(runId: string): Replay | undefined {
    const recording = this.file.runs.find(({ run }) => run.id === runId)
    if (!recording) return undefined
    const replay = this.replays.get(runId) ?? new Replay(this.file.warehouse, recording)
    this.replays.set(runId, replay)
    return replay
  }

  // -> address of what the cameras saw during a recorded run
  videoOf = (runId: string) => `${this.folder}${runId}.mp4`

  private find(runId: string): Recording | undefined {
    return [...this.file.runs, ...this.answers.runs].find(({ run }) => run.id === runId)
  }

  private listNewest = (recordings: Recording[]) =>
    recordings.map(({ run }) => run).sort((a, b) => b.started_at.localeCompare(a.started_at))
}
