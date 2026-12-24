// What one robot is doing right now, kept up to date from the live messages

import { useEffect, useReducer, useState } from 'react'
import { isStep, thin } from './geometry'
import type { LiveMessage, Pose, Reports, Run, Source, Task } from './types'

// Wait before the next try if something could not be loaded (ms)
const RETRY_MS = 5000
// Tasks that have ended and are still shown
const ENDED_SHOWN = 8

export interface Live {
  // Before that, nothing is known about the robot
  isLoaded: boolean
  online: boolean
  pose: Pose | null
  // The run it is on, or else the last one, with its reports so far and only the path of its poses
  run: Run | null
  reports: Reports
  // Newest first
  tasks: Task[]
}

export const NO_REPORTS: Reports = { poses: [], inspections: [], deliveries: [], events: [] }
const NOTHING: Live = {
  isLoaded: false,
  online: false,
  pose: null,
  run: null,
  reports: NO_REPORTS,
  tasks: [],
}

type Change = LiveMessage | { type: 'loaded'; live: Omit<Live, 'pose'> } | { type: 'lost' }

// The message may tell of something that was loaded already
function addNew<Item extends { stamp: string }>(items: Item[], item: Item): Item[] {
  const text = JSON.stringify(item)
  const known = items.some((other) => other.stamp === item.stamp && JSON.stringify(other) === text)
  return known ? items : [...items, item]
}

// The same goes for a pose, and one that is as good as the last one is left out
function addPose(path: Pose[], pose: Pose): Pose[] {
  const last = path.at(-1)
  const isNew = !last || Date.parse(pose.stamp) > Date.parse(last.stamp)
  return isNew && isStep(last, pose) ? [...path, pose] : path
}

const ENDED: Task['status'][] = ['succeeded', 'failed', 'cancelled']

export const isOpen = (task: Task) => !ENDED.includes(task.status)

// Tasks, newest first -> the ones to show: open ones as the robot gets them, then the last ended
export function listTasks(tasks: Task[]): Task[] {
  const ended = tasks.filter((task) => !isOpen(task)).slice(0, ENDED_SHOWN)
  return [...tasks.filter(isOpen).toReversed(), ...ended]
}

// Messages about other robots change nothing
export function update(live: Live, robotId: number, change: Change): Live {
  switch (change.type) {
    case 'loaded':
      return { ...change.live, pose: live.pose }
    case 'lost':
      return { ...live, online: false, pose: null }
    case 'logged_in':
    case 'question':
      return live
    case 'task': {
      if (change.task.robot_id !== robotId) return live
      const others = live.tasks.filter((task) => task.id !== change.task.id)
      return { ...live, tasks: [change.task, ...others].sort((a, b) => b.id - a.id) }
    }
    case 'run': {
      if (change.run.robot_id !== robotId) return live
      const isCurrent = live.run?.id === change.run.id
      if (isCurrent && live.run?.status === 'running') return { ...live, run: change.run }
      // The end of an earlier run, which may be heard late
      if (change.run.status !== 'running') return isCurrent ? { ...live, run: change.run } : live
      return { ...live, run: change.run, reports: NO_REPORTS }
    }
  }
  if (change.robot_id !== robotId) return live
  if (change.type === 'robot') {
    return { ...live, online: change.online, pose: change.online ? live.pose : null }
  }
  const { reports } = live
  const isCurrent = change.run_id !== null && change.run_id === live.run?.id
  switch (change.type) {
    case 'pose': {
      const poses = isCurrent ? addPose(reports.poses, change.data) : reports.poses
      return { ...live, pose: change.data, reports: { ...reports, poses } }
    }
    case 'inspection':
      if (!isCurrent) return live
      return {
        ...live,
        reports: { ...reports, inspections: addNew(reports.inspections, change.data) },
      }
    case 'delivery':
      if (!isCurrent) return live
      return {
        ...live,
        reports: { ...reports, deliveries: addNew(reports.deliveries, change.data) },
      }
    case 'event':
      if (!isCurrent) return live
      return { ...live, reports: { ...reports, events: addNew(reports.events, change.data) } }
  }
}

async function load(source: Source, robotId: number): Promise<Omit<Live, 'pose'>> {
  const [robots, tasks, runs] = await Promise.all([
    source.getRobots(),
    source.getTasks(robotId),
    source.getRuns(robotId, 1),
  ])
  const run = runs[0] ?? null
  const reports = run ? await source.getReports(run.id) : NO_REPORTS
  return {
    isLoaded: true,
    online: robots.some((robot) => robot.id === robotId && robot.online),
    tasks,
    run,
    reports: { ...reports, poses: thin(reports.poses) },
  }
}

// -> the robot's state, whether it is connected, and what went wrong if anything did
export function useLive(source: Source, robotId: number) {
  const [live, dispatch] = useReducer(
    (state: Live, change: Change) => update(state, robotId, change),
    NOTHING,
  )
  const [connected, setConnected] = useState(false)
  const [error, setError] = useState('')
  useEffect(() => {
    // Messages that come while the rest is loaded wait for it, null if nothing is being loaded
    let waiting: LiveMessage[] | null = null
    let connection = 0
    let timer: ReturnType<typeof setTimeout> | undefined
    const start = async () => {
      connection += 1
      const mine = connection
      waiting = []
      try {
        const loaded = await load(source, robotId)
        if (mine !== connection) return
        dispatch({ type: 'loaded', live: loaded })
        setError('')
      } catch (e) {
        if (mine !== connection) return
        setError((e as Error).message)
        timer = setTimeout(start, RETRY_MS)
      }
      waiting.forEach(dispatch)
      waiting = null
    }
    const stop = source.listen(
      (message) => {
        if (message.type === 'logged_in') {
          setConnected(true)
          void start()
        } else if (waiting) {
          waiting.push(message)
        } else {
          dispatch(message)
        }
      },
      () => {
        connection += 1
        clearTimeout(timer)
        setConnected(false)
        dispatch({ type: 'lost' })
      },
    )
    return () => {
      connection += 1
      clearTimeout(timer)
      stop()
    }
  }, [source, robotId])
  return { live, connected, error }
}
