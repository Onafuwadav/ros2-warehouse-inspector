// What the robot is doing now, and tasks for it

import { type ReactNode, useEffect, useMemo, useState } from 'react'
import { degrees, describeTask, duration, fixed, words } from '../format'
import { isOpen, listTasks, useLive } from '../live'
import { Deliveries, Events, Inspections, Legend, Problem, StatusPill } from '../parts'
import { type Goal, TaskForm } from '../TaskForm'
import type { Kind, Place, Source, Task, Warehouse } from '../types'
import { WarehouseMap } from '../WarehouseMap'

// Goal of the form -> where to draw it, null while its position is not complete
const placeOf = (goal: Goal | null): Place | null =>
  goal && goal.x !== null && goal.y !== null
    ? { x: goal.x, y: goal.y, yaw: goal.yaw ?? 0 }
    : null

interface Props {
  source: Source
  warehouse: Warehouse
  robotId: number
  // Panel that shows what the robot sees
  camera?: ReactNode
}

export function LivePage({ source, warehouse, robotId, camera }: Props) {
  const { live, connected, error } = useLive(source, robotId)
  const [kind, setKind] = useState<Kind>('drive')
  const [goal, setGoal] = useState<Goal | null>(null)
  const [cancelError, setCancelError] = useState('')
  const { run, pose, reports, tasks } = live
  const isRunning = run?.status === 'running'
  const hasDuration = run !== null && (isRunning || run.ended_at !== null)
  // Counts on while a run is going
  const [now, setNow] = useState(source.now)
  useEffect(() => {
    const timer = setInterval(() => setNow(source.now()), 1000)
    return () => clearInterval(timer)
  }, [source])

  const target = useMemo(() => {
    const task = tasks.find(({ status }) => status === 'running' || status === 'cancelling')
    return task?.kind === 'drive' ? (task.params as unknown as Place) : null
  }, [tasks])
  const canPick = !source.readOnly && kind === 'drive'

  const cancel = async (task: Task) => {
    try {
      await source.cancelTask(task.id)
      setCancelError('')
    } catch (e) {
      setCancelError((e as Error).message)
    }
  }

  let state = 'Connecting to the backend'
  if (connected && !live.isLoaded) state = 'Loading'
  else if (connected) state = live.online ? 'Robot online' : 'Robot offline'

  return (
    <div className="live">
      <section className="panel map-panel">
        <div className="readout">
          <span className={`dot ${connected && live.online ? 'on' : ''}`}>
            {state}
          </span>
          {pose && (
            <span className="figures">
              x {fixed(pose.x, 2)} m, y {fixed(pose.y, 2)} m, heading {fixed(degrees(pose.yaw), 0)}°,{' '}
              {Math.abs(pose.linear).toFixed(2)} m/s
            </span>
          )}
        </div>
        <WarehouseMap
          warehouse={warehouse}
          robot={pose}
          path={reports.poses}
          inspections={reports.inspections}
          target={target}
          goal={placeOf(goal)}
          onPick={canPick ? setGoal : undefined}
        />
        <Legend />
        <Problem>{error}</Problem>
      </section>

      <div className="side">
        {camera}
        {!source.readOnly && (
          <section className="panel">
            <h2>Tasks</h2>
            <TaskForm
              warehouse={warehouse}
              kind={kind}
              onKind={(next) => {
                setKind(next)
                setGoal(null)
              }}
              goal={goal}
              onGoal={setGoal}
              onSend={(task) => source.addTask(robotId, task)}
            />
            <Problem>{cancelError}</Problem>
            <ul className="tasks">
              {listTasks(tasks).map((task) => (
                <li key={task.id}>
                  <span>
                    {describeTask(task)}
                    {task.detail && <small>{task.detail}</small>}
                  </span>
                  <StatusPill status={task.status} />
                  {isOpen(task) && task.status !== 'cancelling' && (
                    <button type="button" onClick={() => cancel(task)}>
                      Cancel
                    </button>
                  )}
                </li>
              ))}
            </ul>
          </section>
        )}

        <section className="panel">
          <h2>{isRunning ? 'Current run' : 'Last run'}</h2>
          {run ? (
            <>
              <p className="line">
                <a href={`#/runs/${run.id}`}>{words(run.kind)}</a>
                <StatusPill status={run.status} />
                {hasDuration && (
                  <span className="quiet">{duration(run.started_at, run.ended_at, now)}</span>
                )}
              </p>
              {reports.inspections.length > 0 && (
                <div className="scroll">
                  <Inspections inspections={reports.inspections} isShort />
                </div>
              )}
              {reports.deliveries.length > 0 && <Deliveries deliveries={reports.deliveries} />}
              {reports.events.length > 0 && <Events events={reports.events} />}
            </>
          ) : (
            <p className="quiet">
              {live.isLoaded ? 'The robot has not reported a run yet.' : 'Loading'}
            </p>
          )}
        </section>
      </div>
    </div>
  )
}
