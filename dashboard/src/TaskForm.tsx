// Form that gives the robot a task

import { type Dispatch, type FormEvent, type SetStateAction, useState } from 'react'
import { degrees, radians, words } from './format'
import { Problem } from './parts'
import type { Kind, TaskRequest, Warehouse } from './types'

const KINDS: { kind: Kind; label: string }[] = [
  { kind: 'drive', label: 'Drive' },
  { kind: 'inspect', label: 'Inspect' },
  { kind: 'move_box', label: 'Move a box' },
]

// Place (m, rad) where someone is still filling in the numbers
export interface Goal {
  x: number | null
  y: number | null
  yaw: number | null
}

const NO_GOAL: Goal = { x: null, y: null, yaw: null }

interface Props {
  warehouse: Warehouse
  kind: Kind
  onKind: (kind: Kind) => void
  // Also set by the map
  goal: Goal | null
  onGoal: Dispatch<SetStateAction<Goal | null>>
  onSend: (task: TaskRequest) => Promise<unknown>
}

export function TaskForm({ warehouse, kind, onKind, goal, onGoal, onSend }: Props) {
  const [shelf, setShelf] = useState('')
  const [laps, setLaps] = useState<number | null>(1)
  const [colour, setColour] = useState(warehouse.colours[0] ?? '')
  const [source, setSource] = useState('')
  const [error, setError] = useState('')
  // What was refused is no news about another task
  const [last, setLast] = useState({ kind, goal })
  if (last.kind !== kind || last.goal !== goal) {
    setLast({ kind, goal })
    setError('')
  }
  const [isSending, setSending] = useState(false)
  const stations = warehouse.stations.map(({ name }) => name)
  const [destination, setDestination] = useState(
    stations.find((name) => name === 'loading_bay') ?? stations[0] ?? '',
  )

  const change = (part: Partial<Goal>) =>
    onGoal((current) => ({ ...(current ?? NO_GOAL), ...part }))

  const send = async (event: FormEvent) => {
    event.preventDefault()
    // The browser asks for numbers that are missing or out of range before it calls this
    let task: TaskRequest
    if (kind === 'move_box') {
      task = { kind, colour, sources: source ? [source] : [], destination }
    } else if (kind === 'inspect' && laps !== null) {
      task = { kind, shelves: shelf ? [shelf] : [], laps }
    } else if (kind === 'drive' && goal && goal.x !== null && goal.y !== null && goal.yaw !== null) {
      task = { kind, x: goal.x, y: goal.y, yaw: goal.yaw }
    } else {
      return
    }
    setSending(true)
    try {
      await onSend(task)
      setError('')
      // Unless someone has already picked the next one
      onGoal((current) => (current === goal ? null : current))
    } catch (e) {
      setError((e as Error).message)
    } finally {
      setSending(false)
    }
  }

  return (
    <form onSubmit={send} className="task-form">
      <div className="choices" role="radiogroup" aria-label="Kind of task">
        {KINDS.map((choice) => (
          <label key={choice.kind}>
            <input
              type="radio"
              name="kind"
              checked={kind === choice.kind}
              onChange={() => onKind(choice.kind)}
            />
            {choice.label}
          </label>
        ))}
      </div>
      {kind === 'drive' && (
        <>
          <p className="hint">Press on the map where the robot should go, then drag the goal to turn it.</p>
          <div className="fields">
            <NumberField label="x (m)" value={goal?.x ?? null} onChange={(x) => change({ x })} />
            <NumberField label="y (m)" value={goal?.y ?? null} onChange={(y) => change({ y })} />
            <NumberField
              label="Heading (°)"
              value={goal?.yaw == null ? null : degrees(goal.yaw)}
              onChange={(angle) => change({ yaw: angle === null ? null : radians(angle) })}
            />
          </div>
        </>
      )}
      {kind === 'inspect' && (
        <div className="fields">
          <Choice label="Shelf" value={shelf} onChange={setShelf} names={warehouse.shelves} any="All" />
          <NumberField label="Laps" step={1} min={1} max={100} value={laps} onChange={setLaps} />
        </div>
      )}
      {kind === 'move_box' && (
        <div className="fields">
          <Choice label="Box" value={colour} onChange={setColour} names={warehouse.colours} />
          <Choice label="From" value={source} onChange={setSource} names={stations} any="Any shelf" />
          <Choice label="To" value={destination} onChange={setDestination} names={stations} />
        </div>
      )}
      <Problem>{error}</Problem>
      <button type="submit" className="primary" disabled={isSending}>
        Send task
      </button>
    </form>
  )
}

interface NumberProps {
  label: string
  value: number | null
  // Called with null while the text is empty or not a number
  onChange: (value: number | null) => void
  // Smallest difference between two numbers, by default there is none
  step?: number
  min?: number
  max?: number
}

const show = (value: number | null) => (value === null ? '' : String(Number(value.toFixed(2))))

// Keeps the text as it was typed until someone else changes the number
const NumberField = ({ label, value, onChange, step, ...limits }: NumberProps) => {
  const [text, setText] = useState(show(value))
  const [typed, setTyped] = useState(value)
  if (show(value) !== show(typed)) {
    setTyped(value)
    setText(show(value))
  }
  return (
    <label>
      {label}
      <input
        type="number"
        required
        step={step ?? 'any'}
        {...limits}
        value={text}
        onChange={(e) => {
          const next = e.target.value === '' ? null : Number(e.target.value)
          setText(e.target.value)
          setTyped(next)
          onChange(next)
        }}
      />
    </label>
  )
}

interface ChoiceProps {
  label: string
  value: string
  onChange: (value: string) => void
  names: string[]
  // Text of the choice that names none of them
  any?: string
}

const Choice = ({ label, value, onChange, names, any }: ChoiceProps) => (
  <label>
    {label}
    <select value={value} onChange={(e) => onChange(e.target.value)}>
      {any && <option value="">{any}</option>}
      {names.map((name) => (
        <option key={name} value={name}>
          {words(name)}
        </option>
      ))}
    </select>
  </label>
)
