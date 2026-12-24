// Lets visitors of the demo choose what to watch, and how fast

import { type Clock, useClock } from './clock'
import type { Demo } from './demo'
import { Replay } from './replay'
import type { Simulation } from './sim/Simulation'
import type { Kind, Run } from './types'

const SPEEDS = [1, 2, 4, 8, 16]

const RECORDED_NOTICE =
  'Recorded while the full robot ran in the Gazebo simulation, with the pictures of its cameras.'
const SIMULATED_NOTICE =
  'A simplified simulation that runs in your browser, not Gazebo. The neural network that was ' +
  'trained for the robot steers it. The camera picture is drawn, a marker counts as read once the ' +
  'robot stands in front of it, and the arm moves boxes without its motions being simulated.'

const RECORDED: Record<Kind, string> = {
  drive: 'Watch a drive',
  inspect: 'Watch a patrol',
  move_box: 'Watch a box delivery',
}

// runs -> what each is called, with a number if there are several of a kind
function nameRuns(runs: Run[]): { id: string; name: string }[] {
  return runs.map(({ id, kind }) => {
    const same = runs.filter((run) => run.kind === kind)
    const number = same.findIndex((run) => run.id === id) + 1
    return { id, name: same.length > 1 ? `${RECORDED[kind]} (${number})` : RECORDED[kind] }
  })
}

// seconds -> 1:05
const minutes = (seconds: number) =>
  `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, '0')}`

// watched is what is on the page, null if the address names a run that was not recorded
export function DemoBar({ demo, watched }: { demo: Demo; watched: Simulation | Replay | null }) {
  return (
    <section className="panel demo">
      <nav className="tabs" aria-label="What to watch">
        <a href="#/" aria-current={watched === demo.simulation ? 'page' : undefined}>
          Drive it yourself
        </a>
        {nameRuns(demo.recordings).map(({ id, name }) => (
          <a
            key={id}
            href={`#/watch/${id}`}
            aria-current={watched === demo.replay(id) ? 'page' : undefined}
          >
            {name}
          </a>
        ))}
        {demo.faulty && <a href={`#/runs/${demo.faulty.id}`}>Find out what went wrong</a>}
      </nav>
      {watched && (
        <>
          <Player
            clock={watched.clock}
            onSeek={watched instanceof Replay ? watched.seek : undefined}
          />
          <p className="notice">{watched instanceof Replay ? RECORDED_NOTICE : SIMULATED_NOTICE}</p>
        </>
      )}
    </section>
  )
}

// onSeek is there if the clock has an end
function Player({ clock, onSeek }: { clock: Clock; onSeek?: (time: number) => void }) {
  const { isPlaying, speed, time } = useClock(clock)
  const { length } = clock
  const toggle = () => {
    if (length !== null && time >= length) onSeek?.(0)
    clock.change({ isPlaying: !isPlaying })
  }
  return (
    <div className="player">
      <button type="button" className="primary" onClick={toggle}>
        {isPlaying ? 'Pause' : 'Play'}
      </button>
      {length !== null && onSeek && (
        <>
          <input
            type="range"
            aria-label="Time in the run"
            aria-valuetext={`${minutes(time)} of ${minutes(length)}`}
            min={0}
            max={length}
            step={1}
            value={time}
            onChange={(e) => onSeek(Number(e.target.value))}
          />
          <span className="figures">
            {minutes(time)} / {minutes(length)}
          </span>
        </>
      )}
      <div className="speeds" role="radiogroup" aria-label="Speed">
        {SPEEDS.map((choice) => (
          <label key={choice}>
            <input
              type="radio"
              name="speed"
              checked={speed === choice}
              onChange={() => clock.change({ speed: choice })}
            />
            {choice}×
          </label>
        ))}
      </div>
    </div>
  )
}
