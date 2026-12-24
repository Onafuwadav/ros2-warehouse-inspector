// Lets visitors of the demo choose what to watch, and how fast

import { type Clock, useClock } from './clock'
import type { Demo } from './demo'
import type { Replay } from './replay'
import type { Kind } from './types'

const SPEEDS = [1, 2, 4, 8, 16]

const RECORDED: Record<Kind, string> = {
  drive: 'Watch a drive',
  inspect: 'Watch a patrol',
  move_box: 'Watch a box delivery',
}

// seconds -> 1:05
const minutes = (seconds: number) =>
  `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, '0')}`

export function DemoBar({ demo, replay }: { demo: Demo; replay?: Replay }) {
  return (
    <section className="panel demo">
      <nav className="tabs" aria-label="What to watch">
        <a href="#/" aria-current={replay ? undefined : 'page'}>
          Drive it yourself
        </a>
        {demo.recordings.map(({ id, kind }) => (
          <a
            key={id}
            href={`#/watch/${id}`}
            aria-current={replay && demo.replay(id) === replay ? 'page' : undefined}
          >
            {RECORDED[kind]}
          </a>
        ))}
      </nav>
      <Player clock={replay?.clock ?? demo.simulation.clock} onSeek={replay?.seek} />
      <p className="notice">
        {replay
          ? 'Recorded while the full robot ran in the Gazebo simulation, with the pictures of its cameras.'
          : 'A simplified simulation that runs in your browser, not Gazebo. The neural network ' +
            'that was trained for the robot steers it. The camera picture is drawn, and the arm ' +
            'moves boxes without its motions being simulated.'}
      </p>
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
            step={0.1}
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
