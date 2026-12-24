// What the robot's camera sees: a video of a recorded run, or a drawing of the simulation

import { useEffect, useRef, useState } from 'react'
import { useClock } from './clock'
import { Problem } from './parts'
import type { Replay } from './replay'
import type { Drawing, View } from './sim/drawing'
import type { Simulation } from './sim/Simulation'

// The video may be this far from the time of the replay (s), and more at a higher speed
const DRIFT_S = 0.25
// And this far while it is paused, as browsers round the time that they jump to (s)
const JUMP_S = 0.01

export function RecordedCamera({ replay, video: url }: { replay: Replay; video: string }) {
  const { isPlaying, speed, time } = useClock(replay.clock)
  const video = useRef<HTMLVideoElement>(null)
  const [hasFailed, setFailed] = useState(false)
  // Time that the video was last told to jump to (s)
  const asked = useRef<number | null>(null)
  useEffect(() => {
    const { current } = video
    if (!current) return
    current.playbackRate = speed
    // Where a browser does not let it play, it still jumps along with the replay
    if (isPlaying) current.play()?.catch(() => undefined)
    else current.pause()
  }, [isPlaying, speed])
  const follow = () => {
    const { current } = video
    // A jump that is not finished would only begin again, so this is called once more after it
    if (!current || current.seeking) return
    const now = replay.clock.read()
    const most = now.isPlaying ? DRIFT_S * Math.max(1, now.speed) : JUMP_S
    if (Math.abs(current.currentTime - now.time) <= most) return
    asked.current = now.time
    current.currentTime = now.time
  }
  // A video that cannot get to a time must not be sent there over and over
  const followOn = () => {
    if (asked.current !== replay.clock.read().time) follow()
  }
  useEffect(follow, [replay, isPlaying, speed, time])
  return (
    <section className="panel camera">
      <h2>What the robot saw</h2>
      {hasFailed ? (
        <Problem>The video could not be loaded</Problem>
      ) : (
        <video
          ref={video}
          src={url}
          aria-label="Pictures of the robot's cameras during the run"
          muted
          playsInline
          preload="auto"
          onSeeked={followOn}
          onError={() => setFailed(true)}
        />
      )}
    </section>
  )
}

const VIEWS: { view: View; label: string }[] = [
  { view: 'robot', label: "Robot's camera" },
  { view: 'behind', label: 'Behind the robot' },
]

export function DrawnCamera({ simulation }: { simulation: Simulation }) {
  const [view, setView] = useState<View>('robot')
  const [hasFailed, setFailed] = useState(false)
  const holder = useRef<HTMLDivElement>(null)
  const drawing = useRef<Drawing | null>(null)
  const wanted = useRef(view)
  useEffect(() => {
    let isGone = false
    const start = async () => {
      try {
        // Only loaded here, since it is larger than all the rest of the page
        const { Drawing } = await import('./sim/drawing')
        if (isGone || !holder.current) return
        drawing.current = new Drawing(holder.current, simulation)
        drawing.current.view = wanted.current
      } catch {
        if (!isGone) setFailed(true)
      }
    }
    void start()
    return () => {
      isGone = true
      drawing.current?.dispose()
      drawing.current = null
    }
  }, [simulation])
  useEffect(() => {
    wanted.current = view
    if (drawing.current) drawing.current.view = view
  }, [view])
  return (
    <section className="panel camera">
      <h2>Camera, drawn</h2>
      {hasFailed ? (
        <p className="quiet">This browser cannot draw in 3D, so there is only the map.</p>
      ) : (
        <>
          <div ref={holder} className="drawing" role="img" aria-label="The robot in the warehouse" />
          <div className="choices two" role="radiogroup" aria-label="Camera">
            {VIEWS.map((choice) => (
              <label key={choice.view}>
                <input
                  type="radio"
                  name="view"
                  checked={view === choice.view}
                  onChange={() => setView(choice.view)}
                />
                {choice.label}
              </label>
            ))}
          </div>
        </>
      )}
    </section>
  )
}
