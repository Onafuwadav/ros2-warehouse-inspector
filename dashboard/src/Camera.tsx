// What the robot's camera sees: now, in a video of a recorded run, or drawn for the simulation

import { useEffect, useRef, useState } from 'react'
import { useClock } from './clock'
import { Problem } from './parts'
import type { Replay } from './replay'
import type { Drawing, View } from './sim/drawing'
import type { Simulation } from './sim/Simulation'
import type { CameraName, Source } from './types'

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

// A picture is taken away if no other follows for this long (ms)
const SILENCE_MS = 5000

const CAMERAS: { value: CameraName; label: string }[] = [
  { value: 'front', label: 'Front' },
  { value: 'wrist', label: 'Wrist' },
]

export function LiveCamera({
  robotId,
  watch,
}: {
  robotId: number
  watch: NonNullable<Source['watch']>
}) {
  const [camera, setCamera] = useState<CameraName>('front')
  return (
    <section className="panel camera">
      <h2>What the robot sees</h2>
      <LivePicture key={`${robotId} ${camera}`} robotId={robotId} camera={camera} watch={watch} />
      <Choices label="Camera" choices={CAMERAS} value={camera} onChange={setCamera} />
    </section>
  )
}

interface LivePictureProps {
  robotId: number
  camera: CameraName
  watch: NonNullable<Source['watch']>
}

function LivePicture({ robotId, camera, watch }: LivePictureProps) {
  const [url, setUrl] = useState('')
  const [isSilent, setSilent] = useState(false)
  useEffect(() => {
    let current = ''
    let timer: ReturnType<typeof setTimeout> | undefined
    const show = (jpeg: Blob | null) => {
      const last = current
      current = jpeg ? URL.createObjectURL(jpeg) : ''
      setUrl(current)
      setSilent(true)
      if (last) URL.revokeObjectURL(last)
      if (jpeg) wait()
    }
    const wait = () => {
      setSilent(false)
      clearTimeout(timer)
      timer = setTimeout(show, SILENCE_MS, null)
    }
    let stop: (() => void) | undefined
    // The robot need not send pictures to a tab that nobody can see
    const follow = () => {
      stop?.()
      stop = document.hidden ? undefined : watch(robotId, camera, show)
      wait()
    }
    follow()
    document.addEventListener('visibilitychange', follow)
    return () => {
      document.removeEventListener('visibilitychange', follow)
      stop?.()
      clearTimeout(timer)
      if (current) URL.revokeObjectURL(current)
    }
  }, [robotId, camera, watch])
  if (url) return <img src={url} alt={`Newest picture of the ${camera} camera`} />
  return (
    <p className="no-picture quiet">
      {isSilent ? `There is no picture of the ${camera} camera.` : 'Waiting for a picture'}
    </p>
  )
}

const VIEWS: { value: View; label: string }[] = [
  { value: 'robot', label: "Robot's camera" },
  { value: 'behind', label: 'Behind the robot' },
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
          <Choices label="Camera" choices={VIEWS} value={view} onChange={setView} />
        </>
      )}
    </section>
  )
}

interface ChoicesProps<Value extends string> {
  label: string
  choices: { value: Value; label: string }[]
  value: Value
  onChange: (value: Value) => void
}

function Choices<Value extends string>({ label, choices, value, onChange }: ChoicesProps<Value>) {
  return (
    <div className="choices two" role="radiogroup" aria-label={label}>
      {choices.map((choice) => (
        <label key={choice.value}>
          <input
            type="radio"
            name="camera"
            checked={value === choice.value}
            onChange={() => onChange(choice.value)}
          />
          {choice.label}
        </label>
      ))}
    </div>
  )
}
