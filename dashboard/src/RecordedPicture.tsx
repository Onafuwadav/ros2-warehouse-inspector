// Picture that a camera of the robot took last before a moment of a recorded run

import { useEffect, useState } from 'react'
import { lastUpTo } from './timeline'
import type { CameraName, Recordings } from './types'

// Pictures that are passed quickly while someone drags the cursor are not loaded (ms)
const PASSING_MS = 60

interface Props {
  recordings: Recordings
  runId: string
  camera: CameraName
  // When each picture was taken, and the moment to show, since the start of the recording (s)
  stamps: number[]
  time: number
}

export function RecordedPicture({ recordings, runId, camera, stamps, time }: Props) {
  // The first one is shown before it was taken too
  const number = Math.max(0, lastUpTo(stamps, time))
  const [url, setUrl] = useState('')
  const [problem, setProblem] = useState('')
  useEffect(() => {
    let isGone = false
    const load = async () => {
      try {
        const picture = await recordings.getPicture(runId, camera, number)
        if (isGone) return
        setUrl(URL.createObjectURL(picture))
        setProblem('')
      } catch (e) {
        if (!isGone) setProblem((e as Error).message)
      }
    }
    const timer = setTimeout(load, PASSING_MS)
    return () => {
      isGone = true
      clearTimeout(timer)
    }
  }, [recordings, runId, camera, number])
  useEffect(() => () => URL.revokeObjectURL(url), [url])
  if (problem || !url) return <p className="no-picture quiet">{problem || 'Loading the picture'}</p>
  return <img src={url} alt={`Picture of the ${camera} camera`} />
}
