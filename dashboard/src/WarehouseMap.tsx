// Map of the warehouse with the robot, its path, what it found at each shelf and what went wrong

// It can also have the path of a second run

import { memo, type PointerEvent, useEffect, useMemo, useRef } from 'react'
import { INCIDENTS, INSPECTIONS, words } from './format'
import { ahead, at, drawWalls, middleOf, toMap } from './geometry'
import type { Incident, Inspection, Place, Warehouse } from './types'

// Distance from where the robot stands to the mark of a shelf side or station (m)
const MARK_AHEAD_M = 0.5
// Label of a bay, above and left of its middle (m)
const BAY_LABEL_M = 0.75
const BAY_LABEL_LEFT_M = 0.25
// A shorter drag is only a click (m)
const SHORTEST_DRAG_M = 0.2

interface Props {
  warehouse: Warehouse
  robot?: Place | null
  path?: Place[]
  // Path of another run to compare with
  otherPath?: Place[]
  inspections?: Inspection[]
  incidents?: Incident[]
  // Shelves to point out
  highlighted?: string[]
  // Where the robot is on its way to, shown while no goal is being picked
  target?: Place | null
  goal?: Place | null
  // Called with a place someone clicks or taps, and again while they drag to turn the robot there
  onPick?: (place: Place) => void
}

const ARROW = 'M0.2 0L-0.14 0.13L-0.06 0L-0.14 -0.13Z'

// The same ones each time, so that nothing is drawn again for them
const NO_PLACES: Place[] = []
const NO_INSPECTIONS: Inspection[] = []
const NO_INCIDENTS: Incident[] = []

// Radius of the ring around a shelf that is pointed out (m)
const RING_M = 0.45

export function WarehouseMap({
  warehouse,
  robot,
  path = NO_PLACES,
  otherPath,
  inspections = NO_INSPECTIONS,
  incidents = NO_INCIDENTS,
  highlighted = [],
  target,
  goal,
  onPick,
}: Props) {
  const { path: walls, box } = useMemo(() => drawWalls(warehouse.map), [warehouse])
  const drawing = useRef<SVGSVGElement>(null)
  // Place that is being turned, and where the pointer was pressed to do so
  const turning = useRef<{ place: Place; from: Place } | null>(null)
  // The pointer is down and has not been dragged, so the place is picked once it is up
  const isTap = useRef(false)

  // A finger scrolls the page, except from the goal, and only this kind of listener can say so
  useEffect(() => {
    const keep = (event: TouchEvent) => {
      if ((event.target as Element).closest('.handle')) event.preventDefault()
    }
    const svg = drawing.current
    svg?.addEventListener('touchstart', keep, { passive: false })
    return () => svg?.removeEventListener('touchstart', keep)
  }, [])

  const locate = (event: PointerEvent<SVGSVGElement>): Place => {
    const screen = event.currentTarget.getBoundingClientRect()
    return { ...toMap({ x: event.clientX, y: event.clientY }, screen, box), yaw: robot?.yaw ?? 0 }
  }
  const press = (event: PointerEvent<SVGSVGElement>) => {
    // Not for a second finger
    if (!onPick || !event.isPrimary || event.button !== 0) return
    const from = locate(event)
    const isOnGoal = goal && (event.target as Element).closest('.handle')
    isTap.current = event.pointerType === 'touch' || Boolean(isOnGoal)
    if (isOnGoal) turning.current = { place: goal, from }
    else if (!isTap.current) turning.current = { place: from, from }
    if (turning.current) event.currentTarget.setPointerCapture(event.pointerId)
    if (!isTap.current) onPick(from)
  }
  const drag = (event: PointerEvent<SVGSVGElement>) => {
    if (!onPick || !event.isPrimary || !turning.current) return
    const { place, from } = turning.current
    const { x, y } = locate(event)
    if (Math.hypot(x - from.x, y - from.y) < SHORTEST_DRAG_M) return
    isTap.current = false
    onPick({ ...place, yaw: Math.atan2(y - place.y, x - place.x) })
  }
  const release = (event: PointerEvent<SVGSVGElement>) => {
    if (!event.isPrimary) return
    if (isTap.current) {
      const place = locate(event)
      // A goal that is only moved keeps its heading
      onPick?.({ ...place, yaw: turning.current?.place.yaw ?? place.yaw })
    }
    stop()
  }
  const stop = () => {
    isTap.current = false
    turning.current = null
  }
  const shown = goal ?? target

  return (
    <svg
      ref={drawing}
      className={onPick ? 'map pickable' : 'map'}
      viewBox={`${box.x} ${box.y} ${box.width} ${box.height}`}
      role="group"
      aria-label="Map of the warehouse"
      onPointerDown={press}
      onPointerMove={drag}
      onPointerUp={release}
      onPointerCancel={stop}
    >
      <Floor warehouse={warehouse} walls={walls} />
      {highlighted
        // An older map can have had others
        .filter((shelf) => warehouse.shelves.includes(shelf))
        .map((shelf) => {
          const { x, y } = placeOf(warehouse, shelf)
          return (
            <circle key={shelf} className="ring" cx={x} cy={-y} r={RING_M}>
              <title>{words(shelf)}</title>
            </circle>
          )
        })}
      {otherPath && <Trail path={otherPath} look="other" />}
      <Trail path={path} />
      <Marks warehouse={warehouse} inspections={inspections} />
      {shown && (
        <g className="goal">
          {robot && <line x1={robot.x} y1={-robot.y} x2={shown.x} y2={-shown.y} />}
          <g transform={at(shown)}>
            <circle r={0.24} />
            <path d={ARROW} />
          </g>
        </g>
      )}
      {robot && (
        <g className="robot" transform={at(robot)}>
          <circle r={0.24} />
          <path d={ARROW} />
        </g>
      )}
      <Spots incidents={incidents} />
      {goal && onPick && <circle className="handle" cx={goal.x} cy={-goal.y} />}
    </svg>
  )
}

const placeOf = (warehouse: Warehouse, shelf: string) =>
  middleOf(warehouse.waypoints.filter((waypoint) => waypoint.shelf === shelf))

const Floor = memo(({ warehouse, walls }: { warehouse: Warehouse; walls: string }) => {
  const bays = warehouse.stations.filter(({ name }) => !warehouse.shelves.includes(name))
  return (
    <>
      <path className="walls" d={walls} />
      {warehouse.shelves.map((shelf) => {
        const { x, y } = placeOf(warehouse, shelf)
        return (
          <text key={shelf} x={x} y={-y} className="name">
            {words(shelf).replace('shelf ', '')}
          </text>
        )
      })}
      {bays.map((bay) => {
        const { x, y } = ahead(bay, MARK_AHEAD_M)
        return (
          <text key={bay.name} x={x - BAY_LABEL_LEFT_M} y={-y - BAY_LABEL_M} className="name small">
            {words(bay.name)}
          </text>
        )
      })}
    </>
  )
})

const Trail = memo(({ path, look = '' }: { path: Place[]; look?: string }) => (
  <polyline className={`path ${look}`} points={path.map(({ x, y }) => `${x},${-y}`).join(' ')} />
))

// Points to where something went wrong, from above so that the robot can stand there
const SPOT_ABOVE_M = 0.26

const Spots = memo(({ incidents }: { incidents: Incident[] }) =>
  incidents.map(({ kind, number, x, y }) =>
    x === null || y === null ? null : (
      <g key={number} className="spot" role="img" aria-label={INCIDENTS[kind]}>
        <title>{INCIDENTS[kind]}</title>
        <path d={`M${x} ${-y - SPOT_ABOVE_M}l0.24 -0.4h-0.48z`} />
        <text x={x} y={-y - SPOT_ABOVE_M - 0.27}>
          !
        </text>
      </g>
    ),
  ),
)

type MarksProps = Required<Pick<Props, 'warehouse' | 'inspections'>>

const Marks = memo(({ warehouse, inspections }: MarksProps) => {
  // The last one for each marker counts
  const found = new Map(inspections.map((inspection) => [inspection.expected_marker, inspection]))
  return warehouse.waypoints.map((waypoint) => {
    const { x, y } = ahead(waypoint, MARK_AHEAD_M)
    const inspection = found.get(waypoint.marker_id)
    const look = inspection && INSPECTIONS[inspection.status]
    const label = `${words(waypoint.shelf)}, ${waypoint.side} side: ${look?.label ?? 'not inspected'}`
    return (
      <g
        key={waypoint.marker_id}
        className={`mark ${look?.tone ?? 'none'}`}
        role="img"
        aria-label={label}
      >
        <title>{label}</title>
        <circle cx={x} cy={-y} />
        {look && (
          <text x={x} y={-y}>
            {look.sign}
          </text>
        )}
      </g>
    )
  })
})
