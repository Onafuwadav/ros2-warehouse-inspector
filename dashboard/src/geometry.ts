// Map frame of the robot (m, y up) -> drawing (m, y down)

import type { Place, Warehouse } from './types'

// In the map, or as a robot sees it (m)
export interface Point {
  x: number
  y: number
}

export interface Box {
  x: number
  y: number
  width: number
  height: number
}

// Map pixels darker than this are walls or shelves, and those that are unknown are brighter
const DARKEST_UNKNOWN = 100
const MARGIN_M = 0.3

// saved map -> path around the walls, and the part of the drawing that holds them
export function drawWalls(map: Warehouse['map']): { path: string; box: Box } {
  const pixels = Uint8Array.from(atob(map.pixels), (c) => c.charCodeAt(0))
  const isWall = (row: number, column: number) =>
    (pixels[row * map.width + column] ?? 255) < DARKEST_UNKNOWN
  const size = map.resolution
  const top = -(map.y + map.height * size)
  const parts: string[] = []
  let [left, right, first, last] = [map.width, 0, map.height, 0]
  for (let row = 0; row < map.height; row++) {
    for (let column = 0; column < map.width; column++) {
      if (!isWall(row, column)) continue
      const start = column
      while (column < map.width && isWall(row, column)) column++
      left = Math.min(left, start)
      right = Math.max(right, column)
      first = Math.min(first, row)
      last = Math.max(last, row + 1)
      const x = (map.x + start * size).toFixed(3)
      const width = ((column - start) * size).toFixed(3)
      parts.push(`M${x} ${(top + row * size).toFixed(3)}h${width}v${size}h-${width}z`)
    }
  }
  if (parts.length === 0) {
    const [width, height] = [map.width * size, map.height * size]
    return { path: '', box: { x: map.x, y: top, width, height } }
  }
  return {
    path: parts.join(''),
    box: {
      x: map.x + left * size - MARGIN_M,
      y: top + first * size - MARGIN_M,
      width: (right - left) * size + 2 * MARGIN_M,
      height: (last - first) * size + 2 * MARGIN_M,
    },
  }
}

// Point on the screen, and where the drawing of box is on it -> map position (m)
export function toMap(point: Point, screen: Box, box: Box): Point {
  return {
    x: box.x + ((point.x - screen.x) / screen.width) * box.width,
    y: -(box.y + ((point.y - screen.y) / screen.height) * box.height),
  }
}

// place and distance (m) -> the point that far ahead of it
export const ahead = ({ x, y, yaw }: Place, distance: number) => ({
  x: x + distance * Math.cos(yaw),
  y: y + distance * Math.sin(yaw),
})

// place -> transform that puts a drawing made around 0, 0 and facing right there
export const at = ({ x, y, yaw }: Place) =>
  `translate(${x.toFixed(3)} ${(-y).toFixed(3)}) rotate(${((-yaw * 180) / Math.PI).toFixed(1)})`

// Points of a path closer than this to the one before are left out (m)
const MIN_STEP_M = 0.05

export const isStep = (from: Place | undefined, to: Place) =>
  !from || Math.hypot(to.x - from.x, to.y - from.y) >= MIN_STEP_M

// Path of a robot -> the points that are enough to draw it
export function thin<Point extends Place>(path: Point[]): Point[] {
  const kept: Point[] = []
  for (const point of path) if (isStep(kept.at(-1), point)) kept.push(point)
  return kept
}

// Middle of the places where the robot stands around a shelf
export function middleOf(places: Place[]) {
  const sum = places.reduce((a, b) => ({ x: a.x + b.x, y: a.y + b.y }), { x: 0, y: 0 })
  return { x: sum.x / places.length, y: sum.y / places.length }
}
