// Map frame to drawing and back

import { expect, test } from 'vitest'
import { ahead, at, drawWalls, middleOf, thin, toMap } from '../src/geometry'
import { encode, warehouse } from './data'

test('walls are drawn where the map has them, with y pointing down', () => {
  const { path, box } = drawWalls(warehouse.map)
  // Top wall, which is 2 m up in the map frame
  expect(path.startsWith('M-1.000 -2.000h6.000v1h-6.000z')).toBe(true)
  // Two rows with a wall at each end between the top and the bottom
  expect(path.match(/M/g)).toHaveLength(6)
  expect(box).toEqual({ x: -1.3, y: -2.3, width: 6.6, height: 4.6 })
})

test('unknown places around the walls are left out', () => {
  const pixels = btoa('\xcd'.repeat(4) + '\xcd\0\xfe\xcd' + '\xcd'.repeat(4))
  const map = { width: 4, height: 3, resolution: 0.5, x: 0, y: 0, pixels }
  const { path, box } = drawWalls(map)
  expect(path).toBe('M0.500 -1.000h0.500v0.5h-0.500z')
  expect(box.x).toBeCloseTo(0.2)
  expect(box.width).toBeCloseTo(1.1)
})

test('point on the screen is a place on the map', () => {
  const screen = { x: 100, y: 50, width: 660, height: 460 }
  const { box } = drawWalls(warehouse.map)
  const corner = toMap({ x: 100, y: 50 }, screen, box)
  expect(corner.x).toBeCloseTo(-1.3)
  expect(corner.y).toBeCloseTo(2.3)
  // 100 pixels are 1 m
  const place = toMap({ x: 330, y: 380 }, screen, box)
  expect(place.x).toBeCloseTo(1)
  expect(place.y).toBeCloseTo(-1)
})

test('places are turned against the clock', () => {
  expect(at({ x: 1, y: 2, yaw: Math.PI / 2 })).toBe('translate(1.000 -2.000) rotate(-90.0)')
  const point = ahead({ x: 1, y: 2, yaw: Math.PI / 2 }, 0.5)
  expect(point.x).toBeCloseTo(1)
  expect(point.y).toBeCloseTo(2.5)
  expect(middleOf([{ x: 0, y: 2, yaw: 0 }, { x: 4, y: 0, yaw: 1 }])).toEqual({ x: 2, y: 1 })
})

test('path keeps only points that are apart', () => {
  const path = [0, 0.02, 0.04, 0.06, 0.1, 0.12].map((x) => ({ x, y: 0, yaw: 0 }))
  expect(thin(path).map(({ x }) => x)).toEqual([0, 0.06, 0.12])
  expect(thin([])).toEqual([])
})

test('map that has no walls does not break the drawing', () => {
  const map = { ...warehouse.map, pixels: encode(['......', '......', '......', '......']) }
  expect(drawWalls(map)).toEqual({ path: '', box: { x: -1, y: -2, width: 6, height: 4 } })
})
