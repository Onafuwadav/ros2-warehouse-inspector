// What the 3D drawing hands to the graphics card, which the tests do not have

import { readFileSync } from 'node:fs'
import {
  BufferGeometry,
  type PerspectiveCamera,
  type Quaternion,
  type Scene,
  Vector3,
} from 'three'
import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { Drawing } from '../src/sim/drawing'
import { Simulation, type SimulationFile } from '../src/sim/Simulation'
import { warehouse } from './data'

const shown = vi.hoisted(() => ({ last: null as unknown, count: 0, calls: [] as unknown[] }))

vi.mock('three', async (load) => {
  class WebGLRenderer {
    domElement = document.createElement('canvas')
    setPixelRatio = () => undefined
    setSize = (...size: number[]) => shown.calls.push(size)
    forceContextLoss = () => shown.calls.push('forceContextLoss')
    dispose = () => shown.calls.push('dispose')
    render = (scene: Scene, camera: PerspectiveCamera) => {
      shown.last = { scene, camera }
      shown.count += 1
    }
  }
  return { ...(await load<typeof import('three')>()), WebGLRenderer }
})

const file: SimulationFile = JSON.parse(readFileSync('public/simulation.json', 'utf8'))

beforeEach(() => {
  // Draws only when a test asks for it
  vi.stubGlobal('requestAnimationFrame', (draw: () => void) => {
    next = draw
    return 1
  })
  vi.stubGlobal('cancelAnimationFrame', () => shown.calls.push('cancelAnimationFrame'))
  vi.stubGlobal('ResizeObserver', class {
    constructor(onResize: () => void) {
      resize = onResize
    }
    observe = () => undefined
    disconnect = () => shown.calls.push('disconnect')
  })
  shown.calls = []
  const pencil = { fillRect: () => undefined } as unknown as CanvasRenderingContext2D
  vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockReturnValue(pencil)
})
afterEach(() => {
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

let next: () => void
let resize: () => void

// Draws one picture, long after the last one so that it has caught up with the robot
function draw() {
  vi.spyOn(performance, 'now').mockReturnValue((time += 10000))
  next()
  return shown.last as { scene: Scene; camera: PerspectiveCamera }
}
let time = 1e6

// -> where the camera looks
const direction = (camera: PerspectiveCamera) => camera.getWorldDirection(new Vector3()).toArray()

const expectClose = (numbers: number[], others: number[]) =>
  numbers.forEach((number, i) => expect(number).toBeCloseTo(others[i] as number, 2))

test('the camera is on the robot or behind it, and looks where the robot looks', () => {
  const simulation = new Simulation(warehouse, file)
  const holder = document.createElement('div')
  const drawing = new Drawing(holder, simulation)
  simulation.robot.place = { x: 2, y: 1, yaw: Math.PI / 2 }
  const { scene, camera } = draw()
  expectClose(camera.position.toArray(), [2, 1.08, 0.21])
  expectClose(direction(camera), [0, 1, 0])
  drawing.view = 'behind'
  draw()
  expectClose(camera.position.toArray(), [2.4, 0.25, 0.78])
  expect(direction(camera)[1]).toBeGreaterThan(0.7)
  // With a shelf right behind the robot it comes closer
  simulation.robot.place = { x: 2.4, y: -0.5, yaw: Math.PI / 2 }
  const { x, y } = draw().camera.position
  expect(simulation.floor.distance({ x, y })).toBeGreaterThan(0.04)
  expect(y).toBeLessThan(-0.6)
  // Everything from the world file, the markers, light, floor, robot and boxes
  expect(scene.children).toHaveLength(file.solids.length + file.markers.length + 5)
  expect(holder.children).toHaveLength(1)
  const freed = vi.spyOn(BufferGeometry.prototype, 'dispose')
  shown.calls = []
  drawing.dispose()
  expect(holder.children).toHaveLength(0)
  expect(shown.calls).toEqual(['cancelAnimationFrame', 'disconnect', 'dispose', 'forceContextLoss'])
  expect(freed.mock.calls.length).toBeGreaterThan(file.solids.length)
})

test('the robot is only drawn from behind, and markers face away from their shelf', () => {
  const simulation = new Simulation(warehouse, file)
  const drawing = new Drawing(document.createElement('div'), simulation)
  const { scene } = draw()
  const robot = scene.children[3]
  expect(robot?.visible).toBe(false)
  drawing.view = 'behind'
  draw()
  expect(robot?.visible).toBe(true)
  const [marker] = scene.children.slice(-file.markers.length)
  expectClose(marker?.position.toArray() ?? [], file.markers[0]?.at ?? [0])
  // The first one is on the side of shelf A1 that looks to the middle of the warehouse
  expectClose(new Vector3(0, 0, 1).applyQuaternion(marker?.quaternion as Quaternion).toArray(), [0, -1, 0])
  expectClose(new Vector3(0, 1, 0).applyQuaternion(marker?.quaternion as Quaternion).toArray(), [0, 0, 1])
  drawing.dispose()
})

test('a picture is only drawn again if it would be another one', () => {
  const simulation = new Simulation(warehouse, file)
  const holder = document.createElement('div')
  vi.spyOn(holder, 'clientWidth', 'get').mockReturnValue(400)
  const drawing = new Drawing(holder, simulation)
  expect(shown.calls).toContainEqual([400, 300])
  draw()
  const { count } = shown
  draw()
  expect(shown.count).toBe(count)
  simulation.robot.place = { x: 0, y: 0, yaw: 0.1 }
  draw()
  expect(shown.count).toBe(count + 1)
  resize()
  draw()
  expect(shown.count).toBe(count + 2)
  holder.querySelector('canvas')?.dispatchEvent(new Event('webglcontextrestored'))
  draw()
  expect(shown.count).toBe(count + 3)
  drawing.dispose()
})

test('the picture turns the short way round', () => {
  const simulation = new Simulation(warehouse, file)
  simulation.robot.place = { x: 0, y: 0, yaw: 3.1 }
  const drawing = new Drawing(document.createElement('div'), simulation)
  draw()
  simulation.robot.place = { x: 0, y: 0, yaw: -3.1 }
  // After a time in which it only gets half way
  vi.spyOn(performance, 'now').mockReturnValue((time += 55))
  next()
  const { camera } = shown.last as { camera: PerspectiveCamera }
  expect(direction(camera)[0]).toBeLessThan(-0.99)
  drawing.dispose()
})

test('boxes stand in their slots, and one that is picked moves with the robot', () => {
  const simulation = new Simulation(warehouse, file)
  const drawing = new Drawing(document.createElement('div'), simulation)
  const { scene } = draw()
  const boxes = () => scene.children.at(4)?.children ?? []
  expect(boxes()).toHaveLength(6)
  expectClose(boxes()[0]?.position.toArray() ?? [], file.slots.shelf_A1?.[1] ?? [0])
  expect(scene.getObjectByName('box')).toBeUndefined()

  simulation.robot.place = { x: 5, y: 0, yaw: 0 }
  simulation.boxes = simulation.boxes.slice(1)
  simulation.carried = 'red'
  draw()
  expect(boxes()).toHaveLength(5)
  const [x = 0] = scene.getObjectByName('box')?.getWorldPosition(new Vector3()).toArray() ?? []
  expect(x).toBeGreaterThan(5)
  simulation.boxes = [...simulation.boxes]
  simulation.carried = null
  draw()
  expect(scene.getObjectByName('box')).toBeUndefined()
  drawing.dispose()
})
