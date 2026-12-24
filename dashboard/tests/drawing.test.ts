// What the 3D drawing hands to the graphics card, which the tests do not have

import { readFileSync } from 'node:fs'
import { type PerspectiveCamera, type Scene, Vector3 } from 'three'
import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { Drawing } from '../src/sim/drawing'
import { Simulation, type SimulationFile } from '../src/sim/Simulation'
import { warehouse } from './data'

const shown = vi.hoisted(() => ({ last: null as unknown, disposed: 0 }))

vi.mock('three', async (load) => {
  class WebGLRenderer {
    domElement = document.createElement('canvas')
    setPixelRatio = () => undefined
    setSize = () => undefined
    forceContextLoss = () => undefined
    render = (scene: Scene, camera: PerspectiveCamera) => {
      shown.last = { scene, camera }
    }
    dispose = () => {
      shown.disposed += 1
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
  vi.stubGlobal('ResizeObserver', class {
    observe = () => undefined
    disconnect = () => undefined
  })
  const pencil = { fillRect: () => undefined } as unknown as CanvasRenderingContext2D
  vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockReturnValue(pencil)
})
afterEach(() => {
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

let next: () => void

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
  drawing.dispose()
  expect(holder.children).toHaveLength(0)
  expect(shown.disposed).toBe(1)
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
