// Draws the simulated warehouse in 3D, as the robot's camera would see it or from behind the robot

import {
  AmbientLight,
  BoxGeometry,
  type BufferGeometry,
  CanvasTexture,
  Color,
  CylinderGeometry,
  DirectionalLight,
  Group,
  Matrix4,
  Mesh,
  MeshBasicMaterial,
  MeshLambertMaterial,
  NearestFilter,
  PerspectiveCamera,
  PlaneGeometry,
  Scene,
  SRGBColorSpace,
  Vector3,
  WebGLRenderer,
} from 'three'
import { ahead, type Point } from '../geometry'
import type { Place } from '../types'
import type { Simulation, SimulationFile } from './Simulation'
import { wrap } from './steering'

export type View = 'robot' | 'behind'

// Camera of the robot: how far ahead of its middle and how high (m), and its angle from top to
// bottom (degrees), which goes with 60 degrees from side to side in a 4 to 3 picture
const CAMERA_AHEAD_M = 0.08
const CAMERA_HEIGHT_M = 0.21
const CAMERA_ANGLE = 46.8
const ASPECT = 4 / 3
// Camera behind the robot and to its right, so that the arm does not hide the box, and the height
// and distance ahead of the point it looks at (m)
const BEHIND = { back: 0.75, right: 0.4, height: 0.78, ahead: 0.5, aim: 0.2 }
// Room that it keeps to shelves and walls (m), for which it comes closer to the robot
const BEHIND_ROOM_M = 0.05
// The picture follows the robot's steps smoothly, and is this much behind (s)
const LAG_S = 0.08
const MARKER_M = 0.2
// Way (m) and turn (rad) together that nobody would see
const SMALLEST_WAY = 1e-4
const FLOOR_M = 30
// Where the robot holds a box (m)
const GRIPPER = new Vector3(0.13, 0, 0.3)

// Look of the world in Gazebo, light and colours are set so that both cameras show about the same
const AMBIENT_LIGHT = 1.05
const SUNLIGHT = 1.75
const SKY = [0.8, 0.85, 0.9] as const
const FLOOR = [0.55, 0.55, 0.55] as const

type Three = readonly [number, number, number]

const paint = (colour: Three) =>
  new MeshLambertMaterial({ color: new Color(...colour) })

const block = (size: Three, colour: Three) => new Mesh(new BoxGeometry(...size), paint(colour))

// size is its width twice, and its height; it stands upright
function pillar([width, , height]: Three, colour: Three): Mesh {
  const geometry = new CylinderGeometry(width / 2, width / 2, height, 24)
  return new Mesh(geometry.rotateX(Math.PI / 2), paint(colour))
}

// marker -> its picture on a flat square that faces along yaw
function drawMarker({ at, yaw, squares }: SimulationFile['markers'][number]): Mesh {
  const across = Math.sqrt(squares.length)
  const canvas = document.createElement('canvas')
  canvas.width = canvas.height = across
  const pencil = canvas.getContext('2d') as CanvasRenderingContext2D
  Array.from(squares).forEach((square, i) => {
    pencil.fillStyle = square === '1' ? '#fff' : '#000'
    pencil.fillRect(i % across, Math.floor(i / across), 1, 1)
  })
  const map = new CanvasTexture(canvas)
  map.colorSpace = SRGBColorSpace
  map.magFilter = NearestFilter
  const mesh = new Mesh(new PlaneGeometry(MARKER_M, MARKER_M), new MeshBasicMaterial({ map }))
  const facing = new Vector3(Math.cos(yaw), Math.sin(yaw), 0)
  const up = new Vector3(0, 0, 1)
  mesh.applyMatrix4(new Matrix4().makeBasis(up.clone().cross(facing), up, facing))
  // A little off the shelf, so that it does not flicker
  mesh.position.set(...at).addScaledVector(facing, 0.002)
  return mesh
}

// -> simple likeness of the robot with its arm folded
function drawRobot(): Group {
  const robot = new Group()
  const add = (mesh: Mesh, x: number, y: number, z: number) => {
    mesh.position.set(x, y, z)
    robot.add(mesh)
    return mesh
  }
  const [dark, grey, blue] = [[0.03, 0.03, 0.04], [0.35, 0.37, 0.4], [0.05, 0.25, 0.7]] as const
  add(block([0.26, 0.26, 0.02], dark), -0.064, 0, 0.04)
  add(block([0.24, 0.24, 0.05], grey), -0.064, 0, 0.075)
  add(block([0.26, 0.26, 0.012], dark), -0.064, 0, 0.11)
  for (const y of [-0.144, 0.144]) {
    add(pillar([0.066, 0.066, 0.02], dark), 0, y, 0.033).rotateX(Math.PI / 2)
  }
  add(pillar([0.07, 0.07, 0.04], dark), -0.064, 0, 0.15)
  add(block([0.04, 0.05, 0.05], dark), 0.06, 0, 0.2)
  // Column and links of the arm
  add(block([0.045, 0.045, 0.2], dark), -0.02, 0, 0.21)
  add(block([0.05, 0.05, 0.06], blue), -0.02, 0, 0.34)
  add(block([0.11, 0.035, 0.03], dark), 0.04, 0, 0.35)
  for (const y of [-0.028, 0.028]) add(block([0.06, 0.008, 0.024], blue), 0.12, y, 0.33)
  return robot
}

export class Drawing {
  view: View = 'robot'
  private renderer: WebGLRenderer
  private scene = new Scene()
  private camera = new PerspectiveCamera(CAMERA_ANGLE, ASPECT, 0.02, 40)
  private robot = drawRobot()
  private boxes = new Group()
  // What was drawn last
  private drawn: { place: Place; boxes: Simulation['boxes'] | null; view: View | null }
  private frame = 0
  private last = performance.now()
  private observer: ResizeObserver

  // Raises an Error if the browser cannot draw in 3D
  constructor(
    private holder: HTMLElement,
    private simulation: Simulation,
  ) {
    this.renderer = new WebGLRenderer({ antialias: true })
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    const { file, robot } = simulation
    this.drawn = { place: robot.place, boxes: null, view: null }
    this.scene.background = new Color(...SKY)
    this.camera.up.set(0, 0, 1)
    const sun = new DirectionalLight(0xffffff, SUNLIGHT)
    sun.position.set(3, -2, 9)
    const floor = new Mesh(new PlaneGeometry(FLOOR_M, FLOOR_M), paint(FLOOR))
    this.scene.add(new AmbientLight(0xffffff, AMBIENT_LIGHT), sun, floor, this.robot, this.boxes)
    for (const { round, size, at, colour } of file.solids) {
      const mesh = (round ? pillar : block)(size, colour)
      mesh.position.set(...at)
      this.scene.add(mesh)
    }
    this.scene.add(...file.markers.map(drawMarker))
    // A phone can take the graphics card away from a page in the background, and the picture with it
    this.renderer.domElement.addEventListener('webglcontextrestored', () => {
      this.drawn.view = null
    })
    holder.append(this.renderer.domElement)
    this.observer = new ResizeObserver(() => this.fit())
    this.observer.observe(holder)
    this.fit()
    this.frame = requestAnimationFrame(this.draw)
  }

  dispose() {
    cancelAnimationFrame(this.frame)
    this.observer.disconnect()
    discard(this.scene)
    this.renderer.dispose()
    this.renderer.forceContextLoss()
    this.renderer.domElement.remove()
  }

  private fit() {
    const width = this.holder.clientWidth
    this.renderer.setSize(width, width / ASPECT)
    // That cleared the picture
    this.drawn.view = null
  }

  private draw = () => {
    this.frame = requestAnimationFrame(this.draw)
    const now = performance.now()
    const share = 1 - Math.exp(-(now - this.last) / 1000 / LAG_S)
    this.last = now
    const { place } = this.drawn
    const real = this.simulation.robot.place
    const next = {
      x: place.x + share * (real.x - place.x),
      y: place.y + share * (real.y - place.y),
      yaw: place.yaw + share * wrap(real.yaw - place.yaw),
    }
    const way = Math.hypot(next.x - place.x, next.y - place.y) + Math.abs(next.yaw - place.yaw)
    const isSame = this.drawn.boxes === this.simulation.boxes && this.drawn.view === this.view
    // Drawing the same picture again would only use up the battery
    if (isSame && way < SMALLEST_WAY) return
    this.drawn.place = next
    this.drawn.view = this.view
    this.robot.position.set(next.x, next.y, 0)
    this.robot.rotation.z = next.yaw
    this.stackBoxes()
    this.aim(next)
    this.renderer.render(this.scene, this.camera)
  }

  private aim(place: Place) {
    // The robot's own camera does not see the robot
    this.robot.visible = this.view === 'behind'
    if (this.view === 'robot') {
      const [eye, aim] = [ahead(place, CAMERA_AHEAD_M), ahead(place, 1)]
      this.camera.position.set(eye.x, eye.y, CAMERA_HEIGHT_M)
      this.camera.lookAt(aim.x, aim.y, CAMERA_HEIGHT_M)
    } else {
      const aim = ahead(place, BEHIND.ahead)
      const eye = this.findEye(place)
      this.camera.position.set(eye.x, eye.y, BEHIND.height)
      this.camera.lookAt(aim.x, aim.y, BEHIND.aim)
    }
  }

  // -> where the camera behind the robot is, which is never inside a shelf
  private findEye({ x, y, yaw }: Place): Point {
    const at = (share: number) => {
      const beside = ahead({ x, y, yaw: yaw - Math.PI / 2 }, share * BEHIND.right)
      return ahead({ ...beside, yaw }, -share * BEHIND.back)
    }
    let share = 1
    while (share > 0.1 && this.simulation.floor.distance(at(share)) < BEHIND_ROOM_M) share -= 0.05
    return at(share)
  }

  // Draws the boxes again after one was picked or placed
  private stackBoxes() {
    const { file, boxes, carried } = this.simulation
    if (this.drawn.boxes === boxes) return
    this.drawn.boxes = boxes
    const make = (colour: string) => block(file.box_size, file.colours[colour] ?? [1, 1, 1])
    for (const old of [this.boxes, this.robot.getObjectByName('box')]) {
      if (old) discard(old)
    }
    this.boxes.clear()
    this.robot.getObjectByName('box')?.removeFromParent()
    for (const { colour, station, slot } of boxes) {
      const at = file.slots[station]?.[slot]
      if (!at) continue
      const mesh = make(colour)
      mesh.position.set(...at)
      this.boxes.add(mesh)
    }
    if (carried) {
      const mesh = make(carried)
      mesh.name = 'box'
      mesh.position.copy(GRIPPER)
      this.robot.add(mesh)
    }
  }
}

// Frees the memory of the graphics card
function discard(object: { traverse: Group['traverse'] }) {
  object.traverse((part) => {
    const { geometry, material } = part as Partial<Mesh<BufferGeometry, MeshBasicMaterial>>
    geometry?.dispose()
    material?.map?.dispose()
    material?.dispose()
  })
}
