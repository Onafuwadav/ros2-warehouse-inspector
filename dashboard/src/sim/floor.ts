// Flat copy of the warehouse: what the laser sees, and the way to a goal

// As in learning/warehouse_sim.py, in which the network was trained

import type { Point } from '../geometry'
import type { Place } from '../types'
import { ANGLES, LASER_AHEAD_M } from './steering'

// Left, lower, right and upper side in the map (m)
export type Obstacle = [number, number, number, number]

const LASER_MAX_M = 20
// Robot and costmap as Nav2 has them (m, and 1/m)
const ROBOT_RADIUS_M = 0.22
const INFLATION_M = 0.3
const COST_SCALING = 10
const CELL_M = 0.05
// Cost of a free cell and share of the inflation on top, as in Nav2's planner
const FREE_COST = 50
const COST_FACTOR = 0.8
// Steps to neighbour cells, the knight's moves keep a path from zigzagging
const MOVES = [-2, -1, 0, 1, 2].flatMap((right) =>
  [-2, -1, 0, 1, 2]
    .filter((up) => Math.abs(up) + Math.abs(right) === 3 || Math.max(Math.abs(up), Math.abs(right)) === 1)
    .map((up) => ({ right, up, length: Math.hypot(right, up) })),
)
// Goals whose routes are kept, enough for all shelves
const KEPT_ROUTES = 32

interface Route {
  // Cost to go, and the next cell towards the goal, -1 at the goal itself
  costs: Float64Array
  next: Int32Array
}

// Cells to visit, the one with the least cost comes out first
class Queue {
  private items: { cost: number; cell: number }[] = []

  add(cost: number, cell: number) {
    const { items } = this
    let at = items.length
    while (at > 0) {
      const parent = (at - 1) >> 1
      const above = items[parent] as { cost: number; cell: number }
      if (above.cost <= cost) break
      items[at] = above
      at = parent
    }
    items[at] = { cost, cell }
  }

  // -> undefined if there is none left
  take() {
    const { items } = this
    const [first] = items
    const last = items.pop()
    if (!last || items.length === 0) return first
    let at = 0
    for (;;) {
      let child = 2 * at + 1
      const [left, right] = [items[child], items[child + 1]]
      if (!left) break
      if (right && right.cost < left.cost) child += 1
      const least = items[child] as { cost: number; cell: number }
      if (least.cost >= last.cost) break
      items[at] = least
      at = child
    }
    items[at] = last
    return first
  }
}

export class Floor {
  private low: Point
  private width: number
  private height: number
  // Cost of each cell, infinite where the robot does not fit
  private costs: Float64Array
  private routes = new Map<number, Route>()

  constructor(private obstacles: Obstacle[]) {
    const sides = [0, 1, 2, 3].map((i) => obstacles.map((obstacle) => obstacle[i] as number))
    const [left, lower, right, upper] = sides as [number[], number[], number[], number[]]
    this.low = { x: Math.min(...left), y: Math.min(...lower) }
    this.width = Math.ceil((Math.max(...right) - this.low.x) / CELL_M)
    this.height = Math.ceil((Math.max(...upper) - this.low.y) / CELL_M)
    this.costs = Float64Array.from({ length: this.width * this.height }, (_, cell) => {
      const room = this.room(this.middleOf(cell))
      if (room <= 0) return Number.POSITIVE_INFINITY
      const isInflated = room + ROBOT_RADIUS_M < INFLATION_M
      return FREE_COST + (isInflated ? COST_FACTOR * 252 * Math.exp(-COST_SCALING * room) : 0)
    })
  }

  // -> distance to the nearest obstacle (m), 0 inside one
  distance({ x, y }: Point): number {
    let nearest = Number.POSITIVE_INFINITY
    for (const [left, lower, right, upper] of this.obstacles) {
      const beside = Math.max(left - x, x - right, 0)
      nearest = Math.min(nearest, Math.hypot(beside, Math.max(lower - y, y - upper, 0)))
    }
    return nearest
  }

  // -> room around a robot in this place (m), 0 or less if it touches something
  room(point: Point): number {
    return this.distance(point) - ROBOT_RADIUS_M
  }

  // -> whether the robot can stand there, which is only inside the walls
  fits(point: Point): boolean {
    return this.cellAt(point) !== null && this.room(point) > 0
  }

  // -> range of every beam (m)
  scan({ x, y, yaw }: Place): number[] {
    const laser = { x: x + LASER_AHEAD_M * Math.cos(yaw), y: y + LASER_AHEAD_M * Math.sin(yaw) }
    return ANGLES.map((angle) => {
      // A beam along a side gives an infinite distance, which compares as it should
      const [alongX, alongY] = [1 / Math.cos(yaw + angle), 1 / Math.sin(yaw + angle)]
      let nearest = LASER_MAX_M
      for (const [left, lower, right, upper] of this.obstacles) {
        const [x0, x1] = [(left - laser.x) * alongX, (right - laser.x) * alongX]
        const [y0, y1] = [(lower - laser.y) * alongY, (upper - laser.y) * alongY]
        const enter = Math.max(Math.min(x0, x1), Math.min(y0, y1))
        const leave = Math.min(Math.max(x0, x1), Math.max(y0, y1))
        if (enter <= leave && leave > 0) nearest = Math.min(nearest, Math.max(enter, 0))
      }
      return nearest
    })
  }

  // -> path between two places, like Nav2's planner gives it
  // Raises an Error if there is no way
  plan(from: Point, goal: Point): Point[] {
    const { costs, next } = this.route(goal)
    let cell = this.nearestCell(from)
    if (costs[cell] === Number.POSITIVE_INFINITY) throw new Error('There is no way to the goal')
    const path: Point[] = []
    for (; cell >= 0; cell = next[cell] as number) path.push(this.middleOf(cell))
    path[path.length - 1] = { x: goal.x, y: goal.y }
    return path.length > 6 ? smooth(path) : path
  }

  // -> way left as the planner sees it, where a metre in the open is 1
  // Only the tests need it, to compare all routes to a goal with those of the Python code
  toGo(from: Point, goal: Point): number {
    return ((this.route(goal).costs[this.nearestCell(from)] as number) * CELL_M) / FREE_COST
  }

  private middleOf(cell: number): Point {
    const column = cell % this.width
    return {
      x: this.low.x + (column + 0.5) * CELL_M,
      y: this.low.y + ((cell - column) / this.width + 0.5) * CELL_M,
    }
  }

  // -> null outside the walls
  private cellAt({ x, y }: Point): number | null {
    const column = Math.floor((x - this.low.x) / CELL_M)
    const row = Math.floor((y - this.low.y) / CELL_M)
    const isInside = column >= 0 && column < this.width && row >= 0 && row < this.height
    return isInside ? row * this.width + column : null
  }

  // -> the cell of a point, or else the nearest one where the robot fits
  private nearestCell(point: Point): number {
    const own = this.cellAt(point)
    if (own !== null && this.costs[own] !== Number.POSITIVE_INFINITY) return own
    let nearest = 0
    let least = Number.POSITIVE_INFINITY
    this.costs.forEach((cost, cell) => {
      if (cost === Number.POSITIVE_INFINITY) return
      const { x, y } = this.middleOf(cell)
      const distance = Math.hypot(x - point.x, y - point.y)
      if (distance < least) [nearest, least] = [cell, distance]
    })
    return nearest
  }

  // goal -> the way there from every cell, by Dijkstra's algorithm
  private route(goal: Point): Route {
    const start = this.nearestCell(goal)
    const known = this.routes.get(start)
    if (known) return known
    const costs = new Float64Array(this.costs.length).fill(Number.POSITIVE_INFINITY)
    const next = new Int32Array(this.costs.length).fill(-1)
    const queue = new Queue()
    costs[start] = 0
    queue.add(0, start)
    for (let item = queue.take(); item; item = queue.take()) {
      const { cost, cell } = item
      if (cost > (costs[cell] as number)) continue
      const column = cell % this.width
      for (const { right, up, length } of MOVES) {
        const other = cell + up * this.width + right
        if (column + right < 0 || column + right >= this.width) continue
        const step = ((this.costs[cell] as number) + (this.costs[other] ?? Number.POSITIVE_INFINITY)) / 2
        const total = cost + step * length
        if (total >= (costs[other] ?? 0)) continue
        costs[other] = total
        next[other] = cell
        queue.add(total, other)
      }
    }
    if (this.routes.size >= KEPT_ROUTES) this.routes.clear()
    const route = { costs, next }
    this.routes.set(start, route)
    return route
  }
}

// path -> each point as the mean of five around it, only the ends stay
function smooth(path: Point[]): Point[] {
  const last = path.length - 1
  return path.map((point, i) => {
    if (i === 0 || i === last) return point
    const around = [-2, -1, 0, 1, 2].map((step) => path[Math.min(last, Math.max(0, i + step))] as Point)
    return {
      x: around.reduce((sum, { x }) => sum + x, 0) / around.length,
      y: around.reduce((sum, { y }) => sum + y, 0) / around.length,
    }
  })
}
