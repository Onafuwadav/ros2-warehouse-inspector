// What the backend sends and takes, described in backend/app/schemas.py

export interface Place {
  // Position in the map frame (m), and heading (rad)
  x: number
  y: number
  yaw: number
}

export interface Pose extends Place {
  stamp: string
  // Speed (m/s, rad/s)
  linear: number
  angular: number
}

export interface Waypoint extends Place {
  shelf: string
  side: string
  marker_id: number
}

export interface Station extends Place {
  name: string
}

export interface SavedMap {
  width: number
  height: number
  // Size of a pixel (m)
  resolution: number
  // Lower left corner in the map frame (m)
  x: number
  y: number
  // Brightness of each pixel, row by row from the top, in base64
  pixels: string
}

export interface Warehouse {
  map: SavedMap
  shelves: string[]
  waypoints: Waypoint[]
  stations: Station[]
  colours: string[]
}

export interface Robot {
  id: number
  name: string
  online: boolean
  last_seen_at: string | null
}

export type Kind = 'drive' | 'inspect' | 'move_box'

export type TaskRequest =
  | ({ kind: 'drive' } & Place)
  | { kind: 'inspect'; shelves: string[]; laps: number }
  | { kind: 'move_box'; colour: string; sources: string[]; destination: string }

export type TaskStatus =
  | 'pending'
  | 'sent'
  | 'running'
  | 'cancelling'
  | 'succeeded'
  | 'failed'
  | 'cancelled'

export interface Task {
  id: number
  robot_id: number
  // User, null if there is no such user any more
  created_by: number | null
  kind: Kind
  params: Record<string, unknown>
  status: TaskStatus
  detail: string
  created_at: string
  updated_at: string
}

export type RunStatus = 'running' | 'succeeded' | 'failed' | 'cancelled' | 'lost'

export interface Run {
  id: string
  robot_id: number
  task_id: number | null
  kind: Kind
  status: RunStatus
  started_at: string
  ended_at: string | null
}

export type InspectionStatus = 'ok' | 'missing' | 'blurry' | 'wrong_id' | 'nav_failed'

export interface RunSummary extends Run {
  distance_m: number
  inspections: Partial<Record<InspectionStatus, number>>
  markers_read: number
  markers_total: number
}

export interface Inspection {
  stamp: string
  shelf: string
  expected_marker: number
  observed_marker: number | null
  status: InspectionStatus
  // 0 if it could not be measured, and null in the simulation of the demo, which never does
  focus_score: number | null
  marker_error_m: number | null
  dwell_s: number
}

export type DeliveryOutcome =
  | 'delivered'
  | 'not_found'
  | 'pick_failed'
  | 'returned'
  | 'place_failed'
  | 'dock_failed'
  | 'canceled'
  | 'arm_failed'

export interface Delivery {
  stamp: string
  colour: string
  source: string | null
  destination: string
  outcome: DeliveryOutcome
  message: string
  pick_attempts: number
  duration_s: number
}

export type EventLevel = 'info' | 'warn' | 'error'

export interface RobotEvent {
  stamp: string
  level: EventLevel
  source: string
  code: string
  message: string
}

// Everything that one run reported
export interface Reports {
  poses: Pose[]
  inspections: Inspection[]
  deliveries: Delivery[]
  events: RobotEvent[]
}

interface Report<Type extends string, Data> {
  type: Type
  robot_id: number
  run_id: string | null
  data: Data
}

// Messages of /ws/dashboard
export type LiveMessage =
  | { type: 'logged_in' }
  | { type: 'robot'; robot_id: number; online: boolean }
  | { type: 'task'; task: Task }
  | { type: 'run'; run: Run }
  | Report<'pose', Pose>
  | Report<'inspection', Inspection>
  | Report<'delivery', Delivery>
  | Report<'event', RobotEvent>

// Cameras in backend/app/messages.py
export type CameraName = 'front' | 'wrist'

// Where the pages get their data from: a backend, a recorded run or a simulation
export interface Source {
  // Whether the robot takes no tasks
  readOnly: boolean
  // Time where the robot is (ms since 1970)
  now(): number
  getWarehouse(): Promise<Warehouse>
  getRobots(): Promise<Robot[]>
  // All that have not ended, and the last ones that have
  getTasks(robotId: number): Promise<Task[]>
  // Newest first
  getRuns(robotId: number, limit: number): Promise<Run[]>
  getRun(runId: string): Promise<RunSummary>
  getReports(runId: string): Promise<Reports>
  addTask(robotId: number, task: TaskRequest): Promise<Task>
  cancelTask(taskId: number): Promise<Task>
  // Calls back with each message and when the connection comes or goes, until the returned
  // function is called
  listen(onMessage: (message: LiveMessage) => void, onLost: () => void): () => void
  // Calls back with each new JPEG of the camera until the returned function is called
  // Only there if the robot sends pictures while it drives
  watch?(robotId: number, camera: CameraName, onPicture: (jpeg: Blob) => void): () => void
}
