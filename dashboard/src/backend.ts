// Data from the backend over HTTP and its WebSocket

import type {
  Assistant,
  CameraName,
  Incident,
  LiveMessage,
  Question,
  Recordings,
  Reports,
  Robot,
  Run,
  RunRecording,
  RunSummary,
  Source,
  Task,
  TaskRequest,
  Warehouse,
} from './types'

// Most rows that the backend sends at once
const PAGE_SIZE = 5000
// Waits between two tries to connect (ms), twice as long after each one that failed
const FIRST_WAIT_MS = 1000
const LONGEST_WAIT_MS = 30000
// The backend closes with this code when the login is not valid any more
const POLICY_VIOLATION = 1008

// Error of the backend, in words that can be shown
export class BackendError extends Error {
  // status is that of the response, undefined if there was none
  constructor(
    message: string,
    readonly status?: number,
  ) {
    super(message)
  }
}

// Response that is not OK -> why, in the backend's words if it gave some
async function describe(response: Response): Promise<string> {
  const body: unknown = await response.json().catch(() => null)
  const detail = (body as { detail?: unknown } | null)?.detail
  if (typeof detail === 'string') return detail
  if (Array.isArray(detail)) {
    return detail.map((e: { loc: string[]; msg: string }) => `${e.loc.at(-1)}: ${e.msg}`).join('; ')
  }
  return `The backend answered with ${response.status}`
}

// Throws BackendError if the backend cannot be reached
async function request(url: string, init: RequestInit): Promise<Response> {
  try {
    return await fetch(url, init)
  } catch {
    throw new BackendError('The backend cannot be reached')
  }
}

// Throws BackendError if the response is a refusal
async function check(response: Response): Promise<void> {
  if (!response.ok) throw new BackendError(await describe(response), response.status)
}

// Throws BackendError if the response is a refusal, or if it does not come from the backend
async function read<Answer>(response: Response): Promise<Answer> {
  await check(response)
  try {
    return (await response.json()) as Answer
  } catch {
    throw new BackendError('This is not the answer of the backend, its address may be wrong')
  }
}

// email and password -> token
// Throws BackendError if they are wrong
export async function logIn(url: string, email: string, password: string): Promise<string> {
  const response = await request(`${url}/auth/login`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ email, password }),
  })
  return (await read<{ access_token: string }>(response)).access_token
}

export class Backend implements Source {
  readOnly = false
  now = Date.now

  // onLoggedOut is called when the token is not valid any more
  constructor(
    private url: string,
    private token: string,
    private onLoggedOut: () => void,
  ) {}

  getWarehouse = () => this.call<Warehouse>('/warehouse')
  getRobots = () => this.call<Robot[]>('/robots')
  getTasks = async (robotId: number) => {
    const path = `/robots/${robotId}/tasks`
    const [last, open] = await Promise.all([
      this.call<Task[]>(`${path}?limit=20`),
      this.getAll<Task>(path, { only_open: 'true' }),
    ])
    const known = new Set(last.map(({ id }) => id))
    return [...last, ...open.filter(({ id }) => !known.has(id))]
  }
  getRuns = (robotId: number, limit: number) =>
    this.call<Run[]>(`/runs?robot_id=${robotId}&limit=${Math.min(limit, PAGE_SIZE)}`)
  // The id comes from the address of the page, so it can be anything
  getRun = (runId: string) => this.call<RunSummary>(`/runs/${encodeURIComponent(runId)}`)
  addTask = (robotId: number, task: TaskRequest) =>
    this.call<Task>(`/robots/${robotId}/tasks`, task)
  cancelTask = (taskId: number) => this.call<Task>(`/tasks/${taskId}/cancel`, {})

  assistant: Assistant = {
    getModel: async () => (await this.call<{ model: string | null }>('/assistant')).model,
    getQuestions: () => this.call<Question[]>('/questions'),
    ask: (text, follows) =>
      this.call<Question>('/questions', {
        text,
        follows,
        // Says where today begins
        time_zone: Intl.DateTimeFormat().resolvedOptions().timeZone,
      }),
    cancel: (questionId) => this.call<Question>(`/questions/${questionId}/cancel`, {}),
  }

  recordings: Recordings = {
    get: async (runId) => {
      try {
        return await this.call<RunRecording>(`/runs/${encodeURIComponent(runId)}/recording`)
      } catch (e) {
        if (e instanceof BackendError && e.status === 404) return null
        throw e
      }
    },
    getPicture: async (runId, camera, number) => {
      const path = `/runs/${encodeURIComponent(runId)}/recording/${camera}/${number}`
      const response = await this.send(path)
      await check(response)
      return response.blob()
    },
    getIncidents: (runId) => this.call<Incident[]>(`/runs/${encodeURIComponent(runId)}/incidents`),
    search: ({ robotId, kind, shelf }, limit) => {
      const query = new URLSearchParams({
        robot_id: String(robotId),
        limit: String(Math.min(limit, PAGE_SIZE)),
        ...(kind && { kind }),
        ...(shelf && { shelf }),
      })
      return this.call<Incident[]>(`/incidents?${query}`)
    },
  }

  async getReports(runId: string): Promise<Reports> {
    const path = `/runs/${encodeURIComponent(runId)}`
    const [poses, inspections, deliveries, events] = await Promise.all([
      this.getAll<Reports['poses'][number]>(`${path}/poses`),
      this.getAll<Reports['inspections'][number]>(`${path}/inspections`),
      this.getAll<Reports['deliveries'][number]>(`${path}/deliveries`),
      this.getAll<Reports['events'][number]>(`${path}/events`),
    ])
    return { poses, inspections, deliveries, events }
  }

  listen(onMessage: (message: LiveMessage) => void, onLost: () => void): () => void {
    const onData = (data: unknown) => onMessage(JSON.parse(data as string) as LiveMessage)
    return this.connect('/ws/dashboard', onData, onLost)
  }

  watch = (robotId: number, camera: CameraName, onPicture: (jpeg: Blob) => void) =>
    this.connect(`/ws/robots/${robotId}/cameras/${camera}`, (data, socket) => {
      // The answer to the login
      if (typeof data === 'string') return
      onPicture(new Blob([data as Blob], { type: 'image/jpeg' }))
      // Asks for the next one, so that a slow connection does not fall behind
      socket.send('next')
    })

  // path of a WebSocket -> function that ends the connection, which is made again if it is lost
  private connect(
    path: string,
    onData: (data: unknown, socket: WebSocket) => void,
    onLost = () => {},
  ): () => void {
    let socket: WebSocket
    let timer: ReturnType<typeof setTimeout> | undefined
    let wait = FIRST_WAIT_MS
    let stopped = false
    const open = () => {
      socket = new WebSocket(`${this.url.replace(/^http/, 'ws')}${path}`)
      socket.onopen = () => socket.send(JSON.stringify({ type: 'login', token: this.token }))
      socket.onmessage = (event) => {
        wait = FIRST_WAIT_MS
        onData(event.data, socket)
      }
      socket.onclose = (event) => {
        if (stopped) return
        onLost()
        if (event.code === POLICY_VIOLATION) {
          this.onLoggedOut()
          return
        }
        timer = setTimeout(open, wait)
        wait = Math.min(2 * wait, LONGEST_WAIT_MS)
      }
    }
    open()
    return () => {
      stopped = true
      clearTimeout(timer)
      socket.close()
    }
  }

  // All rows, however many there are
  private async getAll<Row>(path: string, filter: Record<string, string> = {}): Promise<Row[]> {
    const rows: Row[] = []
    for (;;) {
      const query = new URLSearchParams({
        ...filter,
        limit: String(PAGE_SIZE),
        offset: String(rows.length),
      })
      const page = await this.call<Row[]>(`${path}?${query}`)
      rows.push(...page)
      if (page.length < PAGE_SIZE) return rows
    }
  }

  // path, and what to post if anything -> answer
  // Throws BackendError if there is none, or if it is a refusal
  private async call<Answer>(path: string, body?: object): Promise<Answer> {
    return read(await this.send(path, body))
  }

  // The same -> response, which can be a refusal
  // Throws BackendError if there is none
  private async send(path: string, body?: object): Promise<Response> {
    const response = await request(this.url + path, {
      method: body ? 'POST' : 'GET',
      headers: { Authorization: `Bearer ${this.token}`, 'Content-Type': 'application/json' },
      body: body && JSON.stringify(body),
    })
    if (response.status === 401) this.onLoggedOut()
    return response
  }
}
