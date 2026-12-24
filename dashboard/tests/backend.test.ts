// Requests to the backend, and the live connection

import { afterEach, beforeEach, expect, test, vi } from 'vitest'
import { Backend, logIn } from '../src/backend'
import { makePose, makeTask } from './data'

const answer = (status: number, body: unknown) =>
  new Response(typeof body === 'string' ? body : JSON.stringify(body), { status })

const fetched = vi.fn<typeof fetch>()

class FakeSocket {
  static all: FakeSocket[] = []
  sent: string[] = []
  isClosed = false
  onopen = () => {}
  onmessage: (event: { data: unknown }) => void = () => {}
  onclose: (event: { code: number }) => void = () => {}
  constructor(public url: string) {
    FakeSocket.all.push(this)
  }
  send(text: string) {
    this.sent.push(text)
  }
  close() {
    this.isClosed = true
    this.onclose({ code: 1005 })
  }
}

beforeEach(() => {
  vi.useFakeTimers()
  vi.stubGlobal('fetch', fetched)
  vi.stubGlobal('WebSocket', FakeSocket)
  FakeSocket.all = []
  fetched.mockReset()
})
afterEach(() => {
  vi.useRealTimers()
  vi.unstubAllGlobals()
})

const makeBackend = (onLoggedOut = () => {}) =>
  new Backend('https://example.com', 'secret', onLoggedOut)

test('login gives a token or says what is wrong', async () => {
  fetched.mockResolvedValueOnce(answer(200, { access_token: 'secret' }))
  expect(await logIn('https://example.com', 'me@example.com', 'pw')).toBe('secret')
  const [url, init] = fetched.mock.calls[0] ?? []
  expect(url).toBe('https://example.com/auth/login')
  expect(JSON.parse(init?.body as string)).toEqual({ email: 'me@example.com', password: 'pw' })
  fetched.mockResolvedValueOnce(answer(401, { detail: 'Wrong email or password' }))
  await expect(logIn('', 'a', 'b')).rejects.toThrow('Wrong email or password')
})

test('requests carry the token, and post only when there is something to post', async () => {
  fetched.mockImplementation(async () => answer(200, []))
  const backend = makeBackend()
  await backend.getRuns(3, 51)
  await backend.addTask(3, { kind: 'inspect', shelves: [], laps: 2 })
  await backend.cancelTask(9)
  const calls = fetched.mock.calls.map(([url, init]) => [url, init?.method, init?.body])
  expect(calls).toEqual([
    ['https://example.com/runs?robot_id=3&limit=51', 'GET', undefined],
    [
      'https://example.com/robots/3/tasks',
      'POST',
      '{"kind":"inspect","shelves":[],"laps":2}',
    ],
    ['https://example.com/tasks/9/cancel', 'POST', '{}'],
  ])
  const headers = fetched.mock.calls[0]?.[1]?.headers as Record<string, string>
  expect(headers.Authorization).toBe('Bearer secret')
})

test('questions go to the assistant with the time zone of the browser', async () => {
  fetched.mockImplementation(async () => answer(200, { model: 'small:4b' }))
  const { assistant } = makeBackend()
  expect(await assistant.getModel()).toBe('small:4b')
  await assistant.getQuestions()
  await assistant.ask('Why?', 7)
  await assistant.cancel(8)
  const time_zone = Intl.DateTimeFormat().resolvedOptions().timeZone
  const calls = fetched.mock.calls.map(([url, init]) => [
    String(url).replace('https://example.com', ''),
    init?.method,
    init?.body && JSON.parse(init.body as string),
  ])
  expect(calls).toEqual([
    ['/assistant', 'GET', undefined],
    ['/questions', 'GET', undefined],
    ['/questions', 'POST', { text: 'Why?', follows: 7, time_zone }],
    ['/questions/8/cancel', 'POST', {}],
  ])
})

test.each([
  [422, { detail: 'The robot does not fit' }, 'The robot does not fit'],
  [
    422,
    { detail: [{ loc: ['body', 'laps'], msg: 'too large' }, { loc: ['body', 'x'], msg: 'missing' }] },
    'laps: too large; x: missing',
  ],
  [502, '<html>', 'The backend answered with 502'],
  [200, '<html>', 'its address may be wrong'],
])('refusal or wrong answer %d is explained', async (status, body, reason) => {
  fetched.mockResolvedValueOnce(answer(status, body))
  await expect(makeBackend().getRobots()).rejects.toThrow(reason)
})

test('backend that is off is told', async () => {
  fetched.mockRejectedValueOnce(new TypeError('Failed to fetch'))
  await expect(makeBackend().getRobots()).rejects.toThrow('The backend cannot be reached')
})

test('login that has expired logs out', async () => {
  const onLoggedOut = vi.fn()
  fetched.mockResolvedValueOnce(answer(401, { detail: 'Not logged in' }))
  await expect(makeBackend(onLoggedOut).getRobots()).rejects.toThrow('Not logged in')
  expect(onLoggedOut).toHaveBeenCalledOnce()
})

test('open tasks are found however many there are', async () => {
  const last = [makeTask({ id: 40 }), makeTask({ id: 39, status: 'failed' })]
  const open = [makeTask({ id: 40 }), makeTask({ id: 3, status: 'running' })]
  fetched.mockImplementation(async (url) =>
    answer(200, new URL(url as string).searchParams.get('only_open') ? open : last),
  )
  const tasks = await makeBackend().getTasks(3)
  expect(tasks.map(({ id }) => id)).toEqual([40, 39, 3])
  expect(new URL(fetched.mock.calls[0]?.[0] as string).pathname).toBe('/robots/3/tasks')
})

test('odd ids and long lists are asked for in a way the backend understands', async () => {
  fetched.mockImplementation(async () => answer(200, []))
  const backend = makeBackend()
  await backend.getRun('?x')
  await backend.getReports('../robots')
  await backend.getRuns(1, 5001)
  const urls = fetched.mock.calls.map(([url]) => url as string)
  expect(urls[0]).toBe('https://example.com/runs/%3Fx')
  expect(urls[1]).toContain('/runs/..%2Frobots/poses?')
  expect(urls.at(-1)).toBe('https://example.com/runs?robot_id=1&limit=5000')
})

test('a run without a recording has none, and other refusals are told', async () => {
  const { recordings } = makeBackend()
  fetched.mockResolvedValueOnce(answer(200, { length_s: 9 }))
  expect(await recordings.get('a/b')).toEqual({ length_s: 9 })
  expect(fetched.mock.calls[0]?.[0]).toBe('https://example.com/runs/a%2Fb/recording')
  fetched.mockResolvedValueOnce(answer(404, { detail: 'This run has no recording' }))
  expect(await recordings.get('run-1')).toBeNull()
  fetched.mockResolvedValueOnce(answer(500, 'oops'))
  await expect(recordings.get('run-1')).rejects.toThrow('The backend answered with 500')
  fetched.mockRejectedValueOnce(new TypeError('Failed to fetch'))
  await expect(recordings.get('run-1')).rejects.toThrow('The backend cannot be reached')
})

test('pictures of a recording are fetched with the token', async () => {
  const { recordings } = makeBackend()
  fetched.mockResolvedValueOnce(answer(200, 'jpeg'))
  expect((await recordings.getPicture('run-1', 'front', 7)).size).toBe(4)
  expect(fetched.mock.calls[0]?.[0]).toBe('https://example.com/runs/run-1/recording/front/7')
  const headers = fetched.mock.calls[0]?.[1]?.headers as Record<string, string>
  expect(headers.Authorization).toBe('Bearer secret')
  fetched.mockResolvedValueOnce(answer(404, { detail: 'Picture not found' }))
  await expect(recordings.getPicture('run-1', 'front', 8)).rejects.toThrow('Picture not found')
})

test('incidents are searched with only what was chosen', async () => {
  fetched.mockImplementation(async () => answer(200, []))
  const { recordings } = makeBackend()
  await recordings.getIncidents('run-1')
  await recordings.search({ robotId: 3 }, 51)
  await recordings.search({ robotId: 3, kind: 'stuck', shelf: 'shelf_A1' }, 90_000)
  expect(fetched.mock.calls.map(([url]) => (url as string).slice(19))).toEqual([
    '/runs/run-1/incidents',
    '/incidents?robot_id=3&limit=51',
    '/incidents?robot_id=3&limit=5000&kind=stuck&shelf=shelf_A1',
  ])
})

test('long runs are fetched in pages', async () => {
  const poses = Array.from({ length: 5001 }, (_, i) => makePose(i, i))
  fetched.mockImplementation(async (url) => {
    const { pathname, searchParams } = new URL(url as string)
    const offset = Number(searchParams.get('offset'))
    const rows = pathname.endsWith('/poses') ? poses : []
    return answer(200, rows.slice(offset, offset + Number(searchParams.get('limit'))))
  })
  const reports = await makeBackend().getReports('run-1')
  expect(reports.poses.map(({ x }) => x)).toEqual(poses.map(({ x }) => x))
  expect(reports.events).toEqual([])
})

test('live connection logs in and passes messages on', () => {
  const onMessage = vi.fn()
  const stop = makeBackend().listen(onMessage, () => {})
  const [socket] = FakeSocket.all
  expect(socket?.url).toBe('wss://example.com/ws/dashboard')
  socket?.onopen()
  expect(socket?.sent).toEqual(['{"type":"login","token":"secret"}'])
  socket?.onmessage({ data: '{"type":"logged_in"}' })
  expect(onMessage).toHaveBeenCalledWith({ type: 'logged_in' })
  stop()
  expect(socket?.isClosed).toBe(true)
  vi.advanceTimersByTime(60000)
  expect(FakeSocket.all).toHaveLength(1)
})

test('pictures of a camera come one after the other', async () => {
  const pictures: Blob[] = []
  const stop = makeBackend().watch(3, 'wrist', (jpeg) => pictures.push(jpeg))
  const [socket] = FakeSocket.all
  expect(socket?.url).toBe('wss://example.com/ws/robots/3/cameras/wrist')
  socket?.onopen()
  expect(socket?.sent).toEqual(['{"type":"login","token":"secret"}'])
  socket?.onmessage({ data: '{"type":"logged_in"}' })
  expect(pictures).toEqual([])
  expect(socket?.sent).toHaveLength(1)
  socket?.onmessage({ data: new Blob(['picture']) })
  expect(pictures.map(({ type }) => type)).toEqual(['image/jpeg'])
  expect(await pictures[0]?.text()).toBe('picture')
  // Which the backend waits for before it sends another one
  expect(socket?.sent.slice(1)).toEqual(['next'])
  socket?.onclose({ code: 1006 })
  vi.advanceTimersByTime(1000)
  expect(FakeSocket.all).toHaveLength(2)
  stop()
  expect(FakeSocket.all[1]?.isClosed).toBe(true)
})

test('connection that is given up while it waits for the next try stays closed', () => {
  const stop = makeBackend().listen(() => {}, () => {})
  FakeSocket.all[0]?.onclose({ code: 1006 })
  stop()
  vi.advanceTimersByTime(60000)
  expect(FakeSocket.all).toHaveLength(1)
})

test('lost connection is tried again, after longer and longer waits', () => {
  const onLost = vi.fn()
  makeBackend().listen(() => {}, onLost)
  const lose = () => FakeSocket.all.at(-1)?.onclose({ code: 1006 })
  lose()
  expect(onLost).toHaveBeenCalledOnce()
  vi.advanceTimersByTime(1000)
  expect(FakeSocket.all).toHaveLength(2)
  lose()
  vi.advanceTimersByTime(1999)
  expect(FakeSocket.all).toHaveLength(2)
  vi.advanceTimersByTime(1)
  expect(FakeSocket.all).toHaveLength(3)
  // A message shows that it works again
  FakeSocket.all.at(-1)?.onmessage({ data: '{"type":"logged_in"}' })
  lose()
  vi.advanceTimersByTime(1000)
  expect(FakeSocket.all).toHaveLength(4)
  // 2, 4, 8 and 16 s, and never more than 30 s
  for (const wait of [2000, 4000, 8000, 16000, 30000, 30000]) {
    const count = FakeSocket.all.length
    lose()
    vi.advanceTimersByTime(wait - 1)
    expect(FakeSocket.all).toHaveLength(count)
    vi.advanceTimersByTime(1)
    expect(FakeSocket.all).toHaveLength(count + 1)
  }
})

test('connection refused for its login is not tried again', () => {
  const onLoggedOut = vi.fn()
  makeBackend(onLoggedOut).listen(() => {}, () => {})
  FakeSocket.all[0]?.onclose({ code: 1008 })
  vi.advanceTimersByTime(60000)
  expect(onLoggedOut).toHaveBeenCalledOnce()
  expect(FakeSocket.all).toHaveLength(1)
})
