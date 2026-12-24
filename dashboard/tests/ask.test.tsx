// The page with questions to the assistant, as someone uses it

import { act, cleanup, render, screen, waitFor, within } from '@testing-library/react'
import userEvent from '@testing-library/user-event'
import { afterEach, expect, test, vi } from 'vitest'
import { Pages } from '../src/App'
import { describeLookup, listShelves, put, show, splitAnswer } from '../src/questions'
import { RecordedAnswers } from '../src/recordedAnswers'
import type { Assistant, LiveMessage, Question } from '../src/types'
import { WarehouseMap } from '../src/WarehouseMap'
import { makeQuestion, makeSource, stamp, warehouse } from './data'

afterEach(() => {
  cleanup()
  vi.useRealTimers()
  window.location.hash = ''
})

// Shows the page with these questions, connected unless told otherwise
async function open(questions: Question[], fields: Partial<Assistant> = {}, connects = true) {
  window.location.hash = '#/ask'
  const assistant = {
    getModel: async () => 'small:4b',
    getQuestions: vi.fn(async () => questions),
    ask: vi.fn(async (text: string) => makeQuestion({ text })),
    cancel: vi.fn(async () => makeQuestion({ status: 'cancelled' })),
    ...fields,
  }
  const made = makeSource({ assistant })
  render(<Pages source={made.source} />)
  await screen.findByRole('navigation')
  if (connects) {
    await screen.findByText('Loading the questions')
    await act(async () => made.send({ type: 'logged_in' }))
  }
  return { ...made, assistant, user: userEvent.setup() }
}

const field = () => screen.getByRole<HTMLInputElement>('textbox', { name: 'Question' })

test('an answer links to the runs it is based on, and shows what was looked up', async () => {
  await open([makeQuestion()])
  expect(await screen.findByRole('heading', { name: 'Which shelf failed?' })).toBeTruthy()
  const link = screen.getByRole('link', { name: '[2]' })
  expect(link.getAttribute('href')).toBe('#/runs/run-1')
  expect(link.closest('p')?.textContent).toBe('Shelf B1 was blurry [2][1].')
  expect(link.getAttribute('title')).toBe('shelf B1, marker 4: blurry')
  // A source that is not a single run has no page
  expect(screen.queryByRole('link', { name: '[1]' })).toBeNull()
  const sources = within(screen.getByRole('list', { name: 'Sources' })).getAllByRole('listitem')
  expect(sources.map(({ textContent }) => textContent)).toEqual([
    '[1] shelf B1: 1 of 2 failed',
    '[2] shelf B1, marker 4: blurry',
  ])
  const lookup = screen.getByText('All shelves compared: last 7 days').closest('details')
  const rows = within(lookup as HTMLElement).getAllByRole('row', { hidden: true })
  expect(rows.map((row) => [...row.children].map(({ textContent }) => textContent))).toEqual([
    ['source', 'shelf', 'by result', 'mean focus score'],
    ['[1]', 'shelf B1', 'blurry: 1', ''],
    ['[3]', 'shelf A1', '', ''],
  ])
  expect(lookup?.textContent).toContain('not inspectednone')
  expect(screen.getByText(/small:4b, took 1 min 05 s/)).toBeTruthy()
  expect(screen.queryByRole('note')).toBeNull()
  // Only a question without an answer needs to say how it stands
  expect(document.querySelector('.pill')).toBeNull()
  expect(screen.getByRole('link', { name: 'Ask' }).getAttribute('aria-current')).toBe('page')
})

test('the map points out the shelves of the answer', async () => {
  const other = makeQuestion({ id: 2, text: 'And A1?', answer: 'It was fine [3].' })
  const { user, send } = await open([other, makeQuestion()])
  await screen.findByRole('heading', { name: 'And A1?' })
  const rings = () => [...document.querySelectorAll('.ring')].map(({ textContent }) => textContent)
  expect(rings()).toEqual(['shelf A1'])
  await user.click(screen.getByRole('button', { name: 'Show on the map' }))
  expect(rings()).toEqual(['shelf B1'])
  // A new question brings its own shelves
  await user.type(field(), 'And now?{Enter}')
  const newest = makeQuestion({ id: 3, text: 'And now?', answer: 'It was fine [3].' })
  act(() => send({ type: 'question', question: newest }))
  expect(rings()).toEqual(['shelf A1'])
})

test('a shelf is pointed out in the middle of its two places', () => {
  const place = { shelf: 'shelf_A1', side: 'aisle', marker_id: 0, x: 1, y: 0, yaw: 0 }
  const waypoints = [place, { ...place, y: 1 }]
  render(<WarehouseMap warehouse={{ ...warehouse, waypoints }} highlighted={['shelf_A1']} />)
  const ring = document.querySelector('.ring')
  // In the drawing up is minus
  expect([ring?.getAttribute('cx'), ring?.getAttribute('cy')]).toEqual(['1', '-0.5'])
})

test('a shelf that is not on the map is not pointed out', async () => {
  const sources = [{ number: 1, label: 'shelf Z9', run_id: null, shelf: 'shelf_Z9', at: null }]
  await open([makeQuestion({ answer: 'Z9 was fine [1].', sources })])
  await screen.findByText('shelf Z9')
  expect(screen.queryByRole('button', { name: 'Show on the map' })).toBeNull()
  expect(document.querySelector('.ring')).toBeNull()
})

test('a source with a moment leads there', async () => {
  const source = { number: 1, label: 'stuck, 12:20', run_id: 'run-1', shelf: null, at: stamp(20) }
  await open([makeQuestion({ answer: 'It was stuck [1].', sources: [source] })])
  const link = await screen.findByRole('link', { name: 'stuck, 12:20' })
  expect(link.getAttribute('href')).toBe(`#/runs/run-1?at=${encodeURIComponent(stamp(20))}`)
})

test('what the data does not confirm is marked', async () => {
  await open([makeQuestion({ doubts: ['7 is not in what was looked up', 'It names no source'] })])
  const note = await screen.findByRole('note')
  expect(note.textContent).toBe(
    'Not confirmed by the data: 7 is not in what was looked up; It names no source',
  )
})

test('a question is sent, and its answer appears step by step', async () => {
  const { assistant, send, user } = await open([])
  expect(await screen.findByRole('button', { name: 'Were all boxes delivered?' })).toBeTruthy()
  expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Ask' }).disabled).toBe(true)
  await user.type(field(), 'Which shelf failed?')
  await user.click(screen.getByRole('button', { name: 'Ask' }))
  expect(assistant.ask).toHaveBeenCalledExactlyOnceWith('Which shelf failed?', null)
  await waitFor(() => expect(field().value).toBe(''))

  const running = { status: 'running', answer: '', ended_at: null } as const
  const tell = (question: Question) => act(() => send({ type: 'question', question }))
  tell(makeQuestion({ ...running, status: 'waiting', lookups: [], sources: [] }))
  expect(screen.getByText('waiting')).toBeTruthy()
  expect(screen.queryByRole('button', { name: 'Were all boxes delivered?' })).toBeNull()
  tell(makeQuestion(running))
  expect(screen.getByText('All shelves compared: last 7 days')).toBeTruthy()
  expect(screen.queryByRole('list', { name: 'Sources' })).toBeNull()
  await user.click(screen.getByRole('button', { name: 'Cancel' }))
  expect(assistant.cancel).toHaveBeenCalledWith(1)
  tell(makeQuestion())
  expect(screen.getAllByRole('heading', { name: 'Which shelf failed?' })).toHaveLength(1)
  expect(screen.queryByText('running')).toBeNull()
  expect(screen.queryByRole('button', { name: 'Cancel' })).toBeNull()
})

test('a question can go on from an answer, or not after all', async () => {
  const { assistant, send, user } = await open([makeQuestion({ id: 5 })])
  await user.click(await screen.findByRole('button', { name: 'Ask more about this' }))
  expect(screen.getByText(/Goes on from "Which shelf failed\?"/)).toBeTruthy()
  await user.type(field(), 'Why?{Enter}')
  expect(assistant.ask).toHaveBeenCalledWith('Why?', 5)
  await waitFor(() => expect(screen.queryByText(/Goes on from/)).toBeNull())
  act(() => send({ type: 'question', question: makeQuestion({ id: 6, text: 'Why?', follows: 5 }) }))
  expect(screen.getByText('After "Which shelf failed?"')).toBeTruthy()

  await user.click(screen.getAllByRole('button', { name: 'Ask more about this' })[0] as HTMLElement)
  await user.click(screen.getByRole('button', { name: 'Start anew' }))
  await user.type(field(), 'And now?{Enter}')
  expect(assistant.ask).toHaveBeenLastCalledWith('And now?', null)
})

test('a question that was refused stays in the field', async () => {
  const refuse = vi.fn(async () => {
    throw new Error('Too many questions are waiting')
  })
  const { user } = await open([], { ask: refuse })
  await user.type(field(), 'Why?{Enter}')
  expect((await screen.findByRole('alert')).textContent).toBe('Too many questions are waiting')
  expect(field().value).toBe('Why?')
  refuse.mockResolvedValueOnce(makeQuestion() as never)
  await user.type(field(), '{Enter}')
  await waitFor(() => expect(screen.queryByRole('alert')).toBeNull())
})

test('nothing else can be asked while a question is sent', async () => {
  let answer: () => void = () => undefined
  const send = vi.fn(() => new Promise<Question>((resolve) => { answer = () => resolve(makeQuestion()) }))
  const { user } = await open([], { ask: send })
  await user.dblClick(await screen.findByRole('button', { name: 'Were all boxes delivered?' }))
  await user.type(field(), 'Why?{Enter}')
  expect(send).toHaveBeenCalledTimes(1)
  await act(async () => answer())
  await user.type(field(), '{Enter}')
  expect(send).toHaveBeenCalledTimes(2)
})

test('a question that cannot be cancelled says why', async () => {
  const refuse = async () => {
    throw new Error('The question is not being answered')
  }
  const { user } = await open([makeQuestion({ status: 'running' })], { cancel: refuse })
  await user.click(await screen.findByRole('button', { name: 'Cancel' }))
  expect((await screen.findByRole('alert')).textContent).toBe('The question is not being answered')
})

test('what is typed while a question is sent stays', async () => {
  let answer: () => void = () => undefined
  const send = () => new Promise<Question>((resolve) => { answer = () => resolve(makeQuestion()) })
  const { user } = await open([], { ask: send })
  await user.type(field(), 'First?{Enter} Second')
  await act(async () => answer())
  expect(field().value).toBe('First? Second')
})

test('a blank question is not sent, and none is longer than the backend allows', async () => {
  const { assistant, user } = await open([])
  await user.type(field(), '   {Enter}')
  expect(assistant.ask).not.toHaveBeenCalled()
  expect(field().maxLength).toBe(500)
})

test('a question without an answer says why', async () => {
  const failed = { status: 'failed', answer: '', detail: 'It cannot be reached' } as const
  await open([makeQuestion(failed)])
  expect((await screen.findByRole('alert')).textContent).toBe('It cannot be reached')
  // It may have been closed long after it was lost
  expect(screen.queryByText(/took/)).toBeNull()
  expect(screen.queryByRole('button', { name: 'Ask more about this' })).toBeNull()
})

test('what is told while the questions load is not lost', async () => {
  let answer: (questions: Question[]) => void = () => undefined
  const load = () => new Promise<Question[]>((resolve) => { answer = resolve })
  const { send } = await open([], { getQuestions: load })
  act(() => send({ type: 'question', question: makeQuestion({ answer: 'Newer' }) }))
  await act(async () => answer([makeQuestion({ answer: 'Older' }), makeQuestion({ id: 0 })]))
  expect(screen.getByText('Newer')).toBeTruthy()
  expect(screen.queryByText('Older')).toBeNull()
  expect(screen.getAllByRole('heading', { name: 'Which shelf failed?' })).toHaveLength(2)
})

test('questions are loaded again after the connection was lost', async () => {
  const { assistant, lose, send } = await open([makeQuestion()])
  await screen.findByRole('heading', { name: 'Which shelf failed?' })
  act(() => lose())
  expect(screen.getByText('Loading the questions')).toBeTruthy()
  await act(async () => send({ type: 'logged_in' }))
  expect(assistant.getQuestions).toHaveBeenCalledTimes(2)
  expect(screen.getByRole('heading', { name: 'Which shelf failed?' })).toBeTruthy()
})

test('questions that could not be loaded are asked for again', async () => {
  const load = vi.fn(async () => [makeQuestion()])
  load.mockRejectedValueOnce(new Error('The backend cannot be reached'))
  vi.useFakeTimers({ shouldAdvanceTime: true })
  await open([], { getQuestions: load })
  expect((await screen.findByRole('alert')).textContent).toBe('The backend cannot be reached')
  await act(async () => vi.advanceTimersByTimeAsync(5000))
  expect(screen.getByRole('heading', { name: 'Which shelf failed?' })).toBeTruthy()
  expect(screen.queryByRole('alert')).toBeNull()
})

test.each(['loaded', 'refused'])('questions of a lost connection that are %s late are ignored', async (end) => {
  const late: { resolve: (questions: Question[]) => void; reject: (e: Error) => void }[] = []
  const load = vi.fn(
    () => new Promise<Question[]>((resolve, reject) => late.push({ resolve, reject })),
  )
  vi.useFakeTimers({ shouldAdvanceTime: true })
  const { lose } = await open([], { getQuestions: load })
  act(() => lose())
  await act(async () => {
    if (end === 'loaded') late[0]?.resolve([makeQuestion()])
    else late[0]?.reject(new Error('Late'))
    await vi.advanceTimersByTimeAsync(6000)
  })
  expect(screen.getByText('Loading the questions')).toBeTruthy()
  expect(screen.queryByRole('alert')).toBeNull()
  expect(load).toHaveBeenCalledTimes(1)
})

test.each(['lost', 'closed'])('nothing is loaded again after the page was %s', async (end) => {
  const load = vi.fn(async () => {
    throw new Error('The backend cannot be reached')
  })
  vi.useFakeTimers({ shouldAdvanceTime: true })
  const { listeners, lose } = await open([], { getQuestions: load })
  await screen.findByRole('alert')
  const before = listeners.size
  if (end === 'lost') act(() => lose())
  else cleanup()
  await act(async () => vi.advanceTimersByTimeAsync(6000))
  expect(load).toHaveBeenCalledTimes(1)
  if (end === 'closed') expect([before, listeners.size]).toEqual([1, 0])
})

test('the name of the model is asked for again on demand', async () => {
  const getModel = vi.fn(async () => 'small:4b')
  getModel.mockRejectedValueOnce(new Error('The backend cannot be reached'))
  const { user } = await open([], { getModel }, false)
  await user.click(await screen.findByRole('button', { name: 'Try again' }))
  expect(await screen.findByRole('textbox')).toBeTruthy()
})

test('a backend without a language model says so', async () => {
  await open([], { getModel: async () => null }, false)
  expect(await screen.findByText(/no language model/)).toBeTruthy()
  expect(screen.queryByRole('textbox')).toBeNull()
})

test('a source without an assistant has no page for questions', async () => {
  window.location.hash = '#/ask'
  render(<Pages source={makeSource().source} />)
  expect(await screen.findByText('Connecting to the backend')).toBeTruthy()
  expect(screen.queryByRole('link', { name: 'Ask' })).toBeNull()
})

test('numbers of sources are taken out of the answer', () => {
  expect(splitAnswer('B1 [2][13] and [x].')).toEqual(['B1 ', 2, 13, ' and [x].'])
  expect(splitAnswer('')).toEqual([])
})

test('shelves come from the answer, or from everything seen so far', () => {
  expect(listShelves(makeQuestion())).toEqual(['shelf_B1'])
  expect(listShelves(makeQuestion({ status: 'running', answer: '' }))).toEqual([
    'shelf_B1',
    'shelf_A1',
  ])
})

test('newest question comes first, and a changed one keeps its place', () => {
  const [first, second] = [makeQuestion({ id: 1 }), makeQuestion({ id: 2 })]
  const changed = { ...first, answer: 'New' }
  expect(put(put([first], second), changed)).toEqual([second, changed])
})

test('lookups and values are put in words', () => {
  const lookup = { arguments: { shelf: 'B3', limit: 5, result: 'nav_failed' }, result: {} }
  expect(describeLookup({ ...lookup, tool: 'list_inspections' })).toBe(
    'Inspections: B3, not reached',
  )
  expect(describeLookup({ ...lookup, arguments: {}, tool: 'new' })).toBe('Unknown lookup')
  const day = { period: 'today', day: '2026-12-24', kind: 'any' }
  expect(describeLookup({ ...lookup, arguments: day, tool: 'list_runs' })).toBe('Runs: 2026-12-24')
  expect(show({ laps: 1, shelves: ['shelf_A1', 'shelf_B1'], detail: null })).toBe(
    'laps: 1, shelves: shelf A1; shelf B1, detail: ',
  )
})

test('recorded answers are played back one lookup at a time', async () => {
  vi.useFakeTimers()
  const [lookup] = makeQuestion().lookups
  const recorded = makeQuestion({
    id: 9,
    lookups: [lookup, lookup] as Question['lookups'],
    doubts: ['It names no source'],
  })
  const answers = new RecordedAnswers([recorded])
  const told: Question[] = []
  const stop = answers.listen((message: LiveMessage) => {
    if (message.type === 'question') told.push(message.question)
  })
  await expect(answers.ask('Something else')).rejects.toThrow('No answer')
  await answers.ask(recorded.text)
  await vi.runAllTimersAsync()
  expect(told.map(({ status, lookups }) => [status, lookups.length])).toEqual([
    ['running', 0],
    ['running', 1],
    ['answered', 2],
  ])
  expect(told[1]).toMatchObject({ answer: '', doubts: [], sources: [], ended_at: null })
  expect(told[2]).toEqual({ ...recorded, id: 1 })

  await answers.ask(recorded.text)
  expect(await answers.cancel(2)).toMatchObject({ id: 2, status: 'cancelled' })
  await vi.runAllTimersAsync()
  expect((await answers.getQuestions()).map(({ id, status }) => [id, status])).toEqual([
    [2, 'cancelled'],
    [1, 'answered'],
  ])
  stop()
  await answers.ask(recorded.text)
  expect(told).toHaveLength(5)
})
