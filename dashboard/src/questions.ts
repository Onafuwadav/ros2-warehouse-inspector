// The questions to the assistant with their answers so far, and those in words

import { useEffect, useState } from 'react'
import { date, INSPECTIONS, words } from './format'
import type { LiveMessage, Lookup, Question, Source } from './types'

// Time until a failed request is tried again (ms)
const RETRY_MS = 5000

export const isOpen = ({ status }: Question) => status === 'waiting' || status === 'running'

// Questions, and one that is new or has changed -> all of them, newest first
export function put(questions: Question[], question: Question): Question[] {
  const others = questions.filter(({ id }) => id !== question.id)
  return [question, ...others].sort((a, b) => b.id - a.id)
}

// -> questions, null until they are loaded, and what went wrong if anything did
export function useQuestions(source: Source) {
  const [questions, setQuestions] = useState<Question[] | null>(null)
  const [error, setError] = useState('')
  useEffect(() => {
    let connection = 0
    let timer: ReturnType<typeof setTimeout> | undefined
    const start = async () => {
      connection += 1
      const mine = connection
      try {
        const loaded = (await source.assistant?.getQuestions()) ?? []
        if (mine !== connection) return
        // What came as a message meanwhile is newer
        setQuestions((heard) => (heard ?? []).reduce(put, loaded))
        setError('')
      } catch (e) {
        if (mine !== connection) return
        setError((e as Error).message)
        timer = setTimeout(start, RETRY_MS)
      }
    }
    const stop = source.listen(
      (message: LiveMessage) => {
        if (message.type === 'logged_in') void start()
        else if (message.type === 'question') {
          setQuestions((known) => put(known ?? [], message.question))
        }
      },
      () => {
        connection += 1
        clearTimeout(timer)
        // They may change unheard
        setQuestions(null)
      },
    )
    return () => {
      connection += 1
      clearTimeout(timer)
      stop()
    }
  }, [source])
  return { questions, error }
}

const LOOKUPS: Record<string, string> = {
  list_runs: 'Runs',
  get_run: 'One run',
  list_inspections: 'Inspections',
  compare_shelves: 'All shelves compared',
  list_deliveries: 'Deliveries',
  list_events: 'Warnings and errors',
  list_incidents: 'Incidents',
  get_robots: 'Robots',
}

// The other results already are words
const FAILURES: Record<string, string> = {
  wrong_id: INSPECTIONS.wrong_id.label,
  nav_failed: INSPECTIONS.nav_failed.label,
}

// -> such as "Inspections: B3, last 7 days"
export function describeLookup({ tool, arguments: given }: Lookup): string {
  const details = Object.entries(given)
    // How many rows are listed says nothing about what was looked at, and a day replaces the period
    .filter(([name, value]) => name !== 'limit' && value !== 'any')
    .filter(([name]) => name !== 'period' || !given.day)
    .map(([name, value]) => (name === 'result' && FAILURES[String(value)]) || words(String(value)))
  const name = LOOKUPS[tool] ?? 'Unknown lookup'
  return details.length ? `${name}: ${details.join(', ')}` : name
}

// answer -> its text, with the numbers of the sources in between
export function splitAnswer(answer: string): (string | number)[] {
  return answer
    .split(/\[(\d+)\]/)
    .map((part, i) => (i % 2 ? Number(part) : part))
    .filter((part) => part !== '')
}

// Sources that the answer names, in the order of their numbers
export const listCited = ({ answer, sources }: Question) => {
  const cited = new Set(splitAnswer(answer).filter((part) => typeof part === 'number'))
  return sources.filter(({ number }) => cited.has(number))
}

// Shelves that the answer is based on, or that are looked at while there is none
export function listShelves(question: Question): string[] {
  const sources = question.status === 'answered' ? listCited(question) : question.sources
  return [...new Set(sources.flatMap(({ shelf }) => shelf ?? []))]
}

// Any value of a result -> text for a table
export function show(value: unknown): string {
  if (value === null || value === undefined) return ''
  if (Array.isArray(value)) return value.map(show).join('; ')
  if (typeof value === 'object') {
    return Object.entries(value)
      .map(([name, item]) => `${words(name)}: ${show(item)}`)
      .join(', ')
  }
  return words(String(value))
}

export const describeAsked = ({ asked_at, model }: Question) => `${date(asked_at)}, ${model}`
