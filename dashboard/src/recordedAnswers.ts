// Assistant of the demo, which plays back what a language model answered about the recorded runs

import type { Recording } from './replay'
import type { Assistant, LiveMessage, Question } from './types'

// Time that each step takes here (ms), a real one takes several times longer
const STEP_MS = 1200

// public/assistant.json, made by backend/measure_assistant.py
export interface AnswersFile {
  // What the questions are about, besides the runs in demo.json
  runs: Recording[]
  questions: Question[]
}

export class RecordedAnswers implements Assistant {
  readonly examples: string[]
  private asked: Question[] = []
  private listeners = new Set<(message: LiveMessage) => void>()
  private timers = new Map<number, ReturnType<typeof setTimeout>>()

  constructor(private recorded: Question[]) {
    this.examples = recorded.map(({ text }) => text)
  }

  getModel = async () => this.recorded[0]?.model ?? null
  getQuestions = async () => this.asked.toReversed()

  ask = async (text: string) => {
    const recorded = this.recorded.find((question) => question.text === text)
    if (!recorded) throw new Error('No answer to this question was recorded')
    const id = this.asked.length + 1
    // Its sources would tell the result before the lookups do
    const steps: Question[] = recorded.lookups.map((_, i) => ({
      ...recorded,
      id,
      status: 'running',
      answer: '',
      doubts: [],
      sources: [],
      lookups: recorded.lookups.slice(0, i),
      ended_at: null,
    }))
    const [first = { ...recorded, id }, ...others] = [...steps, { ...recorded, id }]
    this.asked.push(first)
    this.tell(first)
    this.play(id, others)
    return first
  }

  cancel = async (id: number) => {
    clearTimeout(this.timers.get(id))
    const question = this.asked[id - 1]
    if (!question) throw new Error('There is no such question')
    return this.change({ ...question, status: 'cancelled' })
  }

  listen(onMessage: (message: LiveMessage) => void): () => void {
    this.listeners.add(onMessage)
    return () => this.listeners.delete(onMessage)
  }

  private play(id: number, [next, ...others]: Question[]) {
    if (!next) return
    const timer = setTimeout(() => {
      this.change(next)
      this.play(id, others)
    }, STEP_MS)
    this.timers.set(id, timer)
  }

  private change(question: Question): Question {
    this.asked[question.id - 1] = question
    this.tell(question)
    return question
  }

  private tell(question: Question) {
    for (const listener of this.listeners) listener({ type: 'question', question })
  }
}
