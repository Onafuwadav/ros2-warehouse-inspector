// Questions about the runs to the assistant, and what its answers are based on

import { type FormEvent, useState } from 'react'
import { duration, words } from '../format'
import { Problem, StatusPill, useLoaded } from '../parts'
import {
  describeAsked,
  describeLookup,
  isOpen,
  listCited,
  listShelves,
  show,
  splitAnswer,
  useQuestions,
} from '../questions'
import { addressOf } from '../recorded'
import type { Assistant, Citation, Lookup, Question, Source, Warehouse } from '../types'
import { WarehouseMap } from '../WarehouseMap'

// As the backend allows
const LONGEST_QUESTION = 500

const IDEAS = [
  'How did the last patrol go?',
  'Which shelf failed most often in the last 7 days, and why?',
  'Were all boxes delivered?',
]

interface Props {
  source: Source
  assistant: Assistant
  warehouse: Warehouse
}

export function AskPage({ source, assistant, warehouse }: Props) {
  const { value: model, error, retry } = useLoaded(
    async () => ({ name: await assistant.getModel() }),
    [assistant],
  )
  if (error) return <Problem onRetry={retry}>{error}</Problem>
  if (!model) return <p className="quiet">Loading</p>
  if (model.name === null) {
    return (
      <p className="quiet">
        This backend has no language model that could answer questions. The README says how to add
        one.
      </p>
    )
  }
  return <Conversation source={source} assistant={assistant} warehouse={warehouse} />
}

function Conversation({ source, assistant, warehouse }: Props) {
  const { questions, error } = useQuestions(source)
  // Question that the next one goes on from
  const [follows, setFollows] = useState<Question | null>(null)
  // Question whose shelves are on the map, by default the newest one
  const [shownId, setShownId] = useState<number | null>(null)
  const [problem, setProblem] = useState('')
  // One at a time, or a double click would ask twice
  const [isSending, setSending] = useState(false)
  const shown = questions?.find(({ id }) => id === shownId) ?? questions?.[0]

  // -> whether it was asked
  const ask = async (text: string) => {
    if (isSending) return false
    setSending(true)
    try {
      await assistant.ask(text, follows?.id ?? null)
    } catch (e) {
      setProblem((e as Error).message)
      return false
    } finally {
      setSending(false)
    }
    setProblem('')
    setFollows(null)
    setShownId(null)
    return true
  }
  const cancel = async (question: Question) => {
    try {
      await assistant.cancel(question.id)
      setProblem('')
    } catch (e) {
      setProblem((e as Error).message)
    }
  }

  return (
    <div className="live">
      <div className="run">
        <section className="panel">
          <h2>Ask about the robot's runs</h2>
          {assistant.examples ? (
            <>
              <p className="notice">
                There is no language model behind this page. The answers were recorded from one that
                looked at the runs of this demo, choose a question to see how it got there. Its times are in
                UTC.
              </p>
              <Examples texts={assistant.examples} isSending={isSending} onAsk={ask} />
            </>
          ) : (
            <>
              <QuestionForm
                follows={follows}
                isSending={isSending}
                onStop={() => setFollows(null)}
                onAsk={ask}
              />
              {questions?.length === 0 && (
                <Examples texts={IDEAS} isSending={isSending} onAsk={ask} />
              )}
            </>
          )}
          <Problem>{problem || error}</Problem>
        </section>
        {!questions && !error && <p className="quiet">Loading the questions</p>}
        {questions?.map((question) => (
          <QuestionPanel
            key={question.id}
            question={question}
            earlier={questions.find(({ id }) => id === question.follows)}
            isShown={question === shown}
            onShow={() => setShownId(question.id)}
            onCancel={() => cancel(question)}
            onFollow={assistant.examples ? undefined : () => setFollows(question)}
          />
        ))}
      </div>
      <section className="panel aside">
        <h2>Shelves it looked at</h2>
        <WarehouseMap warehouse={warehouse} highlighted={shown ? listShelves(shown) : []} />
      </section>
    </div>
  )
}

interface ExamplesProps {
  texts: string[]
  isSending: boolean
  onAsk: (text: string) => void
}

const Examples = ({ texts, isSending, onAsk }: ExamplesProps) => (
  <ul className="examples">
    {texts.map((text) => (
      <li key={text}>
        <button type="button" disabled={isSending} onClick={() => onAsk(text)}>
          {text}
        </button>
      </li>
    ))}
  </ul>
)

interface QuestionFormProps {
  follows: Question | null
  isSending: boolean
  // Begins a new conversation instead
  onStop: () => void
  onAsk: (text: string) => Promise<boolean>
}

function QuestionForm({ follows, isSending, onStop, onAsk }: QuestionFormProps) {
  const [text, setText] = useState('')
  const send = async (event: FormEvent) => {
    event.preventDefault()
    if (!text.trim() || !(await onAsk(text))) return
    // What was typed meanwhile stays
    setText((now) => (now === text ? '' : now))
  }
  return (
    <form className="task-form" onSubmit={send}>
      {follows && (
        <p className="line quiet">
          Goes on from "{follows.text}"
          <button type="button" onClick={onStop}>
            Start anew
          </button>
        </p>
      )}
      <div className="ask">
        <input
          aria-label="Question"
          placeholder="Why did shelf B3 fail?"
          maxLength={LONGEST_QUESTION}
          value={text}
          onChange={(e) => setText(e.target.value)}
        />
        <button type="submit" className="primary" disabled={!text.trim() || isSending}>
          Ask
        </button>
      </div>
    </form>
  )
}

interface QuestionPanelProps {
  question: Question
  // The one that it goes on from, if it is listed
  earlier?: Question
  isShown: boolean
  onShow: () => void
  onCancel: () => void
  // Not there if no other question can go on from it
  onFollow?: () => void
}

function QuestionPanel(props: QuestionPanelProps) {
  const { question, earlier, isShown, onShow, onCancel, onFollow } = props
  const cited = listCited(question)
  const { asked_at, ended_at, status } = question
  const took = status === 'answered' && ended_at && duration(asked_at, ended_at)
  return (
    <section className={isShown ? 'panel question shown' : 'panel question'}>
      {earlier && <p className="quiet">After "{earlier.text}"</p>}
      <h2>{question.text}</h2>
      {question.lookups.length > 0 && (
        <ol className="lookups">
          {question.lookups.map((lookup, i) => (
            <li key={`${i} ${lookup.tool}`}>
              <LookupDetails lookup={lookup} />
            </li>
          ))}
        </ol>
      )}
      {question.answer && <Answer question={question} />}
      {question.doubts.length > 0 && (
        <div className="problem" role="note">
          <p>Not confirmed by the data: {question.doubts.join('; ')}</p>
        </div>
      )}
      {cited.length > 0 && (
        <ol className="sources" aria-label="Sources">
          {cited.map((source) => (
            <li key={source.number}>
              <span className="quiet">[{source.number}]</span> <SourceName source={source} />
            </li>
          ))}
        </ol>
      )}
      {question.detail && <Problem>{question.detail}</Problem>}
      <p className="line quiet">
        {question.status !== 'answered' && <StatusPill status={question.status} />}
        <small>
          {describeAsked(question)}
          {took && `, took ${took}`}
        </small>
        {isOpen(question) && (
          <button type="button" onClick={onCancel}>
            Cancel
          </button>
        )}
        {question.status === 'answered' && onFollow && (
          <button type="button" onClick={onFollow}>
            Ask more about this
          </button>
        )}
        {!isShown && listShelves(question).length > 0 && (
          <button type="button" onClick={onShow}>
            Show on the map
          </button>
        )}
      </p>
    </section>
  )
}

function Answer({ question: { answer, sources } }: { question: Question }) {
  return (
    <p className="answer">
      {splitAnswer(answer).map((part, i) => {
        if (typeof part === 'string') return part
        const source = sources.find(({ number }) => number === part)
        const key = `${i} ${part}`
        if (!source?.run_id) {
          return (
            <span key={key} title={source?.label}>
              [{part}]
            </span>
          )
        }
        return (
          <a key={key} href={addressOf(source.run_id, source.at)} title={source.label}>
            [{part}]
          </a>
        )
      })}
    </p>
  )
}

const SourceName = ({ source }: { source: Citation }) =>
  source.run_id ? <a href={addressOf(source.run_id, source.at)}>{source.label}</a> : <>{source.label}</>

type Row = Record<string, unknown>

const isTable = (value: unknown): value is Row[] =>
  Array.isArray(value) && value.length > 0 && value.every((row) => row && typeof row === 'object')

// What was looked up, and everything that was found once it is opened
function LookupDetails({ lookup }: { lookup: Lookup }) {
  const parts = Object.entries(lookup.result)
  return (
    <details>
      <summary>{describeLookup(lookup)}</summary>
      <dl>
        {parts.map(([name, value]) => (
          <div key={name}>
            <dt>{words(name)}</dt>
            <dd>{isTable(value) ? <Rows rows={value} /> : show(value) || 'none'}</dd>
          </div>
        ))}
      </dl>
    </details>
  )
}

function Rows({ rows }: { rows: Row[] }) {
  // Not every row has every column
  const columns = [...new Set(rows.flatMap(Object.keys))]
  return (
    <div className="scroll">
      <table>
        <thead>
          <tr>
            {columns.map((column) => (
              <th key={column}>{words(column)}</th>
            ))}
          </tr>
        </thead>
        <tbody>
          {rows.map((row, i) => (
            <tr key={`${i} ${show(row.source)}`}>
              {columns.map((column) => (
                <td key={column}>{show(row[column])}</td>
              ))}
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  )
}
