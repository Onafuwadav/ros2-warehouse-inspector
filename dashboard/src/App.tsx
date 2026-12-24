// Chooses the page from the address: #/ for the live one, #/runs, #/runs/<id> and #/ask

// The demo has #/watch/<id> for a recorded run too

import { useCallback, useEffect, useMemo, useState } from 'react'
import { Backend } from './backend'
import { DrawnCamera, LiveCamera, RecordedCamera } from './Camera'
import type { Demo } from './demo'
import { DemoBar } from './DemoBar'
import { AskPage } from './pages/AskPage'
import { LivePage } from './pages/LivePage'
import { LoginPage } from './pages/LoginPage'
import { RunPage } from './pages/RunPage'
import { RunsPage } from './pages/RunsPage'
import { Problem, SlowStart, useLoaded } from './parts'
import type { Source } from './types'

// Gone when the browser tab is closed
const TOKEN = 'token'

function useAddress(): string {
  const [address, setAddress] = useState(window.location.hash)
  useEffect(() => {
    const read = () => setAddress(window.location.hash)
    window.addEventListener('hashchange', read)
    return () => window.removeEventListener('hashchange', read)
  }, [])
  return address
}

// demo is what to show instead of a backend, if there is none
export function App({ backendUrl, demo }: { backendUrl: string; demo?: Demo }) {
  const url = backendUrl.replace(/\/+$/, '')
  const [token, setToken] = useState(() => sessionStorage.getItem(TOKEN))
  const [hasExpired, setExpired] = useState(false)
  const changeToken = useCallback((next: string | null) => {
    if (next === null) sessionStorage.removeItem(TOKEN)
    else sessionStorage.setItem(TOKEN, next)
    setToken(next)
    setExpired(false)
  }, [])
  const source = useMemo(() => {
    if (demo || !token) return demo?.source
    return new Backend(url, token, () => {
      // The answer to an old request must not end a newer login
      if (sessionStorage.getItem(TOKEN) !== token) return
      changeToken(null)
      setExpired(true)
    })
  }, [demo, url, token, changeToken])
  if (!source) return <LoginPage backendUrl={url} hasExpired={hasExpired} onToken={changeToken} />
  return <Pages source={source} demo={demo} onLogOut={demo ? undefined : () => changeToken(null)} />
}

interface PagesProps {
  source: Source
  demo?: Demo
  onLogOut?: () => void
}

export function Pages({ source, demo, onLogOut }: PagesProps) {
  const address = useAddress()
  const [robotId, setRobotId] = useState<number | null>(null)
  const { value, error, retry } = useLoaded(
    async () => ({ warehouse: await source.getWarehouse(), robots: await source.getRobots() }),
    [source],
  )
  const [, page, runId] = address.split('/')
  const isAsk = page === 'ask' && source.assistant !== undefined
  const isRuns = page === 'runs'
  const isLive = !isRuns && !isAsk
  const robot = robotId ?? value?.robots[0]?.id
  const isRecorded = demo !== undefined && page === 'watch' && runId !== undefined
  const replay = isRecorded ? demo.replay(runId) : undefined
  const watched = isRecorded ? (replay ?? null) : demo?.simulation
  return (
    <>
      <header>
        <h1>Warehouse Inspector</h1>
        <nav>
          <a href="#/" aria-current={isLive ? 'page' : undefined}>
            Live
          </a>
          <a href="#/runs" aria-current={isRuns ? 'page' : undefined}>
            Runs
          </a>
          {source.assistant && (
            <a href="#/ask" aria-current={isAsk ? 'page' : undefined}>
              Ask
            </a>
          )}
        </nav>
        {value && value.robots.length > 1 && (
          <select
            aria-label="Robot"
            value={robot}
            onChange={(e) => setRobotId(Number(e.target.value))}
          >
            {value.robots.map(({ id, name }) => (
              <option key={id} value={id}>
                {name}
              </option>
            ))}
          </select>
        )}
        {onLogOut && (
          <button type="button" onClick={onLogOut}>
            Log out
          </button>
        )}
      </header>
      <main>
        {demo && isLive && <DemoBar demo={demo} watched={watched ?? null} />}
        <Problem onRetry={retry}>{error}</Problem>
        {!value && !error && (
          <>
            <p className="quiet">Loading the warehouse</p>
            <SlowStart />
          </>
        )}
        {value && robot === undefined && (
          <p className="quiet">There is no robot yet. Add one with backend/manage.py.</p>
        )}
        {isRecorded && !replay && <Problem>There is no recording of this run</Problem>}
        {value && demo && runId && replay && (
          <LivePage
            key={runId}
            source={replay}
            warehouse={value.warehouse}
            robotId={replay.robotId}
            camera={<RecordedCamera replay={replay} video={demo.videoOf(runId)} />}
          />
        )}
        {value && robot !== undefined && isLive && !isRecorded && (
          <LivePage
            key={robot}
            source={source}
            warehouse={value.warehouse}
            robotId={robot}
            camera={
              demo ? (
                <DrawnCamera simulation={demo.simulation} />
              ) : (
                source.watch && <LiveCamera robotId={robot} watch={source.watch} />
              )
            }
          />
        )}
        {value && robot !== undefined && isRuns && !runId && (
          <RunsPage key={robot} source={source} robotId={robot} />
        )}
        {value && isRuns && runId && (
          <RunPage
            source={source}
            warehouse={value.warehouse}
            runId={runId}
            recording={demo?.replay(runId) && `#/watch/${runId}`}
          />
        )}
        {value && isAsk && source.assistant && (
          <AskPage source={source} assistant={source.assistant} warehouse={value.warehouse} />
        )}
      </main>
    </>
  )
}
