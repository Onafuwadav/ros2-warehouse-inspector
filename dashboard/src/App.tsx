// Chooses the page from the address, #/ for the live one, #/runs and #/runs/<id>

import { useCallback, useEffect, useMemo, useState } from 'react'
import { Backend } from './backend'
import { SPEED_UP } from './demo'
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
export function App({ backendUrl, demo }: { backendUrl: string; demo?: Source }) {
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
    if (demo || !token) return demo
    return new Backend(url, token, () => {
      // The answer to an old request must not end a newer login
      if (sessionStorage.getItem(TOKEN) !== token) return
      changeToken(null)
      setExpired(true)
    })
  }, [demo, url, token, changeToken])
  if (!source) return <LoginPage backendUrl={url} hasExpired={hasExpired} onToken={changeToken} />
  return <Pages source={source} onLogOut={demo ? undefined : () => changeToken(null)} />
}

function Pages({ source, onLogOut }: { source: Source; onLogOut?: () => void }) {
  const address = useAddress()
  const [robotId, setRobotId] = useState<number | null>(null)
  const { value, error, retry } = useLoaded(
    async () => ({ warehouse: await source.getWarehouse(), robots: await source.getRobots() }),
    [source],
  )
  const [, page, runId] = address.split('/')
  const isLive = page !== 'runs'
  const robot = robotId ?? value?.robots[0]?.id
  return (
    <>
      <header>
        <h1>Warehouse Inspector</h1>
        <nav>
          <a href="#/" aria-current={isLive ? 'page' : undefined}>
            Live
          </a>
          <a href="#/runs" aria-current={isLive ? undefined : 'page'}>
            Runs
          </a>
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
        {source.readOnly && (
          <p className="notice">
            Demo: runs recorded in the simulation, replayed {SPEED_UP} times as fast.
          </p>
        )}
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
        {value && robot !== undefined && isLive && (
          <LivePage key={robot} source={source} warehouse={value.warehouse} robotId={robot} />
        )}
        {value && robot !== undefined && !isLive && !runId && (
          <RunsPage key={robot} source={source} robotId={robot} />
        )}
        {value && !isLive && runId && (
          <RunPage source={source} warehouse={value.warehouse} runId={runId} />
        )}
      </main>
    </>
  )
}
