// Starts the dashboard with a backend, or with a simulation and recorded runs as a demo

import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import { App } from './App'
import { Demo } from './demo'
import './style.css'

async function loadDemo(): Promise<Demo> {
  const [runs, simulation, answers, recordings] = await Promise.all(
    ['demo.json', 'simulation.json', 'assistant.json', 'recordings.json'].map(async (name) => {
      const response = await fetch(import.meta.env.BASE_URL + name)
      if (!response.ok) throw new Error('A part of the demo is missing')
      return response.json()
    }),
  )
  return new Demo(runs, simulation, answers, recordings, import.meta.env.BASE_URL)
}

// Address of the backend, or VITE_DEMO=true for the demo in public/, which needs none
const { VITE_BACKEND_URL = 'http://localhost:8000', VITE_DEMO } = import.meta.env
const root = createRoot(document.getElementById('root') as HTMLElement)
try {
  const demo = VITE_DEMO === 'true' ? await loadDemo() : undefined
  root.render(
    <StrictMode>
      <App backendUrl={VITE_BACKEND_URL} demo={demo} />
    </StrictMode>,
  )
} catch (e) {
  root.render(<p className="problem">{(e as Error).message}</p>)
}
