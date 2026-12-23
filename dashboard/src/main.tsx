// Starts the dashboard with a backend, or with recorded runs if it was built as a demo

import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import { App } from './App'
import { Demo, type DemoFile } from './demo'
import './style.css'

async function loadDemo(): Promise<Demo> {
  const response = await fetch(`${import.meta.env.BASE_URL}demo.json`)
  if (!response.ok) throw new Error('The recorded runs are missing')
  return new Demo((await response.json()) as DemoFile)
}

// Address of the backend, or VITE_DEMO=true to replay public/demo.json without one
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
