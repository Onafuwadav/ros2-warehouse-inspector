// Builds the dashboard and runs its tests

// The page itself reads VITE_BACKEND_URL and VITE_DEMO from the environment, see src/main.tsx

import react from '@vitejs/plugin-react'
import { defineConfig } from 'vitest/config'

// Folder of the website that the dashboard is put in, with or without a slash at its end
const folder = (process.env.BASE_PATH ?? '').replace(/\/+$/, '')

export default defineConfig({
  base: `${folder}/`,
  plugins: [react()],
  // For three.js, which is loaded once the page is there
  build: { chunkSizeWarningLimit: 600 },
  test: { environment: 'jsdom', include: ['tests/**/*.test.{ts,tsx}'] },
})
