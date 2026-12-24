// Settings of the build

import { afterEach, expect, test, vi } from 'vitest'

afterEach(() => vi.unstubAllEnvs())

// -> settings with the environment as it is now
async function configure() {
  vi.resetModules()
  const { default: make } = await import('../vite.config')
  return make({ mode: 'production', command: 'build' })
}

test.each([
  ['', '/'],
  ['/', '/'],
  ['/inspector', '/inspector/'],
  ['/inspector/', '/inspector/'],
])('dashboard in folder "%s" finds its files in %s', async (folder, base) => {
  vi.stubEnv('BASE_PATH', folder)
  expect(await configure()).toMatchObject({ base })
})

test.each([
  ['true', 'public'],
  ['false', false],
  [undefined, false],
])('files of the demo are only part of the demo, VITE_DEMO=%s', async (demo, publicDir) => {
  vi.stubEnv('VITE_DEMO', demo)
  expect(await configure()).toMatchObject({ publicDir })
})
