// Settings of the build

import { afterEach, expect, test, vi } from 'vitest'

afterEach(() => vi.unstubAllEnvs())

test.each([
  ['', '/'],
  ['/', '/'],
  ['/inspector', '/inspector/'],
  ['/inspector/', '/inspector/'],
])('dashboard in folder "%s" finds its files in %s', async (folder, base) => {
  vi.stubEnv('BASE_PATH', folder)
  vi.resetModules()
  expect((await import('../vite.config')).default).toMatchObject({ base })
})
