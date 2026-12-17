import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync } from 'node:fs'
import { resolve, dirname } from 'node:path'
import { fileURLToPath } from 'node:url'

// Builds and runs the peripheral data channel's app-switch test on the host.
const here = dirname(fileURLToPath(import.meta.url))
const output = resolve(process.env.GEA_TEST_OUTPUT || resolve(process.cwd(), 'build'))
mkdirSync(output, { recursive: true })
// Windows cannot start an executable without its suffix.
const binary = resolve(output, `peripheral-channel-links-test${process.platform === 'win32' ? '.exe' : ''}`)
const compiled = spawnSync(process.env.CXX || (process.platform === 'win32' ? 'clang++' : 'c++'), ['-std=c++20', '-O1', '-g',
  '-fsanitize=address,undefined', '-Wall', '-Wextra', '-Werror', '-UNDEBUG',
  resolve(here, 'peripheral-channel-links.cpp'), '-o', binary],
  { encoding: 'utf8' })
assert.equal(compiled.status, 0, compiled.stderr)
const run = spawnSync(binary, [], { encoding: 'utf8' })
assert.equal(run.status, 0, run.stderr)
process.stdout.write(run.stdout)
