import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs'
import { dirname, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

// Runs the real factory reset on the host, on a flash whose erases can fail.
const here = dirname(fileURLToPath(import.meta.url))
const root = resolve(here, '../../../..')
const core = resolve(process.env.GEA_CORE_DIR || resolve(root, 'core/packages/core'))
const host = resolve(process.env.GEA_HOST_DIR || resolve(root, 'core/packages/host'))
const output = resolve(process.env.GEA_TEST_OUTPUT || resolve(process.cwd(), 'build'), 'factory-reset-test')
rmSync(output, { recursive: true, force: true })
mkdirSync(output, { recursive: true })

const storagePath = '"/storage/ls_kv.blob"'
const withoutIdf = file => readFileSync(resolve(here, '..', file), 'utf8').replace(/^#include "(esp_|nvs).*$/gm, '')
const storageService = withoutIdf('services/storage_service.cpp')
assert.ok(storageService.includes(storagePath))
writeFileSync(resolve(output, 'storage_service.inc'), storageService.replace(storagePath, '"ls_kv.blob"'))
writeFileSync(resolve(output, 'system_control.inc'), withoutIdf('system_control.cpp'))

// Windows cannot start an executable without its suffix.
const binary = resolve(output, `factory-reset-test${process.platform === 'win32' ? '.exe' : ''}`)
const compiled = spawnSync(process.env.CXX || (process.platform === 'win32' ? 'clang++' : 'c++'), ['-std=c++20', '-O1', '-g',
  '-Wall', '-Wextra', '-Werror', '-D_CRT_SECURE_NO_WARNINGS',
  '-DGEA_STORAGE_SPIFFS=1', '-DGEA_STORAGE_HAS_LITTLEFS=1',
  '-I', output, '-I', resolve(core, 'include'), '-I', resolve(host, 'include'),
  resolve(here, 'factory-reset.cpp'), '-o', binary],
  { encoding: 'utf8' })
assert.equal(compiled.status, 0, compiled.error?.message ?? compiled.stderr)
const run = spawnSync(binary, [], { cwd: output, encoding: 'utf8' })
assert.equal(run.status, 0, run.error?.message ?? run.stderr)
process.stdout.write(run.stdout)
