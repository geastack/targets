import assert from 'node:assert/strict'
import { after, test } from 'node:test'
import { mkdtempSync, mkdirSync, readFileSync, realpathSync, rmSync, writeFileSync } from 'node:fs'
import os from 'node:os'
import path from 'node:path'
import { spawnSync } from 'node:child_process'
import { fileURLToPath } from 'node:url'

const script = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'geatsc-input-set.mjs')

const temporaryRoots = []
after(() => {
  for (const root of temporaryRoots) rmSync(root, { recursive: true, force: true })
})

function temporaryRoot() {
  // The script reports real paths; macOS's tmpdir is a symlink into /private.
  const root = realpathSync(mkdtempSync(path.join(os.tmpdir(), 'geatsc-input-set-test-')))
  temporaryRoots.push(root)
  return root
}

function write(file, text = '') {
  mkdirSync(path.dirname(file), { recursive: true })
  writeFileSync(file, text)
}

function run(args) {
  const result = spawnSync(process.execPath, [script, ...args], { encoding: 'utf8' })
  assert.equal(result.status, 0, result.stderr)
}

function depfileEntries(file) {
  return readFileSync(file, 'utf8')
    .split('\n')
    .slice(1)
    .map((line) => line.replace(/\\$/, '').trim())
    .filter(Boolean)
}

test('sources imported from outside the app are listed from the dirs file', () => {
  const root = temporaryRoot()
  const framework = path.join(root, 'framework')
  const shared = path.join(root, 'shared')
  const out = path.join(root, 'out')
  write(path.join(framework, 'core.ts'))
  write(path.join(shared, 'fixtures', 'Scene.tsx'))
  write(path.join(shared, 'fixtures', 'style.css'))
  write(path.join(shared, 'node_modules', 'dep', 'index.js'))
  write(path.join(shared, 'notes.txt'))
  write(path.join(out, 'gea-source-dirs.txt'), `${shared}\n`)
  const depfile = path.join(out, 'geatsc_build.d')
  run([
    '--depfile', depfile,
    '--target', path.join(out, 'stamp'),
    '--query', framework, 'node_modules', '.ts,.tsx', '-', '-',
    '--query-dirs-file', path.join(out, 'gea-source-dirs.txt'), 'node_modules', '.tsx,.css', '-',
  ])
  const entries = depfileEntries(depfile).map((file) => path.relative(root, file).split(path.sep).join('/')).sort()
  assert.deepEqual(entries, ['framework/core.ts', 'shared/fixtures/Scene.tsx', 'shared/fixtures/style.css'])
})

test('a missing dirs file adds nothing', () => {
  const root = temporaryRoot()
  const framework = path.join(root, 'framework')
  write(path.join(framework, 'core.ts'))
  const depfile = path.join(root, 'geatsc_build.d')
  run([
    '--depfile', depfile,
    '--target', path.join(root, 'stamp'),
    '--query', framework, '-', '.ts', '-', '-',
    '--query-dirs-file', path.join(root, 'absent.txt'), '-', '.tsx', '-',
  ])
  assert.deepEqual(depfileEntries(depfile).map((file) => path.basename(file)), ['core.ts'])
})
