import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { readFileSync, readdirSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { cmakeBinary } from '../../cmake/test/cmake-binary.mjs'
const result = spawnSync(cmakeBinary() ?? 'cmake', ['-P', fileURLToPath(new URL('./display-dimensions.cmake', import.meta.url))], { encoding: 'utf8' })
assert.equal(result.status, 0, result.stderr || String(result.error))
console.log('Board defaults and landscape dimension overrides passed')

// Boards live at <chip>/<vendor>/<board>, shared components at <chip>/...: walk
// every build file rather than one level of target directories, which stopped
// reaching the boards when they moved and checked only the SPI component.
const targets = fileURLToPath(new URL('../../', import.meta.url))
const skipped = ['test', 'build', 'managed_components', 'node_modules']
let checked = 0
for (const entry of readdirSync(targets, { recursive: true })) {
  if (!/(^|[\\/])CMakeLists\.txt$|\.cmake$/.test(entry)) continue
  if (entry.split(/[\\/]/).some((part) => skipped.includes(part))) continue
  const file = join(targets, entry)
  const source = readFileSync(file, 'utf8')
  if (!/--font-device-pixel-ratio\s/.test(source) || !source.includes('build-gea-vite-geatsc.mjs')) continue
  assert.match(source, /--font-viewport-width\s+\$\{\w+\}/, `${file} should forward the render width`)
  assert.match(source, /--font-viewport-height\s+\$\{\w+\}/, `${file} should forward the render height`)
  checked++
}
// A walk that matches nothing passes with nothing checked.
assert.ok(checked >= 10, `expected the board and shared-component build files, checked ${checked}`)
console.log(`${checked} build files forward the render dimensions`)
