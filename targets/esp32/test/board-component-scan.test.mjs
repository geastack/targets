// Every ESP32 board's main component must survive ESP-IDF's requirement scan,
// the first thing a real configure does with it: board-component-scan.cmake
// runs each main/CMakeLists.txt in script mode the way IDF does, so a shared
// component that resolves the package root wrongly for some board depth fails
// here instead of on the first board someone builds. The SPI panel component
// shipped climbing three levels from main/ after boards moved to
// <chip>/<vendor>/<board>/main, and every board using it failed to configure.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdtempSync, readFileSync, readdirSync, rmSync } from 'node:fs'
import os from 'node:os'
import { dirname, join, relative, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
import { cmakeBinary } from '../../cmake/test/cmake-binary.mjs'

const here = dirname(fileURLToPath(import.meta.url))
const targetsDir = resolve(here, '../..')
const root = resolve(here, '../../../..')
const packages = resolve(root, 'core/packages')

// The package directories the gea CLI exports before it configures a board.
const env = {
  ...process.env,
  GEA_CORE_DIR: process.env.GEA_CORE_DIR || join(packages, 'core'),
  GEA_ENGINE_DIR: process.env.GEA_ENGINE_DIR || join(packages, 'engine'),
  GEA_HOST_DIR: process.env.GEA_HOST_DIR || join(packages, 'host'),
  GEA_CHIPS_DIR: process.env.GEA_CHIPS_DIR || join(packages, 'chips'),
  GEA_ELEMENTS_DIR: process.env.GEA_ELEMENTS_DIR || join(packages, 'elements'),
  GEA_PLUGIN_DIR: process.env.GEA_PLUGIN_DIR || join(packages, 'geatsc-plugin-gea'),
  GEA_COMPILER_DIR: process.env.GEA_COMPILER_DIR || resolve(root, 'compiler'),
}

const cmake = cmakeBinary()
assert.ok(cmake, 'cmake is required: set $CMAKE, put cmake on PATH, or install ESP-IDF')

const boards = []
for (const chip of readdirSync(targetsDir, { withFileTypes: true })) {
  if (!chip.isDirectory() || !chip.name.startsWith('esp32') || chip.name === 'esp32') continue
  for (const entry of readdirSync(join(targetsDir, chip.name), { recursive: true })) {
    const file = join(targetsDir, chip.name, entry)
    const parts = entry.split(/[\\/]/)
    // IDF downloads managed_components into a board dir on its first build;
    // their own examples and tests are not board components.
    if (parts.some((part) => ['test', 'build', 'managed_components', 'node_modules'].includes(part))) continue
    if (entry.endsWith(join('main', 'CMakeLists.txt'))) boards.push(dirname(file))
  }
}
// Guard the guard: the board layout moved once and a directory walk that no
// longer matched anything would pass with nothing checked.
assert.ok(boards.length >= 20, `expected the ESP32 boards, found ${boards.length}`)
assert.ok(
  boards.some((main) => readFileSync(join(main, 'CMakeLists.txt'), 'utf8').includes('gea_spi_panel_component.cmake')),
  'expected boards that use the shared SPI panel component'
)

const failures = []
for (const main of boards.sort()) {
  const scratch = mkdtempSync(join(os.tmpdir(), 'gea-board-scan-'))
  try {
    const result = spawnSync(cmake, ['-DGEA_TEST_BOARD_MAIN=' + main, '-P', join(here, 'board-component-scan.cmake')],
      { cwd: scratch, env, encoding: 'utf8' })
    if (result.status !== 0 || !result.stdout.includes('registered;'))
      failures.push(`${relative(targetsDir, main)}\n${(result.stderr || String(result.error)).trim()}`)
  } finally {
    rmSync(scratch, { recursive: true, force: true })
  }
}
assert.deepEqual(failures, [], `board components that fail the IDF requirement scan:\n\n${failures.join('\n\n')}`)
console.log(`${boards.length} ESP32 board components pass the IDF requirement scan`)
