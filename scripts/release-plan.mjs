import { join } from 'node:path'
export default function register({ output, checkout, add, last, esp32Env }) {
  const test = 'targets/esp32/test/test_echo_cancellation_adapter.py'
  add('targets', 'echo cancellation adapter', checkout('targets', test), ['python3', test], {
    TMPDIR: output,
    GEA_TEST_BUILD_DIR: output
  })

  add('targets', 'RISC-V GCC optimized string concatenation', checkout('targets', 'scripts/test-string-concatenation.mjs'), ['node', 'scripts/test-string-concatenation.mjs'])
  const demos = checkout('demos', 'apps/axel/package.json')
  const cli = checkout('cli', 'bin/gea.mjs')
  // Build a real camera/worker app with ESP-IDF's GCC, not the desktop Clang
  // harness. Runtime headers can fail on this toolchain without moving emitted C++.
  // The build must also leave the targets checkout as it found it: the
  // component manager once rewrote the board's tracked dependencies.lock.
  const targets = checkout('targets', 'scripts/mosaico-gcc-boards.json')
  const build = [
    join(cli, 'bin/gea.mjs'),
    'build',
    '--board',
    'mosaico',
    '--app',
    'axel',
    '--boards-config',
    join(targets, 'scripts/mosaico-gcc-boards.json')
  ]
  last(
    'targets',
    'Axel ESP32-S31 GCC firmware',
    join(demos, 'apps/axel'),
    [
      'node',
      '-e',
      [
        `const { spawnSync, execFileSync } = require('node:child_process')`,
        `const before = execFileSync('git', ['status', '--porcelain'], { cwd: ${JSON.stringify(targets)}, encoding: 'utf8' })`,
        `if (spawnSync(process.execPath, ${JSON.stringify(build)}, { stdio: 'inherit' }).status !== 0) process.exit(1)`,
        `const after = execFileSync('git', ['status', '--porcelain'], { cwd: ${JSON.stringify(targets)}, encoding: 'utf8' })`,
        `if (after !== before) { console.error('the build changed the targets checkout:', after); process.exit(1) }`
      ].join('\n')
    ],
    esp32Env
  )
}
