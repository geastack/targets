import assert from 'node:assert/strict'
import { execFileSync } from 'node:child_process'
import { existsSync, readFileSync } from 'node:fs'
import { dirname, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
import { cmakeBinary } from '../../cmake/test/cmake-binary.mjs'

const here = dirname(fileURLToPath(import.meta.url))
const repo = resolve(here, '../../..')
const root = dirname(repo)
const manifests = execFileSync('git', ['ls-files', 'targets/esp32-*/main/idf_component.yml'], {
  cwd: repo, encoding: 'utf8'
}).trim().split('\n')
assert.ok(manifests.length >= 24)
for (const file of manifests) {
  const manifest = join(repo, file)
  const catalog = join(dirname(manifest), 'gea-dependencies.json')
  for (const source of [manifest, catalog]) {
    if (existsSync(source)) assert.doesNotMatch(readFileSync(source, 'utf8'), /esp_peer|esp_libsrtp|esp_audio_codec|esp-opus/, source)
  }
}
const shared = readFileSync(join(here, '../optional/gea_webrtc/idf_component.yml'), 'utf8')
assert.match(shared, /espressif\/esp_peer:/)
assert.match(shared, /espressif\/esp_audio_codec:/)

const env = { ...process.env, GEA_COMPILER_DIR: join(root, 'compiler') }
for (const pkg of ['core', 'host', 'engine', 'chips', 'elements', 'geatsc-plugin-gea']) {
  env[`GEA_${pkg === 'geatsc-plugin-gea' ? 'PLUGIN' : pkg.toUpperCase()}_DIR`] = join(root, 'core/packages', pkg)
}
const cmake = cmakeBinary()
for (const [network, rtc, expected] of [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 1]]) {
  execFileSync(cmake, [`-DGEA_EMBEDDED_CAPABILITY_NETWORK=${network}`, `-DGEA_EMBEDDED_CAPABILITY_RTC=${rtc}`,
    `-DEXPECT_RTC=${expected}`, '-P', join(here, 'rtc-dependencies.cmake')], { env })
}
console.log(`Checked ${manifests.length} board manifests and all four network/RTC combinations`)
