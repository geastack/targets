// connectivity/wifi.cpp as it is, against the fake ESP-IDF of wifi-fixture/.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, writeFileSync } from 'node:fs'
import { dirname, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const here = dirname(fileURLToPath(import.meta.url))
const root = resolve(here, '../../../..')
const core = resolve(process.env.GEA_CORE_DIR || resolve(root, 'core/packages/core'))
const host = resolve(process.env.GEA_HOST_DIR || resolve(root, 'core/packages/host'))
const output = resolve(process.env.GEA_TEST_OUTPUT || resolve(process.cwd(), 'build'))

// Every ESP-IDF header the station includes is the one fake.
const sdk = resolve(output, 'wifi-join-sdk')
for (const header of ['sdkconfig.h', 'esp_event.h', 'esp_heap_caps.h', 'esp_log.h', 'esp_mac.h', 'esp_netif.h', 'esp_timer.h',
  'esp_wifi.h', 'esp_wifi_default.h', 'nvs.h', 'freertos/FreeRTOS.h', 'freertos/event_groups.h', 'freertos/idf_additions.h', 'freertos/task.h',
  'lwip/ip_addr.h', 'lwip/tcpip.h', 'lwip/udp.h']) {
  mkdirSync(dirname(resolve(sdk, header)), { recursive: true })
  writeFileSync(resolve(sdk, header), '#include "fake_wifi.h"\n')
}

const binary = resolve(output, `wifi-join-test${process.platform === 'win32' ? '.exe' : ''}`)
const compiled = spawnSync(process.env.CXX || (process.platform === 'win32' ? 'clang++' : 'c++'), ['-std=c++20', '-O1', '-g',
  '-fsanitize=address,undefined', '-I', sdk, '-I', resolve(here, 'wifi-fixture'), '-I', resolve(here, '..'),
  '-I', resolve(core, 'include'), '-I', resolve(host, 'include'),
  resolve(here, 'wifi-join.cpp'), resolve(here, '../connectivity/wifi.cpp'), resolve(host, 'wifi.cpp'), '-o', binary],
  { encoding: 'utf8' })
assert.equal(compiled.status, 0, compiled.error?.message ?? compiled.stderr)

// The station is one object for the whole process, so each case gets its own.
for (const scenario of ['timeout', 'no-address', 'second-join', 'in-time', 'no-radio', 'off-and-on', 'off-in-join', 'late-stop'])
  for (const order of ['at-once', 'later', 'only-when-connected']) {
    const run = spawnSync(binary, [scenario, order], { encoding: 'utf8' })
    assert.equal(run.status, 0, `${scenario}, disconnect event ${order}: ${run.error?.message ?? run.stderr}`)
  }
console.log('wifi-join: a join that runs out of time goes back to the previous network, and Wi-Fi turns off in order')
