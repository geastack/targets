import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { resolve } from 'node:path'
import test from 'node:test'

const dir = resolve(import.meta.dirname, '..')
const read = file => readFileSync(resolve(dir, file), 'utf8')
const id = 'esp32-s3-heltec-vision-master-t190'
const board = JSON.parse(read('../../../../targets.json'))[id]

test('v1.2 has a 16 MiB layout with aligned, equally sized OTA slots', () => {
  assert.equal(resolve(dir, '../../../..', board.targetPath), dir)
  assert.equal(board.flashSize, '16MB')
  const rows = read('partitions.csv').split('\n').filter(line => line && !line.startsWith('#'))
  let end = 0x9000
  const apps = []
  for (const row of rows) {
    const [, type, , offset, size] = row.split(',').map(col => col.trim())
    assert.ok(Number(offset) >= end)
    if (type === 'app') {
      assert.equal(Number(offset) % 65536, 0)
      apps.push(Number(size))
    }
    end = Number(offset) + Number(size)
  }
  assert.deepEqual(apps, [0x700000, 0x700000])
  assert.equal(end, 16 * 1024 * 1024)
  assert.match(read('sdkconfig.defaults'), /CONFIG_SPIRAM_MODE_OCT=y/)
})

test('v1.2 landscape defaults to hardware rotation and independent radio bus', () => {
  assert.deepEqual(board.buttons.map(b => [b.code, b.pin, b.activeLevel]), [['Boot', 0, 0], ['User', 21, 0]])
  const config = JSON.parse(read('../../../../build-config.json'))
  assert.match(read('sdkconfig.defaults'), /^CONFIG_SPIRAM=y$/m)
  assert.equal(config.boards[id].defaults?.renderer?.framebuffer ?? config.platforms.esp32.defaults.renderer.framebuffer, 'auto')
  const component = read('main/CMakeLists.txt')
  assert.match(component, /GEA_SPI_LCD_INITIAL_BRIGHTNESS=50\b/)
  assert.match(component, /if\(NOT .*MATCHES ";GEA_EMBEDDED_DISPLAY_ROTATE_LANDSCAPE=1;"\)\s+list\(APPEND GEA_EMBEDDED_TARGET_COMPILE_DEFINITIONS GEA_ST7789_HARDWARE_ROTATION=1\)/)
  assert.match(component, /DISPLAY_WIDTH 320/)
  assert.match(component, /DISPLAY_HEIGHT 170/)
  assert.match(component, /DISPLAY_NATIVE_WIDTH 170/)
  assert.match(component, /DISPLAY_NATIVE_HEIGHT 320/)
  assert.match(component, /GEA_ST7789_GAP_X=35 GEA_ST7789_GAP_Y=0/)
  assert.match(read('main/include/board.h'), /SPI3_HOST, GPIO_NUM_48, GPIO_NUM_38, GPIO_NUM_39, GPIO_NUM_47, GPIO_NUM_40, GPIO_NUM_17/)
  assert.match(read('../common/power.cpp'), /EspHal hal\(9, 11, 10, SPI2_HOST\)/)
  assert.match(read('../common/power.cpp'), /module\(&hal, 8, 14, 12, 13\)/)
})

test('P2P counters have dedicated flash outside default NVS and OTA images', () => {
  const csv = read('partitions.csv')
  const rows = csv.split('\n').map(line => line.split(',').map(col => col.trim()))
  const state = rows.find(row => row[0] === 'p2p_state')
  assert.deepEqual(state.slice(1, 3), ['data', 'nvs'])
  assert.equal(Number(state[3]), 0x12000)
  assert.equal(Number(state[3]) + Number(state[4]), 0x20000)
  assert.equal(Number(rows.find(row => row[0] === 'ota_0')[3]), 0x20000)
})
