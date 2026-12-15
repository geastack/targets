import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
const read = file => readFileSync(new URL('../' + file, import.meta.url), 'utf8')
test('E290 v0.3.2 panel, QuickLink, battery and buttons', () => {
  const target = JSON.parse(read('../../../../targets.json'))['esp32-s3-heltec-vision-master-e290']
  assert.equal(target.flashSize, '16MB')
  assert.deepEqual(target.buttons.map(b => [b.code, b.pin, b.activeLevel]), [['Boot',0,0],['User',21,0]])
  const pins = read('main/include/board.h')
  assert.match(pins, /SPI3_HOST, GPIO_NUM_1, GPIO_NUM_2, GPIO_NUM_3, GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6/)
  assert.match(pins, /GPIO_NUM_39, GPIO_NUM_38/)
  assert.match(pins, /batteryPin = 7/)
  assert.match(pins, /externalPower = GPIO_NUM_18/)
  assert.match(pins, /led = GPIO_NUM_45/)
  assert.match(read('main/CMakeLists.txt'), /DISPLAY_MONOCHROME 1/)
  assert.match(read('sdkconfig.defaults'), /CONFIG_SPIRAM_MODE_OCT=y/)
  assert.equal(read('partitions.csv').split('\n').slice(2).join('\n'), read('../vision-master-t190/partitions.csv').split('\n').slice(2).join('\n'))
})
