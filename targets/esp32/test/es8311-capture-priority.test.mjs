// The ES8311 capture task has to outrank an app's Worker (priority 8, on the same
// core). Otherwise a Worker callback that runs longer than the I2S ring holds
// makes a recording lose samples.
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'

const source = readFileSync(new URL('../chip_bindings/audio/es8311.cpp', import.meta.url), 'utf8').replace(/\r\n/g, '\n')
const attach = source.slice(source.indexOf('void attachTrack('), source.indexOf('void detachTrack('))
assert.ok(attach.length > 0, 'attachTrack is in es8311.cpp')

const creations = [...attach.matchAll(/xTaskCreatePinnedToCoreWithCaps\(\s*captureTaskTrampoline,\s*"gea_mic",\s*\d+,\s*this,\s*([^,]+),/g)]
assert.equal(creations.length, 2, 'both capture paths (with and without echo cancellation) create gea_mic')
for (const [, priority] of creations) assert.equal(priority.trim(), 'configMAX_PRIORITIES - 1')

console.log('es8311 capture priority OK')
