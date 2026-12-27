// Home's export table (geapp/home-exports.mjs): what a program may bind to.
// A thread-local variable is exported as its offset in Home's TLS segment,
// tagged, so the loader can bind a program's TLS relocations to it.
import assert from 'node:assert/strict'

import { TLS_EXPORT_TAG, exportedSymbols } from '../geapp/home-exports.mjs'

const symbol = (name, value, type = 'OBJECT', bind = 'GLOBAL', ndx = '5') => ({ name, value, size: 4, type, bind, ndx })

const exports = exportedSymbols([
  symbol('errno', 0, 'TLS', 'GLOBAL', '22'),
  symbol('_ZN3gea6detail18activeRuntimeRealmE', 0x78, 'TLS', 'WEAK', '23'),
  symbol('geapp_program_tls', 0xc0, 'TLS', 'GLOBAL', '23'),
  symbol('_ZN3gea4host12_GLOBAL__N_1L6activeE', 0x54, 'TLS', 'LOCAL', '23'),
  symbol('gea_board_format_sdcard', 0x40005678, 'FUNC'),
  symbol('malloc', 0x40001234, 'FUNC'),
  symbol('unset', 0, 'OBJECT')
])

assert.equal(exports.get('errno'), TLS_EXPORT_TAG >>> 0, 'a TLS variable at offset 0 is exported')
assert.equal(exports.get('_ZN3gea6detail18activeRuntimeRealmE'), (TLS_EXPORT_TAG | 0x78) >>> 0)
assert.equal(exports.get('geapp_program_tls'), (TLS_EXPORT_TAG | 0xc0) >>> 0)
assert.equal(exports.has('_ZN3gea4host12_GLOBAL__N_1L6activeE'), false, 'local TLS stays Home\'s')
assert.equal(exports.get('malloc'), 0x40001234)
assert.equal(exports.has('unset'), false)
assert.throws(() => exportedSymbols([symbol('high', 0x80000010, 'FUNC')]), /TLS export tag/)

console.log('geapp exports: ok')

assert.equal(exports.has('gea_board_format_sdcard'), false, 'programs cannot import the raw SD erase hook')
