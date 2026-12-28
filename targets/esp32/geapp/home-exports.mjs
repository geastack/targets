#!/usr/bin/env node
// SPDX-License-Identifier: GPL-3.0-only
// Fills the firmware's .geapp export table (geapp_exports.cpp) from the linked
// ELF's own symbol table, in place, before the ELF becomes the flashable image.
//
//   node home-exports.mjs <firmware.elf> <readelf> [--list <exports.txt>]
//
// Exported: every defined global or weak symbol with a nonzero address, minus
//  - anonymous-namespace entities (`_GLOBAL__N_`): they are private to their
//    translation unit, and a program's own may share a mangled name with the
//    firmware's by accident (geatsc numbers declarations per file);
//  - the program hooks: what a program defines for the runtime to call. A
//    program must bind its own, never the firmware program's;
//  - the runtime's per-program registries (PROGRAM_STATE_REGISTRIES).
// The table is keyed by the 64-bit FNV-1a hash of the name, sorted by hash; a
// collision between two exported names fails the build. Each entry also
// carries 32 bits of the export's signature digest (its type, or its return
// and parameter types), read from the ELF's DWARF (dwarf-abi.mjs).
//
// The same pass fills the layout table (gea_home_layouts): a digest of every
// named type's layout. A program records the layouts and signatures it was
// compiled against (its abi/<target> entry) and the device refuses it when
// any of them differs here. <firmware.elf>.abi.json keeps both tables for
// program builds and SDKs.

import { execFileSync } from 'node:child_process'
import fs from 'node:fs'
import { pathToFileURL } from 'node:url'

import { abiFacts, fnv1a64, homeAbiTables, sharedLayoutFingerprint, writeHomeAbi } from './dwarf-abi.mjs'

export { fnv1a64 }

const MAGIC = 'GEAXPORT'
const VERSION = 1
const HEADER_BYTES = 24
const ENTRY_BYTES = 16
const LAYOUTS_MAGIC = 'GEALAYOT'
const LAYOUT_BYTES = 12

// Names a program defines and the runtime calls (gea_app_entry.cpp,
// app_main.cpp, the asset and font registries).
export const PROGRAM_HOOK_NAMES = new Set([
  '_Z15__gea_top_levelv',
  '_Z31gea_plugin_cpp_register_preludev',
  '_Z24gea_cpp_clear_microtasksv',
  'gea_cycle_collection_defer_begin',
  'gea_cycle_collection_defer_end',
  'gea_embedded_asset_lookup',
  'gea_embedded_assets_prepare',
  'gea_home_exports'
])
// Whole namespaces of generated program entry points.
export const PROGRAM_HOOK_PREFIXES = [
  '_ZN3gea9framework3app9generated',
  '_ZN3gea9framework8graphics9generated'
]

// The compiler runtime's registries of per-program state (gea_runtime.h):
// class statics, key tables, boxing tables, caches keyed by a program's own
// addresses or declaration names. Bound to the firmware's copy, a program
// files its entries in a table that outlives it -- objects its static
// destructors have destroyed, keys into an image that has been freed, and a
// declaration name another program reuses for a different class. Unexported,
// each program keeps its own copy, destroyed at finalize and freed with it.
// Matched on the mangled function name, so the function, its local statics
// and their guards all stay private together.
export const PROGRAM_STATE_REGISTRIES = [
  '27constructorStaticViewOwners',
  '28sharedConstructorStaticState',
  '23nativeKeyTablePositions',
  '17hostViewToStrings',
  '15boxedPromiseOps',
  '11boxedMapOps',
  '19promisePayloadTypes',
  '17errorPayloadTypes',
  '14symbolRegistry',
  '17declaredSymbolIds',
  '20hostIntrinsicSidecar',
  '23builtinFunctionIdentity',
  '18literalPropertyGet'
]

export function isExportable(name) {
  if (!name || name.includes('_GLOBAL__N_')) return false
  // Only the firmware's Settings service may invoke the board erase hook.
  if (name === 'gea_board_format_sdcard') return false
  if (PROGRAM_HOOK_NAMES.has(name)) return false
  if (PROGRAM_STATE_REGISTRIES.some((registry) => name.includes(registry))) return false
  return !PROGRAM_HOOK_PREFIXES.some((prefix) => name.startsWith(prefix))
}

// readelf -sW: Num: Value Size Type Bind Vis Ndx Name
export function readSymbols(elf, readelf) {
  const output = execFileSync(readelf, ['-sW', elf], { encoding: 'utf8', maxBuffer: 1 << 28 })
  const symbols = []
  for (const line of output.split('\n')) {
    const match = line.match(/^\s*\d+:\s+([0-9a-f]+)\s+(\d+|0x[0-9a-f]+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)/)
    if (!match) continue
    const [, value, size, type, bind, , ndx, name] = match
    symbols.push({ value: parseInt(value, 16), size: Number(size), type, bind, ndx, name })
  }
  return symbols
}

function readSections(elf, readelf) {
  const output = execFileSync(readelf, ['-SW', elf], { encoding: 'utf8', maxBuffer: 1 << 26 })
  const sections = []
  for (const line of output.split('\n')) {
    const match = line.match(/^\s*\[\s*\d+\]\s+(\S+)\s+(\S+)\s+([0-9a-f]+)\s+([0-9a-f]+)\s+([0-9a-f]+)/)
    if (!match) continue
    const [, name, type, address, offset, size] = match
    sections.push({ name, type, address: parseInt(address, 16), offset: parseInt(offset, 16), size: parseInt(size, 16) })
  }
  return sections
}

// A thread-local variable's entry is its offset in Home's TLS segment with
// this bit set (geapp_exports.h kTlsExportTag): the loader binds a program's
// TLS relocations to it. No firmware address has the bit.
export const TLS_EXPORT_TAG = 0x80000000

export function exportedSymbols(symbols) {
  const byName = new Map()
  for (const symbol of symbols) {
    // UNIQUE: a header-inline function's static local, the singleton programs must share.
    if (symbol.bind !== 'GLOBAL' && symbol.bind !== 'WEAK' && symbol.bind !== 'UNIQUE') continue
    if (symbol.ndx === 'UND' || symbol.type === 'FILE' || symbol.type === 'SECTION') continue
    if (!isExportable(symbol.name) || byName.has(symbol.name)) continue
    if (symbol.type === 'TLS') {
      // Offset 0 is a real variable (errno).
      byName.set(symbol.name, (TLS_EXPORT_TAG | symbol.value) >>> 0)
      continue
    }
    if (symbol.value === 0) continue
    if (symbol.value & TLS_EXPORT_TAG) throw new Error(`${symbol.name} at 0x${symbol.value.toString(16)} collides with the TLS export tag`)
    byName.set(symbol.name, symbol.value)
  }
  return byName
}

// Where the reserved table `name` sits in the ELF file.
function tableOffset(elf, symbols, sections, name) {
  const table = symbols.find((symbol) => symbol.name === name && symbol.ndx !== 'UND')
  if (!table) throw new Error(`${elf} has no ${name} table (is geapp_exports.cpp linked?)`)
  const section = sections.find(
    (candidate) => candidate.type === 'PROGBITS' && table.value >= candidate.address && table.value + table.size <= candidate.address + candidate.size
  )
  if (!section) throw new Error(`${name} at 0x${table.value.toString(16)} is in no loadable section`)
  return { fileOffset: section.offset + (table.value - section.address), size: table.size }
}

export function fillExports(elf, readelf, { list } = {}) {
  const symbols = readSymbols(elf, readelf)
  const sections = readSections(elf, readelf)
  const { fileOffset, size: tableBytes } = tableOffset(elf, symbols, sections, 'gea_home_exports')
  const layoutsTable = tableOffset(elf, symbols, sections, 'gea_home_layouts')

  const fd = fs.openSync(elf, 'r+')
  try {
    const header = Buffer.alloc(HEADER_BYTES)
    fs.readSync(fd, header, 0, HEADER_BYTES, fileOffset)
    if (header.toString('latin1', 0, 8) !== MAGIC) throw new Error(`gea_home_exports in ${elf} does not start with ${MAGIC}`)
    const capacity = header.readUInt32LE(16)
    if (HEADER_BYTES + capacity * ENTRY_BYTES > tableBytes) throw new Error(`gea_home_exports capacity ${capacity} exceeds its ${tableBytes} bytes`)

    const exports = exportedSymbols(symbols)
    const abi = homeAbiTables(abiFacts(fs.readFileSync(elf)), exports.keys())
    // What the tables need, recorded before they are checked: the build sizes
    // them from this (sizeHomeTables) and links again when they are too small.
    fs.writeFileSync(`${elf}.tables.json`, JSON.stringify({ exports: exports.size, layouts: abi.layouts.size }) + '\n')
    if (exports.size > capacity) {
      throw new Error(`the firmware exports ${exports.size} symbols but the table holds ${capacity}`)
    }
    const entries = []
    const seen = new Map()
    for (const [name, address] of exports) {
      const hash = fnv1a64(name)
      const other = seen.get(hash)
      if (other !== undefined) throw new Error(`export hash collision: ${other} and ${name}`)
      seen.set(hash, name)
      entries.push({ hash, address, name })
    }
    entries.sort((a, b) => (a.hash < b.hash ? -1 : a.hash > b.hash ? 1 : 0))

    const body = Buffer.alloc(HEADER_BYTES + entries.length * ENTRY_BYTES)
    body.write(MAGIC, 0, 'latin1')
    body.writeUInt32LE(VERSION, 8)
    body.writeUInt32LE(entries.length, 12)
    body.writeUInt32LE(capacity, 16)
    entries.forEach((entry, index) => {
      const at = HEADER_BYTES + index * ENTRY_BYTES
      body.writeBigUInt64LE(entry.hash, at)
      body.writeUInt32LE(entry.address >>> 0, at + 8)
      body.writeUInt32LE(abi.signatures.get(entry.hash) || 0, at + 12)
    })
    fs.writeSync(fd, body, 0, body.length, fileOffset)

    const layoutHeader = Buffer.alloc(HEADER_BYTES)
    fs.readSync(fd, layoutHeader, 0, HEADER_BYTES, layoutsTable.fileOffset)
    if (layoutHeader.toString('latin1', 0, 8) !== LAYOUTS_MAGIC) throw new Error(`gea_home_layouts in ${elf} does not start with ${LAYOUTS_MAGIC}`)
    const layoutCapacity = layoutHeader.readUInt32LE(16)
    if (HEADER_BYTES + layoutCapacity * LAYOUT_BYTES > layoutsTable.size) throw new Error(`gea_home_layouts capacity ${layoutCapacity} exceeds its ${layoutsTable.size} bytes`)
    if (abi.layouts.size > layoutCapacity) {
      throw new Error(`the firmware has ${abi.layouts.size} type layouts but the table holds ${layoutCapacity}`)
    }
    const layouts = [...abi.layouts].sort((a, b) => (a[0] < b[0] ? -1 : a[0] > b[0] ? 1 : 0))
    const layoutBody = Buffer.alloc(HEADER_BYTES + layouts.length * LAYOUT_BYTES)
    layoutBody.write(LAYOUTS_MAGIC, 0, 'latin1')
    layoutBody.writeUInt32LE(VERSION, 8)
    layoutBody.writeUInt32LE(layouts.length, 12)
    layoutBody.writeUInt32LE(layoutCapacity, 16)
    layouts.forEach(([hash, value], index) => {
      const at = HEADER_BYTES + index * LAYOUT_BYTES
      layoutBody.writeUInt32LE(Number(hash & 0xffffffffn), at)
      layoutBody.writeUInt32LE(Number(hash >> 32n), at + 4)
      layoutBody.writeUInt32LE(value, at + 8)
    })
    fs.writeSync(fd, layoutBody, 0, layoutBody.length, layoutsTable.fileOffset)
    // A v2 loader reserves a fingerprint after the full, fixed-capacity
    // array. An earlier loader has no room there and keeps v1 packages.
    const fingerprintOffset = HEADER_BYTES + layoutCapacity * LAYOUT_BYTES
    if (layoutsTable.size === fingerprintOffset + 32) {
      abi.shared = sharedLayoutFingerprint(abi.layouts)
      const fingerprint = abi.shared ? Buffer.from(abi.shared, 'hex') : Buffer.alloc(32)
      fs.writeSync(fd, fingerprint, 0, fingerprint.length, layoutsTable.fileOffset + fingerprintOffset)
    }
    writeHomeAbi(`${elf}.abi.json`, abi, fs)
    if (list) fs.writeFileSync(list, entries.map((entry) => entry.name).sort().join('\n') + '\n')
    return { count: entries.length, capacity, layouts: layouts.length, layoutCapacity, signatures: abi.signatures.size }
  } finally {
    fs.closeSync(fd)
  }
}

// The tables are reserved in Home's image, so their size is flash Home spends:
// sized from what the last link needed, with room to grow before the next
// resize. geapp_exports.cpp includes the header; a missing one (the first
// configure) gets the defaults there. Returns true when the header changed and
// Home has to be compiled and linked again.
export const TABLE_CAPACITY_HEADER = 'geapp_table_capacity.h'
const roomFor = (needed, headroom) => Math.ceil((needed * headroom) / 1024) * 1024

export function sizeHomeTables(elf, header) {
  if (!fs.existsSync(`${elf}.tables.json`)) return false
  const needs = JSON.parse(fs.readFileSync(`${elf}.tables.json`, 'utf8'))
  const current = fs.existsSync(header) ? fs.readFileSync(header, 'utf8') : ''
  const capacityOf = (name) => Number(current.match(new RegExp(`#define ${name} (\\d+)`))?.[1] || 0)
  const sized = (name, needed) => {
    const capacity = capacityOf(name)
    return capacity >= needed && capacity <= roomFor(needed, 1.3) ? capacity : roomFor(needed, 1.1)
  }
  const body =
    '// Written by the build from what the last link needed (home-exports.mjs).\n' +
    `#define GEA_GEAPP_EXPORTS_CAPACITY ${sized('GEA_GEAPP_EXPORTS_CAPACITY', needs.exports)}\n` +
    `#define GEA_GEAPP_LAYOUTS_CAPACITY ${sized('GEA_GEAPP_LAYOUTS_CAPACITY', needs.layouts)}\n`
  if (body === current) return false
  fs.writeFileSync(header, body)
  return true
}

if (process.argv[1] && import.meta.url === pathToFileURL(fs.realpathSync(process.argv[1])).href) {
  const [elf, readelf, ...rest] = process.argv.slice(2)
  if (!elf || !readelf) {
    console.error('usage: home-exports.mjs <firmware.elf> <readelf> [--list <exports.txt>]')
    process.exit(2)
  }
  const listIndex = rest.indexOf('--list')
  const list = listIndex >= 0 ? rest[listIndex + 1] : undefined
  try {
    const { count, capacity, layouts, layoutCapacity, signatures } = fillExports(elf, readelf, { list })
    console.log(`geapp: exported ${count} of ${capacity} firmware symbols (${signatures} with signatures), ${layouts} of ${layoutCapacity} type layouts`)
  } catch (error) {
    console.error(`geapp: ${error.message}`)
    process.exit(1)
  }
}
