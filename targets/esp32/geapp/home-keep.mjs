// SPDX-License-Identifier: GPL-3.0-only
// Home's public API, kept through --gc-sections for the programs it loads.
//
// A program links against Home, not against libraries of its own: whatever it
// calls has to be in Home's image and in Home's export table. --gc-sections
// drops every function Home itself never calls, so without help a program that
// uses a framework function Home does not (or a libc or libstdc++ function) is
// refused at launch. This writes an implicit linker script of EXTERN() entries
// naming every public definition in the archives programs build against: the
// framework, Home's own services, and the toolchain's libc, libm, libstdc++ and
// libgcc. Runs as the firmware's pre-link step, so the list always matches the
// archives being linked.
//
// What is left out:
//  - weak definitions: libstdc++'s template copies and header-inline functions
//    exist in every program that instantiates them, and a program keeps its own;
//  - a toolchain library member that defines something the firmware already
//    defines (ESP-IDF supplies its own malloc and free, and the member holding
//    picolibc's would clash with them), or that calls what nothing here defines
//    (TLS setup reads linker-script symbols, the page allocator calls
//    sigprocmask): pulling it would break the link;
//  - anything isExportable refuses (anonymous namespaces, the hooks a program
//    defines itself, state each program must own; see home-exports.mjs).
//  - a toolchain library member with thread-local data: ESP-IDF's FreeRTOS port
//    reserves the firmware's whole TLS block at the top of every task's stack,
//    so picolibc's buffers for its non-reentrant calls (fcvtl alone has 4,967
//    bytes, with fcvt, ecvt, localtime, asctime, strtok, rand48...) grew every
//    task by 5.6 KB: the IPC task no longer fit its stack and the Mosaico
//    aborted before app_main, and the S3 AMOLED ran out of internal RAM for
//    Bluetooth. Home still links any such member it calls itself (errno).
import { execFileSync } from 'node:child_process'
import fs from 'node:fs'
import path from 'node:path'
import { pathToFileURL } from 'node:url'

import { isExportable } from './home-exports.mjs'

const STRONG = /^[TDBRGSu]$/
const DEFINED = /^[TDBRGSuVWvwiC]$/

function nmLines(nm, args) {
  return execFileSync(nm, ['-P', ...args], { encoding: 'utf8', maxBuffer: 1 << 29, stdio: ['ignore', 'pipe', 'ignore'] }).split('\n')
}

// The members of `archive` with a non-empty .tdata or .tbss section, by file
// name. readelf -S prints "File: archive(member)" before each member's table.
function threadLocalMembers(archive, nm) {
  const readelf = nm.replace(/nm(\.exe)?$/, 'readelf$1')
  const found = new Set()
  let member = null
  const output = execFileSync(readelf, ['-SW', archive], { encoding: 'utf8', maxBuffer: 1 << 29, stdio: ['ignore', 'pipe', 'ignore'] })
  for (const line of output.split('\n')) {
    const file = line.match(/^File: .*\(([^()]+)\)$/)
    if (file) {
      member = file[1]
      continue
    }
    const section = line.match(/\]\s+\.t(?:data|bss)\S*\s+\S+\s+[0-9a-f]+\s+[0-9a-f]+\s+([0-9a-f]+)/)
    if (member && section && Number.parseInt(section[1], 16) > 0) found.add(member)
  }
  return found
}

// nm -P: "name type value size", grouped under "archive[member]:" headers.
export function archiveMembers(archive, nm, { threadLocal = false } = {}) {
  const members = []
  const tls = threadLocal ? threadLocalMembers(archive, nm) : new Set()
  let member = null
  for (const line of nmLines(nm, ['-g', archive])) {
    if (line.endsWith(':') && !line.includes(' ')) {
      const name = line.slice(0, -1)
      const file = name.match(/\[([^\]]+)\]$/)
      member = { name, strong: [], defined: [], undefined: [], threadLocal: Boolean(file && tls.has(file[1])) }
      members.push(member)
      continue
    }
    const [name, type] = line.split(' ')
    if (!member || !type) continue
    if (type === 'U') member.undefined.push(name)
    else if (DEFINED.test(type)) {
      member.defined.push(name)
      if (STRONG.test(type)) member.strong.push(name)
    }
  }
  return members
}

// Every definition in the firmware's own archives (ESP-IDF and its components),
// less the archives in `exclude`.
function firmwareDefinitions(buildDir, nm, exclude = []) {
  const skip = new Set(exclude.map((archive) => path.resolve(archive)))
  const archives = []
  const walk = (dir) => {
    for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, entry.name)
      if (entry.isDirectory()) walk(full)
      else if (entry.name.endsWith('.a') && !skip.has(path.resolve(full))) archives.push(full)
    }
  }
  walk(path.join(buildDir, 'esp-idf'))
  const names = new Set()
  for (const archive of archives) {
    for (const line of nmLines(nm, ['-g', '--defined-only', archive])) {
      const [name, type] = line.split(' ')
      if (type && !name.endsWith(':')) names.add(name)
    }
  }
  return names
}

// The members that can be linked, given the definitions in `base`: every
// reference `needs` selects resolves to `base` or another such member (a
// fixpoint, since dropping one member can strand another).
function linkableMembers(members, base, needs = () => true) {
  for (;;) {
    const available = new Set(base)
    for (const member of members) for (const name of member.defined) available.add(name)
    const linkable = members.filter((member) => member.undefined.every((name) => !needs(name) || available.has(name)))
    if (linkable.length === members.length) return members
    members = linkable
  }
}

// A reference into Gea's own namespace. The toolchain, ESP-IDF and the ROM
// (whose symbols come from linker scripts, not archives) satisfy everything
// else; what can be missing is a Gea platform piece the board does not build.
const geaReference = (name) => /^_ZN?K?3gea/.test(name)

// The toolchain members that can be linked into this firmware: none redefines
// a firmware symbol with a strong definition, and every reference resolves.
// Weak and link-once definitions do not clash: every C++ object with exception
// tables carries DW.ref.__gxx_personality_v0, so counting it as a redefinition
// dropped libstdc++'s floating_from_chars.o (std::from_chars) from Home, and a
// program that parses a number refused to build.
function linkableToolchainMembers(libraries, firmware, nm) {
  const members = libraries.flatMap((archive) => archiveMembers(archive, nm, { threadLocal: true })).filter((member) => !member.strong.some((name) => firmware.has(name)))
  return linkableMembers(members, firmware)
}

export function publicDefinitions(archive, nm) {
  return archiveMembers(archive, nm).flatMap((member) => member.strong).filter(isExportable)
}

// The toolchain archives a link with these flags uses. -print-file-name ignores
// -specs, which is what moves the libraries to picolibc's tree, so the linker
// is asked instead: an empty program linked with them, tracing what it opens.
function toolchainLibraries(cxx, flags) {
  const output = execFileSync(
    cxx,
    [...flags, '-nostartfiles', '-Wl,--unresolved-symbols=ignore-all', '-Wl,-t', '-x', 'c++', '-', '-o', '/dev/null', '-lstdc++', '-lm', '-lc', '-lgcc'],
    { encoding: 'utf8', input: 'int main() { return 0; }\n', stdio: ['pipe', 'pipe', 'pipe'] }
  )
  const found = new Set()
  for (const line of output.split('\n')) {
    const match = line.trim().match(/^(.*\/lib(?:c|m|stdc\+\+|gcc)\.a)/)
    if (match) found.add(match[1])
  }
  if (found.size !== 4) throw new Error(`could not find libc, libm, libstdc++ and libgcc for ${cxx} (found ${[...found].join(', ') || 'none'})`)
  return [...found]
}

// The framework and Home's services are kept member by member too: a member
// that refers to a Gea symbol nothing defines -- the camera backend on a board
// with no camera driver -- would break the link once forced in, so it is left
// out, along with whatever needs it.
export function writeKeepScript(out, { nm, cxx, buildDir, flags = [], archives }) {
  const firmware = firmwareDefinitions(buildDir, nm)
  const toolchain = linkableToolchainMembers(toolchainLibraries(cxx, flags), firmware, nm)
  const base = firmwareDefinitions(buildDir, nm, archives)
  for (const member of toolchain) for (const name of member.defined) base.add(name)
  const kept = linkableMembers(archives.flatMap((archive) => archiveMembers(archive, nm)), base, geaReference)
  const names = new Set()
  // A thread-local member still resolves references (above) but is not forced,
  // and neither is a member that would pull one in: fcvtl calls fcvt, ctime
  // calls asctime, psignal calls strsignal, each with a buffer of its own.
  const forced = [...kept, ...linkableMembers(toolchain.filter((member) => !member.threadLocal), firmware)]
  for (const member of forced) for (const name of member.strong) if (isExportable(name)) names.add(name)
  const body = `/* Home's public API, written by home-keep.mjs before every link. */\nEXTERN(\n${[...names].sort().join('\n')}\n)\n`
  if (!fs.existsSync(out) || fs.readFileSync(out, 'utf8') !== body) fs.writeFileSync(out, body)
  return names.size
}

if (process.argv[1] && import.meta.url === pathToFileURL(fs.realpathSync(process.argv[1])).href) {
  // home-keep.mjs <out.ld> <nm> <c++> <build-dir> [--flags <flag>... --] <archive>...
  const [out, nm, cxx, buildDir, ...rest] = process.argv.slice(2)
  let archives = rest
  let flags = []
  if (rest[0] === '--flags') {
    const end = rest.indexOf('--')
    flags = rest.slice(1, end < 0 ? rest.length : end).filter(Boolean)
    archives = end < 0 ? [] : rest.slice(end + 1)
  }
  if (!out || !nm || !cxx || !buildDir || archives.length === 0) {
    console.error('usage: home-keep.mjs <out.ld> <nm> <c++> <build-dir> [--flags <flag>... --] <archive>...')
    process.exit(2)
  }
  try {
    writeKeepScript(out, { nm, cxx, buildDir, flags, archives })
  } catch (error) {
    console.error(`geapp: ${error.message}`)
    process.exit(1)
  }
}
