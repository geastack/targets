// What a .geapp program and Home must agree on, read from their DWARF.
//
// A program binds Home's functions and variables by name, and a mangled name
// carries a C++ function's parameters but not the layout of the types it
// passes, nor its return type, nor a variable's type; a C name carries
// nothing. So beside the names, each side records:
//
//   layouts     every named, complete type: size, members with their offsets
//               and types, bases, virtual-table slots, enumerator values; a
//               typedef records what it names
//   signatures  every external function (return and parameter types) and
//               variable (its type), keyed by its symbol name
//
// each as a 64-bit digest of a canonical text. A program is compatible with a
// Home when every layout and signature the program was compiled against is
// unchanged in that Home: a Home may add types, members of types the program
// never sees, functions and variables, and may change code, without breaking
// installed programs.
//
// The reader handles the DWARF 4 and 5 GCC emits for ESP32 targets, in a
// linked image (Home's ELF, a program's .so): no relocations to apply.

import { createHash } from 'node:crypto'
import { readFileSync } from 'node:fs'

// ---- ELF ---------------------------------------------------------------

export function elfSections(buffer) {
  if (buffer.readUInt32BE(0) !== 0x7f454c46) throw new Error('not an ELF file')
  if (buffer[4] !== 1 || buffer[5] !== 1) throw new Error('only 32-bit little-endian ELF is supported')
  const shoff = buffer.readUInt32LE(0x20)
  const shentsize = buffer.readUInt16LE(0x2e)
  const shnum = buffer.readUInt16LE(0x30)
  const shstrndx = buffer.readUInt16LE(0x32)
  const headers = []
  for (let i = 0; i < shnum; i++) {
    const at = shoff + i * shentsize
    headers.push({
      nameOffset: buffer.readUInt32LE(at),
      type: buffer.readUInt32LE(at + 4),
      flags: buffer.readUInt32LE(at + 8),
      offset: buffer.readUInt32LE(at + 16),
      size: buffer.readUInt32LE(at + 20)
    })
  }
  const names = headers[shstrndx]
  const sections = new Map()
  for (const header of headers) {
    const start = names.offset + header.nameOffset
    const name = buffer.toString('latin1', start, buffer.indexOf(0, start))
    if (header.flags & 0x800) throw new Error(`section ${name} is compressed; build without --compress-debug-sections`)
    sections.set(name, header.type === 8 ? Buffer.alloc(0) : buffer.subarray(header.offset, header.offset + header.size))
  }
  return sections
}

// ---- DWARF -------------------------------------------------------------

const TAG = {
  array: 0x01, class: 0x02, enumeration: 0x04, formalParameter: 0x05, member: 0x0d, pointer: 0x0f, reference: 0x10,
  compileUnit: 0x11, structure: 0x13, subroutine: 0x15, typedef: 0x16, union: 0x17, inheritance: 0x1c,
  ptrToMember: 0x1f, subrange: 0x21, baseType: 0x24, const: 0x26, enumerator: 0x28, subprogram: 0x2e,
  variable: 0x34, volatile: 0x35, restrict: 0x37, namespace: 0x39, unspecified: 0x3b, rvalueReference: 0x42,
  atomic: 0x47, unspecifiedParameters: 0x18
}
const AT = {
  name: 0x03, byteSize: 0x0b, bitOffset: 0x0c, bitSize: 0x0d, constValue: 0x1c, upperBound: 0x2f, count: 0x37,
  dataMemberLocation: 0x38, declaration: 0x3c, external: 0x3f, specification: 0x47, type: 0x49,
  virtuality: 0x4c, vtableElemLocation: 0x4d, dataBitOffset: 0x6b, linkageName: 0x6e, mipsLinkageName: 0x2007,
  artificial: 0x34, strOffsetsBase: 0x72, encoding: 0x3e, declFile: 0x3a
}
const WANTED = new Set(Object.values(AT))

class Reader {
  constructor(buffer, offset = 0) {
    this.b = buffer
    this.p = offset
  }
  u8() { return this.b[this.p++] }
  u16() { const v = this.b.readUInt16LE(this.p); this.p += 2; return v }
  u32() { const v = this.b.readUInt32LE(this.p); this.p += 4; return v }
  u64() { const v = this.b.readBigUInt64LE(this.p); this.p += 8; return v }
  uleb() {
    let result = 0, shift = 0, byte
    do {
      byte = this.b[this.p++]
      result += (byte & 0x7f) * 2 ** shift
      shift += 7
    } while (byte & 0x80)
    return result
  }
  sleb() {
    let result = 0n, shift = 0n, byte
    do {
      byte = this.b[this.p++]
      result |= BigInt(byte & 0x7f) << shift
      shift += 7n
    } while (byte & 0x80)
    if (byte & 0x40) result -= 1n << shift
    return Number(result)
  }
  cstr() {
    const end = this.b.indexOf(0, this.p)
    const s = this.b.toString('utf8', this.p, end)
    this.p = end + 1
    return s
  }
}

function parseAbbrevs(buffer, offset) {
  const r = new Reader(buffer, offset)
  const table = new Map()
  for (;;) {
    const code = r.uleb()
    if (code === 0) break
    const tag = r.uleb()
    const children = r.u8() === 1
    const specs = []
    for (;;) {
      const at = r.uleb()
      const form = r.uleb()
      if (at === 0 && form === 0) break
      specs.push([at, form, form === 0x21 ? r.sleb() : 0])
    }
    table.set(code, { tag, children, specs })
  }
  return table
}

// A location or vtable slot written as DW_OP_constu/plus_uconst N.
function exprConstant(block) {
  if (!block || !block.length) return undefined
  const r = new Reader(block)
  const op = r.u8()
  if (op === 0x10 || op === 0x23) return r.uleb()  // constu, plus_uconst
  if (op >= 0x30 && op <= 0x4f) return op - 0x30  // lit0..lit31
  return undefined
}

// Every DIE of every compilation unit, one unit at a time:
// visit(unit) gets { dies: Map<offset, die> } with die = { tag, attrs, children, parent }.
function forEachUnit(sections, visit) {
  const info = sections.get('.debug_info')
  const abbrev = sections.get('.debug_abbrev')
  const str = sections.get('.debug_str') || Buffer.alloc(0)
  const lineStr = sections.get('.debug_line_str') || Buffer.alloc(0)
  const strOffsets = sections.get('.debug_str_offsets')
  if (!info || !abbrev) throw new Error('no DWARF (.debug_info): build with -g')
  const abbrevCache = new Map()
  const at = (s, o) => s.toString('utf8', o, s.indexOf(0, o))
  let offset = 0
  while (offset < info.length) {
    const r = new Reader(info, offset)
    let length = r.u32()
    if (length === 0xffffffff) throw new Error('64-bit DWARF is not supported')
    const end = r.p + length
    const version = r.u16()
    let addressSize, abbrevOffset, unitType = 1
    if (version >= 5) {
      unitType = r.u8()
      addressSize = r.u8()
      abbrevOffset = r.u32()
      if (unitType === 2 || unitType === 6) { r.p += 12 }  // type / split type units
      else if (unitType === 4 || unitType === 5) { r.p += 8 }  // skeleton / split compile
    } else {
      abbrevOffset = r.u32()
      addressSize = r.u8()
    }
    if (!abbrevCache.has(abbrevOffset)) abbrevCache.set(abbrevOffset, parseAbbrevs(abbrev, abbrevOffset))
    const abbrevs = abbrevCache.get(abbrevOffset)
    const dies = new Map()
    const stack = []
    let strOffsetsBase = 8
    const readForm = (form, implicit) => {
      switch (form) {
        case 0x01: { const v = addressSize === 4 ? r.u32() : Number(r.u64()); return v }
        case 0x03: { const n = r.u16(); const v = info.subarray(r.p, r.p + n); r.p += n; return v }
        case 0x04: { const n = r.u32(); const v = info.subarray(r.p, r.p + n); r.p += n; return v }
        case 0x05: return r.u16()
        case 0x06: return r.u32()
        case 0x07: return Number(r.u64())
        case 0x08: return r.cstr()
        case 0x09: case 0x18: { const n = r.uleb(); const v = info.subarray(r.p, r.p + n); r.p += n; return v }
        case 0x0a: { const n = r.u8(); const v = info.subarray(r.p, r.p + n); r.p += n; return v }
        case 0x0b: return r.u8()
        case 0x0c: return r.u8() !== 0
        case 0x0d: return r.sleb()
        case 0x0e: return at(str, r.u32())
        case 0x0f: return r.uleb()
        case 0x10: return { abs: r.u32() }
        case 0x11: return { rel: r.u8() }
        case 0x12: return { rel: r.u16() }
        case 0x13: return { rel: r.u32() }
        case 0x14: return { rel: Number(r.u64()) }
        case 0x15: return { rel: r.uleb() }
        case 0x16: return readForm(r.uleb(), 0)
        case 0x17: return r.u32()
        case 0x19: return true
        case 0x1a: case 0x25: case 0x26: case 0x27: case 0x28: {
          const index = form === 0x1a ? r.uleb() : form === 0x25 ? r.u8() : form === 0x26 ? r.u16() : form === 0x27 ? (r.u16() | (r.u8() << 16)) : r.u32()
          if (!strOffsets) throw new Error('DW_FORM_strx without .debug_str_offsets')
          return at(str, strOffsets.readUInt32LE(strOffsetsBase + index * 4))
        }
        case 0x1b: return r.uleb()
        case 0x1c: return r.u32()
        case 0x1d: return r.u32()
        case 0x1e: r.p += 16; return null
        case 0x1f: return at(lineStr, r.u32())
        case 0x20: return { sig: r.u64() }
        case 0x21: return implicit
        case 0x22: case 0x23: return r.uleb()
        case 0x24: return Number(r.u64())
        case 0x29: return r.u8()
        case 0x2a: return r.u16()
        case 0x2b: r.p += 3; return null
        case 0x2c: return r.u32()
        default: throw new Error(`unsupported DWARF form 0x${form.toString(16)} at .debug_info+0x${r.p.toString(16)}`)
      }
    }
    while (r.p < end) {
      const dieOffset = r.p - offset
      const code = r.uleb()
      if (code === 0) {
        stack.pop()
        continue
      }
      const abbreviation = abbrevs.get(code)
      if (!abbreviation) throw new Error(`bad abbreviation ${code} at .debug_info+0x${(r.p - 1).toString(16)}`)
      const attrs = {}
      for (const [name, form, implicit] of abbreviation.specs) {
        const value = readForm(form, implicit)
        if (WANTED.has(name)) attrs[name] = value
      }
      if (abbreviation.tag === TAG.compileUnit && attrs[AT.strOffsetsBase] !== undefined) strOffsetsBase = attrs[AT.strOffsetsBase]
      const die = { offset: dieOffset, tag: abbreviation.tag, attrs, children: [], parent: stack.length ? stack[stack.length - 1] : null }
      if (die.parent) die.parent.children.push(die)
      dies.set(dieOffset, die)
      if (abbreviation.children) stack.push(die)
    }
    if (unitType === 1 || unitType === 3) visit({ dies, version })
    offset = end
  }
}

// ---- canonical descriptions ---------------------------------------------

const SCOPES = new Set([TAG.namespace, TAG.structure, TAG.class, TAG.union, TAG.enumeration])
const RECORDS = new Set([TAG.structure, TAG.class, TAG.union])

function unitModel(dies) {
  const ref = (die, name) => {
    const value = die.attrs[name]
    if (!value) return null
    if (value.rel !== undefined) return dies.get(value.rel) || null
    return null  // cross-unit and type-unit references are described by name only
  }
  // The DIE that carries the name for a definition written out of line.
  const named = (die) => {
    let current = die
    for (let i = 0; i < 4 && current; i++) {
      if (current.attrs[AT.name] !== undefined) return current
      current = ref(current, AT.specification)
    }
    return die
  }
  const scopeCache = new Map()
  const scopeOf = (die) => {
    if (scopeCache.has(die)) return scopeCache.get(die)
    let parent = die.parent
    // A definition out of line belongs where its declaration was.
    const spec = ref(die, AT.specification)
    if (spec) parent = spec.parent
    let result = ''
    if (parent && SCOPES.has(parent.tag)) {
      const own = parent.attrs[AT.name]
      const outer = scopeOf(parent)
      if (own === undefined) result = parent.tag === TAG.namespace ? `${outer}(anonymous)::` : `${outer}{anon}::`
      else result = `${outer}${own}::`
    }
    scopeCache.set(die, result)
    return result
  }
  const qualified = (die) => {
    const n = named(die)
    const own = n.attrs[AT.name]
    return own === undefined ? null : `${scopeOf(n)}${own}`
  }

  // Type names for a layout keep typedef names: libstdc++ spells a member
  // through a typedef that means different things in different units
  // (std::__cow_string is the old basic_string inside cow-stdexcept.cc, a
  // wrapper of the same size in the headers), so resolving it would invent a
  // mismatch. A signature resolves typedefs: what is passed is the type
  // underneath, and the P4's newlib declares `tan(__float64)` where the
  // header says `double`.
  const namer = (resolveTypedefs) => {
    const nameCache = new Map()
    const typeName = (die, depth = 0) => {
      if (!die) return 'void'
      if (nameCache.has(die)) return nameCache.get(die)
      if (depth > 64) return '?'
      nameCache.set(die, '?')  // cycles through anonymous records
      const inner = () => typeName(ref(die, AT.type), depth + 1)
      let result
      switch (die.tag) {
        // C spells its boolean `_Bool`, C++ `bool`: one type, passed alike, and
        // a C library's header is read by both sides (a C program's unit, Home's
        // C++ unit that includes it).
        case TAG.baseType: case TAG.unspecified: result = die.attrs[AT.name] === '_Bool' ? 'bool' : (die.attrs[AT.name] ?? '?'); break
        case TAG.pointer: result = `${inner()}*`; break
        case TAG.reference: result = `${inner()}&`; break
        case TAG.rvalueReference: result = `${inner()}&&`; break
        case TAG.const: result = `const ${inner()}`; break
        case TAG.volatile: result = `volatile ${inner()}`; break
        // A restrict qualifier does not change how a value is passed, and the
        // two sides disagree on it: the P4's newlib carries its own debug info
        // (gmtime_r's parameters are `restrict`), a program sees the public
        // header (they are not).
        case TAG.restrict: result = inner(); break
        case TAG.typedef: result = resolveTypedefs ? inner() : (qualified(die) ?? inner()); break
        case TAG.atomic: result = `_Atomic ${inner()}`; break
        case TAG.array: {
          const dims = die.children.filter((c) => c.tag === TAG.subrange).map((c) => {
            if (c.attrs[AT.count] !== undefined && typeof c.attrs[AT.count] === 'number') return `[${c.attrs[AT.count]}]`
            if (typeof c.attrs[AT.upperBound] === 'number') return `[${c.attrs[AT.upperBound] + 1}]`
            return '[]'
          })
          result = `${inner()}${dims.join('')}`
          break
        }
        case TAG.subroutine: result = `fn(${parameters(die)})->${inner()}`; break
        case TAG.ptrToMember: result = `${inner()} ${typeName(dies.get(die.attrs[0x1d]?.rel), depth + 1)}::*`; break
        case TAG.structure: case TAG.class: case TAG.union: case TAG.enumeration: {
          const q = qualified(die)
          // An unnamed record or enum is part of whatever names it: describe it.
          result = q ?? `{${describe(die, depth + 1)}}`
          break
        }
        default: result = `?${die.tag}`
      }
      nameCache.set(die, result)
      return result
    }
    // A parameter's top-level const is the callee's business, not the
    // caller's: `void f(const int)` and `void f(int)` are one function, and
    // GCC records whichever spelling the unit it compiled saw (a definition's,
    // a header's declaration).
    const parameterType = (die) => {
      let type = ref(die, AT.type)
      for (let depth = 0; type && depth < 64; depth++) {
        if (type.tag === TAG.const) return typeName(ref(type, AT.type))
        if (!(resolveTypedefs && type.tag === TAG.typedef)) break
        type = ref(type, AT.type)
      }
      return typeName(ref(die, AT.type))
    }
    const parameters = (die) => die.children
      .filter((c) => (c.tag === TAG.formalParameter && !c.attrs[AT.artificial]) || c.tag === TAG.unspecifiedParameters)
      .map((c) => (c.tag === TAG.unspecifiedParameters ? '...' : parameterType(c)))
      .join(',')
    return { typeName, parameters }
  }
  const { typeName, parameters } = namer(false)
  const signatureNames = namer(true)

  const describe = (die, depth = 0) => {
    const size = die.attrs[AT.byteSize]
    if (RECORDS.has(die.tag)) {
      const parts = [`${die.tag === TAG.union ? 'union' : 'struct'} size=${size}`]
      let destructor = false
      for (const child of die.children) {
        if (child.tag === TAG.member && !child.attrs[AT.declaration] && child.attrs[AT.external] === undefined) {
          const loc = child.attrs[AT.dataMemberLocation]
          const offset = typeof loc === 'number' ? loc : exprConstant(loc) ?? 0
          const bits = child.attrs[AT.bitSize] !== undefined
            ? `:${child.attrs[AT.dataBitOffset] ?? child.attrs[AT.bitOffset]}/${child.attrs[AT.bitSize]}` : ''
          parts.push(`m ${memberName(child.attrs[AT.name])}@${offset}${bits} ${typeName(ref(child, AT.type), depth + 1)}`)
        } else if (child.tag === TAG.inheritance) {
          const loc = child.attrs[AT.dataMemberLocation]
          const offset = typeof loc === 'number' ? loc : exprConstant(loc)
          parts.push(`b ${typeName(ref(child, AT.type), depth + 1)}@${offset ?? 'v'}${child.attrs[AT.virtuality] ? ' virtual' : ''}`)
        } else if (child.tag === TAG.subprogram && (child.attrs[AT.vtableElemLocation] !== undefined || child.attrs[AT.virtuality])) {
          const symbol = child.attrs[AT.linkageName] ?? child.attrs[AT.mipsLinkageName] ?? child.attrs[AT.name]
          // A virtual destructor is described differently by different
          // translation units: from a header GCC declares only the unified
          // destructor (D4) with no slot; the unit that emits the vtable
          // (libstdc++'s own objects, for its stream classes) lists the
          // complete and deleting destructors (D1, D0) with their slots. Both
          // are the same vtable, so every destructor is one entry, slotless.
          if (/D[0-4]Ev$/.test(String(symbol)) || String(child.attrs[AT.name] ?? '').startsWith('~')) {
            if (!destructor) parts.push('v dtor')
            destructor = true
            continue
          }
          const slot = exprConstant(child.attrs[AT.vtableElemLocation])
          parts.push(`v ${slot ?? '-'} ${symbol}`)
        }
      }
      return parts.join(';')
    }
    if (die.tag === TAG.enumeration) {
      const values = die.children.filter((c) => c.tag === TAG.enumerator).map((c) => `${c.attrs[AT.name]}=${c.attrs[AT.constValue]}`)
      return `enum size=${size} ${typeName(ref(die, AT.type), depth + 1)} ${values.join(',')}`
    }
    if (die.tag === TAG.typedef) return `typedef ${typeName(ref(die, AT.type), depth + 1)}`
    return '?'
  }

  return { ref, named, qualified, typeName, parameters, signatureTypeName: signatureNames.typeName, signatureParameters: signatureNames.parameters, describe, scopeOf }
}

// Mbed TLS names its struct members through MBEDTLS_PRIVATE(x), which is
// `private_x` unless a unit defines MBEDTLS_ALLOW_PRIVATE_ACCESS (its own
// library sources do; a program including its headers does not). One member
// either way: same offset, same type.
function memberName(name) {
  if (name === undefined) return ''
  return String(name).startsWith('private_') ? String(name).slice(8) : name
}

function digest(text) {
  return createHash('sha256').update(text).digest().readBigUInt64LE(0)
}

// Everything one image (Home or a program) was compiled against:
//   layouts:    Map<qualified type name, digest | AMBIGUOUS>
//   signatures: Map<symbol name, digest | AMBIGUOUS>
// A name with two different descriptions in one image (C has no one-definition
// rule; two .c files may each define their own `struct state`) is AMBIGUOUS:
// nothing can bind to it by name, so it is left out of every comparison.
export const AMBIGUOUS = -1n

export function abiFacts(elfBuffer, { keepText = false } = {}) {
  const sections = elfSections(elfBuffer)
  const layouts = new Map()
  const signatures = new Map()
  const texts = keepText ? new Map() : null
  const record = (map, name, text) => {
    const value = digest(text)
    const old = map.get(name)
    if (old === undefined) map.set(name, value)
    else if (old !== value) map.set(name, AMBIGUOUS)
    if (texts && old === undefined) texts.set(name, text)
  }
  forEachUnit(sections, ({ dies }) => {
    const model = unitModel(dies)
    for (const die of dies.values()) {
      const { tag, attrs } = die
      if (RECORDS.has(tag) || tag === TAG.enumeration || tag === TAG.typedef) {
        if (attrs[AT.declaration]) continue
        const name = model.qualified(die)
        if (!name || name.includes('(anonymous)')) continue
        // A function-local type is private to its function.
        if (die.parent && (die.parent.tag === TAG.subprogram || die.parent.tag === 0x0b)) continue
        record(layouts, name, model.describe(die))
      } else if (tag === TAG.subprogram || tag === TAG.variable) {
        // The declaration (in a header) and the definition (in the source)
        // both name the symbol; read whichever carries the types.
        const decl = model.ref(die, AT.specification) || die
        const symbol = attrs[AT.linkageName] ?? attrs[AT.mipsLinkageName] ?? decl.attrs[AT.linkageName] ?? decl.attrs[AT.mipsLinkageName]
          ?? ((attrs[AT.external] || decl.attrs[AT.external]) && !model.scopeOf(decl) ? (attrs[AT.name] ?? decl.attrs[AT.name]) : undefined)
        if (!symbol) continue
        // A declaration no source file made: GCC's own (the __cxa_atexit it
        // registers static destructors through), with no types to compare.
        if (decl.attrs[AT.declaration] && decl.attrs[AT.declFile] === undefined && attrs[AT.declFile] === undefined) continue
        // GCC's builtin declarations (__builtin_fputc where it rewrote a
        // printf, linkage name fputc) carry no parameter or return types, so
        // they would record fputc as fn()->void against the real prototype.
        if (decl.attrs[AT.declaration] && String(attrs[AT.name] ?? decl.attrs[AT.name] ?? '').startsWith('__builtin_')) continue
        if (!(attrs[AT.external] || decl.attrs[AT.external] || decl.parent && RECORDS.has(decl.parent.tag))) continue
        if (model.scopeOf(decl).includes('(anonymous)')) continue
        const text = tag === TAG.variable
          ? `var ${model.signatureTypeName(model.ref(decl, AT.type))}`
          : `fn(${model.signatureParameters(decl)})->${model.signatureTypeName(model.ref(decl, AT.type))}`
        record(signatures, symbol, text)
      }
    }
  })
  return { layouts, signatures, texts }
}

// ---- tables: Home's (firmware and SDK) and a program's (its package) -----

// The 64-bit FNV-1a of a name: how the firmware's tables key names.
export function fnv1a64(name) {
  let hash = 0xcbf29ce484222325n
  for (const byte of Buffer.from(name, 'utf8')) {
    hash ^= BigInt(byte)
    hash = (hash * 0x100000001b3n) & 0xffffffffffffffffn
  }
  return hash
}

// The firmware keeps 32 bits of each digest; 0 means "nothing recorded".
export function digest32(value) {
  return Number(value & 0xffffffffn) || 1
}

// Home's side, by name hash: every unambiguous type layout, and the
// signature of every name it exports. Two names with one hash are dropped:
// neither can be told apart on the device.
export function homeAbiTables(facts, exportedNames) {
  const layouts = new Map()
  const owner = new Map()
  const dropped = new Set()
  for (const [name, value] of facts.layouts) {
    if (value === AMBIGUOUS) continue
    const hash = fnv1a64(name)
    if (owner.has(hash) && owner.get(hash) !== name) dropped.add(hash)
    owner.set(hash, name)
    layouts.set(hash, digest32(value))
  }
  for (const hash of dropped) layouts.delete(hash)
  const signatures = new Map()
  for (const name of exportedNames) {
    const value = facts.signatures.get(name)
    if (value !== undefined && value !== AMBIGUOUS) signatures.set(fnv1a64(name), digest32(value))
  }
  return { layouts, signatures }
}

const hex = (hash) => hash.toString(16).padStart(16, '0')

// Only the tools need this list. Home already stores every layout. Its
// post-link pass writes one fingerprint over the sorted (ID, digest) pairs.
// The list is deliberately fixed across compatible firmware additions.
let sharedIds
export function sharedLayoutFingerprint(layouts) {
  sharedIds ??= new Set(readFileSync(new URL('./shared-layouts-v1.txt', import.meta.url), 'utf8')
    .trim().split(/\s+/).map(key => BigInt('0x' + key)))
  const bytes = Buffer.alloc(sharedIds.size * 12)
  let at = 0
  for (const hash of sharedIds) {
    const digest = layouts.get(hash)
    if (!digest) return undefined
    bytes.writeBigUInt64LE(hash, at)
    bytes.writeUInt32LE(digest, at + 8)
    at += 12
  }
  return createHash('sha256').update(bytes).digest('hex')
}

export function writeHomeAbi(file, tables, fs) {
  const entries = (map) => [...map].sort((a, b) => (a[0] < b[0] ? -1 : 1)).map(([hash, value]) => [hex(hash), value])
  fs.writeFileSync(file, JSON.stringify({ version: 1, shared: tables.shared, layouts: entries(tables.layouts), signatures: entries(tables.signatures) }) + '\n')
}

export function readHomeAbi(file, fs) {
  const json = JSON.parse(fs.readFileSync(file, 'utf8'))
  if (json.version !== 1) throw new Error(`${file}: unsupported Home ABI format ${json.version}`)
  const map = (entries) => new Map(entries.map(([hash, value]) => [BigInt(`0x${hash}`), value]))
  return { layouts: map(json.layouts), signatures: map(json.signatures), ...(json.shared ? { shared: json.shared } : {}) }
}

export const ABI_ENTRY_MAGIC = 'GEAPPABI'
export const ABI_ENTRY_VERSION = 1

export function abiEntryName(targetKey) {
  return `abi/${targetKey}`
}

// What a program depends on, checked against `home` (homeAbiTables):
//  - each type in its DWARF that Home also has: the program's layout must be
//    Home's (a program-private type, which Home lacks, is the program's own);
//  - each name it imports that Home records a signature for: the same.
// Returns the package entry (the device checks it again against the firmware
// it runs on) and the names that already differ from this Home.
export function programAbiEntry(programFacts, imports, home) {
  const layouts = []
  const signatures = []
  const layoutMismatches = []
  const signatureMismatches = []
  for (const [name, value] of programFacts.layouts) {
    if (value === AMBIGUOUS) continue
    const hash = fnv1a64(name)
    const theirs = home.layouts.get(hash)
    if (theirs === undefined) continue
    const ours = digest32(value)
    if (ours !== theirs) layoutMismatches.push(name)
    layouts.push([hash, ours])
  }
  for (const name of imports) {
    const value = programFacts.signatures.get(name)
    if (value === undefined || value === AMBIGUOUS) continue
    const hash = fnv1a64(name)
    const theirs = home.signatures.get(hash)
    if (theirs === undefined) continue
    const ours = digest32(value)
    if (ours !== theirs) signatureMismatches.push(name)
    signatures.push([hash, ours])
  }
  const entry = encodeProgramAbi(layouts, signatures, layoutMismatches.length ? undefined : home.shared)
  return { entry, layouts: layouts.length, signatures: signatures.length, layoutMismatches, signatureMismatches }
}

export function encodeProgramAbi(layouts, signatures, fingerprint) {
  const byHash = (a, b) => (a[0] < b[0] ? -1 : a[0] > b[0] ? 1 : 0)
  // Only fold a complete, exact match. An old SDK, a smaller app, a
  // different dictionary or any changed field keeps the full v1 record.
  const shared = fingerprint && sharedLayoutFingerprint(new Map(layouts)) === fingerprint
  const explicit = shared ? layouts.filter(([hash]) => !sharedIds.has(hash)) : [...layouts]
  const header = shared ? 56 : 24
  const entry = Buffer.alloc(header + (explicit.length + signatures.length) * 12)
  entry.write(ABI_ENTRY_MAGIC, 0, 'latin1')
  entry.writeUInt32LE(shared ? 2 : ABI_ENTRY_VERSION, 8)
  entry.writeUInt32LE(explicit.length, 12)
  entry.writeUInt32LE(signatures.length, 16)
  if (shared) entry.write(fingerprint, 24, 'hex')
  let at = header
  for (const [hash, value] of [...explicit.sort(byHash), ...[...signatures].sort(byHash)]) {
    entry.writeUInt32LE(Number(hash & 0xffffffffn), at)
    entry.writeUInt32LE(Number(hash >> 32n), at + 4)
    entry.writeUInt32LE(value, at + 8)
    at += 12
  }
  return entry
}
