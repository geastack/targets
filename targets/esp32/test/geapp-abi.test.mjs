// The geapp ABI records (geapp/dwarf-abi.mjs): what a program was compiled
// against, read from DWARF, and how it is compared with a Home. The fixtures
// are one source in four variants (fixtures/geapp-abi/abi.cpp), built for
// RISC-V and Xtensa: a compatible change must keep every record a program
// depends on, a layout or signature break must show.
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'

import {
  ABI_ENTRY_MAGIC,
  AMBIGUOUS,
  abiFacts,
  digest32,
  encodeProgramAbi,
  fnv1a64,
  homeAbiTables,
  programAbiEntry,
  readHomeAbi,
  sharedLayoutFingerprint,
  writeHomeAbi
} from '../geapp/dwarf-abi.mjs'

const fixture = (arch, variant) => readFileSync(new URL(`./fixtures/geapp-abi/${arch}-v${variant}.so`, import.meta.url))

// Names whose record differs between two images (both have them).
function changed(a, b, kind) {
  const names = []
  for (const [name, value] of a[kind]) {
    const other = b[kind].get(name)
    if (other !== undefined && other !== AMBIGUOUS && value !== AMBIGUOUS && other !== value) names.push(name)
  }
  return names.sort()
}

for (const arch of ['riscv32', 'xtensa']) {
  const base = abiFacts(fixture(arch, 0), { keepText: true })
  const compatible = abiFacts(fixture(arch, 1))
  const compatibleTexts = abiFacts(fixture(arch, 1), { keepText: true })
  const layoutBreak = abiFacts(fixture(arch, 2))
  const signatureBreak = abiFacts(fixture(arch, 3))

  // What the reader sees in the base.
  for (const name of ['gea::Point', 'gea::Shape', 'gea::Mode', 'gea::Position', 'gea::Holder']) {
    assert.ok(base.layouts.has(name), `${arch}: ${name} is recorded`)
  }
  assert.match(base.texts.get('gea::Point'), /^struct size=8;m x@0 int;m y@4 int$/, `${arch}: Point`)
  assert.match(base.texts.get('gea::Shape'), /v dtor;v 2 _ZNK3gea5Shape4areaEv/, `${arch}: Shape's virtual destructor (one slotless entry, however GCC described it) and slot`)
  assert.match(base.texts.get('gea::Shape'), /m flags@\d+:\d+\/3 /, `${arch}: Shape's bitfields`)
  assert.equal(base.texts.get('gea::Mode'), 'enum size=1 uint8_t Idle=0,Busy=1', `${arch}: Mode`)
  assert.equal(base.texts.get('gea::Position'), 'typedef gea::Point', `${arch}: Position`)
  assert.match(base.texts.get('gea::Holder'), /m callback@\d+ fn\(const gea::Point&,int\)->int\*/, `${arch}: a function pointer member`)
  assert.match(base.texts.get('gea::Holder'), /m name@\d+ char\[12\]/, `${arch}: an array member`)
  assert.match(base.texts.get('gea::Holder'), /m pair@\d+ \{struct size=4;m a@0 short int;m b@2 short int\}/, `${arch}: an unnamed member type`)
  assert.equal(base.texts.get('_ZN3gea4makeEi'), 'fn(int)->int', `${arch}: make's signature`)
  assert.equal(base.texts.get('_ZN3gea7counterE'), 'var int', `${arch}: counter's type`)
  // say's fprintf becomes fputc, described only by GCC's typeless
  // __builtin_fputc declaration: that is no signature for fputc.
  assert.equal(base.texts.get('fputc'), undefined, `${arch}: a builtin declaration records no signature`)
  assert.equal(base.texts.get('_ZN3gea4drawERNS_6HolderEPKNS_5ShapeE'), 'fn(gea::Holder&,const gea::Shape*)->void', `${arch}: draw's signature`)

  // Spellings of one ABI: a parameter's top-level const and an Mbed TLS
  // MBEDTLS_PRIVATE member name are not part of it (the compatible variant
  // switches both, so the comparison below must not see them).
  assert.equal(base.texts.get('_ZN3gea4tickEiPKc'), 'fn(int,const char*)->void', `${arch}: tick's signature`)
  assert.equal(compatibleTexts.texts.get('_ZN3gea4tickEiPKc'), 'fn(int,const char*)->void', `${arch}: tick's top-level consts are dropped`)
  assert.equal(compatibleTexts.texts.get('gea::Cipher'), base.texts.get('gea::Cipher'), `${arch}: private_ member names read as the plain ones`)
  assert.match(base.texts.get('gea::Cipher'), /^struct size=20;m alg@0 int;m iv@4 unsigned char\[16\]$/, `${arch}: Cipher`)

  // A compatible Home: nothing a program used changed; it only gained.
  assert.deepEqual(changed(base, compatible, 'layouts'), [], `${arch}: compatible layouts`)
  assert.deepEqual(changed(base, compatible, 'signatures'), [], `${arch}: compatible signatures`)
  assert.ok(compatible.layouts.has('gea::Extra') && !base.layouts.has('gea::Extra'), `${arch}: the new type is only in the new Home`)

  // A member added to Point moves Point and everything that holds one by
  // value; Shape holds one, Holder holds a Position (a Point).
  assert.deepEqual(changed(base, layoutBreak, 'layouts'), ['gea::Holder', 'gea::Point', 'gea::Shape'], `${arch}: the layout break`)
  // Signatures name types, so a layout change alone moves none of them.
  assert.deepEqual(changed(base, layoutBreak, 'signatures'), [], `${arch}: no signature moves with a layout`)

  // A return type and a variable's type: invisible in the mangled names.
  assert.deepEqual(changed(base, signatureBreak, 'signatures'), ['_ZN3gea4makeEi', '_ZN3gea7counterE'], `${arch}: the signature break`)
  assert.deepEqual(changed(base, signatureBreak, 'layouts'), [], `${arch}: no layout moves with a signature`)

  // End to end: a program built against the base, checked against each Home.
  const imports = ['_ZN3gea4makeEi', '_ZN3gea7counterE', '_ZN3gea4drawERNS_6HolderEPKNS_5ShapeE']
  const exported = [...base.signatures.keys()]
  const record = programAbiEntry(base, imports, homeAbiTables(base, exported))
  assert.equal(record.entry.toString('latin1', 0, 8), ABI_ENTRY_MAGIC)
  assert.equal(record.layoutMismatches.length + record.signatureMismatches.length, 0, `${arch}: a program matches its own Home`)
  assert.equal(record.signatures, imports.length, `${arch}: every import's signature is recorded`)
  assert.equal(record.entry.length, 24 + (record.layouts + record.signatures) * 12)

  const against = (home) => programAbiEntry(base, imports, homeAbiTables(home, [...home.signatures.keys()]))
  const onCompatible = against(compatible)
  assert.deepEqual([onCompatible.layoutMismatches, onCompatible.signatureMismatches], [[], []], `${arch}: runs on the compatible Home`)
  assert.deepEqual(against(layoutBreak).layoutMismatches.sort(), ['gea::Holder', 'gea::Point', 'gea::Shape'], `${arch}: refused by the layout break`)
  assert.deepEqual(against(signatureBreak).signatureMismatches.sort(), ['_ZN3gea4makeEi', '_ZN3gea7counterE'], `${arch}: refused by the signature break`)
}

// A type the program has and Home lacks is the program's own: not recorded,
// never a mismatch. Ambiguous names (two layouts in one image) are skipped.
{
  const program = { layouts: new Map([['app::Own', 5n], ['gea::Shared', 7n], ['gea::Twice', AMBIGUOUS]]), signatures: new Map([['f', 9n]]) }
  const home = { layouts: new Map([[fnv1a64('gea::Shared'), digest32(7n)], [fnv1a64('gea::Twice'), digest32(3n)]]), signatures: new Map([[fnv1a64('f'), digest32(8n)]]) }
  const record = programAbiEntry(program, ['f', 'g'], home)
  assert.equal(record.layouts, 1)
  assert.deepEqual(record.layoutMismatches, [])
  assert.deepEqual(record.signatureMismatches, ['f'])
}

// Home's tables survive their JSON (what program builds and SDKs read), and
// a digest's low 32 bits are never 0 (0 means "nothing recorded").
{
  const tables = { layouts: new Map([[fnv1a64('gea::A'), 17], [fnv1a64('gea::B'), 4]]), signatures: new Map([[fnv1a64('s'), 99]]) }
  let written = ''
  writeHomeAbi('home.abi.json', tables, { writeFileSync: (_file, text) => (written = text) })
  const read = readHomeAbi('home.abi.json', { readFileSync: () => written })
  assert.deepEqual(read, tables)
  assert.equal(digest32(0x100000000n), 1)
}

// Only the fixed intersection participates. App-specific additions do not
// invalidate the dictionary. A missing member must disable folding entirely.
{
  const ids = readFileSync(new URL('../geapp/shared-layouts-v1.txt', import.meta.url), 'utf8')
    .trim().split(/\s+/).map(key => BigInt('0x' + key))
  assert.equal(new Set(ids).size, 6472)
  const layouts = new Map(ids.map(id => [id, 1]))
  const shared = sharedLayoutFingerprint(layouts)
  assert.match(shared, /^[a-f0-9]{64}$/)
  layouts.set(0n, 123)
  assert.equal(sharedLayoutFingerprint(new Map([...layouts].reverse())), shared)
  const pack = fingerprint => encodeProgramAbi([...layouts], [[7n, 4]], fingerprint)
  const folded = pack(shared)
  assert.equal(folded.length, 56 + 2 * 12)
  assert.deepEqual([8, 12, 16].map(at => folded.readUInt32LE(at)), [2, 1, 1])
  assert.equal(folded.toString('hex', 24, 56), shared)
  assert.deepEqual([56, 64, 68, 76].map(at => folded.readUInt32LE(at)), [0, 123, 7, 4])
  assert.equal(pack().length - folded.length, 77632)
  const home = { layouts, signatures: new Map(), shared }
  let written
  writeHomeAbi('sdk', home, { writeFileSync: (_, text) => (written = text) })
  assert.deepEqual(readHomeAbi('sdk', { readFileSync: () => written }), home)
  const small = programAbiEntry({ layouts: new Map(), signatures: new Map() }, [], home)
  assert.equal(small.entry.readUInt32LE(8), 1)
  layouts.set(ids[0], 2)
  assert.notEqual(sharedLayoutFingerprint(layouts), shared)
  assert.deepEqual(pack(shared), pack())
  layouts.delete(ids[0])
  assert.equal(sharedLayoutFingerprint(layouts), undefined)
  assert.deepEqual(pack(shared), pack())
}

console.log('geapp ABI records: ok')
