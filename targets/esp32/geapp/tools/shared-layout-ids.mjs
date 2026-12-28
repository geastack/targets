// Feed v1 ABI records from multiple representative applications, including
// the smallest. The names form a stable SDK dictionary. Never regenerate on
// each Home link: adding unrelated types must not change existing references.
// node tools/shared-layout-ids.mjs <abi/esp32-xtensa-s3> ... >shared-layouts-v1.txt
import { readFileSync } from 'node:fs'
const files = process.argv.slice(2)
if (files.length < 2) throw new Error('Expected at least two ABI records')
let common
for (const file of files) {
  const b = readFileSync(file)
  if (b.toString('ascii', 0, 8) !== 'GEAPPABI' || b.readUInt32LE(8) !== 1 ||
      24 + (b.readUInt32LE(12) + b.readUInt32LE(16)) * 12 !== b.length) throw new Error('Expected a complete v1 ABI record')
  const rows = new Map()
  for (let i = 0; i < b.readUInt32LE(12); i++) rows.set(b.readBigUInt64LE(24 + i * 12), b.readUInt32LE(32 + i * 12))
  if (!common) common = rows
  else for (const [hash, digest] of common) if (rows.get(hash) !== digest) common.delete(hash)
}
if (!common.size) throw new Error('No common layouts')
console.log([...common.keys()].map(id => id.toString(16).padStart(16, '0')).sort().join('\n'))
