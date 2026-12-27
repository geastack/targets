import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { execFileSync } from 'node:child_process'
import { fileURLToPath } from 'node:url'

const cwd = fileURLToPath(new URL('../../../', import.meta.url))
const manifests = execFileSync('git', ['ls-files', 'targets/**/gea-dependencies.json'], { cwd, encoding: 'utf8' })
let count = 0
for (const file of manifests.trim().split('\n')) {
  const entry = JSON.parse(readFileSync(cwd + file, 'utf8'))['espressif/esp_websocket_client']
  if (!entry) continue
  // patch_streaming_dependencies.py matches the SDK source verbatim.
  assert.ok(['==1.7.0', '==1.8.0'].includes(entry.dependency.version), file)
  count++
}
assert.ok(count > 0)
console.log('Checked websocket pins in', count, 'manifests')
