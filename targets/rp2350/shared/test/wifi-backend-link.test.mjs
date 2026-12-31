// RP2350 has no Wi-Fi driver and defines core's WifiBackend itself, so a
// function missing here only shows when an app that needs it doesn't link.
// Links the definitions with everything backends.h declares and with an app's
// two forms of configure(), unoptimized: an optimizer can drop a call, and the
// error with it.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { dirname, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const here = dirname(fileURLToPath(import.meta.url))
const root = resolve(here, '../../../../..')
const core = resolve(process.env.GEA_CORE_DIR || resolve(root, 'core/packages/core'))
const host = resolve(process.env.GEA_HOST_DIR || resolve(root, 'core/packages/host'))
const output = resolve(process.env.GEA_TEST_OUTPUT || resolve(process.cwd(), 'build'))
mkdirSync(output, { recursive: true })
const read = (file) => readFileSync(file, 'utf8').replaceAll('\r\n', '\n')

// The whole platform file needs the Pico SDK; its Wi-Fi block doesn't.
const definitions = read(resolve(here, '../rp2350_gea_platform.cpp'))
  .match(/^namespace gea::framework::network \{\n[^]*?^\}  \/\/ namespace gea::framework::network$/m)?.[0]
assert.ok(definitions, 'the Wi-Fi block of rp2350_gea_platform.cpp')
const declared = read(resolve(host, 'include/host/backends.h')).match(/^class WifiBackend \{\n([^]*?)^\};$/m)?.[1]
const names = [...(declared ?? '').matchAll(/^  static [\w:]+ (\w+)\(/gm)].map(([, name]) => name)
assert.ok(names.includes('configure') && names.includes('join'), 'the functions of WifiBackend')

const program = `
#include "host/navigator.h"
#include <optional>
#include <string>
${definitions}
using gea::framework::network::WifiBackend;
template <typename Function> void use(Function function) { volatile Function kept = function; (void)kept; }
struct Options { std::optional<bool> store; std::optional<double> timeoutMs; };
int main() {
  const gea::host::WiFi wifi{};
  wifi.configure("network", "password");
  const Options options{true, 20000};
  wifi.configure("network", "password", &options);
${names.map((name) => `  use(&WifiBackend::${name});`).join('\n')}
}
`
const binary = resolve(output, `wifi-backend-link-test${process.platform === 'win32' ? '.exe' : ''}`)
const linked = spawnSync(process.env.CXX || (process.platform === 'win32' ? 'clang++' : 'c++'), ['-std=c++20', '-O0', '-Wall', '-Wextra', '-Werror',
  '-I', resolve(core, 'include'), '-I', resolve(host, 'include'), '-x', 'c++', '-', '-o', binary],
  { input: program, encoding: 'utf8' })
assert.equal(linked.status, 0, linked.error?.message ?? linked.stderr)
console.log(`wifi-backend-link: ${names.length} functions link`)
