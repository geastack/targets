#!/usr/bin/env node
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const repoRoot = resolve(fileURLToPath(new URL('../../../../..', import.meta.url)))

function source(path) {
  return readFileSync(resolve(repoRoot, path), 'utf8').replace(/\r\n/g, '\n')
}

const targetMetadata = JSON.parse(source('targets.json'))
const boardHeader = source('targets/rp2350/waveshare/touch-amoled-2.41/main/include/board.h')
const cmake = source('targets/rp2350/waveshare/touch-amoled-2.41/CMakeLists.txt')

const { board, ...adapter } = targetMetadata['rp2350-waveshare-touch-amoled-2.41']
assert.equal(board.alias, 'waveshare-rp2350-amoled-2.41')
assert.match(board.capabilities.display, /RM690B0/)
assert.match(board.capabilities.touch, /FT6336/)
assert.deepEqual(
  adapter,
  {
    adapter: 'rp2350-pico',
    clockProfile: 'rp2350',
    targetPath: 'targets/rp2350/waveshare/touch-amoled-2.41',
    flashSize: '16MB',
    appPlatform: 'rp2350'
  },
  'RP2350 target should advertise its Pico SDK adapter metadata'
)

const expectedPins = [
  '.sda = 6',
  '.scl = 7',
  '.cs = 9',
  '.sclk = 10',
  '.data0 = 11',
  '.data1 = 12',
  '.data2 = 13',
  '.data3 = 14',
  '.reset = 15',
  '.interrupt = 4',
  '.powerKey = 24',
  '.powerHold = 25',
  '.batteryAdc = 40',
  '.batteryAdcChannel = 0'
]
for (const pin of expectedPins) {
  assert.match(boardHeader, new RegExp(pin.replace('.', '\\.')), `board.h should include ${pin}`)
}

assert.match(boardHeader, /rm690b0::kWidth/, 'board should use the RM690B0 display core')
assert.match(boardHeader, /ft6336::kI2cAddress/, 'board should use the FT6336 touch core')
assert.match(boardHeader, /qmi8658::kI2cAddress/, 'board should use the QMI8658 IMU core')
assert.match(boardHeader, /pcf85063::kI2cAddress/, 'board should use the PCF85063 RTC core')
assert.match(boardHeader, /16U \* 1024U \* 1024U/, 'board should declare 16 MB flash')
assert.match(boardHeader, /\.psramBytes = 8U \* 1024U \* 1024U/, 'board should declare 8 MB PSRAM')

assert.match(cmake, /PICO_BOARD waveshare_rp2350_touch_amoled_2_41/, 'target should select the custom Pico board')
assert.match(cmake, /rm690b0\/rm690b0\.cpp/, 'target should link the RM690B0 chip core')
assert.match(cmake, /ft6336\/ft6336\.cpp/, 'target should link the FT6336 chip core')
assert.match(cmake, /pcf85063\/pcf85063\.cpp/, 'target should link the PCF85063 chip core')
assert.match(cmake, /eta6098\/eta6098\.cpp/, 'target should link the ETA6098 chip core')

assert.match(cmake, /GEA_RP2350_PSRAM_SIZE_BYTES=8388608/)
assert.match(cmake, /GEA_EMBEDDED_TEXT_SPRITE_SLOTS=1/)
assert.match(cmake, /GEA_RP2350_LIBC_PSRAM=1/)
for (const name of ['malloc', 'calloc', 'realloc', 'free']) {
  assert.ok(cmake.includes('__wrap_' + name + '=gea_sram_' + name))
}
assert.match(cmake, /pico_set_thread_local_implementation\(\S+ none\)/)
assert.match(cmake, /add_dependencies\(\S+_geatsc_archive\s+\S+_codegen\)/)

// Exercise the real poller with reordered contacts and both release orders.
const { spawnSync } = await import('node:child_process')
const { existsSync, mkdirSync } = await import('node:fs')
const platform = source('targets/rp2350/shared/rp2350_gea_platform.cpp')
const poller = platform.match(/void pollTouch\(\)\n\{[\s\S]*?\n\}/)
assert.ok(poller)
const contact = platform.match(/struct PanelContact \{[\s\S]*?\n\}\n/)
assert.ok(contact)
const panel = source('targets/rp2350/waveshare/touch-amoled-2.41/main/rp2350_panel.cpp')
assert.match(panel, /if constexpr \(kPanelLandscape\) writeCommandData\(0x36, 0x30\)/)
assert.match(panel, /kXGap = kPanelLandscape \? 0 : 16/)
assert.match(panel, /kYGap = kPanelLandscape \? 16 : 0/)
const build = process.env.GEA_TEST_BUILD_DIR || resolve(repoRoot, 'build')
mkdirSync(build, { recursive: true })
const binary = resolve(build, 'rp2350-touch-test' + (process.platform === 'win32' ? '.exe' : ''))
const localChips = resolve(repoRoot, '../core/packages/chips')
const chips = process.env.GEA_CHIPS_DIR || (existsSync(localChips) ? localChips : resolve(repoRoot, 'node_modules/@geastack/chips'))
const program = `
#include <algorithm>
#include <cassert>
#include <vector>
#define GEA_RP2350_HAS_TOUCH 1
namespace gea::platform::touch { enum class Phase { Down, Move, Up }; }
using gea::platform::touch::Phase;
#include "touch/ft6336/ft6336.h"
using namespace gea::chips::ft6336;
ControllerCore gTouchCore;
struct Bus final : RegisterBus {
  std::uint8_t report[13]{};
  bool writeRegister(std::uint8_t, std::uint8_t) override { return false; }
  bool readRegister(std::uint8_t, std::uint8_t&) override { return false; }
  bool readRegisters(std::uint8_t reg, std::uint8_t *data, std::size_t length) override {
    assert(reg == 2 && length == sizeof(report));
    std::copy_n(report, length, data);
    return true;
  }
} gTouchBus;
struct { bool active; } gSyntheticDrag{};
void pollSyntheticDrag() { assert(false); }
int gTouchX, gTouchY;
bool gTouchInitialized = true, gTouching;
#include "rp2350_panel.h"
${contact[0]}
std::vector<int> events;
void record(Phase phase, bool down, int x, int y, int slot) {
  // Both hardware IDs must map the raw row 563 without clipping to 449.
  assert((gea::rp2350::kPanelLandscape ? x : y) == (gea::rp2350::kPanelLandscape ? 36 : 563));
  assert(down == (phase != Phase::Up));
  events.push_back(slot * 10000 + int(phase) * 1000 + (gea::rp2350::kPanelLandscape ? y : x));
}
auto gPointerObserver = &record;
auto gTouchObserver = +[](Phase p, bool d, int x, int y) { record(p, d, x, y, 0); };
${poller[0]}
int main() {
  using namespace gea::rp2350;
  assert(kPanelWidth == (kPanelLandscape ? 600 : 450));
  assert(kPanelHeight == (kPanelLandscape ? 450 : 600));
  for (int y = 0; y < 600; ++y) {
    for (int x = 0; x < 450; ++x) {
      auto point = panelContact(x, y);
      assert(point.x == (kPanelLandscape ? 599 - y : x));
      assert(point.y == (kPanelLandscape ? x : y));
    }
  }
  constexpr int row = 563;
  auto sample = [&](std::uint8_t count, int id = 0, int x = 0, int other = 0, int x2 = 0) {
    auto *r = gTouchBus.report;
    r[0] = count;
    r[1] = x >> 8; r[2] = x & 255; r[3] = (id << 4) | (row >> 8); r[4] = row & 255;
    r[7] = x2 >> 8; r[8] = x2 & 255; r[9] = (other << 4) | (row >> 8); r[10] = row & 255;
    pollTouch();
  };
  sample(0xff);
  assert(events.empty());
  sample(1, 7, 50);
  sample(2, 3, 300, 7, 50);
  sample(1, 7, 50);
  assert(gTouching);
  sample(2, 7, 50, 3, 310);
  sample(1, 3, 315);
  assert(!gTouching);
  sample(0);
  assert((events == std::vector<int>{50,10300,12300,10310,2050,11315,12315}));
  events.clear();
  auto hold = [&](int x) { for (int i=0;i<5;++i) sample(1,0,x); };
  hold(36);
  hold(202);
  hold(36);
  hold(202);
  sample(0);
  // A single record moving to a midpoint must not fabricate a second pointer.
  for (int e : events) assert(e < 10000);
  events.clear();
  hold(36);
  for (int x=56;x<=256;x+=20) sample(1,0,x);
  hold(256);
  sample(0);
  sample(1,0,36);
  hold(202);
  sample(0);
  for (int e : events) assert(e < 10000);

}
`
for (const flags of [[], ['-DGEA_RP2350_RM690B0_LANDSCAPE=1']]) {
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++17', ...flags, '-I', resolve(repoRoot, 'targets/rp2350/waveshare/touch-amoled-2.41/main'), '-I', chips, resolve(chips, 'touch/ft6336/ft6336.cpp'), '-x', 'c++', '-', '-o', binary],
    { input: program, encoding: 'utf8', env: { ...process.env, TMPDIR: build } })
  assert.equal(compile.status, 0, compile.stderr || String(compile.error))
  const result = spawnSync(binary, [], { encoding: 'utf8', timeout: 10000 })
  assert.equal(result.status, 0, result.stderr || String(result.error))
}
