import assert from 'node:assert/strict'
import { mkdirSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { spawnSync } from 'node:child_process'
import { fileURLToPath } from 'node:url'

const source = readFileSync(new URL('../display.cpp', import.meta.url), 'utf8').replace(/\r\n/g, '\n')
function method(name, type) {
  const match = source.match(new RegExp(`    ${type} ${name}\\([^]*?\\n    \\{[^]*?\\n    \\}`))
  assert.ok(match, `missing ${name}`)
  return match[0]
}
const paceStart = source.indexOf('        if (streamFlush)\n        {\n          streamChunksSincePace++;')
assert.ok(paceStart >= 0, 'missing framebuffer stream pacing')
const pacing = source.slice(paceStart, source.indexOf('\n#endif', paceStart))
const spin = source.match(/    bool waitForFlushCompleteSpin\([^]*?\n    \{[^]*?\n    \}/)[0]
const uploadRow = source.match(/  constexpr int uploadRow\([^]*?\n  \}/)[0]
const program = `
#include "displays/co5300/co5300.h"
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <vector>

constexpr int kFlushChunkMin = 2;
constexpr int kFlushChunkDefault = 16;
constexpr int kFlushChunkLimit = 128;
struct Pipeline {
  int flushQueueDepth_ = 2;
  int flushBufferCapacity_ = 466 * 16;
  int requestedFlushChunkRows_ = 16;
  int logicalDisplayWidth() const { return 466; }
  int logicalDisplayHeight() const { return 466; }
${method('normalizeFlushChunkRows', 'int')}
${method('canUseFramebufferColorStream', 'bool')}
};

struct Panel {
  std::vector<std::uint16_t> pixels = std::vector<std::uint16_t>(480 * 480, 0xf81f);
  unsigned windows = 0, writes = 0;
  int left = 0, top = 0, width = 0, height = 0, cursor = 0;
  void window(int x, int y, int w, int h) {
    const auto address = gea::chips::co5300::CommandSet::addressWindow(x, y, x + w - 1, y + h - 1);
    const auto unpack = [](auto bytes, int offset) { return int(bytes[offset]) * 256 + bytes[offset + 1]; };
    left = unpack(address.columns, 0); top = unpack(address.rows, 0);
    width = unpack(address.columns, 2) - left + 1;
    height = unpack(address.rows, 2) - top + 1;
    assert(left == x + 6 && top == y && width == w && height == h);
    assert(left >= 0 && left + width <= 480 && top >= 0 && top + height <= 480);
    cursor = 0; ++windows;
  }
  void color(int command, const std::vector<std::uint16_t>& data) {
    if (command == 0x2c) cursor = 0;
    else assert(command == 0x3c);
    ++writes;
    for (const auto pixel : data) {
      assert(cursor < width * height);
      pixels[(top + cursor / width) * 480 + left + cursor % width] = pixel;
      ++cursor;
    }
  }
};

constexpr int GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS = 4;
using int64_t = std::int64_t;
int64_t simulatedClock = 0;
int64_t esp_timer_get_time() { simulatedClock += 100; return simulatedClock; }
using UBaseType_t = unsigned;
unsigned semaphorePolls = 0, readyAfter = 0;
UBaseType_t uxSemaphoreGetCount(void*) {
  ++semaphorePolls;
  return readyAfter && semaphorePolls >= readyAfter ? 2 : 0;
}
struct SpinDrain {
  void* flushSlots_ = this;
  int flushQueueDepth_ = 2;
  unsigned blockingCalls = 0;
  bool endPresentTail(int) { return true; }
  bool waitForFlushComplete(int reserved) { assert(reserved == 0); ++blockingCalls; return true; }
${spin}
};
enum class FlushStage { WaitComplete, Idle };
struct Pacing {
  unsigned drains = 0;
  struct { int64_t completeWaitUs = 0; } flushStats_;
  void setFlushStage(FlushStage, int) {}
  bool waitForFlushCompleteSpin(int budget) { assert(budget == 4000); ++drains; return true; }
  bool run(bool streamFlush) {
    int streamChunksSincePace = 0;
    const int y1 = 333;
    for (int row = 0; row <= y1; row += 16) {
      const int chunkRows = std::min(16, y1 - row + 1);
${pacing}
    }
    return true;
  }
};

namespace platform_display { constexpr int kHeight = 502; }
namespace present { struct Rect { int x0, y0, x1, y1; }; }
${uploadRow}
struct Scan {
  static constexpr int kQspiPclkHz = 80000000;
  int64_t lastBandScan_ = 0;
  ${method('bandReadyUs', 'int64_t')}
  ${method('bandScanStart', 'int64_t')}
  int teLine_ = 382;
  int64_t syncPxNsQ8_ = 100 * 256;
  static constexpr int kSyncTeStepUs = 250, kSyncTeBandRows = 4, kSyncTeMarginUs = 1000;
${method('syncWriteCrosses', 'bool')}
  bool reference(const present::Rect *windows, int count, int64_t t, int64_t edge, int64_t period) const {
    for (int i = 0; i < count; ++i) {
      auto r = windows[i];
      // Bottom first: the glass scans the picture from its last row.
      if (GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP) r = {r.x0, 501 - r.y1, r.x1, 501 - r.y0};
      int64_t rows = r.y1 - r.y0 + 1;
      int64_t duration = ((rows * (r.x1-r.x0+1) * syncPxNsQ8_) >> 8) / 1000 + kSyncTeMarginUs;
      int previous = -1, sign = 0;
      for (int64_t dt = 0; dt <= duration; dt += kSyncTeStepUs) {
        auto y = (teLine_ + (((t + dt - edge) % period + period) % period) * 502 / period) % 502;
        auto next = y >= r.y0 + rows * dt / duration ? 1 : -1;
        if (y < previous) sign = 0;
        bool inside = y >= r.y0 - kSyncTeBandRows && y <= r.y1 + kSyncTeBandRows;
        if (inside && sign && sign != next) return true;
        sign = inside ? next : 0;
        previous = int(y);
      }
      t += duration;
    }
    return false;
  }
};

int main() {
  Scan scan;
  const present::Rect regions[] = {{0,110,409,301},{32,340,371,386},{0,0,409,501}};
  const int64_t edge = 10000000000LL;
  for (int line : {0, 382}) for (int period : {16000,16667,20000}) {
    scan.teLine_ = line;
    for (int delta = -300; delta < period * 2; delta += 37) {
      for (int count : {1,2,3})
        assert(scan.syncWriteCrosses(regions,count,edge+delta,edge,period) ==
               scan.reference(regions,count,edge+delta,edge,period));
    }
  }
  // Strips cover a region once, in the order the glass is scanned.
  for (auto r : regions) {
    int edgeRow = GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP ? r.y1 + 1 : r.y0;
    for (int sent = 0, height = r.y1 - r.y0 + 1; sent < height;) {
      const int rows = std::min(16, height - sent);
      const int row = uploadRow(r.y0, r.y1, sent, rows);
      if (GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP) { assert(row + rows == edgeRow); edgeRow = row; }
      else { assert(row == edgeRow); edgeRow = row + rows; }
      sent += rows;
    }
    assert(edgeRow == (GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP ? r.y0 : r.y1 + 1));
  }
  // The scan is between two small writes. Neither window tears internally,
  // but showing the old upper band with the new lower band splits the frame.
  const present::Rect bands[] = {{0,0,479,39},{0,400,479,451}};
  scan.teLine_ = 0;
  scan.syncPxNsQ8_ = 60 * 256;
  assert(!scan.syncWriteCrosses(bands, 2, edge+7000, edge, 16667));
  assert(scan.bandScanStart(bands,2,edge,0,16667) == 0);
  assert(scan.bandScanStart(bands,2,edge+90000,edge,16667) == 0);
  for (int line : {0, 382}) for (int period : {16000,16667,20000}) {
    scan.teLine_ = line;
    for (int phase = 0; phase < period; phase += 37) {
      auto now = edge + phase;
      const auto pass = scan.bandScanStart(bands,2,now,edge,period);
      assert((pass - edge + line * period / 502) % period == 0);
      for (auto r : bands) {
        now = std::max(now, pass + scan.bandReadyUs(r,period));
        for (int row = r.y0; row <= r.y1; ++row) {
          auto read = pass + row * period / 502;
          assert(now > read && now + 30 < read + period);
          now += 24;
        }
      }
      scan.lastBandScan_ = pass;
      assert(scan.bandScanStart(bands,2,now,edge,period) >= pass+period);
      scan.lastBandScan_ = 0;
    }
  }
  SpinDrain slow;
  const auto before = simulatedClock;
  assert(slow.waitForFlushCompleteSpin(4000));
  assert(slow.blockingCalls == 1 && simulatedClock - before <= 4200);
  SpinDrain ready;
  readyAfter = 3; semaphorePolls = 0;
  assert(ready.waitForFlushCompleteSpin(4000) && ready.blockingCalls == 0);
  readyAfter = 0;
  Pacing paced;
  assert(paced.run(true) && paced.drains == 5);
  assert(paced.run(false) && paced.drains == 5);
  Pipeline pipeline;
  assert(pipeline.canUseFramebufferColorStream(66, 334, 334, false));
  assert(pipeline.canUseFramebufferColorStream(66, 334, 334, true));
  assert(pipeline.canUseFramebufferColorStream(462, 4, 100, true));
  assert(!pipeline.canUseFramebufferColorStream(66, 334, 16, false));
  assert(!pipeline.canUseFramebufferColorStream(-1, 334, 334, false));
  assert(!pipeline.canUseFramebufferColorStream(133, 334, 334, false));
  assert(!pipeline.canUseFramebufferColorStream(466, 1, 334, false));
  assert(!pipeline.canUseFramebufferColorStream(0, 0, 334, false));
  assert(!pipeline.canUseFramebufferColorStream(0, 334, 467, false));
  pipeline.flushQueueDepth_ = 1;
  assert(!pipeline.canUseFramebufferColorStream(66, 334, 334, false));
  pipeline.flushQueueDepth_ = 2;
  pipeline.flushBufferCapacity_ = 466 * 2;
  assert(!pipeline.canUseFramebufferColorStream(0, 4, 16, false)); // Packed single chunk.
  assert(pipeline.canUseFramebufferColorStream(0, 4, 18, false));

  Panel serial, stream;
  stream.window(66, 66, 334, 334);
  for (int row = 0; row < 334; row += 16) {
    const int rows = std::min(16, 334 - row);
    std::vector<std::uint16_t> payload;
    for (int y = 0; y < rows; ++y)
      for (int x = 0; x < 334; ++x)
        payload.push_back(std::uint16_t((x * 31 + (row + y) * 71) & 65535));
    serial.window(66, 66 + row, 334, rows);
    serial.color(0x2c, payload);
    stream.color(row == 0 ? 0x2c : 0x3c, payload);
  }
  assert(stream.cursor == 334 * 334 && stream.windows == 1 && stream.writes == 21);
  assert(serial.windows == 21 && serial.pixels == stream.pixels);
  assert(stream.pixels[66 * 480 + 71] == 0xf81f); // Left neighbor remains intact.
  assert(stream.pixels[400 * 480 + 72] == 0xf81f); // Bottom neighbor remains intact.
}
`
// The caller's build output (GEA_TEST_BUILD_DIR), else this checkout's build/,
// which a fresh clone does not have yet -- never another package's dist/.
const buildDir = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build', import.meta.url))
mkdirSync(buildDir, { recursive: true })
// Windows cannot start an executable without its suffix.
const output = join(buildDir, `test_framebuffer_partial_stream${process.platform === 'win32' ? '.exe' : ''}`)
const chips = fileURLToPath(new URL('../../../../core/packages/chips/', import.meta.url))
for (const bottomUp of [0, 1]) {
  const result = spawnSync(process.env.CXX || 'clang++', [
    '-std=c++20', '-fsanitize=address,undefined', '-DGEA_EMBEDDED_CO5300_PANEL_X_GAP=6',
    '-DGEA_EMBEDDED_CO5300_PANEL_Y_GAP=0', `-DGEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP=${bottomUp}`, '-I' + chips,
    '-x', 'c++', '-', chips + 'displays/co5300/co5300.cpp', '-o', output,
  ], { input: program, encoding: 'utf8', env: { ...process.env, TMPDIR: buildDir } })
  assert.equal(result.status, 0, result.stderr || String(result.error))
  const run = spawnSync(output, [], { encoding: 'utf8' })
  assert.equal(run.status, 0, `bottomUp=${bottomUp}\n${run.stderr || String(run.error)}`)
}
console.log('partial-window stream eligibility, packed chunk limits, panel gap and pixel equivalence, both upload directions: PASS')
