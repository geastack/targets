import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'

const root = new URL('../../../../../', import.meta.url)
const source = readFileSync(new URL('targets/esp32/chip_bindings/displays/st7789_spi_lcd.cpp', root), 'utf8')
const build = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('build/', root))
mkdirSync(build, { recursive: true })
const output = join(build, 't190-rotation' + (process.platform === 'win32' ? '.exe' : ''))

// Compare the driver's scan-order, transposed, linear and direct DMA paths.
function method(signature) {
  const start = source.indexOf(signature)
  const end = source.indexOf('\n\t}', start)
  assert.ok(start >= 0 && end > start, signature)
  return source.slice(start, end + 3)
}
const flush = method('bool flushRotatedLogicalRect(')
const nativeFlush = method('bool flushNativeLogicalRect(')
const bands = method('template<class Raster>\n\tbool streamBands(')
const program = `
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstring>
namespace present { struct Rect { int x0, y0, x1, y1; }; bool valid(Rect r) { return r.x1 >= r.x0 && r.y1 >= r.y0; } }
constexpr int kNativeHeight = 320, kNativeWidth = 170, kFlushRowsDefault = 64;
constexpr int kFlushRotationLandscapePrimary = 1;
constexpr int kFlushRotationNone = 0;
int kStagingBytes = 170*64*2;
#define ESP_LOGI(...) ((void)0)
struct Driver {
  bool needsFullPhysicalFlush_ = true;
  int odometerCalls_ = 0;
  struct { int callCount = 0, totalUs = 0; } flushStats_;
  int esp_timer_get_time() { return 0; }
  ${bands}
  int logicalWidth() { return logicalStride_; }
  int logicalHeight() { return 54400/logicalStride_; }
  present::Rect clampLogicalRect(present::Rect r, int, int) { return r; }
#define GEA_ST7789_HARDWARE_ROTATION 1
  ${nativeFlush}
#undef GEA_ST7789_HARDWARE_ROTATION
  bool awake_ = true, panel_ = true, stagingPixels_[1] = {true};
  int flushRotation_, logicalStride_, flushRows_;
  uint16_t storage[54400], panel[54400];
  uint16_t *frameBuffer_ = storage;
  void take() {}
  void give() {}
  void bindCanvasLocked() {}
  template<class Fill>
  void submitBand(int l, int t, int r, int b, int n, Fill fill, bool = false) {
    uint16_t band[170 * 64];
    assert(n == (b-t)*(r-l) && n*2 <= kStagingBytes);
    fill(band);
    for (int y = t; y < b; ++y)
      for (int x = l; x < r; ++x)
        panel[y*(flushRotation_ ? 170 : logicalStride_)+x] = band[(y-t)*(r-l)+x-l];
  }
#define GEA_EMBEDDED_DISPLAY_ROTATE_LANDSCAPE 1
  ${flush}
#undef GEA_EMBEDDED_DISPLAY_ROTATE_LANDSCAPE
  ${flush.replace('flushRotatedLogicalRect', 'rotateOnFlush')}
};
int main() {
  static Driver a{}, b{}, c{}, direct{};
  direct.frameBuffer_ = nullptr;
  direct.logicalStride_ = 320;
  a.logicalStride_ = 170;
  b.logicalStride_ = c.logicalStride_ = 320;
  for (int y = 0; y < 170; ++y)
    for (int x = 0; x < 320; ++x)
      a.storage[(319-x)*170+y] = b.storage[y*320+x] = c.storage[y*320+x] = 1+x+y*320;
  for (int budget : {16, 64}) for (int width : {170, 320}) {
    kStagingBytes = 170 * budget * 2;
    direct.logicalStride_ = width;
    direct.flushRows_ = budget;
    assert(direct.streamBands({0, 0, width-1, 54400/width-1},
      [width](uint16_t *dst, int w, int h, int x, int y) {
        assert(x == 0 && w == width);
        for (int i = 0; i < w*h; ++i) dst[i] = y*w+i+1;
      }));
    for (int i = 0; i < 54400; ++i) assert(direct.panel[i] == i+1);
  }
  for (int mode : {1, 2}) for (int rows : {1, 7, 16, 64}) for (int k = 0; k < 200; ++k) {
    int x = k*13%320, y = k*17%170;
    present::Rect rect{x, y, std::min(319, x+k*23%321), std::min(169, y+k*29%171)};
    if (!k) rect = {0, 0, 319, 169};
    std::memset(a.panel, 0, sizeof a.panel);
    std::memset(b.panel, 0, sizeof b.panel);
    std::memset(c.panel, 0, sizeof c.panel);
    a.flushRotation_ = 1;
    b.flushRotation_ = mode;
    a.flushRows_ = b.flushRows_ = c.flushRows_ = rows;
    assert(c.flushNativeLogicalRect(rect));
    std::memset(direct.panel, 0, sizeof direct.panel);
    direct.flushRows_ = rows;
    assert(direct.streamBands(rect, [](uint16_t *dst, int w, int h, int x, int y) {
      for (int j = 0; j < h; ++j)
        for (int i = 0; i < w; ++i)
          dst[j*w+i] = 1+x+i+(y+j)*320;
    }));
    assert(!direct.frameBuffer_ && !direct.needsFullPhysicalFlush_);
    assert(std::memcmp(c.panel, direct.panel, sizeof c.panel) == 0);
    assert(a.flushRotatedLogicalRect(rect) && b.rotateOnFlush(rect));
    for (int i = 0; i < 54400; ++i) {
      int lx = 319-i/170, ly = i%170;
      bool inside = lx >= rect.x0 && lx <= rect.x1 && ly >= rect.y0 && ly <= rect.y1;
      assert(a.panel[i] == (inside ? 1+lx+ly*320 : 0));
      assert(a.panel[i] == c.panel[ly*320+lx]);
      assert(a.panel[i] == b.panel[mode == 2 ? 54399-i : i]);
    }
  }
}
`
const compile = spawnSync(process.env.CXX || 'clang++', [
  '-std=c++20', '-O1', '-fsanitize=address,undefined', '-x', 'c++', '-', '-o', output,
], { input: program, encoding: 'utf8', env: { ...process.env, TMPDIR: build } })
assert.equal(compile.status, 0, compile.stderr || String(compile.error))
const result = spawnSync(output, [], { encoding: 'utf8' })
assert.equal(result.status, 0, result.stderr || String(result.error))
