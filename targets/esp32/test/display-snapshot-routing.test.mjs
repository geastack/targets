import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'

const source = readFileSync(new URL('../display.cpp', import.meta.url), 'utf8').replace(/\r\n/g, '\n')
// The caller's build output (GEA_TEST_BUILD_DIR), else the checkout's build/,
// which a fresh clone does not have yet.
const buildDir = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build', import.meta.url))
mkdirSync(buildDir, { recursive: true })
// Windows cannot start an executable without its suffix.
const output = join(buildDir, `display-snapshot-routing-test${process.platform === 'win32' ? '.exe' : ''}`)

function method(signature) {
  const start = source.indexOf(signature)
  assert.notEqual(start, -1, `missing production method ${signature}`)
  const brace = source.indexOf('{', start)
  let depth = 1
  let end = brace + 1
  while (depth > 0 && end < source.length) {
    if (source[end] === '{') depth++
    else if (source[end] === '}') depth--
    end++
  }
  assert.equal(depth, 0, `unclosed production method ${signature}`)
  return source.slice(start, end)
}

// Compile the actual routing and cleanup methods against two tiny canvases.
// No ESP-IDF task scheduler is needed: changing currentCore between calls
// deterministically exercises the unpinned control task's CPU migration.
const program = `
#include <algorithm>
#include <cstring>
#include <cassert>
#include <cstdint>
namespace gea::embedded::ui { bool gSnapshotRasterActive = false; }
int currentCore = 0;
int xPortGetCoreID() { return currentCore; }
#define GEA_UPLOAD_UNDERLAY 1
namespace platform_display {
constexpr int kWidth = 4, kHeight = 2;
struct DisplayFlushRect { int x0,y0,x1,y1; };
}
constexpr int kFramebufferStridePx = 4;
namespace gea::framework::graphics {
struct Canvas {
  std::uint16_t *pixels = nullptr;
  std::uint8_t alpha = 255;
  void bindPixels(std::uint16_t *next, int, int, int) { pixels = next; }
  void setGlobalAlpha(std::uint8_t next) { alpha = next; }
  std::uint8_t globalAlpha() const { return alpha; }
};
}
void xSemaphoreGive(int *counter) { ++*counter; }
struct DisplayBackend {
  static constexpr int layerW = 10, layerH = 17, layerSize = layerW * layerH;
  std::uint16_t *layerPixels_ = nullptr, *cleanSuffix_ = nullptr;
  bool singlePlane_ = false;
  int cleanTop_ = 12;
  ${method('void copySuffix(')}
  bool assisting_ = false;
  int *blendRequest_ = nullptr;
  ${method('void finishAssist()')}
  ${method('static int previousBandStart(')}
  gea::framework::graphics::Canvas canvas_, workerCanvas_;
  std::uint16_t *frameBuffer_ = nullptr;
  int renderCoreId_ = -1;
  bool underlayStale_ = false;
  bool onFrameTask() { return currentCore == renderCoreId_; }
  std::uint16_t *presentBuffer_ = nullptr;
  ${method('void prepareUnderlay(')}
  ${method('bool onWorkerCore() const')}
  ${method('gea::framework::graphics::Canvas &replayCanvas()')}
  ${method('gea::framework::graphics::Canvas *canvas()')}
  ${method('void setAlpha(std::uint8_t alpha)')}
  ${method('std::uint8_t alpha() const')}
  ${method('void rebindCanvasToFramebuffer()')}
};
int main() {
  // The presenter must wake a waiting producer exactly once, including
  // when the error cleanup runs after the normal handoff.
  DisplayBackend presenter;
  // The next opaque repaint may skip only rows it fully overwrites.
  std::uint16_t front[8]{1,2,3,4,5,6,7,8}, back[8]{};
  presenter.frameBuffer_ = back;
  presenter.presentBuffer_ = front;
  presenter.renderCoreId_ = currentCore;
  for (int first = 0; first < 2; ++first) {
    for (int last = first; last < 2; ++last) {
      std::fill_n(back, 8, 0);
      presenter.underlayStale_ = true;
      platform_display::DisplayFlushRect r{0,first,3,last};
      presenter.prepareUnderlay(&r, 1);
      assert(!presenter.underlayStale_);
      for (int i=0; i<8; ++i)
        assert(back[i] == ((i/4 >= first && i/4 <= last) ? 0 : front[i]));
    }
  }
  platform_display::DisplayFlushRect narrow{1,0,3,1};
  presenter.underlayStale_ = true;
  presenter.prepareUnderlay(&narrow, 1);
  assert(std::equal(front, front+8, back));
  std::fill_n(back, 8, 0);
  presenter.underlayStale_ = true;
  presenter.canvas();
  assert(std::equal(front, front+8, back));
  int wakes = 0;
  presenter.blendRequest_ = &wakes;
  presenter.finishAssist();
  assert(wakes == 0);
  presenter.assisting_ = true;
  presenter.finishAssist();
  presenter.finishAssist();
  assert(!presenter.assisting_ && wakes == 1);
  // Save two partial bands, overwrite the source, then restore only
  // the lower band as on a drag interrupting an idle overlay rebuild.
  for (int planes : {1, 3}) {
    std::uint16_t pixels[3*170], saved[3*50];
    presenter.layerPixels_ = pixels;
    presenter.cleanSuffix_ = saved;
    presenter.singlePlane_ = planes == 1;
    for (int i = 0; i < 510; ++i) pixels[i] = i+1;
    presenter.copySuffix(15,17,false);
    presenter.copySuffix(12,15,false);
    std::memset(pixels,0,sizeof(pixels));
    presenter.copySuffix(15,17,true);
    for (int i = 0; i < 510; ++i)
      assert(pixels[i] == ((i/170 < planes && i%170 >= 150) ? i+1 : 0));
    presenter.copySuffix(12,17,true);
    for (int i = 0; i < 510; ++i)
      assert(pixels[i] == ((i/170 < planes && i%170 >= 120) ? i+1 : 0));
  }
  // Every row of a live suffix is rebuilt once, even with a short last
  // transfer and an overlay starting inside a DMA strip.
  for (int height : {7, 240, 466, 502})
    for (int step : {2, 8, 16, 24, 32, 48})
      for (int first : {std::min(step,16), step})
        for (int lower = 0; lower < height; ++lower) {
          int end = height;
          while (end > lower) {
            int start = DisplayBackend::previousBandStart(end, first, step, lower);
            assert(start >= lower && start < end && end - start <= step);
            assert(start == lower || (start >= first && (start-first)%step == 0));
            end = start;
          }
        }
  for (int renderCore : {0, 1}) {
    std::uint16_t framebuffer[8]{}, snapshot[8]{};
    DisplayBackend backend;
    backend.frameBuffer_ = framebuffer;
    backend.renderCoreId_ = renderCore;
    backend.canvas_.bindPixels(framebuffer, 4, 2, 4);
    backend.workerCanvas_.bindPixels(framebuffer, 4, 2, 4);
    backend.canvas_.setGlobalAlpha(255);
    backend.workerCanvas_.setGlobalAlpha(87);
    currentCore = 1 - renderCore;
    assert(backend.canvas() == &backend.workerCanvas_);
    assert(backend.alpha() == 87);

    gea::embedded::ui::gSnapshotRasterActive = true;
    auto *bound = backend.canvas();
    assert(bound == &backend.canvas_);
    bound->bindPixels(snapshot, 4, 2, 4);
    for (int step = 0; step < 8; ++step) {
      currentCore = step & 1;
      assert(backend.canvas() == bound);
      assert(backend.canvas()->pixels == snapshot);
      backend.setAlpha(static_cast<std::uint8_t>(100 + step));
      assert(backend.alpha() == 100 + step);
      backend.canvas()->pixels[step] = static_cast<std::uint16_t>(step + 1);
      assert(backend.workerCanvas_.pixels == framebuffer);
      assert(backend.workerCanvas_.globalAlpha() == 87);
    }
    for (int i = 0; i < 8; ++i) {
      assert(snapshot[i] == i + 1);
      assert(framebuffer[i] == 0);
    }
    currentCore = 1 - renderCore;
    backend.rebindCanvasToFramebuffer();
    gea::embedded::ui::gSnapshotRasterActive = false;
    assert(backend.canvas() == &backend.workerCanvas_);
    assert(backend.canvas_.pixels == framebuffer);
    assert(backend.workerCanvas_.pixels == framebuffer);
    currentCore = renderCore;
    assert(backend.canvas() == &backend.canvas_);

    // A fused flush can bind either core to a DMA strip. The next app's
    // unpinned mount must see the full framebuffer on both cores.
    for (int core = 0; core < 2; ++core) {
      currentCore = core;
      backend.canvas()->bindPixels(snapshot, 4, 2, 4);
      backend.rebindCanvasToFramebuffer();
      assert(backend.canvas_.pixels == framebuffer);
      assert(backend.workerCanvas_.pixels == framebuffer);
    }
  }
}
`

const compile = spawnSync(process.env.CXX || 'clang++', [
  '-std=c++20', '-include', 'initializer_list', '-fsanitize=address,undefined',
  '-x', 'c++', '-', '-o', output
], { input: program, encoding: 'utf8', env: { ...process.env, TMPDIR: dirname(output) } })
assert.equal(compile.status, 0, compile.stderr || String(compile.error))
const run = spawnSync(output, [], { encoding: 'utf8' })
assert.equal(run.status, 0, run.stderr || String(run.error))
console.log('Snapshot replay preserves canvas/alpha routing across CPU migration and restores framebuffer bindings')
