// Run the production refresh worker and pixel-drive code against a simulated
// SSD1681: SPI writes, BUSY and FreeRTOS are doubles, the drive logic is the
// board's own source. Covers the mode transitions, analog power, LUT reloads,
// BUSY timeouts, failed drive setup, recovery and exit, a panel that keeps
// failing, and the cleaning cadence.
import assert from 'node:assert/strict'
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs'
import { spawnSync } from 'node:child_process'
import { fileURLToPath } from 'node:url'
import test from 'node:test'

const root = fileURLToPath(new URL('..', import.meta.url))
const display = readFileSync(`${root}/main/display.cpp`, 'utf8').replace(/\r\n/g, '\n')
// Windows cannot start an executable without its suffix.
const exe = process.platform === 'win32' ? '.exe' : ''
function between(source, begin, end) {
  const start = source.indexOf(begin)
  assert.notEqual(start, -1, `missing production section: ${begin}`)
  const stop = source.indexOf(end, start)
  assert.notEqual(stop, -1, `missing end of production section: ${begin}`)
  return source.slice(start, stop)
}
const constants = between(display, 'constexpr const char *kTag', '\n// Waveshare 1.54" V2')
const waitBusy = between(display, '\tvoid waitBusy(int pollMs = 5)', '\n\tvoid spiSendByte')
const worker = between(display, '\t// --- refresh worker', '\tenum class PartialLut')
const modes = between(display, '\tenum class PartialLut', '\npublic:')
const setters = between(display, '\tvoid setRefreshConfig(', '\nprivate:\n\tstatic bool applyCustomLut')
const luts = between(display, '\tstatic bool applyCustomLut', '\n\t// 4-level grayscale refresh')
const transmit = between(display, '\tvoid transmitFrame()', '\n\tvoid take()')
const members = between(display, '\tSemaphoreHandle_t mutex_ = nullptr;', '\n};\n\n}  // namespace gea::platform::esp32_s3_epaper::display')

const fixture = `
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <vector>
using TickType_t = std::uint32_t;
using SemaphoreHandle_t = void *;
using TaskHandle_t = void *;
using spi_device_handle_t = void *;
#define portMAX_DELAY 0xffffffffu
#define pdTRUE 1
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGD(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
#define MALLOC_CAP_DMA 4
#define MALLOC_CAP_INTERNAL 8
void *heap_caps_malloc(std::size_t n, unsigned) { return std::malloc(n); }
void *heap_caps_calloc(std::size_t n, std::size_t size, unsigned) { return std::calloc(n, size); }
void heap_caps_free(void *p) { std::free(p); }
int xSemaphoreTake(void *, TickType_t) { return 1; }
// Runs once at the next mutex release: another task acting right there.
std::function<void()> onGive;
int xSemaphoreGive(void *) {
  if (onGive) { auto hook = std::move(onGive); onGive = nullptr; hook(); }
  return 1;
}
void xTaskNotifyGive(void *) {}
std::int64_t nowUs = 0;
std::int64_t esp_timer_get_time() { return nowUs += 10; }
void vTaskDelay(TickType_t ticks) { nowUs += static_cast<std::int64_t>(ticks) * 1000; }
int busyLevel = 0;
int gpio_get_level(int) { return busyLevel; }
namespace gea::platform::board { struct { int busy = 0; } display; }
namespace gea::framework::graphics { struct Canvas {}; }
namespace gea::framework::display_present { struct Frame {}; }
namespace platform_display {
constexpr int kNativeWidth = 200;
constexpr int kNativeHeight = 200;
struct DisplayFlushPerfStats { std::int64_t txUs = 0, totalUs = 0; int chunkCount = 0, callCount = 0, pixelCount = 0; };
}  // namespace platform_display
namespace present = gea::framework::display_present;
struct Stop {};
std::function<void(bool)> onWait;
std::uint32_t ulTaskNotifyTake(int, TickType_t timeout) { onWait(timeout == 0); return 1; }
${constants}
std::uint8_t kLutPartial[kLutBytes];
std::uint8_t kLutPartialFast[kLutBytes];

// The simulated panel: RAM planes, analog supply, and per-pixel drive pulses.
struct Panel {
  bool analog = false;
  std::uint8_t command = 0, option = 0;
  int scans = 0, scanAttempts = 0, failScan = -1, failFrom = -1;
  int fulls = 0, partials = 0, grays = 0, driveLutLoads = 0;
  // Fail the next N LUT activations, analog enables or power-downs, RAM
  // writes or full refreshes.
  int failLuts = 0, failAnalogOn = 0, failAnalogOff = 0, failWrites = 0, failFulls = 0;
  // Fail the next write to this RAM plane.
  std::uint8_t failPlane = 0;
  // Whether a power-down whose BUSY sticks still dropped the supply.
  bool failedOffDrops = true;
  bool fullBroken = false;
  std::uint8_t driveLut[kLutBytes]{};
  std::vector<std::uint8_t> ram24 = std::vector<std::uint8_t>(kPackedBytes, 0xff);
  std::vector<std::uint8_t> ram26 = std::vector<std::uint8_t>(kPackedBytes, 0xff);
  std::vector<int> black = std::vector<int>(kMaxPixels), white = std::vector<int>(kMaxPixels);
  std::vector<std::uint8_t> shown, shown26;
  void update() {
    if (option == 0xc0) {
      if (failAnalogOn > 0) { --failAnalogOn; busyLevel = 1; return; }
      analog = true;
    }
    else if (option == 0x03) {
      if (failAnalogOff > 0) {
        --failAnalogOff;
        busyLevel = 1;
        if (!failedOffDrops) return;
      }
      analog = false;
    }
    else if (option == 0x0c) {
      assert(analog);
      if (++scanAttempts == failScan || (failFrom > 0 && scanAttempts >= failFrom)) { busyLevel = 1; return; }
      ++scans;
      for (int i = 0; i < kPackedBytes; ++i)
        for (int bit = 0; bit < 8; ++bit) {
          const bool b26 = ram26[i] >> bit & 1, b24 = ram24[i] >> bit & 1;
          if (b26 && !b24) ++black[i * 8 + bit];
          if (!b26 && b24) ++white[i * 8 + bit];
        }
    }
  }
  int pulses() const {
    int sum = 0;
    for (int p = 0; p < kMaxPixels; ++p) sum += black[p] + white[p];
    return sum;
  }
} panel;

struct DisplayBackend {
  DisplayBackend() {
    pendingPack_ = static_cast<uint8_t *>(std::malloc(kPackedBytes));
    txPack_ = static_cast<uint8_t *>(std::malloc(kPackedBytes));
    frame_ = static_cast<uint8_t *>(std::malloc(kPackedBytes));
    std::memset(pendingPack_, 0xff, kPackedBytes);
    std::memset(txPack_, 0xff, kPackedBytes);
    std::memset(frame_, 0xff, kPackedBytes);
    initialized_ = true;
  }
  // What the app has drawn, packed: bit set = white.
  std::vector<std::uint8_t> app = std::vector<std::uint8_t>(kPackedBytes, 0xff);
  void setPixel(int p, bool white) {
    if (white) app[p / 8] |= static_cast<std::uint8_t>(1u << (p % 8));
    else app[p / 8] &= static_cast<std::uint8_t>(~(1u << (p % 8)));
  }
  bool init() { return true; }
  void requestRefresh() {
    std::memcpy(pendingPack_, app.data(), kPackedBytes);
    if (grayscaleEnabled_) std::memset(pendingPack26_, 0x5a, kPackedBytes);
    pendingSeq_.fetch_add(1, std::memory_order_release);
  }
  void sendCommand(std::uint8_t c) {
    busyLevel = 0;
    panel.command = c;
    if (c == 0x20) panel.update();
  }
  void sendData(std::uint8_t d) { if (panel.command == 0x22) panel.option = d; }
  void writeRam(std::uint8_t reg, const std::uint8_t *packed) {
    if (reg == panel.failPlane) { panel.failPlane = 0; transportFailed_ = true; return; }
    if (panel.failWrites > 0) { --panel.failWrites; transportFailed_ = true; return; }
    std::memcpy((reg == 0x26 ? panel.ram26 : panel.ram24).data(), packed, kPackedBytes);
  }
  void activatePartialLut(const std::uint8_t *lut, bool pingPong = true) {
    if (panel.failLuts > 0) { --panel.failLuts; transportFailed_ = true; return; }
    panel.analog = true;
    if (!pingPong) {
      ++panel.driveLutLoads;
      std::memcpy(panel.driveLut, lut, kLutBytes);
    }
  }
  void panelInitFull() {
    ++panel.fulls;
    panel.fullBroken = panel.failFulls > 0 && panel.failFulls--;
  }
  void turnOnDisplayFull() {
    if (panel.fullBroken) { transportFailed_ = true; return; }
    panel.analog = false;
    panel.shown = panel.ram24;
  }
  // A controller reset releases BUSY.
  void hardwareReset() { busyLevel = 0; }
  void transmitGrayFrame(std::int64_t) {
    forceFullRefresh_.exchange(false, std::memory_order_acq_rel);
    panelMode_ = PanelMode::Gray;
    ++panel.grays;
    panel.analog = false;
    panel.shown.assign(txPack_, txPack_ + kPackedBytes);
    panel.shown26.assign(txPack26_, txPack26_ + kPackedBytes);
  }
  // A partial update shows plane 0x24 and ends with the analog supply off.
  void turnOnDisplayPartial() {
    ++panel.partials;
    panel.analog = false;
    panel.shown = panel.ram24;
  }
${transmit}
${waitBusy}
${worker}
${modes}
public:
${setters}
${luts}
${members}
};

DisplayBackend *backend = nullptr;
int ticks = 0;
// Run the worker; step(tick, driving) runs before each wait and throws Stop.
void run(const std::function<void(int, bool)> &step) {
  ticks = 0;
  onWait = [&](bool driving) {
    assert(++ticks < 100000);
    step(ticks, driving);
  };
  try { backend->refreshLoop(); } catch (Stop &) {}
}
// Run until the worker would block with nothing left to do. A fresh
// refreshLoop starts with driving = false, so the first wait says nothing.
void settle() {
  run([](int tick, bool driving) { if (tick > 1 && !driving) throw Stop{}; });
}
DisplayBackend &fresh() {
  delete backend;
  panel = Panel{};
  busyLevel = 0;
  backend = new DisplayBackend();
  return *backend;
}

// One changed pixel: eight pulses toward its color, then one HOLD scan.
void singleChange() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(123, false);
  d.requestRefresh();
  settle();
  assert(panel.scans == 9);
  assert(panel.black[123] == 8 && panel.pulses() == 8);
  assert(!panel.analog);
}

// Entering drive on an unchanged image powers down the analog supply a full
// refresh left on.
void entryPowersDown() {
  auto &d = fresh();
  d.requestFullRefresh();
  d.requestRefresh();
  settle();
  assert(panel.fulls == 1 && panel.analog);
  d.setPixelDrive(true);
  settle();
  assert(panel.scans == 0 && !panel.analog);
}

// Disabling during non-stop animation finishes the owned pulses, exits, and
// hands the newest frame to the waveform path.
void disableDuringAnimation() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  int exitedAt = -1;
  run([&](int tick, bool) {
    d.setPixel(0, tick & 1);
    d.requestRefresh();
    if (tick == 50) d.setPixelDrive(false);
    if (tick > 50 && exitedAt < 0 && !d.driveEntered_) exitedAt = tick;
    if (tick == 200) throw Stop{};
  });
  assert(exitedAt > 50 && exitedAt - 50 <= 12);
  settle();
  assert(panel.shown == d.app);
}

// Switching to grayscale mid-drive sends the gray frame, with no B/W flash.
void grayscaleDuringDrive() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(7, false);
  d.requestRefresh();
  run([](int tick, bool) { if (tick == 3) throw Stop{}; });
  assert(panel.scans > 0 && panel.black[7] < 8);
  d.setGrayscale(true);
  settle();
  assert(!d.driveEntered_);
  assert(panel.grays == 1 && panel.fulls == 0);
  assert(panel.shown26 == std::vector<std::uint8_t>(kPackedBytes, 0x5a));
}

// Grayscale turned on between the worker's mode snapshot and its drive step:
// the step consumes the refresh as a B/W one, and the gray frame still goes
// out after the exit, though its B/W plane matches what drive showed.
void grayscaleRacesDriveStep() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(7, false);
  d.requestRefresh();
  run([&](int tick, bool) {
    if (tick == 3) onGive = [&] { d.setGrayscale(true); };
    if (tick == 4) throw Stop{};
  });
  assert(panel.fulls == 1);
  settle();
  assert(!d.driveEntered_ && panel.grays == 1);
  assert(panel.shown26 == std::vector<std::uint8_t>(kPackedBytes, 0x5a));
}

// A new partial waveform reloads the drive LUT before the next scan.
void lutChangeReloadsDriveLut() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(1, false);
  d.requestRefresh();
  settle();
  assert(panel.driveLutLoads == 1 && panel.driveLut[100] == kLutPartial[100]);
  std::uint8_t custom[kLutBytes];
  for (int i = 0; i < kLutBytes; ++i) custom[i] = static_cast<std::uint8_t>(200 - i);
  d.setRefreshConfig(-1, -1, -1, custom, kLutBytes, nullptr, -1);
  d.setPixel(1, true);
  d.requestRefresh();
  settle();
  assert(panel.driveLutLoads == 2);
  assert(panel.driveLut[100] == custom[100]);
  assert(panel.driveLut[1] == 0 && panel.driveLut[37] == 0 && panel.driveLut[60] == 0 && panel.driveLut[68] == 0);
}

// A scan that times out on BUSY is not counted, and a full refresh rebuilds
// the panel instead of trusting the budgets.
void busyTimeout() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(9, false);
  d.requestRefresh();
  panel.failScan = panel.scanAttempts + 3;
  settle();
  assert(panel.black[9] == 2);
  assert(panel.fulls == 1 && panel.shown == d.app && panel.ram26 == d.app);
}

// A failed final HOLD scan rebuilds the panel at once, not at the next frame.
void holdScanTimeout() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(9, false);
  d.requestRefresh();
  panel.failScan = panel.scanAttempts + 9;
  settle();
  assert(panel.black[9] == 8 && panel.fulls == 1 && panel.shown == d.app && panel.ram26 == d.app);
}

// Scans that keep failing while drive is off still end the drain, and the
// waveform path rebuilds the panel.
void drainWithFailingScans() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(9, false);
  d.requestRefresh();
  run([](int tick, bool) { if (tick == 2) throw Stop{}; });
  d.setPixelDrive(false);
  panel.failFrom = panel.scanAttempts + 1;
  run([](int tick, bool) { if (tick == 20) throw Stop{}; });
  assert(!d.driveEntered_);
  assert(panel.fulls == 1 && panel.shown == d.app);
}

// A mask write that failed sends no update, since the stale plane would pulse
// every unchanged pixel, and a failed first plane stops the scan before the
// second. The panel is rebuilt with no pulse delivered.
void maskWriteFailure() {
  for (const std::uint8_t plane : {0x26, 0x24}) {
    auto &d = fresh();
    d.setPixelDrive(true);
    settle();
    d.setPixel(5, false);
    d.requestRefresh();
    panel.failPlane = plane;
    const auto ram24 = panel.ram24;
    run([](int tick, bool) { if (tick == 2) throw Stop{}; });
    assert(panel.failPlane == 0 && panel.scanAttempts == 0 && panel.fulls == 0);
    if (plane == 0x26) assert(panel.ram24 == ram24);
    settle();
    assert(panel.scanAttempts == 0 && panel.pulses() == 0);
    assert(panel.fulls == 1 && panel.shown == d.app && panel.ram26 == d.app && !panel.analog);
  }
}

// A drive LUT that did not load charges no pulse, and the panel is rebuilt.
void driveLutFailure() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(123, false);
  d.requestRefresh();
  panel.failLuts = 1;
  settle();
  assert(panel.pulses() == 0);
  assert(panel.fulls == 1 && panel.shown == d.app && !panel.analog);
}

// An analog enable that timed out charges no pulse, and the panel is rebuilt.
void analogEnableFailure() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(5, false);
  d.requestRefresh();
  settle();
  assert(panel.black[5] == 8 && !panel.analog);
  d.setPixel(6, false);
  d.requestRefresh();
  panel.failAnalogOn = 1;
  settle();
  assert(panel.black[6] == 0 && panel.pulses() == 8);
  assert(panel.fulls == 1 && panel.shown == d.app && !panel.analog);
}

// A panel whose scans and recoveries keep failing gets kDriveMaxFailures tries,
// is left powered down, gets one more per new frame, and recovers once it
// answers again.
void persistentFailure() {
  auto &d = fresh();
  d.setPixelDrive(true);
  settle();
  d.setPixel(9, false);
  d.requestRefresh();
  panel.failFrom = panel.scanAttempts + 1;
  panel.failFulls = 1000;
  settle();
  assert(panel.fulls == kDriveMaxFailures - 1 && !panel.analog);
  d.setPixel(10, false);
  d.requestRefresh();
  settle();
  assert(panel.fulls == kDriveMaxFailures && !panel.analog);
  panel.failFrom = -1;
  panel.failFulls = 0;
  // The recovery clears the failure count: a redrive whose first scan fails
  // right after it is retried at once.
  panel.failScan = panel.scanAttempts + 1;
  d.requestFullRefresh();
  d.setPixel(11, false);
  d.requestRefresh();
  settle();
  assert(panel.fulls == kDriveMaxFailures + 2 && panel.shown == d.app && !panel.analog);
  d.setPixel(13, false);
  d.requestRefresh();
  settle();
  assert(panel.black[13] == 8 && !panel.analog);
}

// A power-down that timed out with the supply still up is retried without
// another frame, while drive stays on and while it turns off.
void analogOffRetry() {
  for (const bool disable : {false, true}) {
    auto &d = fresh();
    d.setPixelDrive(true);
    settle();
    d.setPixel(5, false);
    d.requestRefresh();
    panel.failAnalogOff = 1;
    panel.failedOffDrops = false;
    run([&](int tick, bool driving) {
      if (disable && tick == 2) d.setPixelDrive(false);
      if (tick > 1 && !driving) throw Stop{};
    });
    assert(panel.failAnalogOff == 0 && panel.black[5] == 8 && !panel.analog);
    assert(d.driveEntered_ == !disable);
  }
}

// A power-down that succeeds ends the streak of failed ones: the next frame
// still gets its recovery when one LUT load fails.
void analogOffRecovery() {
  auto &d = fresh();
  d.setPixelDrive(true);
  panel.failAnalogOff = kDriveMaxFailures - 1;
  settle();
  assert(panel.failAnalogOff == 0 && !panel.analog);
  d.setPixel(5, false);
  d.requestRefresh();
  panel.failLuts = 1;
  settle();
  assert(panel.fulls == 1 && panel.shown == d.app && !panel.analog);
}

// A power-down that keeps timing out, whether or not the supply dropped, gets
// kDriveMaxFailures tries, also while drive turns off, and the worker then
// blocks. The next pulse raises the supply instead of scanning unpowered, and
// the next idle powers it down.
void analogOffFailure() {
  for (const bool disable : {false, true})
    for (const bool drops : {true, false}) {
      auto &d = fresh();
      d.setPixelDrive(true);
      settle();
      d.setPixel(5, false);
      d.requestRefresh();
      panel.failAnalogOff = 1000;
      panel.failedOffDrops = drops;
      run([&](int tick, bool driving) {
        if (disable && tick == 2) d.setPixelDrive(false);
        if (tick > 1 && !driving) throw Stop{};
      });
      assert(panel.failAnalogOff == 1000 - kDriveMaxFailures);
      assert(panel.black[5] == 8 && panel.analog == !drops && d.driveEntered_ == !disable);
      panel.failAnalogOff = 0;
      if (disable) d.setPixelDrive(true);
      d.setPixel(6, false);
      d.requestRefresh();
      settle();
      assert(panel.black[6] == 8 && panel.driveLutLoads == 2 && !panel.analog);
    }
}

// A drive exit whose planes did not reach the panel ends in a full refresh,
// not a partial that diffs against unknown planes; if that refresh fails too,
// the next frame is a full refresh again.
void exitFailure() {
  for (const bool rebuildFails : {false, true}) {
    auto &d = fresh();
    d.setPixelDrive(true);
    settle();
    d.setPixel(3, false);
    d.requestRefresh();
    settle();
    d.setPixelDrive(false);
    panel.failWrites = 1;
    panel.failFulls = rebuildFails ? 1 : 0;
    settle();
    assert(!d.driveEntered_ && panel.fulls == 1);
    if (rebuildFails) {
      d.setPixel(4, false);
      d.requestRefresh();
      settle();
      assert(panel.fulls == 2);
    }
    assert(panel.partials == 0 && panel.shown == d.app);
  }
}

void animate(DisplayBackend &d, int scans) {
  run([&](int tick, bool) {
    d.setPixel(0, tick & 1);
    d.requestRefresh();
    if (tick == scans) throw Stop{};
  });
}

// pixelDriveHardCapScans bounds cleaning during non-stop animation; 0 turns
// it off; pixelDriveCleanScans cleans at the first idle moment.
void cleaningCadence() {
  auto &capped = fresh();
  capped.setPixelDrive(true);
  capped.setPixelDriveCleaning(0, 20);
  settle();
  animate(capped, 100);
  assert(panel.fulls >= 3);

  auto &off = fresh();
  off.setPixelDrive(true);
  off.setPixelDriveCleaning(0, 0);
  settle();
  animate(off, 100);
  settle();
  assert(panel.fulls == 0);

  auto &idle = fresh();
  idle.setPixelDrive(true);
  idle.setPixelDriveCleaning(10, 0);
  settle();
  animate(idle, 30);
  assert(panel.fulls == 0);
  settle();
  assert(panel.fulls == 1);
}

// A redrive requested just before drive is turned off becomes a waveform clean.
void redriveAtDisable() {
  auto &d = fresh();
  d.setPixelDrive(true);
  d.requestFullRefresh();
  d.setPixelDrive(false);
  settle();
  assert(panel.fulls == 1);
  assert(!d.redriveDue_.load());
}

int main() {
  for (int i = 0; i < kLutBytes; ++i) kLutPartial[i] = kLutPartialFast[i] = static_cast<std::uint8_t>(i + 1);
  singleChange();
  entryPowersDown();
  disableDuringAnimation();
  grayscaleDuringDrive();
  grayscaleRacesDriveStep();
  lutChangeReloadsDriveLut();
  busyTimeout();
  holdScanTimeout();
  drainWithFailingScans();
  maskWriteFailure();
  driveLutFailure();
  analogEnableFailure();
  persistentFailure();
  analogOffRetry();
  analogOffRecovery();
  analogOffFailure();
  exitFailure();
  cleaningCadence();
  redriveAtDisable();
}
`

const build = `${root}/test/.build`
mkdirSync(build, { recursive: true })
function compileAndRun(name, source) {
  const file = `${build}/${name}.cpp`, binary = `${build}/${name}${exe}`
  writeFileSync(file, source)
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-O1', '-g', file, '-o', binary], { encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr || String(compile.error))
  return spawnSync(binary, [], { encoding: 'utf8', timeout: 60000 })
}

test('pixel drive transitions, power, LUT, timeouts, failures and cleaning', () => {
  const run = compileAndRun('pixel-drive', fixture)
  assert.equal(run.status, 0, run.stderr || String(run.error))
})

// Prove the harness detects each regression the review found.
for (const [name, from, to] of [
  ['analog marked off on drive entry', '(activatePartialLut), a partial update (0x22 = 0xCF) turns it off.\n\t\t\tanalogOn_ = true;', 'analogOn_ = false;'],
  ['disable keeps admitting new targets', 'prepareDrive(wantDrive ? frame_ : reinterpret_cast<const uint8_t *>(drive_->target))', 'prepareDrive(frame_)'],
  ['drive consumes the grayscale refresh', '\t\tif (wantDrive) {\n\t\t\tif (forceFullRefresh_', '\t\tif (true) {\n\t\t\tif (forceFullRefresh_'],
  ['pending full refresh dropped on exit', 'standardDue_ = txGrayscale_ || forceFullRefresh_.load(std::memory_order_acquire) ||', 'standardDue_ = txGrayscale_ ||'],
  ['gray frame dropped after a raced drive step', 'standardDue_ = txGrayscale_ || forceFullRefresh_', 'standardDue_ = forceFullRefresh_'],
  ['full refresh skips its RAM writes', '\t\twriteRam(0x24, txPack_);\n\t\twriteRam(0x26, txPack_);\n\t\tturnOnDisplayFull();', '\t\tturnOnDisplayFull();'],
  ['full refresh leaves plane 0x26 stale', '\t\twriteRam(0x24, txPack_);\n\t\twriteRam(0x26, txPack_);\n\t\tturnOnDisplayFull();', '\t\twriteRam(0x24, txPack_);\n\t\tturnOnDisplayFull();'],
  ['drive LUT not invalidated', 'driveLutStale_.store(true, std::memory_order_release);', ''],
  ['BUSY timeout charged as a pulse', 'if (!ready || !scanMasks(driveBlack_, driveWhite_)) return driveFailed(wantDrive);', 'if (!ready) return driveFailed(wantDrive);\n\t\tscanMasks(driveBlack_, driveWhite_);'],
  ['failed drain scan retried forever', '\t\tstd::memset(drive_->count, 0, sizeof(drive_->count));\n\t\tdriveLutLoaded_ = false;', '\t\tdriveLutLoaded_ = false;'],
  ['failed HOLD scan waits for the next frame', 'if (!scanMasks(driveBlack_, driveWhite_)) return driveFailed(wantDrive);\n\t\t\t\tdriveFailures_ = 0;\n\t\t\t}', 'if (!scanMasks(driveBlack_, driveWhite_)) forceFullRefresh_.store(true, std::memory_order_release);\n\t\t\t\tdriveFailures_ = 0;\n\t\t\t}'],
  ['drive LUT failure reset before the pulse', 'const bool ready = driveLutLoaded_ ? analogOn_ || setAnalog(true) : loadDriveLut();', 'const bool ready = (driveLutLoaded_ ? analogOn_ || setAnalog(true) : loadDriveLut()) || true;'],
  ['analog enable failure ignored', 'analogOn_ || setAnalog(true) :', 'analogOn_ || (setAnalog(true), true) :'],
  ['failed recovery trusted', 'if (!fullRefresh()) return driveFailed(wantDrive);', 'fullRefresh();'],
  ['failing panel retried forever', 'if (!wantDrive || ++driveFailures_ < kDriveMaxFailures) return true;', 'if (true) return true;'],
  ['second plane written after the first failed', 'writeRam(0x26, txPack_);\n\t\tif (transportFailed_) return false;\n', 'writeRam(0x26, txPack_);\n'],
  ['failed mask write still scanned', '\t\tif (transportFailed_) return false;\n\t\tsendCommand(0x20);', '\t\tsendCommand(0x20);'],
  ['failed power-down left for the next frame', '\t\t\t\tif (++driveFailures_ < kDriveMaxFailures) return true;\n', ''],
  ['failed power-down retried forever', '\t\t\t\tif (++driveFailures_ < kDriveMaxFailures) return true;', '\t\t\t\tif (true) return true;'],
  ['power-down keeps the failure count', '} else {\n\t\t\t\tdriveFailures_ = 0;\n\t\t\t}', '}'],
  ['failed power-down trusted', '\t\t\tanalogOn_ = true;\n\t\t\tdriveLutLoaded_ = false;\n\t\t\treturn false;', '\t\t\treturn false;'],
  ['failed waveform rebuild replaced by a partial', 'if (!fullRefresh()) forceFullRefresh_.store(true, std::memory_order_release);', 'fullRefresh();'],
  ['recovery keeps the failure count', '\t\t\t\tholdEndingDue_ = false;\n\t\t\t\tdriveFailures_ = 0;', '\t\t\t\tholdEndingDue_ = false;'],
  ['failed exit not rebuilt', 'if (transportFailed_) forceFullRefresh_.store(true, std::memory_order_release);\n\t\tloadedPartialLut_', 'loadedPartialLut_'],
  ['BUSY timeout not reported', 'transportFailed_ = true;\n\t\t\t\treturn;', 'return;'],
  ['no hard cap on cleaning', 'if (wantDrive && hardCapScans > 0', 'if (false && hardCapScans > 0'],
  ['redrive left pending at disable', 'if (!wantDrive && redriveDue_.exchange', 'if (false && redriveDue_.exchange'],
]) test(`reject regression: ${name}`, () => {
  const mutant = fixture.replace(from, to)
  assert.notEqual(mutant, fixture)
  const run = compileAndRun('pixel-drive-mutant', mutant)
  assert.notEqual(run.status, 0, `${name} should fail`)
  // libc spells the abort differently: macOS "Assertion failed: (expr)", glibc "Assertion `expr' failed."
  assert.match(run.stderr, /Assertion (?:failed|`.*' failed)/)
})
