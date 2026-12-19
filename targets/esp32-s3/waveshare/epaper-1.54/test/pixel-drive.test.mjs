// Run the production refresh worker and pixel-drive code against a simulated
// SSD1681: SPI writes, BUSY and FreeRTOS are doubles, the drive logic is the
// board's own source. Covers the mode transitions, analog power, LUT reloads,
// BUSY timeouts and the cleaning cadence.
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
int xSemaphoreGive(void *) { return 1; }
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
struct DisplayFlushPerfStats {};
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
  std::uint8_t driveLut[kLutBytes]{};
  std::vector<std::uint8_t> ram24 = std::vector<std::uint8_t>(kPackedBytes, 0xff);
  std::vector<std::uint8_t> ram26 = std::vector<std::uint8_t>(kPackedBytes, 0xff);
  std::vector<int> black = std::vector<int>(kMaxPixels), white = std::vector<int>(kMaxPixels);
  std::vector<std::uint8_t> shown, shown26;
  void update() {
    if (option == 0xc0) analog = true;
    else if (option == 0x03) analog = false;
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
    std::memcpy((reg == 0x26 ? panel.ram26 : panel.ram24).data(), packed, kPackedBytes);
  }
  void activatePartialLut(const std::uint8_t *lut, bool pingPong = true) {
    panel.analog = true;
    if (!pingPong) {
      ++panel.driveLutLoads;
      std::memcpy(panel.driveLut, lut, kLutBytes);
    }
  }
  void panelInitFull() { ++panel.fulls; }
  void turnOnDisplayFull() { panel.analog = false; panel.shown.assign(txPack_, txPack_ + kPackedBytes); }
  void hardwareReset() {}
  void transmitFrame() {
    if (txGrayscale_) {
      forceFullRefresh_.exchange(false, std::memory_order_acq_rel);
      panelMode_ = PanelMode::Gray;
      ++panel.grays;
      panel.analog = false;
      panel.shown.assign(txPack_, txPack_ + kPackedBytes);
      panel.shown26.assign(txPack26_, txPack26_ + kPackedBytes);
      return;
    }
    if (panelMode_ != PanelMode::BlackWhite) reinitBlackWhite();
    if (forceFullRefresh_.exchange(false, std::memory_order_acq_rel)) {
      fullRefresh();
      return;
    }
    ++panel.partials;
    panel.analog = true;
    writeRam(0x24, txPack_);
    panel.shown.assign(txPack_, txPack_ + kPackedBytes);
  }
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

// Entering drive on an unchanged image powers the analog supply down.
void entryPowersDown() {
  auto &d = fresh();
  d.requestRefresh();
  settle();
  assert(panel.partials == 1 && panel.analog);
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
  assert(panel.fulls == 1 && panel.shown == d.app);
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
  assert(panel.black[9] == 8 && panel.fulls == 1 && panel.shown == d.app);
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
  lutChangeReloadsDriveLut();
  busyTimeout();
  holdScanTimeout();
  drainWithFailingScans();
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

test('pixel drive transitions, power, LUT, timeouts and cleaning', () => {
  const run = compileAndRun('pixel-drive', fixture)
  assert.equal(run.status, 0, run.stderr || String(run.error))
})

// Prove the harness detects each regression the review found.
for (const [name, from, to] of [
  ['analog marked off on drive entry', 'enables it and partial updates (0x22 = 0xCF) never disable it.\n\t\t\tanalogOn_ = true;', 'analogOn_ = false;'],
  ['disable keeps admitting new targets', 'prepareDrive(wantDrive ? frame_ : reinterpret_cast<const uint8_t *>(drive_->target))', 'prepareDrive(frame_)'],
  ['drive consumes the grayscale refresh', '\t\tif (wantDrive) {\n\t\t\tif (forceFullRefresh_', '\t\tif (true) {\n\t\t\tif (forceFullRefresh_'],
  ['pending full refresh dropped on exit', 'standardDue_ = forceFullRefresh_.load(std::memory_order_acquire) ||', 'standardDue_ ='],
  ['drive LUT not invalidated', 'driveLutStale_.store(true, std::memory_order_release);', ''],
  ['BUSY timeout charged as a pulse', 'if (!scanMasks(driveBlack_, driveWhite_)) return scanFailed();\n\t\tcompleteDrive();', 'scanMasks(driveBlack_, driveWhite_);\n\t\tcompleteDrive();'],
  ['failed drain scan retried forever', '\t\tstd::memset(drive_->count, 0, sizeof(drive_->count));\n\t\tforceFullRefresh_', '\t\tforceFullRefresh_'],
  ['failed HOLD scan waits for the next frame', 'if (!scanMasks(driveBlack_, driveWhite_)) return scanFailed();\n\t\t\t}', 'if (!scanMasks(driveBlack_, driveWhite_)) forceFullRefresh_.store(true, std::memory_order_release);\n\t\t\t}'],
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
