// Execute the production scheduler/DMA bodies with deterministic clock/RTOS
// doubles. No wall-clock assertions, ESP SDK, or production test hooks required.
import assert from 'node:assert/strict'
import { readFileSync, mkdirSync, writeFileSync } from 'node:fs'
import { spawnSync } from 'node:child_process'
import { fileURLToPath } from 'node:url'
import test from 'node:test'

const root = fileURLToPath(new URL('..', import.meta.url))
const scheduler = readFileSync(`${root}/services/frame_scheduler.cpp`, 'utf8').replace(/\r\n/g, '\n')
const display = readFileSync(`${root}/display.cpp`, 'utf8').replace(/\r\n/g, '\n')
const rgb = readFileSync(`${root}/chip_bindings/displays/rgb_panel.cpp`, 'utf8').replace(/\r\n/g, '\n')
const scanDeadline = between(rgb.slice(rgb.indexOf('void commitSwap(int back)')), 'constexpr std::int64_t prefetchUs', '#if GEA_RGB_LINK_SWITCH_COMPLETE')
test('IDF 6.1 S31 direct RGB frees a buffer on one link switch and never restarts in VSYNC', () => {
  const policy = between(rgb, '#if GEA_EMBEDDED_DISPLAY_DSI\n#define GEA_RGB_PANEL_RESTART', '// The pipelined strip copy-back')
  const swap = between(rgb, '#if GEA_RGB_LINK_SWITCH_COMPLETE', '\n#endif\n\tg_freeSeq[g_frontIndex] = seq;')
  for (const [chip, minor, bounce, dsi, restart, linkSwitch] of [
    ['ESP32S31', 1, 0, 0, 0, 1],
    ['ESP32S31', 2, 0, 0, 0, 1],
    ['ESP32S31', 1, 1, 0, 0, 0],
    ['ESP32S3', 1, 1, 0, 1, 0],
    ['ESP32P4', 1, 0, 1, 0, 0],
    ['ESP32P4', 0, 0, 0, 1, 0]
  ]) {
    const input = `
#define ESP_IDF_VERSION_VAL(a,b,c) (((a) << 16) | ((b) << 8) | (c))
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(6, ${minor}, 1)
#define CONFIG_IDF_TARGET_${chip} 1
#define GEA_EMBEDDED_DISPLAY_RGB_BOUNCE ${bounce}
#define GEA_EMBEDDED_DISPLAY_DSI ${dsi}
${policy}
static_assert(GEA_RGB_PANEL_RESTART == ${restart});
static_assert(GEA_RGB_LINK_SWITCH_COMPLETE == ${linkSwitch});
constexpr int freeSequence(bool relinkedEarly, int g_scanFbCount = 2) {
  int seq = 0, seqBefore = 10, g_frameSeq = 11;
  ${swap}
  return seq;
}
static_assert(freeSequence(false) == ${linkSwitch ? 11 : 13});
static_assert(freeSequence(true) == ${linkSwitch ? 11 : 12});
// On triple-buffered DSI the spare lets both in-flight scans finish.
static_assert(freeSequence(false, 3) == ${linkSwitch ? 11 : 13});
static_assert(freeSequence(true, 3) == ${linkSwitch ? 11 : dsi ? 13 : 12});
`
    const result = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-fsyntax-only', '-x', 'c++', '-'], { input, encoding: 'utf8' })
    assert.equal(result.status, 0, `${chip} 6.${minor}.1: ${result.stderr}`)
  }
})
// Windows cannot start an executable without its suffix.
const exe = process.platform === 'win32' ? '.exe' : ''
function between(source, begin, end) {
  const start = source.indexOf(begin)
  assert.notEqual(start, -1, `missing production section: ${begin}`)
  const stop = source.indexOf(end, start)
  assert.notEqual(stop, -1, `missing end of production section: ${end}`)
  return source.slice(start, stop)
}
const defaults = between(scheduler, '#ifndef GEA_EMBEDDED_FRAME_SCHEDULER_DROP_CATCHUP_FRAMES', '#ifndef GEA_EMBEDDED_FRAME_SCHEDULER_USE_ESP_TIMER')
const catchup = between(scheduler, '\t\tconst bool timerCatchUpDue =', '\n\t\t}\n\n\tvoid setFrameIntervalMs')
const blockingWait = between(display, '    bool waitForFlushComplete(int reservedSlots', '\n    // Like waitForFlushComplete()')
const wait = between(display, '    bool waitForFlushCompleteSpin(', '\n    esp_err_t tryConfigureFlushPipelineCandidate')
const presentTail = between(display, '    bool endPresentTail(', '\n    const char *flushStageName')
const tailStart = display.indexOf('// Region tail: spin for the last queued chunks')
assert.ok(tailStart >= 0)
const tail = between(display.slice(tailStart), '        const bool ok =', '\n      }')
const lateEdge = between(scheduler, '\t\t// An edge during the synchronous DMA drain', '\n#endif\n#if GEA_EMBEDDED_COMPARISON_BENCHMARK')
const touchDrain = between(scheduler, '\tvoid dispatchFrameTouches()', '\n\tvoid runFrame(')
const fixture = `
#include <atomic>
#include <cassert>
#include <cstdint>
#include <vector>
${defaults}
std::vector<int> delays;
int idles = 0;
void gea_display_frame_idle() { ++idles; }
void vTaskDelay(int ticks) { delays.push_back(ticks); }
namespace gea::framework::events {
  enum class EventType { Frame, Touch };
  struct Event { EventType type; int id = 0; };
  std::vector<Event> queued;
  std::vector<int> delivered;
  struct TouchRuntime {
    static bool dispatchEvent(Event event) {
      delivered.push_back(event.id);
      if (event.id == 4) queued.push_back({EventType::Touch, 5});
      return true;
    }
  };
}
using namespace gea::framework::events;
using UBaseType_t = unsigned;
constexpr int pdPASS = 1;
unsigned uxQueueMessagesWaiting(void*) { return queued.size(); }
int xQueuePeek(void*, Event* e, int) { if (queued.empty()) return 0; *e = queued.front(); return pdPASS; }
int xQueueReceive(void*, Event* e, int) { *e = queued.front(); queued.erase(queued.begin()); return pdPASS; }
struct Scheduler {
  void* eventQueue_ = this;
  ${touchDrain}
  std::atomic<bool> eventPending_{false};
  std::atomic<uint32_t> lastVsyncPostUs_{0};
  int posts = 0;
  bool accepting = true;
  bool sendEvent(gea::framework::events::Event, int) { ++posts; return accepting; }
  void complete(int64_t frameStartUs, int64_t frameDoneUs) { ${lateEdge} }

  std::atomic<bool> catchUpFrameDue_{false}, catchUpRequest_{false}, vsyncDriven_{false};
  int catchUpBurstFrames_ = 0;
  int64_t catchUpBurstStartUs_ = 0;
  int64_t frameIntervalUs() { return 8333; }
  void finish(int64_t frameStartUs, int64_t frameDoneUs) { ${catchup}
  }
};
using UBaseType_t = unsigned;
int64_t nowUs = 0, dmaDoneAt = 0;
unsigned reservedSlots = 0;
int64_t esp_timer_get_time() { nowUs += 25; return nowUs; }
unsigned uxSemaphoreGetCount(void *) { return nowUs >= dmaDoneAt ? 2 - reservedSlots : 0; }
#define GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM 1
namespace qspi_panel {
  struct Panel { int closes = 0; int64_t closedAt = 0; void endColorStream() { ++closes; closedAt = nowUs; } } panel;
  Panel &qspiPanel() { return panel; }
}
struct Flush {
  std::atomic<bool> presentTail_{false};
  void *flushSlots_ = this;
  int flushQueueDepth_ = 2, blockingCalls = 0, closes = 0, lastReserved = -1;
  bool fallbackResult = true;
  struct { int64_t completeWaitUs = 0; } flushStats_;
  enum class FlushStage { Idle };
  void setFlushStage(FlushStage, int) {}
  void closeCsHeldStream() { ++closes; }
  bool waitForFlushComplete(int reserved = 0) { lastReserved = reserved; ++blockingCalls; if (fallbackResult) nowUs = dmaDoneAt; return fallbackResult; }
  ${presentTail}
  ${wait}
  bool finish() { const int64_t waitStartUs = esp_timer_get_time(); ${tail} }
};
struct Slots { int count; };
constexpr int pdTRUE = 1;
int pdMS_TO_TICKS(int value) { return value; }
int xSemaphoreTake(void *handle, int) {
  auto &slots = *static_cast<Slots*>(handle);
  if (!slots.count) return 0;
  --slots.count; return pdTRUE;
}
void xSemaphoreGive(void *handle) { ++static_cast<Slots*>(handle)->count; }
#define ESP_LOGE(...) ((void)0)
struct BlockingFlush {
  void *flushSlots_;
  int flushQueueDepth_ = 2;
  bool endPresentTail(int = 0) { return true; }
  ${blockingWait}
};
bool canReuseAfterNextSync(bool dsi, int frontPorch, int elapsed, unsigned g_frameSeq = 1) {
  const bool GEA_EMBEDDED_DISPLAY_DSI = dsi;
  const int kWidth = 480, kHeight = 480, kPixelClockHz = 24000000;
  const struct { int hsyncPulseWidth, hsyncBackPorch, hsyncFrontPorch,
                     vsyncPulseWidth, vsyncBackPorch, vsyncFrontPorch; } d{2,40,40,4,8,frontPorch};
  const unsigned seqBefore = 1;
  const std::int64_t lastFrameEndUs = 100000, relinkedUs = lastFrameEndUs + elapsed;
  ${scanDeadline}
  return relinkedEarly;
}
int main() {
  // Same VSYNC interval, different buffer latch points. A submission
  // in the vertical front porch can miss DSI DMA's next buffer selection.
  assert(canReuseAfterNextSync(true, 200, 9000));
  assert(!canReuseAfterNextSync(true, 200, 12000));
  assert(canReuseAfterNextSync(false, 200, 12000));
  assert(!canReuseAfterNextSync(true, 200, 2000, 2));
  assert(!canReuseAfterNextSync(true, 8, 11000));
  Slots complete{2}; BlockingFlush all{&complete};
  assert(all.waitForFlushComplete() && complete.count == 2);
  Slots oneReserved{1}; BlockingFlush previous{&oneReserved};
  assert(previous.waitForFlushComplete(1) && oneReserved.count == 1);
  Slots partlyComplete{1}; BlockingFlush failed{&partlyComplete};
  assert(!failed.waitForFlushComplete() && partlyComplete.count == 1);
  Slots pending{0}; BlockingFlush failedReserved{&pending};
  assert(!failedReserved.waitForFlushComplete(1) && pending.count == 0);
  Scheduler input;
  queued = {{EventType::Touch, 1}, {EventType::Touch, 2}, {EventType::Touch, 3}, {EventType::Frame}};
  input.dispatchFrameTouches();
  assert(delivered.empty());
  input.vsyncDriven_ = true;
  input.dispatchFrameTouches();
  assert((delivered == std::vector<int>{1,2,3}));
  assert(queued.size() == 1 && queued.front().type == EventType::Frame && input.posts == 0);
  queued = {{EventType::Touch, 4}};
  input.dispatchFrameTouches();
  assert(delivered.back() == 4 && queued.size() == 1 && queued.front().id == 5 && input.posts == 0);
  Scheduler te;
  te.lastVsyncPostUs_ = 16667;
  te.complete(0,17000);
  assert(!te.posts);
  te.vsyncDriven_ = true;
#if GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
  te.complete(0,26168); // outside the longer scan-following window
#else
  te.complete(0,20000); // stale
#endif
  te.complete(16667,17000); // already used
  assert(!te.posts);
#if GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
  te.complete(0,23000);
  assert(te.posts == 1 && te.eventPending_);
#endif
  te.complete(0,17000);
  te.complete(0,17001);
  assert(te.posts == 1 && te.eventPending_);
  te.eventPending_ = false;
  te.accepting = false;
  te.lastVsyncPostUs_ = UINT32_MAX-200;
  te.complete(4294950000LL,4294967300LL);
  assert(te.posts == 2 && !te.eventPending_);
  Scheduler s;
#if GEA_EMBEDDED_FRAME_SCHEDULER_DROP_CATCHUP_FRAMES
  s.finish(0, 17000);
  assert(!s.catchUpRequest_ && delays.size() == 1 && delays.back() >= 1);
#else
  constexpr int burst = GEA_EMBEDDED_FRAME_SCHEDULER_MAX_CATCHUP_FRAMES_BEFORE_YIELD;
  static_assert(burst > 0, "default must bound catch-up to let the idle watchdog run");
  for (int i = 1; i <= burst * 3; ++i) {
    s.finish(0, 17000);
    assert(s.catchUpRequest_);
    assert(delays.size() == unsigned(i / burst));
    if (i % burst == 0) assert(delays.back() >= 2); // 1 can expire at a tick boundary.
  }
  // Slow frames must yield within one second even before the frame limit.
  Scheduler slowFrames;
  delays.clear();
  for (int i = 0; i < 10; ++i) slowFrames.finish(i * 100000LL, (i + 1) * 100000LL);
  assert(slowFrames.catchUpRequest_ && slowFrames.catchUpBurstFrames_ == 0);
  assert(delays.size() == 1 && delays.back() >= 2);
  delays.clear();
  // A frame that catches up resets the burst, not merely its next deadline.
  for (int i = 0; i < burst - 1; ++i) s.finish(0, 17000);
  s.finish(0, 1000);
  assert(!s.catchUpRequest_ && s.catchUpBurstFrames_ == 0);
  delays.clear();
  s.finish(0, 17000);
  assert(delays.empty());
  s.catchUpFrameDue_ = true;
  s.finish(0, 1000);
  assert(s.catchUpRequest_ && !s.catchUpFrameDue_);
  // TE must remain the sole frame producer: even overdue timers cannot catch up.
  s.vsyncDriven_ = true; s.catchUpFrameDue_ = true;
  s.finish(0, 17000);
  assert(!s.catchUpRequest_ && s.catchUpBurstFrames_ == 0);
  delays.clear();
  s.eventPending_ = true;
  s.finish(0, 17000);
  assert(delays.empty() && !s.catchUpRequest_);
#endif
  // Only a frame that is followed right away may leave the panel's bus held.
  Scheduler resting;
  idles = 0;
  resting.finish(0, 17000);
  assert(idles == !resting.catchUpRequest_);
  idles = 0;
  resting.finish(0, 1000);
  assert(idles == 1);
  // The end of a present is waited for once, by whoever comes next, and the bus
  // is given back only after the last strip has been sent.
  Flush sending;
  nowUs = 0; dmaDoneAt = 2700;
  assert(sending.endPresentTail() && qspi_panel::panel.closes == 0 && nowUs == 0);
  sending.presentTail_ = true;
  assert(sending.waitForFlushCompleteSpin() && qspi_panel::panel.closes == 1);
  assert(qspi_panel::panel.closedAt >= dmaDoneAt && !sending.presentTail_);
  assert(sending.endPresentTail() && qspi_panel::panel.closes == 1);
  Flush normal;
  nowUs = 0; dmaDoneAt = 2700; // two normal 64-row QSPI chunks
  assert(normal.finish() && normal.blockingCalls == 0 && normal.closes == 1);
  assert(nowUs >= dmaDoneAt);
  Flush slow;
  nowUs = 0; dmaDoneAt = 20000;
  assert(slow.finish() && slow.blockingCalls == 1 && slow.closes == 1);
  Flush stuck; stuck.fallbackResult = false;
  nowUs = 0; dmaDoneAt = 20000;
  assert(!stuck.finish() && stuck.blockingCalls == 1 && stuck.closes == 1);
  assert(nowUs < 10000); // bounded spin, then propagate failure
  Flush inactive; inactive.flushSlots_ = nullptr;
  assert(inactive.waitForFlushCompleteSpin() && inactive.blockingCalls == 0);
  // A prepared but unsubmitted slot must not be mistaken for outstanding DMA.
  reservedSlots = 1;
  Flush nextBand;
  nowUs = 0; dmaDoneAt = 2700;
  assert(nextBand.waitForFlushCompleteSpin(4000, 1) && nextBand.blockingCalls == 0);
  Flush delayedBand;
  nowUs = 0; dmaDoneAt = 20000;
  assert(delayedBand.waitForFlushCompleteSpin(4000, 1));
  assert(delayedBand.blockingCalls == 1 && delayedBand.lastReserved == 1);
  // The next region has painted its first strip meanwhile and holds a slot.
  Flush following;
  nowUs = 0; dmaDoneAt = 2700;
  following.presentTail_ = true;
  assert(following.endPresentTail(1) && following.blockingCalls == 0 && qspi_panel::panel.closes == 2);
  assert(qspi_panel::panel.closedAt >= dmaDoneAt);
}
`
const build = `${root}/test/.build`
mkdirSync(build, { recursive: true })
const source = `${build}/frame-cadence.cpp`
writeFileSync(source, fixture)
for (const [name, flags] of [
  ['default catch-up and DMA tail', []],
  ['coherent band scan catch-up', ['-DGEA_EMBEDDED_DISPLAY_COHERENT_BANDS=1']],
  ['board catch-up override', ['-DGEA_EMBEDDED_FRAME_SCHEDULER_MAX_CATCHUP_FRAMES_BEFORE_YIELD=60']],
  ['drop catch-up override', ['-DGEA_EMBEDDED_FRAME_SCHEDULER_DROP_CATCHUP_FRAMES=1']],
]) test(name, () => {
  const binary = `${build}/frame-cadence${exe}`
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-O2', ...flags, source, '-o', binary], { encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr || String(compile.error))
  const run = spawnSync(binary, [], { encoding: 'utf8' })
  assert.equal(run.status, 0, run.stderr || String(run.error))
})

// Prove the harness detects the actual prior regressions, not just valid output.
for (const [name, mutant] of [
  ['reuse during DSI front porch', fixture.replace('frameUs - porchUs - prefetchUs', 'frameUs - prefetchUs')],
  ['one-tick idle yield', fixture.replace('vTaskDelay(2);', 'vTaskDelay(1);')],
  ['short DMA tail spin', fixture.replace('waitForFlushCompleteSpin(4000);', 'waitForFlushCompleteSpin(2000);')],
]) test(`reject prior regression: ${name}`, () => {
  assert.notEqual(mutant, fixture)
  const source = `${build}/frame-cadence-mutant.cpp`, binary = `${build}/frame-cadence-mutant${exe}`
  writeFileSync(source, mutant)
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-O2', source, '-o', binary], { encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr)
  const run = spawnSync(binary, [], { encoding: 'utf8' })
  assert.notEqual(run.status, 0, `${name} should fail`)
  // libc spells the abort differently: macOS "Assertion failed: (expr)", glibc "Assertion `expr' failed."
  assert.match(run.stderr, /Assertion (?:failed|`.*' failed)/)
})

test('debug FPS caps timer, TE and input/catch-up admission and handles timestamp wrap', () => {
  const debugMethods = between(scheduler, '\tvoid setDebuggerFrameRate(int fps)', '\n#endif\nprivate:')
  const interval = between(scheduler, '\tint64_t frameIntervalUs() const', '\n\tstatic int64_t normalizeFrameIntervalUs')
  const admission = between(scheduler, '\t\tconst int64_t frameStartUs = esp_timer_get_time();', '\n#if GEA_EMBEDDED_COMPARISON_BENCHMARK')
  const timerGate = between(scheduler, '\tvoid queueFrameEvent()', '\n\t\ttimerTickCount_.fetch_add')
  const teGate = between(scheduler, '\tvoid notifyVsyncFromISR()', '\n\t\tif (eventPending_.load')
  const cpp = `
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <vector>
#define GEA_NATIVE_DEBUGGER 1
#define GEA_EMBEDDED_FRAME_SCHEDULER_USE_ESP_TIMER 0
${defaults}
std::vector<int> delays;
void gea_display_frame_idle() {}
void vTaskDelay(int ticks) { delays.push_back(ticks); }
uint32_t clockUs=0;
int64_t esp_timer_get_time() { return clockUs; }
struct DebugScheduler {
 std::atomic<int> debuggerFps_{0};
 std::atomic<int64_t> frameIntervalUs_{16667};
 std::atomic<uint32_t> nextDebuggerFrameUs_{0},lastVsyncPostUs_{0};
 std::atomic<bool> eventPending_{false},catchUpRequest_{false},catchUpFrameDue_{false},vsyncDriven_{false};
 int catchUpBurstFrames_=0,frames=0,timerPosts=0,tePosts=0;void *eventQueue_=this;
 int64_t catchUpBurstStartUs_=0;
 ${debugMethods}
 ${interval}
 void run() { ${admission}
 frames++; }
 ${timerGate}
 timerPosts++; }
 ${teGate}
 tePosts++; }
 void finish(int64_t frameStartUs,int64_t frameDoneUs) { ${catchup}
 }
};
int main(){
 DebugScheduler s;s.setDebuggerFrameRate(10);assert(s.frameIntervalUs()==100000);
 clockUs=1;s.run();assert(s.frames==1);
 clockUs=98000;s.queueFrameEvent();s.notifyVsyncFromISR();s.run();assert(s.frames==1&&s.timerPosts==0&&s.tePosts==0);
 clockUs=100001;s.queueFrameEvent();s.notifyVsyncFromISR();s.run();assert(s.frames==2&&s.timerPosts==1&&s.tePosts==1);
 s.catchUpFrameDue_=true;s.finish(0,200000);assert(!s.catchUpRequest_);
 s.setDebuggerFrameRate(30);assert(s.frameIntervalUs()==33334);
 clockUs=100002;s.run();assert(s.frames==3);clockUs=132335;s.run();assert(s.frames==3);clockUs=133335;s.run();assert(s.frames==4);
 s.frameIntervalUs_=200000;assert(s.frameIntervalUs()==200000);
 s.nextDebuggerFrameUs_=uint32_t(0xfffffff0u+33334u);assert(!s.debuggerFrameDue(uint32_t(0xfffffff0u+10000u)));assert(s.debuggerFrameDue(uint32_t(0xfffffff0u+33334u)));
 s.setDebuggerFrameRate(0);assert(s.debuggerFrameDue(1));s.frameIntervalUs_=16667;assert(s.frameIntervalUs()==16667);
}
`
  const source = `${build}/debug-frame-cadence.cpp`, binary = `${build}/debug-frame-cadence${exe}`
  writeFileSync(source, cpp)
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-O2', source, '-o', binary], { encoding:'utf8' })
  assert.equal(compile.status,0,compile.stderr)
  const run=spawnSync(binary,[],{encoding:'utf8'})
  assert.equal(run.status,0,run.stderr)
})

test('RGB joins preempt a busy compute task only while blocked and keep borrowed data alive', () => {
  const join = between(rgb, 'static void joinSubmittedRows()', 'extern "C" void gea_render_parallel_wait()')
  assert.equal(rgb.match(/\bjoinSubmittedRows\(\);/g)?.length, 2)
  const code = `
#include "render_worker_join.h"
#include <initializer_list>
#include <cassert>
using UBaseType_t = unsigned;
constexpr int configMAX_PRIORITIES = 25;
#define ESP_LOGW(...) ((void)0)
#define CONFIG_IDF_TARGET_ESP32P4 1
struct { std::atomic<bool> done{false}; unsigned priority = 5; int task = 1; } g_renderRowWorker;
unsigned priority = 5, switches = 0;
long long now = 0;
void vTaskPrioritySet(int, unsigned p) { priority = p; ++switches; }
long long esp_timer_get_time() {
  // The pending row can only run when it outranks the compute task.
  if (priority > 8 || now == 1000) g_renderRowWorker.done.store(true);
  assert(now < 16000);
  return ++now;
}
${join}
#define GEA_EMBEDDED_APP_USES_AUDIO 1
${join.replace('joinSubmittedRows', 'joinMediaRows')}
#undef GEA_EMBEDDED_APP_USES_AUDIO
#define GEA_EMBEDDED_RUNTIME_TASK_PRIORITY 3
${join.replace('joinSubmittedRows', 'joinCustomRows')}
int main() {
  for (auto wait : {joinMediaRows, joinCustomRows}) {
    wait();
    assert(g_renderRowWorker.done && now >= 1000 && switches == 0);
    g_renderRowWorker.done.store(false);
    now = 0;
  }
  joinSubmittedRows();
  assert(g_renderRowWorker.done && switches == 2 && priority == 5 && now < 1000);
  joinSubmittedRows();
  assert(switches == 2);
  g_renderRowWorker.done.store(false);
  now = 0;
  gea::platform::esp32::display::detail::joinRowWorker(
    g_renderRowWorker.done, 5u, 9u, [](unsigned) { assert(false); },
    [] { if (++now == 20) g_renderRowWorker.done.store(true); return now; },
    [](auto, bool) { assert(false); });
  assert(now < 100);
}`
  const binary = `${build}/frame-cadence${exe}`
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-O2', '-I', root, '-x', 'c++', '-', '-o', binary], { input: code, encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr)
  const run = spawnSync(binary, [], { encoding: 'utf8', timeout: 5000 })
  assert.equal(run.status, 0, run.stderr || String(run.error))
})

// Exercise the shared bare-metal scheduling code with a fake microsecond
// clock. Substitute only the architecture-specific stack switch and sleep.
test('cooperative workers respect frame deadlines, lock ownership and fair turns', () => {
  const threads = readFileSync(`${root}/../rp2350/shared/gea_cooperative_threads.cpp`, 'utf8').replace(/\r\n/g, '\n')
  for (const board of ['pimoroni/tufty-2350', 'waveshare/touch-amoled-2.41']) {
    assert.match(readFileSync(`${root}/../rp2350/${board}/CMakeLists.txt`, 'utf8'), /--cooperative-workers/)
  }
  assert.match(readFileSync(`${root}/../rp2350/shared/app.cpp`, 'utf8'), /gea_worker_tick = true;/)
  const code = `
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <vector>
${between(threads, 'struct Thread {', 'std::uint32_t readStackLimit()')}
volatile bool gea_worker_tick = false;
std::uint64_t clockUs = 0;
std::uint64_t time_us_64() { return clockUs; }
bool locked = false;
bool gea_worker_holds_mutex() { return locked; }
void sleep_us(std::uint64_t duration) { clockUs += duration; }
void switchTo(Thread &next) {
  gCurrent = &next;
  if (&next != &gMain) next.body();
}
${between(threads, 'bool ready(', '[[noreturn]] void threadEntry()')}
${between(threads, 'extern "C" void gea_worker_checkpoint()', 'namespace gea::host::cooperative {')}
${between(threads, 'void runThreadsUntil(', '}  // namespace gea::rp2350')}
int main() {
  Thread a, b;
  int visits = 0;
  a.body = [&] {
    assert(++visits == 1);
    assert(!gea_worker_tick);
    gea_worker_tick = true;
    clockUs = 1499;
    gea_worker_checkpoint();
    assert(gCurrent == &a);
    assert(!gea_worker_tick);
    gea_worker_tick = true;
    locked = true;
    ++clockUs;
    gea_worker_checkpoint();
    assert(gCurrent == &a);
    locked = false;
    gea_worker_checkpoint();
    assert(gCurrent == &gMain);
  };
  b.body = [&] {
    assert(++visits == 2);
    // A worker gets no more than one 4 ms slice before its peer.
    clockUs += 4000;
    gea_worker_checkpoint();
    assert(gCurrent == &gMain);
    b.waiting = true;
  };
  gThreads = {&a, &b};
  runThreadsUntil(1500);
  assert(visits == 1);
  a.waiting = true;
  std::uint32_t generation = 0;
  a.waitGeneration = &generation;
  b.waitGeneration = &generation;
  runThreadsUntil(16000);
  assert(visits == 2 && clockUs == 16000);
  ++generation;
  a.body = b.body = [&] { ++visits; assert(gea_worker_tick); gea_worker_checkpoint(); assert(gCurrent == &gMain); };
  runThreadsUntil(15999);
  assert(visits == 3);
}`
  const binary = `${build}/frame-cadence${exe}`
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-O2', '-x', 'c++', '-', '-o', binary], { input: code, encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr)
  const run = spawnSync(binary, [], { encoding: 'utf8', timeout: 5000 })
  assert.equal(run.status, 0, run.stderr || String(run.error))
})
