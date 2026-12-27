// The USB WIFI command calls the same synchronous reserve/apply pair as
// application startup. A second task must never drain or replace live slots.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'

const source = readFileSync(new URL('../display.cpp', import.meta.url), 'utf8')
const scheduler = readFileSync(new URL('../services/frame_scheduler.cpp', import.meta.url), 'utf8')
assert.match(scheduler, /if \(gea_display_begin_frame\) gea_display_begin_frame\(\);\s*gea::platform::display::Display::applyPendingInternalReserve\(\);/)
function method(signature) {
  const start = source.indexOf(signature)
  assert(start >= 0, signature)
  let depth = 0
  for (let i = source.indexOf('{', start); i < source.length; i++) {
    if (source[i] === '{') depth++
    if (source[i] === '}' && --depth === 0) return source.slice(start, i + 1)
  }
  assert.fail(signature)
}
const program = `
#include <atomic>
#include <cassert>
#include <thread>
#include <cstddef>
thread_local int current=1;
int xTaskGetCurrentTaskHandle(){return current;}
constexpr std::size_t kFlushBufferMaxBytes=65536, kFlushBufferMinBytes=1640;
constexpr std::size_t kNoFlushRequest=static_cast<std::size_t>(-1);
std::atomic<std::size_t> g_pendingFlushRequest{kNoFlushRequest};
std::size_t g_flushBudgetBytes=kFlushBufferMaxBytes;
bool g_flushBudgetDirty=false;
struct DisplayBackend {
  std::atomic<int> frameTask_{0};
  int configuredRequestFlushChunkRows_=0,configuredRequestFlushQueueDepth_=0;
  int requestedFlushChunkRows_=8,requestedFlushQueueDepth_=2;
  int resizes=0;
  static DisplayBackend& instance(){static DisplayBackend d;return d;}
  int flushBufferBytes(){assert(current==1);return 9840;}
  std::size_t unreservedFlushBudget(){return kFlushBufferMaxBytes;}
  void configureFlushPipeline(int,int){assert(current==1);++resizes;}
  struct Loans { template<class A,class B> void serve(A,B){assert(current==1);} } loans_;
  void *lendHere(std::size_t){return nullptr;}
  void takeBackHere(void*){}
  ${method('bool onFrameTask() const')}
  ${method('void noteFrameTask()')}
  ${method('void serveLoans()')}
  ${method('void reserveInternal(std::size_t bytes)')}
  ${source.includes('void consumeFlushRequest()') ? method('void consumeFlushRequest()') : ''}
  ${method('void applyReservation()')}
};
${method('void platform_display::Display::applyPendingInternalReserve()').replace('platform_display::Display::','')}
${method('void gea_display_begin_frame()')}
int main(){
  auto &d=DisplayBackend::instance();
  current=4; // Display::start runs during boot on the IDF main task.
  d.noteFrameTask();
  current=1; // Runtime::run is dispatched on a fresh task.
  std::thread usb([&]{
    current=2;
    d.reserveInternal(56*1024);
    applyPendingInternalReserve();
    assert(!d.onFrameTask());
  });
  usb.join();
  assert(!d.onFrameTask());
  gea_display_begin_frame();
  assert(d.resizes==0 && d.onFrameTask());
  applyPendingInternalReserve();
  assert(d.resizes==1 && g_flushBudgetBytes==1640);
  std::thread radio([&]{current=3;d.reserveInternal(0);});
  radio.join();
  assert(d.resizes==1);
  applyPendingInternalReserve();
  assert(d.resizes==2 && g_flushBudgetBytes==kFlushBufferMaxBytes);
  d.reserveInternal(56*1024);
  applyPendingInternalReserve();
  assert(d.resizes==3 && g_flushBudgetBytes==1640);
  applyPendingInternalReserve();
  assert(d.resizes==3);
}`
const dir = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build', import.meta.url))
mkdirSync(dir, { recursive: true })
const exe = join(dir, 'display-reservation-task' + (process.platform === 'win32' ? '.exe' : ''))
const build = spawnSync(process.env.CXX || 'c++', ['-x', 'c++', '-std=c++20', '-pthread', '-o', exe, '-'], { input: program, encoding: 'utf8' })
assert.equal(build.status, 0, build.stderr)
const test = spawnSync(exe, [], { encoding: 'utf8' })
assert.equal(test.status, 0, test.stderr)
console.log('PASS USB, radio and frame task display reservations')
