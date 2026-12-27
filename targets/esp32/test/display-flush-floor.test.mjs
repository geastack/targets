// Exercise the real resize path with the DMA budget observed while reconnecting
// Wi-Fi on a 410 px AMOLED. A failed upgrade must not discard the only slot.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'

const source = readFileSync(new URL('../display.cpp', import.meta.url), 'utf8')
const start = source.indexOf('    esp_err_t configureFlushPipeline(')
const end = source.indexOf('\n    }', start)
assert(start > 0 && end > start)
const program = `
#include <cassert>
#include <cstddef>
#define ESP_LOGE(...)
#define ESP_LOGW(...)
#define ESP_LOGI(...)
using esp_err_t = int;
constexpr int ESP_OK=0, ESP_ERR_NO_MEM=1, ESP_ERR_TIMEOUT=2;
constexpr int MALLOC_CAP_DMA=1, MALLOC_CAP_INTERNAL=2;
constexpr int kFlushChunkMin=2;
constexpr size_t kFlushBufferMinBytes=1640, kFlushDmaReserveBytes=24576;
struct Display {
  int flushChunkRows_=2, flushQueueDepth_=1, tears=0;
  int configuredRequestFlushChunkRows_=0, configuredRequestFlushQueueDepth_=0;
  bool flushBuffers_[1]={true}, flushSlots_=true, flushBuffersFromPool_=false;
  size_t g_flushBudgetBytes=65536, available=24160-1640;
  int normalizeFlushChunkRows(int n) { return n; }
  int normalizeFlushQueueDepth(int n) { return n; }
  int drains=0;
  bool waitForFlushIdle() { ++drains; return true; }
  int nextSmallerChunk(int n) { return n-2; }
  size_t heap_caps_get_free_size(int) { return available; }
  void teardownFlushPipeline() {
    ++tears;
    if (flushBuffers_[0]) available += flushChunkRows_*flushQueueDepth_*820;
    flushBuffers_[0]=flushSlots_=false;
  }
  int tryConfigureFlushPipelineCandidate(int rows, int depth, int, int) {
    size_t bytes=rows*depth*820;
    if (bytes>g_flushBudgetBytes || available<bytes+kFlushDmaReserveBytes) return ESP_ERR_NO_MEM;
    available-=bytes;
    flushBuffers_[0]=flushSlots_=true;
    flushChunkRows_=rows;
    flushQueueDepth_=depth;
    return ESP_OK;
  }
${source.slice(start,end+6)}
};
int main(){
  Display d;
  assert(d.configureFlushPipeline(8,2)==ESP_OK);
  assert(!d.drains && !d.tears && d.flushBuffers_[0] && d.flushSlots_);
  d.available=50000;
  d.g_flushBudgetBytes=kFlushBufferMinBytes;
  d.configuredRequestFlushChunkRows_=0;
  assert(d.configureFlushPipeline(8,2)==ESP_OK && !d.drains && !d.tears);
  d.g_flushBudgetBytes=65536;
  d.configuredRequestFlushChunkRows_=0;
  assert(d.configureFlushPipeline(8,2)==ESP_OK && d.drains==1 && d.tears==1);
  assert(d.flushChunkRows_==8 && d.flushQueueDepth_==2);
  d.g_flushBudgetBytes=kFlushBufferMinBytes;
  assert(d.configureFlushPipeline(8,2)==ESP_OK && d.tears==2);
  assert(d.flushChunkRows_==2 && d.flushQueueDepth_==1);
  Display empty;
  empty.flushSlots_=empty.flushBuffers_[0]=false;
  assert(empty.configureFlushPipeline(8,2)==ESP_ERR_NO_MEM);
}`
const dir = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build', import.meta.url))
mkdirSync(dir, { recursive: true })
const exe = join(dir, 'display-flush-floor' + (process.platform === 'win32' ? '.exe' : ''))
const build = spawnSync(process.env.CXX || 'c++', ['-x', 'c++', '-std=c++20', '-o', exe, '-'], { input: program, encoding: 'utf8' })
assert.equal(build.status, 0, build.stderr)
const test = spawnSync(exe, [], { encoding: 'utf8' })
assert.equal(test.status, 0, test.stderr)
console.log('PASS LCD staging under pressure, growth, shrink and cold allocation failure')
