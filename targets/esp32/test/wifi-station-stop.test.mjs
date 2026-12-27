// ESP-IDF delivers disconnect and stop asynchronously. Only the matching
// event makes the previous operation complete, even on a fast USB caller.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'

const source = readFileSync(new URL('../connectivity/wifi.cpp', import.meta.url), 'utf8')
const program = `
#include <cassert>
using esp_err_t = int;
enum { ESP_OK, ESP_ERR_WIFI_NOT_STARTED, kStoppedBit=4, kDisconnectedBit=8, pdFALSE=0 };
#define pdMS_TO_TICKS(n) (n)
#define ESP_ERROR_CHECK_WITHOUT_ABORT(call) (void)(call)
#define ESP_LOGE(...)
int pending, events, stopError, deinitError, missing;
bool released, cleared, hadAddress;
void xEventGroupClearBits(int, int bits) { events &= ~bits; }
int xEventGroupWaitBits(int, int bit, int, int, int timeout) {
  assert(timeout>0 && timeout<=2000 && (pending & bit));
  if (missing!=bit) events |= bit;
  return events;
}
int esp_wifi_disconnect() { pending |= kDisconnectedBit; return ESP_OK; }
int esp_wifi_stop() {
  if(hadAddress && missing!=kDisconnectedBit) assert(events & kDisconnectedBit);
  pending |= kStoppedBit;
  return stopError;
}
int esp_wifi_deinit() {
  assert(!stopError && (events & kStoppedBit));
  return deinitError;
}
namespace gea::platform::display::Display {
  void reserveInternal(int bytes) { assert(!bytes && cleared); released=true; }
}
struct Station {
  bool connected_=true, started_=true;
  int eventGroup_=1;
  void clearStation() { assert(!deinitError); cleared=true; }
  ${source.match(/  void stopStation\(\) \{[\s\S]*?\n  \}/)[0]}
};
int main(){
  for(int mode=0;mode<6;mode++) {
    Station station;
    events=kStoppedBit|kDisconnectedBit; // stale bits must not satisfy waits
    pending=0;
    released=cleared=false;
    hadAddress=station.connected_=mode!=1;
    missing=mode==2 ? kDisconnectedBit : mode==3 ? kStoppedBit : 0;
    stopError=mode==4 ? 9 : 0;
    deinitError=mode==5 ? 9 : 0;
    station.stopStation();
    assert(cleared==(mode<3) && released==cleared);
    assert(station.started_==(mode==4));
  }
}`
const dir = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build', import.meta.url))
mkdirSync(dir, { recursive: true })
const exe = join(dir, 'wifi-station-stop' + (process.platform === 'win32' ? '.exe' : ''))
const build = spawnSync(process.env.CXX || 'c++', ['-x', 'c++', '-std=c++20', '-o', exe, '-'], { input: program, encoding: 'utf8' })
assert.equal(build.status, 0, build.stderr)
const test = spawnSync(exe, [], { encoding: 'utf8' })
assert.equal(test.status, 0, test.stderr)
console.log('Wi-Fi station: 6 shutdown order and failure cases passed')
