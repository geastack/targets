// Exercise the production station initialization path with one failed IDF
// call at a time. Every failure must allow a clean manual retry.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'

const source = readFileSync(new URL('../connectivity/wifi.cpp', import.meta.url), 'utf8')
function method(signature) {
  const start = source.indexOf(signature)
  assert.ok(start >= 0)
  return source.slice(start, source.indexOf('\n  }', start) + 4)
}
const program = `
#include <atomic>
#include <cassert>
#include <cstdio>
using esp_err_t = int;
using esp_netif_config_t = int;
using wifi_config_t = int;
using EventBits_t = int;
enum { ESP_OK, ESP_ERR_NO_MEM, ESP_ERR_INVALID_STATE, WIFI_EVENT, IP_EVENT,
 ESP_EVENT_ANY_ID, IP_EVENT_STA_GOT_IP, WIFI_MODE_STA, WIFI_IF_STA,
 kConnectedBit=1, kFailBit=2 };
#define GEA_EMBEDDED_WIFI_SSID ""
#define GEA_EMBEDDED_WIFI_PASSWORD ""
#define ESP_LOGE(...)
#define ESP_ERROR_CHECK_WITHOUT_ABORT(call) (void)(call)
#define ESP_NETIF_DEFAULT_WIFI_STA() 0
#define esp_wifi_set_ps(...) 0
#define xEventGroupWaitBits(...) kConnectedBit
int failAt, step, owned;
int next() { return ++step == failAt ? ESP_ERR_NO_MEM : ESP_OK; }
void* acquire() { if (next()) return nullptr; ++owned; return &owned; }
void* xEventGroupCreate() { return acquire(); }
void vEventGroupDelete(void*) { --owned; }
int esp_netif_init() { return next(); }
int esp_event_loop_create_default() { return next() ? ESP_ERR_NO_MEM : ESP_ERR_INVALID_STATE; }
void* esp_netif_new(int*) { return acquire(); }
void esp_netif_destroy_default_wifi(void*) { --owned; }
int esp_netif_attach_wifi_station(void*) { return next(); }
int esp_wifi_set_default_wifi_sta_handlers() { return next(); }
void esp_wifi_deinit() { --owned; }
int esp_event_handler_instance_register(int,int,void(*)(),void*,void** out) {
  *out = acquire(); return *out ? ESP_OK : ESP_ERR_NO_MEM;
}
void esp_event_handler_instance_unregister(int,int,void*) { --owned; }
void setCredentials(int*,char*,char*) {}
int esp_wifi_set_mode(int) { return next(); }
int esp_wifi_set_config(int,int*) { return next(); }
int esp_wifi_start() { return next(); }
struct WifiStation {
  char ssid_[2]{}, password_[2]{};
  bool initialized_=false, started_=false, enabled_=true, scanPending_=false, connectAfterScan_=false;
  void *netif_=nullptr, *eventGroup_=nullptr, *evtAnyId_=nullptr, *evtGotIp_=nullptr;
  std::atomic<int> debugState_{0}, debugLastError_{ESP_ERR_NO_MEM};
  static void eventHandler() {}
  bool initializeRadio() { return initialized_ = acquire() != nullptr; }
  void resetConnection() {}
  int failedJoins=0;
  void failJoin(const char*) { assert(owned==0); ++failedJoins; }
  bool loadStoredNetwork() { return false; }
  ${method('bool init() override').replace(' override', '')}
  ${method('bool startupFailed(')}
  ${method('void clearStation()')}
};
int main() {
  for (int i=1; i<=12; ++i) {
    WifiStation station;
    step=0; failAt=i;
    assert(!station.init());
    assert(!station.enabled_ && !station.initialized_ && !station.started_ && owned==0);
    assert(station.failedJoins==1);
    step=0; failAt=0; station.enabled_=true;
    assert(station.init() && station.started_ && step==12);
    esp_wifi_deinit();
    station.clearStation();
    assert(owned==0);
  }
}`
const dir = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build', import.meta.url))
mkdirSync(dir, { recursive: true })
const exe = join(dir, 'wifi-station-init' + (process.platform === 'win32' ? '.exe' : ''))
const build = spawnSync(process.env.CXX || 'c++', ['-x', 'c++', '-std=c++20', '-o', exe, '-'], { input: program, encoding: 'utf8' })
assert.equal(build.status, 0, build.stderr)
const test = spawnSync(exe, [], { encoding: 'utf8' })
assert.equal(test.status, 0, test.stderr)
console.log('Wi-Fi station: 12 startup failures and retries passed')
