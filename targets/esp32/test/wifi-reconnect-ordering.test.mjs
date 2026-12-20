// Run the production station configure(), scan() and event handler against a
// mocked ESP-IDF whose events the test delivers in a chosen order. configure()
// and scan() queue requests on the event loop like the driver's own events;
// an event the driver raises while a handler runs is queued behind it, and
// one raised while the app task runs is handled at once, as the event task
// would. The mock follows the documented driver rules: esp_wifi_set_config()
// and esp_wifi_scan_start() return ESP_ERR_WIFI_STATE while the station is
// connecting, and a disconnect while associated raises ASSOC_LEAVE. Whether a
// disconnect during a connect attempt raises an event is not documented, so
// the cases run both ways. Every case counts esp_wifi_connect() calls.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdtempSync, readFileSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import test from 'node:test'

const repoRoot = fileURLToPath(new URL('../../..', import.meta.url))
const wifi = readFileSync(path.join(repoRoot, 'targets/esp32/connectivity/wifi.cpp'), 'utf8').replace(/\r\n/g, '\n')
function between(begin, end) {
  const start = wifi.indexOf(begin)
  assert.notEqual(start, -1, `missing production section: ${begin}`)
  const stop = wifi.indexOf(end, start)
  assert.notEqual(stop, -1, `missing end of production section: ${begin}`)
  return wifi.slice(start, stop)
}
const requests = between('// configure() and scan() hand their driver work', '\n} // namespace')
const configureAndScan = between('  void configure(const std::string &ssid,', '  bool scanning() const override')
const credentials = between('  static void copyWifiString(', '  static std::string stringOrEmpty')
const events = between('  void handleEvent(esp_event_base_t eventBase', '  void handleScanDone() {')
const scanDone = between('  void handleScanDone() {', '  bool initializeRadio() {')

const fixture = `
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>
#define override
using esp_err_t = int;
using esp_event_base_t = const char *;
using TickType_t = std::uint32_t;
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_EVENT_DEFINE_BASE(id) esp_event_base_t const id = #id
constexpr esp_err_t ESP_OK = 0, ESP_ERR_INVALID_ARG = 0x102, ESP_ERR_WIFI_NOT_CONNECT = 0x300f,
                    ESP_ERR_WIFI_STATE = 0x3007, ESP_ERR_WIFI_PASSWORD = 0x300a, ESP_ERR_WIFI_NVS = 0x300c;
const char *WIFI_EVENT = "WIFI_EVENT", *IP_EVENT = "IP_EVENT";
enum { WIFI_EVENT_STA_START, WIFI_EVENT_STA_CONNECTED, WIFI_EVENT_STA_DISCONNECTED, WIFI_EVENT_SCAN_DONE, IP_EVENT_STA_GOT_IP };
enum { WIFI_REASON_ASSOC_LEAVE = 8, WIFI_REASON_BEACON_TIMEOUT = 200, WIFI_REASON_NO_AP_FOUND = 201 };
enum { WIFI_IF_STA };
enum { WIFI_SCAN_TYPE_ACTIVE };
enum { WIFI_AUTH_OPEN };
struct wifi_config_t { struct { std::uint8_t ssid[32]; std::uint8_t password[64]; } sta; };
struct wifi_scan_config_t { int scan_type; struct { struct { int min, max; } active; } scan_time; };
struct wifi_event_sta_disconnected_t { std::uint8_t reason; };
struct wifi_ap_record_t { std::uint8_t ssid[33]; int rssi; int authmode; };
struct ip_event_got_ip_t { struct { std::uint32_t ip; } ip_info; };
#define IPSTR "%d"
#define IP2STR(a) static_cast<int>(*(a))
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
#define ESP_ERROR_CHECK_WITHOUT_ABORT(x) (x)
const char *esp_err_to_name(esp_err_t) { return "error"; }
void xEventGroupSetBits(void *, int) {}
namespace gea::framework::services { struct NetworkServices { static void startDeferredServers() {} }; }
constexpr const char *kTag = "wifi";
${requests}

// The mocked driver: what it holds, what it is doing, and the events it raised
// that the test has not delivered yet.
struct Event { esp_event_base_t base; int id; int reason; std::vector<std::uint8_t> data = {}; };
struct Driver {
  std::string configured;
  bool associated = false, connecting = false, scanning = false;
  int connects = 0, disconnects = 0, configs = 0, scans = 0;
  esp_err_t failConfig = ESP_OK;
  int failScans = 0;
  // Whether a disconnect during a connect attempt raises ASSOC_LEAVE.
  bool abortRaisesEvent = true;
  // The link drops while esp_wifi_set_config runs.
  bool loseDuringConfig = false;
  bool inHandler = false;
  std::deque<Event> queue;
} driver;
struct WifiStation;
WifiStation *station = nullptr;
void deliver(const Event &event);
// The driver raises an event: queued behind a running handler, or handled at
// once when the app task is running (the event task runs alongside it).
void raise(const Event &event) {
  if (driver.inHandler) driver.queue.push_back(event); else deliver(event);
}
esp_err_t esp_event_post(esp_event_base_t base, std::int32_t id, const void *data, std::size_t size, TickType_t) {
  const auto *bytes = static_cast<const std::uint8_t *>(data);
  driver.queue.push_back({base, static_cast<int>(id), 0, std::vector<std::uint8_t>(bytes, bytes + size)});
  return ESP_OK;
}

esp_err_t esp_wifi_connect() { ++driver.connects; driver.connecting = true; return ESP_OK; }
esp_err_t esp_wifi_disconnect() {
  ++driver.disconnects;
  const bool raises = driver.associated || (driver.connecting && driver.abortRaisesEvent);
  driver.associated = driver.connecting = false;
  if (raises) raise({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_ASSOC_LEAVE});
  return ESP_OK;
}
esp_err_t esp_wifi_set_config(int, wifi_config_t *config) {
  ++driver.configs;
  if (driver.loseDuringConfig) {
    driver.loseDuringConfig = false;
    raise({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_BEACON_TIMEOUT});
  }
  if (driver.connecting) return ESP_ERR_WIFI_STATE;
  // The driver's fields are fixed size: a full-length value has no terminator.
  const std::size_t password = strnlen(reinterpret_cast<const char *>(config->sta.password), sizeof(config->sta.password));
  if (password != 0 && password < 8) return ESP_ERR_WIFI_PASSWORD;
  if (driver.failConfig != ESP_OK) return driver.failConfig;
  const auto *ssid = reinterpret_cast<const char *>(config->sta.ssid);
  driver.configured.assign(ssid, strnlen(ssid, sizeof(config->sta.ssid)));
  return ESP_OK;
}
esp_err_t esp_wifi_start() { return ESP_OK; }
esp_err_t esp_wifi_scan_start(const wifi_scan_config_t *, bool) {
  ++driver.scans;
  if (driver.connecting) return ESP_ERR_WIFI_STATE;
  if (driver.failScans > 0) { --driver.failScans; return ESP_ERR_WIFI_STATE; }
  driver.scanning = true;
  return ESP_OK;
}
esp_err_t esp_wifi_sta_get_ap_info(wifi_ap_record_t *) { return driver.associated ? ESP_OK : ESP_ERR_WIFI_NOT_CONNECT; }
esp_err_t esp_wifi_scan_get_ap_num(std::uint16_t *found) { *found = 0; return ESP_OK; }
esp_err_t esp_wifi_scan_get_ap_records(std::uint16_t *, wifi_ap_record_t *) { return ESP_OK; }
esp_err_t esp_wifi_clear_ap_list() { return ESP_OK; }

struct WifiStation {
  static constexpr int kScanMax = 4;
  static constexpr int kConnectedBit = 1;
  bool apOwnsRadio_ = false, initialized_ = true, started_ = true, connected_ = false, enabled_ = true;
  bool apStopped = false;
  std::atomic<bool> scanning_{false}, connectAfterScan_{false}, scanPending_{false};
  std::atomic<bool> leaving_{false}, requestsReady_{true};
  std::atomic<int> debugState_{0}, debugLastError_{0};
  void *eventGroup_ = nullptr;
  int rssi_ = 0, scanCount_ = 0;
  char ssid_[33] = "", password_[65] = "", ip_[16] = "0.0.0.0";
  char scanSsids_[kScanMax][33]{};
  int scanRssi_[kScanMax]{}, scanSecured_[kScanMax]{};
  wifi_ap_record_t scanRecords_[kScanMax]{};
  void stopAccessPoint() { apStopped = true; }
  void ensureBringUp() { assert(false); }
${configureAndScan}
${credentials}
${events}
${scanDone}
};

void deliver(const Event &event) {
  wifi_event_sta_disconnected_t disconnected{static_cast<std::uint8_t>(event.reason)};
  ip_event_got_ip_t gotIp{{1}};
  std::vector<std::uint8_t> request = event.data;
  void *data = !request.empty() ? static_cast<void *>(request.data())
             : event.base != WIFI_EVENT && event.base != IP_EVENT ? nullptr
             : event.id == WIFI_EVENT_STA_DISCONNECTED ? static_cast<void *>(&disconnected)
             : event.id == IP_EVENT_STA_GOT_IP ? static_cast<void *>(&gotIp) : nullptr;
  const bool nested = driver.inHandler;
  driver.inHandler = true;
  station->handleEvent(event.base, event.id, data);
  driver.inHandler = nested;
}
void deliverQueued() {
  while (!driver.queue.empty()) {
    const Event event = driver.queue.front();
    driver.queue.pop_front();
    deliver(event);
  }
}
void associate() {
  driver.connecting = false;
  driver.associated = true;
  deliver({WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, 0});
  deliver({IP_EVENT, IP_EVENT_STA_GOT_IP, 0});
}
void lose(int reason) {
  driver.associated = driver.connecting = false;
  deliver({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, reason});
}
void scanDone() {
  driver.scanning = false;
  deliver({WIFI_EVENT, WIFI_EVENT_SCAN_DONE, 0});
}
WifiStation &freshStation() {
  delete station;
  driver = Driver{};
  station = new WifiStation();
  std::snprintf(station->ssid_, sizeof(station->ssid_), "home");
  std::snprintf(station->password_, sizeof(station->password_), "homepass");
  driver.configured = "home";
  return *station;
}
// A station on "home", as init() leaves it.
WifiStation &connectedHome() {
  auto &s = freshStation();
  associate();
  return s;
}

// Switching networks: the leave's ASSOC_LEAVE event starts no second connect,
// and a later real link loss still reconnects.
void switchNetwork() {
  auto &s = connectedHome();
  s.configure("office", "officepass");
  deliverQueued();
  assert(driver.configured == "office" && driver.connects == 1);
  associate();
  lose(WIFI_REASON_BEACON_TIMEOUT);
  assert(driver.connects == 2);
}

// A CONNECTED raised before the switch, handled before or after it, does not
// end the leave, so the leave's own event starts no second connect.
void staleConnected() {
  for (const bool afterRequest : {false, true}) {
    auto &s = freshStation();
    if (!afterRequest) {
      driver.associated = true;
      driver.queue.push_back({WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, 0});
    }
    s.configure("office", "officepass");
    if (afterRequest) {
      // The station associated while the request waited in the queue.
      driver.associated = true;
      driver.queue.push_back({WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, 0});
    }
    deliverQueued();
    assert(driver.configured == "office" && driver.connects == 1);
  }
}

// Switching while a reconnect attempt is in flight, whether or not the driver
// reports the interrupted attempt: one connect, and the AP's own ASSOC_LEAVE
// after the next association still reconnects.
void switchWhileReconnecting() {
  for (const bool abortRaises : {true, false}) {
    auto &s = connectedHome();
    driver.abortRaisesEvent = abortRaises;
    lose(WIFI_REASON_BEACON_TIMEOUT);
    assert(driver.connects == 1 && driver.connecting);
    s.configure("office", "officepass");
    deliverQueued();
    assert(driver.configured == "office" && driver.connects == 2);
    associate();
    lose(WIFI_REASON_ASSOC_LEAVE);
    assert(driver.connects == 3);
  }
}

// A link loss raised while the new config is being applied waits behind it,
// so no reconnect to the old network makes the driver reject the new config.
void lossDuringConfig() {
  auto &s = connectedHome();
  driver.loseDuringConfig = true;
  s.configure("office", "officepass");
  deliverQueued();
  assert(driver.configured == "office" && std::strcmp(s.ssid_, "office") == 0);
}

// A scan while reconnecting pauses the loop and resumes it once: after the
// scan, or at once when the driver still rejects the scan.
void scanWhileReconnecting() {
  for (const bool rejected : {false, true}) {
    for (const bool abortRaises : {true, false}) {
      auto &s = connectedHome();
      driver.abortRaisesEvent = abortRaises;
      lose(WIFI_REASON_BEACON_TIMEOUT);
      assert(driver.connects == 1 && driver.connecting);
      driver.failScans = rejected ? 1 : 0;
      s.scan();
      assert(s.scanning_ || s.scanPending_);
      deliverQueued();
      assert(driver.disconnects == 1);
      if (!rejected) {
        assert(driver.connects == 1 && s.scanning_);
        scanDone();
      }
      assert(driver.connects == 2 && !s.scanning_ && !s.scanPending_);
    }
  }
}

// An associated station waiting for its address is not dropped by a scan.
void scanBeforeAddress() {
  auto &s = freshStation();
  driver.associated = true;
  deliver({WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, 0});
  s.scan();
  deliverQueued();
  assert(driver.disconnects == 0 && s.scanning_);
  scanDone();
  assert(driver.connects == 0);
}

// A network picked during a scan connects when the scan ends: a connect would
// abort it.
void configureDuringScan() {
  auto &s = connectedHome();
  s.scan();
  deliverQueued();
  assert(s.scanning_);
  s.configure("office", "officepass");
  deliverQueued();
  assert(driver.configured == "office" && driver.connects == 0);
  scanDone();
  assert(driver.connects == 1);
}

// A scan requested before the station started runs at STA_START; one connect
// follows, after the scan or at once when the driver rejects it.
void startupScan() {
  for (const bool rejected : {false, true}) {
    auto &s = freshStation();
    s.scanPending_ = true;
    driver.failScans = rejected ? 1 : 0;
    deliver({WIFI_EVENT, WIFI_EVENT_STA_START, 0});
    assert(driver.scans == 1 && driver.disconnects == 0);
    if (!rejected) {
      assert(driver.connects == 0);
      scanDone();
    }
    assert(driver.connects == 1);
  }
}

// A config the driver rejected: the station goes back to the network the driver
// still holds, and retrying the same request applies it. A WEP-length key goes
// to the driver, which judges it.
void failedConfig() {
  auto &s = connectedHome();
  driver.failConfig = ESP_ERR_WIFI_NVS;
  s.configure("office", "officepass");
  deliverQueued();
  assert(driver.configured == "home" && driver.connects == 1);
  assert(s.debugLastError_ == ESP_ERR_WIFI_NVS && std::strcmp(s.ssid_, "home") == 0);
  associate();
  driver.failConfig = ESP_OK;
  s.configure("office", "officepass");
  deliverQueued();
  assert(driver.configs == 2 && driver.configured == "office" && driver.connects == 2);
  associate();
  s.configure("cafe", "abcde");
  deliverQueued();
  assert(driver.configs == 3 && driver.configured == "office" && driver.connects == 3);
  assert(s.debugLastError_ == ESP_ERR_WIFI_PASSWORD && std::strcmp(s.ssid_, "office") == 0);
}

// Credentials too long for the driver's buffers change nothing: the setup
// access point keeps running and the station keeps its network.
void oversizedCredentials() {
  auto &s = connectedHome();
  s.apOwnsRadio_ = true;
  s.configure(std::string(33, 'x'), "officepass");
  s.configure("office", std::string(65, 'p'));
  deliverQueued();
  assert(!s.apStopped && driver.disconnects == 0 && driver.configs == 0);
  assert(s.connected_ && std::strcmp(s.ssid_, "home") == 0);
  assert(s.debugLastError_ == ESP_ERR_INVALID_ARG);
}

int main() {
  switchNetwork();
  staleConnected();
  switchWhileReconnecting();
  lossDuringConfig();
  scanWhileReconnecting();
  scanBeforeAddress();
  configureDuringScan();
  startupScan();
  failedConfig();
  oversizedCredentials();
}
`

const build = mkdtempSync(path.join(tmpdir(), 'wifi-reconnect-'))
function compileAndRun(name, source) {
  const file = path.join(build, `${name}.cpp`)
  const binary = path.join(build, `${name}${process.platform === 'win32' ? '.exe' : ''}`)
  writeFileSync(file, source)
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-O1', '-g', '-fsanitize=address,undefined', file, '-o', binary], { encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr || String(compile.error))
  return spawnSync(binary, [], { encoding: 'utf8', timeout: 30000 })
}

test('station connects once, to the right network, in every event order', () => {
  const run = compileAndRun('wifi-reconnect', fixture)
  assert.equal(run.status, 0, run.stderr || String(run.error))
})

// Prove the harness detects each ordering bug from review.
for (const [name, from, to] of [
  ['delayed leave event reconnects', 'leaving_.exchange(false))\n        return;', 'false)\n        return;'],
  ['stale CONNECTED ends the leave', 'if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK)\n        leaving_ = false;', 'leaving_ = false;'],
  ['leave outlives the next association', 'if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK)\n        leaving_ = false;', '(void)ap;'],
  ['configure runs on the app task', '    post(kRequestConfigure, &request, sizeof(request));', '    applyConfigure(request);'],
  ['connect aborts a running scan', '    if (scanning_) {\n      connectAfterScan_ = true;\n      return;\n    }\n', ''],
  ['scan drops a station without an address', '    if (startScan() != ESP_ERR_WIFI_STATE', "    if (!connected_ && ssid_[0] != '\\0')\n      leave();\n    if (startScan() != ESP_ERR_WIFI_STATE"],
  ['rejected config left offline', '      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);\n    }\n    resumeConnection();', '      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);\n      return;\n    }\n    resumeConnection();'],
  ['rejected config cached', '    if (err == ESP_OK) {\n      storeCredentials(request.ssid, request.password);\n    } else {', '    storeCredentials(request.ssid, request.password);\n    if (err != ESP_OK) {'],
  ['oversized credentials stop the access point', 'if (ssid.size() > 32 || password.size() > 64) {', 'if (false) {'],
]) test(`reject regression: ${name}`, () => {
  const mutant = fixture.replace(from, to)
  assert.notEqual(mutant, fixture)
  const run = compileAndRun('wifi-reconnect-mutant', mutant)
  assert.notEqual(run.status, 0, `${name} should fail`)
  assert.match(run.stderr, /Assertion (?:failed|`.*' failed)/)
})
