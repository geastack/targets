// Run the production station configure(), scan() and event handler against a
// mocked ESP-IDF whose events the test delivers in a chosen order. configure()
// and scan() queue requests on the event loop like the driver's own events;
// an event the driver raises while a handler runs is queued behind it, and
// one raised while the app task runs is handled at once, as the event task
// would. The mock follows the documented driver rules: esp_wifi_set_config()
// and esp_wifi_scan_start() return ESP_ERR_WIFI_STATE while the station is
// connecting, and a disconnect while associated raises ASSOC_LEAVE. Whether a
// disconnect during a connect attempt raises an event is not documented, so
// the cases run both ways. Every case counts esp_wifi_connect() calls, and the
// public connected() and scanning() are sampled where a reader could look. No
// request may wait for room in the event queue, and the test fires the timers.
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
const enable = between('  void setEnabled(bool enabled) override {', '  // A network switch configure() queued')
const readers = between('  // A network switch configure() queued', '  std::string mac() override')
const configureAndScan = between('  void configure(const std::string &ssid,', '  int scanCount() const override')
const credentials = between('  static void copyWifiString(', '  static void eventHandler(')
const events = between('  void handleEvent(esp_event_base_t eventBase', '  void handleScanDone() {')
const scanDone = between('  void handleScanDone() {', '  bool initializeRadio() {')

const fixture = `
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <future>
#include <mutex>
#include <string>
#include <utility>
#include <vector>
#define override
using esp_err_t = int;
using esp_event_base_t = const char *;
using TickType_t = std::uint32_t;
using esp_event_handler_instance_t = void *;
constexpr std::int32_t ESP_EVENT_ANY_ID = -1;
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_EVENT_DEFINE_BASE(id) esp_event_base_t const id = #id
constexpr esp_err_t ESP_OK = 0, ESP_ERR_INVALID_ARG = 0x102, ESP_ERR_INVALID_STATE = 0x103, ESP_ERR_TIMEOUT = 0x107, ESP_ERR_WIFI_NOT_CONNECT = 0x300f,
                    ESP_ERR_WIFI_STATE = 0x3006, ESP_ERR_WIFI_CONN = 0x3007, ESP_ERR_WIFI_NVS = 0x3008, ESP_ERR_WIFI_PASSWORD = 0x300b;
const char *WIFI_EVENT = "WIFI_EVENT", *IP_EVENT = "IP_EVENT";
enum { WIFI_EVENT_STA_START, WIFI_EVENT_STA_CONNECTED, WIFI_EVENT_STA_DISCONNECTED, WIFI_EVENT_SCAN_DONE, IP_EVENT_STA_GOT_IP };
enum { WIFI_REASON_ASSOC_LEAVE = 8, WIFI_REASON_BEACON_TIMEOUT = 200, WIFI_REASON_NO_AP_FOUND = 201 };
enum { WIFI_IF_STA };
enum { WIFI_SCAN_TYPE_ACTIVE };
enum { WIFI_AUTH_OPEN };
struct wifi_config_t { struct { std::uint8_t ssid[32]; std::uint8_t password[64]; } sta; };
struct wifi_scan_config_t { int scan_type; struct { struct { int min, max; } active; } scan_time; };
struct wifi_event_sta_disconnected_t { std::uint8_t ssid[32]; std::uint8_t ssid_len; std::uint8_t reason; };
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
namespace gea::platform::display { struct Display { static void reserveInternal(int) {} }; }
void vEventGroupDelete(void *) {}
void esp_netif_destroy_default_wifi(void *) {}
constexpr const char *kTag = "wifi";
${requests}

// The mocked driver: what it holds, what it is doing, and the events it raised
// that the test has not delivered yet.
// A disconnect names the network it ends.
struct Event { esp_event_base_t base; int id; int reason; std::string ssid = {}; std::vector<std::uint8_t> data = {}; };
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
  // Refuse the next N esp_event_post calls, as a full event queue does.
  int failPosts = 0;
  // Attempts started. The next N connects return ESP_OK and start none, as a
  // C6 that has not handled the last disconnect does.
  int attempts = 0, stalledConnects = 0;
  // esp_hosted reports a connect refused during an attempt as ESP_OK.
  bool refusalReadsOk = false;
  // The app requests this network while esp_wifi_set_config runs.
  std::string configureDuringConfig;
  bool requestsRegistered = true;
  // scanning() as a reader saw it whenever the driver started a scan or left.
  std::vector<bool> busy;
  bool inHandler = false;
  std::deque<Event> queue;
} driver;
struct WifiStation;
WifiStation *station = nullptr;
bool stationScanning();
void appConfigure(const std::string &network);
void deliver(const Event &event);
// The driver raises an event: queued behind a running handler, or handled at
// once when the app task is running (the event task runs alongside it).
void raise(const Event &event) {
  if (driver.inHandler) driver.queue.push_back(event); else deliver(event);
}
// Runs once, right after the next post is queued: the event task and the app
// can both run before the poster does.
std::function<void()> afterPost;
esp_err_t esp_event_post(esp_event_base_t base, std::int32_t id, const void *data, std::size_t size, TickType_t wait) {
  assert(wait == 0);
  if (driver.failPosts > 0) { --driver.failPosts; return ESP_ERR_TIMEOUT; }
  const auto *bytes = static_cast<const std::uint8_t *>(data);
  driver.queue.push_back({base, static_cast<int>(id), 0, {}, std::vector<std::uint8_t>(bytes, bytes + size)});
  if (afterPost) std::exchange(afterPost, nullptr)();
  return ESP_OK;
}

// One-shot timers. As in ESP-IDF, an armed timer refuses a second start, and
// one that fires is disarmed before its callback runs.
struct FakeTimer { void (*callback)(void *); void *arg; bool armed = false; };
using esp_timer_handle_t = FakeTimer *;
enum { ESP_TIMER_TASK };
struct esp_timer_create_args_t { void (*callback)(void *); void *arg; int dispatch_method; const char *name; bool skip_unhandled_events; };
std::deque<FakeTimer> timers;
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer) {
  timers.push_back({args->callback, args->arg});
  *timer = &timers.back();
  return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, std::uint64_t) {
  if (timer->armed) return ESP_ERR_INVALID_STATE;
  timer->armed = true;
  return ESP_OK;
}
esp_err_t esp_timer_stop(esp_timer_handle_t timer) {
  if (!timer->armed) return ESP_ERR_INVALID_STATE;
  timer->armed = false;
  return ESP_OK;
}
bool esp_timer_is_active(esp_timer_handle_t timer) { return timer->armed; }
void fire(esp_timer_handle_t timer) {
  assert(timer->armed);
  timer->armed = false;
  timer->callback(timer->arg);
}

// An atomic whose reader can be interrupted: betweenLoads runs once, right
// after the next load, so a second load sees what happened in between.
std::function<void()> betweenLoads;
template <typename T> struct InterruptibleAtomic : std::atomic<T> {
  using std::atomic<T>::atomic;
  using std::atomic<T>::operator=;
  operator T() const {
    const T value = this->load();
    if (betweenLoads) std::exchange(betweenLoads, nullptr)();
    return value;
  }
};

// Counts every call. The driver refuses a connect while an attempt is in
// flight.
esp_err_t esp_wifi_connect() {
  ++driver.connects;
  if (driver.connecting) return driver.refusalReadsOk ? ESP_OK : ESP_ERR_WIFI_CONN;
  if (driver.stalledConnects > 0) { --driver.stalledConnects; return ESP_OK; }
  ++driver.attempts;
  driver.connecting = true;
  return ESP_OK;
}
esp_err_t esp_wifi_disconnect() {
  ++driver.disconnects;
  driver.busy.push_back(stationScanning());
  const bool raises = driver.associated || (driver.connecting && driver.abortRaisesEvent);
  driver.associated = driver.connecting = false;
  if (raises) raise({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_ASSOC_LEAVE, driver.configured});
  return ESP_OK;
}
esp_err_t esp_wifi_set_config(int, wifi_config_t *config) {
  ++driver.configs;
  if (driver.loseDuringConfig) {
    driver.loseDuringConfig = false;
    raise({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_BEACON_TIMEOUT, driver.configured});
  }
  if (!driver.configureDuringConfig.empty()) {
    const std::string network = driver.configureDuringConfig;
    driver.configureDuringConfig.clear();
    appConfigure(network);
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
// Requests must be stopped before the driver goes.
esp_err_t esp_wifi_stop() { assert(!driver.requestsRegistered); return ESP_OK; }
esp_err_t esp_wifi_deinit() { assert(!driver.requestsRegistered); return ESP_OK; }
esp_err_t esp_wifi_scan_stop() { driver.scanning = false; return ESP_OK; }
// Queued posts stay in the event loop and reach whichever handler is registered
// when they are delivered.
esp_err_t esp_event_handler_instance_unregister(esp_event_base_t base, std::int32_t, esp_event_handler_instance_t) {
  if (base != GEA_WIFI_STATION_REQUEST) return ESP_OK;
  driver.requestsRegistered = false;
  return ESP_OK;
}
esp_err_t esp_wifi_scan_start(const wifi_scan_config_t *, bool) {
  ++driver.scans;
  driver.busy.push_back(stationScanning());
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
  bool apOwnsRadio_ = false, initialized_ = true, started_ = true, enabled_ = true;
  bool apStopped = false;
  std::atomic<bool> connected_{false}, connectAfterScan_{false};
  InterruptibleAtomic<ScanState> scanState_{ScanState::idle};
  std::atomic<int> attemptChecks_{0};
  std::atomic<std::uint32_t> refusedRequests_{0};
  esp_timer_handle_t attemptTimer_ = nullptr, requestTimer_ = nullptr;
  std::atomic<bool> attemptLive_{false}, associated_{false}, requestsReady_{true};
  std::atomic<int> debugState_{0}, debugLastError_{0};
  std::atomic<bool> switchQueued_{false};
  std::mutex credentialsMutex_;
  ConfigureRequest requestedNetwork_{};
  void *eventGroup_ = nullptr;
  int rssi_ = 0, scanCount_ = 0;
  char ssid_[33] = "", password_[65] = "", ip_[16] = "0.0.0.0";
  char scanSsids_[kScanMax][33]{};
  int scanRssi_[kScanMax]{}, scanSecured_[kScanMax]{};
  wifi_ap_record_t scanRecords_[kScanMax]{};
  void *apNetif_ = nullptr, *netif_ = nullptr;
  esp_event_handler_instance_t evtAnyId_ = nullptr, evtGotIp_ = nullptr, evtRequest_ = &driver;
  int bringUps = 0;
  void stopAccessPoint() { apStopped = true; }
  void ensureBringUp() { ++bringUps; }
${enable}
${readers}
${configureAndScan}
${credentials}
${events}
${scanDone}
};

bool stationScanning() { return station && station->scanning(); }
void appConfigure(const std::string &network) { station->configure(network, network + "pass"); }

void deliver(const Event &event) {
  if (event.base == GEA_WIFI_STATION_REQUEST && !driver.requestsRegistered) return;
  wifi_event_sta_disconnected_t disconnected{};
  std::memcpy(disconnected.ssid, event.ssid.data(), event.ssid.size());
  disconnected.ssid_len = static_cast<std::uint8_t>(event.ssid.size());
  disconnected.reason = static_cast<std::uint8_t>(event.reason);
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
void deliverNext() {
  const Event event = driver.queue.front();
  driver.queue.pop_front();
  deliver(event);
}
void deliverQueued() {
  while (!driver.queue.empty()) deliverNext();
}
void associate() {
  driver.connecting = false;
  driver.associated = true;
  deliver({WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, 0});
  deliver({IP_EVENT, IP_EVENT_STA_GOT_IP, 0});
}
void lose(int reason) {
  driver.associated = driver.connecting = false;
  deliver({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, reason, driver.configured});
}
void scanDone() {
  driver.scanning = false;
  deliver({WIFI_EVENT, WIFI_EVENT_SCAN_DONE, 0});
}
WifiStation &freshStation() {
  delete station;
  driver = Driver{};
  timers.clear();
  station = new WifiStation();
  assert(station->createStationTimers() == ESP_OK);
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
// so no reconnect to the old network makes the driver reject the new config,
// and it starts no second connect.
void lossDuringConfig() {
  auto &s = connectedHome();
  driver.loseDuringConfig = true;
  s.configure("office", "officepass");
  deliverQueued();
  assert(driver.configured == "office" && std::strcmp(s.ssid_, "office") == 0);
  assert(driver.connects == 1);
  associate();
  lose(WIFI_REASON_BEACON_TIMEOUT);
  assert(driver.connects == 2);
}

// Two switches requested before either is applied take one queue slot, so
// the app cannot fill the queue the driver posts its events to: one connect,
// to the last network, whether or not the driver reports the aborted attempt.
void queuedSwitches() {
  for (const bool abortRaises : {true, false}) {
    auto &s = connectedHome();
    driver.abortRaisesEvent = abortRaises;
    s.configure("office", "officepass");
    s.configure("cafe", "cafepass");
    assert(driver.queue.size() == 1);
    deliverQueued();
    assert(driver.configured == "cafe" && driver.connects == 1);
    associate();
    assert(s.connected());
    lose(WIFI_REASON_BEACON_TIMEOUT);
    assert(driver.connects == 2);
  }
}

// A switch requested while the event task applies the previous one queues
// again and applies after it: one connect, to the newest network.
void switchDuringApply() {
  auto &s = connectedHome();
  driver.configureDuringConfig = "cafe";
  s.configure("office", "officepass");
  deliverQueued();
  assert(driver.configured == "cafe" && std::strcmp(s.ssid_, "cafe") == 0);
  assert(driver.connects == 1 && !s.connected());
  associate();
  assert(s.connected());
  lose(WIFI_REASON_BEACON_TIMEOUT);
  assert(driver.connects == 2);
}

// esp_wifi_remote can deliver events after the connect that follows a leave.
// On a switch, the left network's leave, beacon loss and address start no
// connect and report no connection, and its leave arriving after the new
// association leaves that association alone. On a rejected config that
// rejoins the same network, its late leave reads as the attempt's failure and
// costs one connect call, which the driver refuses while the attempt is in
// flight. The attempt stays live, so its own failure still reconnects.
void lateEventsAfterRejoin() {
  for (const bool rejected : {false, true}) {
    auto &s = connectedHome();
    driver.failConfig = rejected ? ESP_ERR_WIFI_NVS : ESP_OK;
    s.configure("office", "officepass");
    deliverNext();
    assert(driver.queue.size() == 2 && driver.queue.front().base == WIFI_EVENT &&
           driver.queue.front().ssid == "home");
    const Event leaveEvent = driver.queue.front();
    driver.queue.pop_front();
    driver.queue.push_back(leaveEvent);
    if (!rejected) {
      driver.queue.push_back({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_BEACON_TIMEOUT, "home"});
      driver.queue.push_back({IP_EVENT, IP_EVENT_STA_GOT_IP, 0});
    }
    while (!driver.queue.empty()) {
      deliverNext();
      assert(!s.connected());
    }
    assert(driver.connects == (rejected ? 2 : 1));
    driver.failConfig = ESP_OK;
    if (rejected) {
      lose(WIFI_REASON_NO_AP_FOUND);
      assert(driver.connects == 3);
    }
    const int connects = driver.connects;
    associate();
    assert(s.connected());
    if (!rejected) {
      deliver(leaveEvent);
      assert(s.connected());
    }
    lose(WIFI_REASON_BEACON_TIMEOUT);
    assert(driver.connects == connects + 1);
  }
}

// Turning WiFi off stops requests before the driver goes. A switch still
// queued stays queued for the next bring-up; a configure() while off replaces
// it and brings WiFi up with its network. The request queued before WiFi went
// off, delivered during or after the bring-up, neither replaces that network
// nor applies the switch twice.
void disableWithQueuedSwitch() {
  for (const bool configureWhileOff : {false, true})
    for (const bool duringBringUp : {false, true}) {
      auto &s = connectedHome();
      s.configure("office", "officepass");
      s.setEnabled(false);
      assert(driver.queue.size() == 1 && !s.connected() && driver.connects == 0);
      assert(s.switchQueued_ && std::strcmp(s.requestedNetwork_.ssid, "office") == 0);
      if (configureWhileOff) {
        s.configure("cafe", "cafepass");
        assert(driver.queue.size() == 1 && s.bringUps == 1);
        assert(!s.switchQueued_ && std::strcmp(s.ssid_, "cafe") == 0);
      }
      // As init() does: register, start the station, take requests, and queue
      // a switch still pending.
      s.enabled_ = s.initialized_ = true;
      driver.requestsRegistered = true;
      if (duringBringUp) {
        // init() holds the lock while the driver starts, and the driver may
        // wait for the event task.
        std::lock_guard<std::mutex> starting(s.credentialsMutex_);
        auto delivered = std::async(std::launch::async, deliverNext);
        assert(delivered.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
      }
      assert(driver.configs == 0 && driver.connects == 0);
      driver.configured = s.ssid_;
      s.started_ = true;
      s.requestsReady_ = true;
      if (s.switchQueued_) s.queueRequest(kRequestConfigure);
      deliver({WIFI_EVENT, WIFI_EVENT_STA_START, 0});
      deliverQueued();
      const std::string network = configureWhileOff ? "cafe" : "office";
      assert(driver.configured == network && s.ssid_ == network);
      assert(driver.connects == (configureWhileOff ? 1 : 2));
      associate();
      assert(s.connected());
    }
}

// An empty SSID leaves the network, or ends the attempt to join it, and nothing
// reconnects until the next configure().
void clearedNetwork() {
  for (const bool reconnecting : {false, true}) {
    auto &s = connectedHome();
    if (reconnecting) lose(WIFI_REASON_BEACON_TIMEOUT);
    const int connects = driver.connects;
    s.configure("", "");
    deliverQueued();
    assert(!driver.associated && !driver.connecting && driver.connects == connects);
    assert(!s.connected() && s.ssid().empty());
    s.configure("office", "officepass");
    deliverQueued();
    associate();
    assert(s.connected() && driver.configured == "office" && driver.connects == connects + 1);
  }
}

// A switch that starts the radio: STA_START, before or after the queued
// connect, starts no second attempt.
void startDuringSwitch() {
  for (const bool startFirst : {true, false}) {
    auto &s = freshStation();
    s.started_ = false;
    s.configure("office", "officepass");
    if (startFirst) driver.queue.push_back({WIFI_EVENT, WIFI_EVENT_STA_START, 0});
    deliverQueued();
    if (!startFirst) deliver({WIFI_EVENT, WIFI_EVENT_STA_START, 0});
    assert(driver.configured == "office" && driver.connects == 1);
    associate();
    lose(WIFI_REASON_BEACON_TIMEOUT);
    assert(driver.connects == 2);
  }
}

// A link loss and an address of the old network, raised before the switch was
// applied, start no connect and report no connection.
void staleEventsBehindSwitch() {
  for (const bool linkDropped : {true, false}) {
    auto &s = connectedHome();
    s.configure("office", "officepass");
    if (linkDropped) driver.associated = false;
    driver.queue.push_back({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_BEACON_TIMEOUT, "home"});
    driver.queue.push_back({IP_EVENT, IP_EVENT_STA_GOT_IP, 0});
    while (!driver.queue.empty()) {
      deliverNext();
      assert(!s.connected());
    }
    assert(driver.configured == "office" && driver.connects == 1);
    associate();
    assert(s.connected());
    lose(WIFI_REASON_BEACON_TIMEOUT);
    assert(driver.connects == 2);
  }
}

// A switch reads as not connected from configure() on, so an immediate wait
// does not return on the previous network. The same network is a no-op. A
// config the driver rejects settles on the network it holds, and a retry
// applies.
void switchVisibility() {
  auto &s = connectedHome();
  s.configure("home", "homepass");
  assert(s.connected() && driver.queue.empty() && driver.disconnects == 0);

  driver.failConfig = ESP_ERR_WIFI_NVS;
  s.configure("office", "officepass");
  assert(!s.connected());
  deliverQueued();
  assert(!s.connected() && driver.connects == 1 && s.debugLastError_ == ESP_ERR_WIFI_NVS);
  associate();
  assert(s.connected() && s.ssid() == "home");

  driver.failConfig = ESP_OK;
  s.configure("office", "officepass");
  assert(!s.connected());
  deliverQueued();
  assert(!s.connected() && driver.connects == 2);
  associate();
  assert(s.connected() && s.ssid() == "office");
}

// A full event queue refuses a request without holding up the app. The switch
// or scan reads as pending until the timer has queued it, however often it is
// refused, and then runs once, for the newest network.
void refusedRequests() {
  for (const int refusals : {1, 3}) {
    auto &s = connectedHome();
    driver.failPosts = refusals;
    s.configure("office", "officepass");
    s.configure("cafe", "cafepass");
    assert(!s.connected() && driver.queue.empty() && driver.disconnects == 0);
    for (int i = 0; i < refusals; i++) fire(s.requestTimer_);
    assert(driver.queue.size() == 1 && !s.requestTimer_->armed);
    deliverQueued();
    assert(driver.configured == "cafe" && driver.configs == 1 && driver.connects == 1);
    associate();
    assert(s.connected());

    driver.failPosts = refusals;
    s.scan();
    s.scan();
    assert(s.scanning() && driver.queue.empty());
    for (int i = 0; i < refusals; i++) fire(s.requestTimer_);
    assert(s.scanning() && driver.queue.size() == 1 && !s.requestTimer_->armed);
    deliverQueued();
    assert(driver.scanning && driver.scans == 1);
    scanDone();
    assert(!s.scanning());
  }
}

// The queued retry runs, and a newer switch is refused, before the timer's
// callback goes on: the newer one stays pending and applies.
void refusedDuringRetry() {
  auto &s = connectedHome();
  driver.failPosts = 1;
  s.configure("office", "officepass");
  afterPost = [&] {
    deliverQueued();
    driver.failPosts = 1;
    s.configure("cafe", "cafepass");
  };
  fire(s.requestTimer_);
  assert(driver.configured == "office");
  fire(s.requestTimer_);
  deliverQueued();
  assert(driver.configured == "cafe");
  associate();
  assert(s.connected());
}

// Turning WiFi off drops a refused scan and keeps a refused switch for the next
// bring-up, with no timer left running.
void disableWithRefusedRequests() {
  auto &s = connectedHome();
  lose(WIFI_REASON_BEACON_TIMEOUT);
  driver.failPosts = 2;
  s.configure("office", "officepass");
  s.scan();
  assert(s.requestTimer_->armed && s.attemptTimer_->armed);
  s.setEnabled(false);
  assert(!s.requestTimer_->armed && !s.attemptTimer_->armed && s.refusedRequests_ == 0);
  assert(s.switchQueued_ && !s.scanning() && driver.queue.empty());
}

// The connect after a leave, refused by a full queue, is queued again behind
// the leave's events: one connect.
void rejoinNotQueued() {
  auto &s = connectedHome();
  s.configure("office", "officepass");
  driver.failPosts = 1;
  deliverNext();
  deliverQueued();
  assert(driver.configured == "office" && driver.connects == 0);
  fire(s.requestTimer_);
  deliverQueued();
  assert(driver.connects == 1);
  associate();
  assert(s.connected());
}

// A connect that returns ESP_OK and starts nothing raises no event. The attempt
// timer connects again, also when its own request is refused once.
void stalledAttempt() {
  for (const bool refused : {false, true}) {
    auto &s = connectedHome();
    driver.stalledConnects = 1;
    s.configure("office", "officepass");
    deliverQueued();
    assert(driver.connects == 1 && driver.attempts == 0 && !driver.connecting && driver.queue.empty());
    driver.failPosts = refused ? 1 : 0;
    fire(s.attemptTimer_);
    if (refused) fire(s.requestTimer_);
    deliverQueued();
    assert(driver.connects == 2 && driver.attempts == 1 && driver.disconnects == 1);
    associate();
    assert(s.connected() && s.ssid() == "office");
    fire(s.attemptTimer_);
    deliverQueued();
    assert(s.connected() && driver.connects == 2 && !s.attemptTimer_->armed);
  }
}

// The retries stop after kMaxAttemptChecks. An attempt that ended with an event
// and a new configure() each start the count again.
void stalledAttemptIsBounded() {
  auto &s = connectedHome();
  const auto exhaust = [&](int connects) {
    assert(driver.connects == connects);
    for (int i = 0; i <= kMaxAttemptChecks; i++) {
      fire(s.attemptTimer_);
      deliverQueued();
    }
    assert(driver.connects == connects + kMaxAttemptChecks && !s.attemptTimer_->armed);
  };
  driver.stalledConnects = 1000;
  s.configure("office", "officepass");
  deliverQueued();
  exhaust(1);
  lose(WIFI_REASON_NO_AP_FOUND);
  exhaust(kMaxAttemptChecks + 2);
  s.configure("office", "officepass");
  deliverQueued();
  exhaust(2 * kMaxAttemptChecks + 3);
}

// A healthy attempt that takes long is left alone: however often its timer
// fires, no second attempt starts and nothing disconnects it. Its own failure
// still reconnects once.
void slowAttempt() {
  for (const bool refusalReadsOk : {false, true})
    for (const bool fails : {false, true}) {
      auto &s = connectedHome();
      driver.refusalReadsOk = refusalReadsOk;
      s.configure("office", "officepass");
      deliverQueued();
      for (int i = 0; i <= kMaxAttemptChecks; i++) {
        fire(s.attemptTimer_);
        deliverQueued();
        assert(driver.connecting && driver.attempts == 1 && driver.disconnects == 1);
      }
      if (fails) {
        lose(WIFI_REASON_NO_AP_FOUND);
        assert(driver.attempts == 2);
      }
      associate();
      assert(s.connected() && driver.attempts == (fails ? 2 : 1));
    }
}

// The timer fired just before the attempt ended, and its check, queued or
// refused at first, arrives after the next attempt started: it makes no connect
// and does not count against that attempt.
void checkFromEndedAttempt() {
  for (const bool refused : {false, true}) {
    auto &s = connectedHome();
    s.configure("office", "officepass");
    deliverQueued();
    driver.failPosts = refused ? 1 : 0;
    fire(s.attemptTimer_);
    lose(WIFI_REASON_NO_AP_FOUND);
    assert(driver.connects == 2);
    if (refused) fire(s.requestTimer_);
    assert(driver.queue.size() == 1);
    deliverQueued();
    assert(driver.connects == 2 && s.attemptChecks_ == 0 && s.attemptTimer_->armed);
  }
}

// The station associated, and its CONNECTED waits behind the check: no connect.
void checkBeforeConnected() {
  auto &s = connectedHome();
  s.configure("office", "officepass");
  deliverQueued();
  driver.connecting = false;
  driver.associated = true;
  fire(s.attemptTimer_);
  driver.queue.push_back({WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, 0});
  driver.queue.push_back({IP_EVENT, IP_EVENT_STA_GOT_IP, 0});
  deliverQueued();
  assert(s.connected() && driver.connects == 1);
}

// A scan can run while an attempt is stalled. The check waits for it, since a
// connect would abort it.
void stalledAttemptDuringScan() {
  auto &s = connectedHome();
  driver.stalledConnects = 1;
  s.configure("office", "officepass");
  deliverQueued();
  s.scan();
  deliverQueued();
  assert(driver.scanning);
  fire(s.attemptTimer_);
  deliverQueued();
  assert(driver.connects == 1);
  scanDone();
  assert(driver.connects == 2 && driver.connecting);
}

// A reader of scanning() interrupted after a load, while the event task starts
// the scan, reads true: for a queued scan, for the leave and retry while
// reconnecting, and at STA_START.
void scanStartsWhileRead() {
  enum { queued, retried, startup };
  for (const int path : {queued, retried, startup}) {
    auto &s = path == startup ? freshStation() : connectedHome();
    if (path == retried) lose(WIFI_REASON_BEACON_TIMEOUT);
    if (path == startup) s.started_ = false;
    s.scan();
    if (path == startup) driver.queue.push_back({WIFI_EVENT, WIFI_EVENT_STA_START, 0});
    betweenLoads = deliverQueued;
    assert(s.scanning());
    assert(!betweenLoads && driver.scanning && driver.scans == (path == retried ? 2 : 1));
    scanDone();
    assert(!s.scanning());
  }
}

// A SCAN_DONE left from an earlier scan does not end one still pending.
void staleScanDone() {
  auto &s = connectedHome();
  s.scan();
  deliver({WIFI_EVENT, WIFI_EVENT_SCAN_DONE, 0});
  assert(s.scanning());
  deliverQueued();
  assert(driver.scanning && s.scanning());
}

// The setup access point's radio takes no station requests, so a scan does not
// stay pending on it.
void scanOnAccessPoint() {
  auto &s = freshStation();
  s.apOwnsRadio_ = true;
  s.scan();
  assert(!s.scanning() && driver.queue.empty());
}

// scanning() stays true from scan() to SCAN_DONE: while queued, while the scan
// starts, across the leave and retry while reconnecting, and at STA_START.
void scanBusy() {
  for (const bool rejected : {false, true}) {
    auto &s = connectedHome();
    lose(WIFI_REASON_BEACON_TIMEOUT);
    driver.failScans = rejected ? 1 : 0;
    s.scan();
    assert(s.scanning());
    deliverQueued();
    assert(driver.busy == std::vector<bool>({true, true, true}));
    assert(s.scanning() == !rejected);
    if (!rejected) scanDone();
    assert(!s.scanning() && driver.connects == 2);
  }
  auto &s = freshStation();
  s.started_ = false;
  s.scan();
  assert(s.scanning());
  s.started_ = true;
  deliver({WIFI_EVENT, WIFI_EVENT_STA_START, 0});
  assert(driver.busy == std::vector<bool>({true}) && s.scanning());
  scanDone();
  assert(!s.scanning() && driver.connects == 1);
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
      assert(s.scanning());
      deliverQueued();
      assert(driver.disconnects == 1);
      if (!rejected) {
        assert(driver.connects == 1 && s.scanState_ == ScanState::running);
        scanDone();
      }
      assert(driver.connects == 2 && !s.scanning());
    }
  }
}

// The reconnect attempt failed just before the scan's leave: its disconnect,
// queued behind the scan request, starts no connect besides the one queued
// after the leave.
void staleFailureBehindScan() {
  auto &s = connectedHome();
  lose(WIFI_REASON_BEACON_TIMEOUT);
  assert(driver.connects == 1 && driver.connecting);
  driver.failScans = 1;
  s.scan();
  driver.queue.push_back({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_NO_AP_FOUND, "home"});
  deliverQueued();
  assert(driver.connects == 2 && !s.scanning());
}

// An associated station waiting for its address is not dropped by a scan.
void scanBeforeAddress() {
  auto &s = freshStation();
  driver.associated = true;
  deliver({WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, 0});
  s.scan();
  deliverQueued();
  assert(driver.disconnects == 0 && s.scanState_ == ScanState::running);
  scanDone();
  assert(driver.connects == 0);
}

// A network picked during a scan connects when the scan ends: a connect would
// abort it.
void configureDuringScan() {
  auto &s = connectedHome();
  s.scan();
  deliverQueued();
  assert(s.scanState_ == ScanState::running);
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
    s.scanState_ = ScanState::pending;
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
  queuedSwitches();
  switchDuringApply();
  lateEventsAfterRejoin();
  disableWithQueuedSwitch();
  clearedNetwork();
  startDuringSwitch();
  staleEventsBehindSwitch();
  switchVisibility();
  refusedRequests();
  refusedDuringRetry();
  disableWithRefusedRequests();
  rejoinNotQueued();
  stalledAttempt();
  stalledAttemptIsBounded();
  slowAttempt();
  checkFromEndedAttempt();
  checkBeforeConnected();
  stalledAttemptDuringScan();
  scanStartsWhileRead();
  staleScanDone();
  scanOnAccessPoint();
  scanBusy();
  scanWhileReconnecting();
  staleFailureBehindScan();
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
  const compile = spawnSync(process.env.CXX || 'clang++', ['-std=c++20', '-pthread', '-O1', '-g', '-fsanitize=address,undefined', file, '-o', binary], { encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr || String(compile.error))
  return spawnSync(binary, [], { encoding: 'utf8', timeout: 30000 })
}

test('station connects once, to the right network, in every event order', () => {
  const run = compileAndRun('wifi-reconnect', fixture)
  assert.equal(run.status, 0, run.stderr || String(run.error))
})

// Prove the harness detects each ordering bug from review.
for (const [name, from, to] of [
  ['connect while an attempt is live', "if (!enabled_ || ssid_[0] == '\\0' || attemptLive_)", "if (!enabled_ || ssid_[0] == '\\0')"],
  ['association not counted as live', '      if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {\n        attemptLive_ = true;', '      if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {'],
  ['association not recorded', '        associated_ = true;\n      }', '      }'],
  ['stale address reported as connected', '      if (!associated_)\n        return;\n      auto *event', '      auto *event'],
  ['address before association reported', '      if (!associated_)\n        return;\n      auto *event', '      if (!attemptLive_)\n        return;\n      auto *event'],
  ['refused connect ends the attempt in flight', '    if (err == ESP_OK || err == ESP_ERR_WIFI_CONN) {', '    if (err == ESP_OK) {'],
  ['late leave event reconnects', '      if (event->ssid_len != 0 &&', '      if (false &&'],
  ['late leave event drops the new link', '      const auto *event =\n          static_cast<wifi_event_sta_disconnected_t *>(eventData);', '      resetConnection();\n      const auto *event =\n          static_cast<wifi_event_sta_disconnected_t *>(eventData);'],
  ['requests taken while the driver stops', '      requestsReady_.store(false, std::memory_order_release);\n      if (evtRequest_) {\n        esp_event_handler_instance_unregister(GEA_WIFI_STATION_REQUEST,\n                                              ESP_EVENT_ANY_ID, evtRequest_);\n        evtRequest_ = nullptr;\n      }\n', ''],
  ['request from before a disable replaces the network', '      if (!switchQueued_)\n        return;\n', ''],
  ['switch applied during the bring-up', '    if (!requestsReady_)\n      return;\n    ConfigureRequest request;', '    ConfigureRequest request;'],
  ['old request waits for the bring-up', /    if \(!requestsReady_\)\n      return;\n(    ConfigureRequest request;\n    \{\n.*\n)      if \(!switchQueued_\)/, '$1      if (!requestsReady_ || !switchQueued_)'],
  ['cleared network left associated', "    if (request.ssid[0] == '\\0') {\n      leave();", "    if (request.ssid[0] == '\\0') {"],
  ['queued switch dropped on disable', '      refusedRequests_ = 0;\n', '      refusedRequests_ = 0;\n      switchQueued_ = false;\n'],
  ['switch connects right after its leave', '      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);\n    }\n    rejoin();', '      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);\n    }\n    resumeConnection();'],
  ['scan retry connects right after its leave', '      else\n        rejoin();', '      else\n        resumeConnection();'],
  ['configure runs on the app task', '    queueRequest(kRequestConfigure);\n  }', '    applyConfigure();\n  }'],
  ['switch invisible until applied', 'bool connected() const override { return !switchQueued_ && connected_; }', 'bool connected() const override { return connected_; }'],
  ['every configure takes a queue slot', '        if (switchQueued_.exchange(true))\n          return;', '        switchQueued_ = true;'],
  ['request cleared after its switch', '      switchQueued_ = false;\n      if (unchanged)\n        return;\n    }\n    switchTo(request);\n', '      if (unchanged) {\n        switchQueued_ = false;\n        return;\n      }\n    }\n    switchTo(request);\n    switchQueued_ = false;\n'],
  ['unchanged network not a no-op', '      if (connected() && std::strcmp(request.ssid, ssid_) == 0 &&', '      if (false && std::strcmp(request.ssid, ssid_) == 0 &&'],
  ['request waits for room in the queue', 'request, nullptr, 0, 0) ==', 'request, nullptr, 0,\n                       pdMS_TO_TICKS(1000)) =='],
  ['refused request not retried', '    esp_timer_start_once(requestTimer_, kRefusedRequestRetryUs);\n', ''],
  ['request refused during its retry lost', '      if (refusedRequests_.fetch_and(~refused) & refused)\n        queueRequest(request);', '      if (refusedRequests_ & refused) {\n        queueRequest(request);\n        refusedRequests_.fetch_and(~refused);\n      }'],
  ['timers left running on disable', '      esp_timer_stop(requestTimer_);\n      esp_timer_stop(attemptTimer_);\n', ''],
  ['stalled attempt not checked', '      esp_timer_start_once(attemptTimer_, kAttemptCheckUs);\n', ''],
  ['stalled attempt retried forever', '    if (attemptChecks_ == kMaxAttemptChecks) {', '    if (false) {'],
  ['new switch inherits the retry count', '    esp_timer_stop(attemptTimer_);\n    attemptChecks_ = 0;\n    attemptLive_ = false;', '    esp_timer_stop(attemptTimer_);\n    attemptLive_ = false;'],
  ['reconnect inherits the retry count', '        return;\n      attemptChecks_ = 0;\n', '        return;\n'],
  ['check drops a slow attempt', '    ++attemptChecks_;\n    attemptLive_ = false;', '    ++attemptChecks_;\n    leave();'],
  ['check from an ended attempt counted', '    if (esp_timer_is_active(attemptTimer_))\n      return;\n', ''],
  ['check connects an associated station', ' || esp_wifi_sta_get_ap_info(&ap) == ESP_OK)\n      return;', ')\n      return;'],
  ['scan state read twice', 'return scanState_ != ScanState::idle;', 'return scanState_ == ScanState::running || scanState_ == ScanState::pending;'],
  ['stale SCAN_DONE ends a pending scan', '    scanState_.compare_exchange_strong(handled, ScanState::idle);', '    scanState_ = ScanState::idle;'],
  ['scan pending on the access point', '    if (!enabled_ || apOwnsRadio_ ||', '    if (!enabled_ ||'],
  ['scan request cleared before the scan starts', '    if (scanState_ != ScanState::pending)\n      return;\n', '    if (scanState_ != ScanState::pending)\n      return;\n    endScan(ScanState::pending);\n'],
  ['startup scan cleared before it starts', '      if (scanState_ == ScanState::pending) {\n', '      if (scanState_ == ScanState::pending) {\n        endScan(ScanState::pending);\n'],
  ['connect aborts a running scan', '    if (scanState_ == ScanState::running) {\n      connectAfterScan_ = true;\n      return;\n    }\n', ''],
  ['scan drops a station without an address', '    if (enabled_ && startScan() == ESP_ERR_WIFI_STATE', "    if (!connected_ && ssid_[0] != '\\0')\n      leave();\n    if (enabled_ && startScan() == ESP_ERR_WIFI_STATE"],
  ['rejected config left offline', '      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);\n    }\n    rejoin();', '      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);\n      return;\n    }\n    rejoin();'],
  ['rejected config cached', '    if (err == ESP_OK) {\n      storeCredentials(request.ssid, request.password);\n    } else {', '    storeCredentials(request.ssid, request.password);\n    if (err != ESP_OK) {'],
  ['oversized credentials stop the access point', 'if (ssid.size() > 32 || password.size() > 64) {', 'if (false) {'],
]) test(`reject regression: ${name}`, () => {
  const mutant = fixture.replace(from, to)
  assert.notEqual(mutant, fixture)
  const run = compileAndRun('wifi-reconnect-mutant', mutant)
  assert.notEqual(run.status, 0, `${name} should fail`)
  assert.match(run.stderr, /Assertion (?:failed|`.*' failed)/)
})
