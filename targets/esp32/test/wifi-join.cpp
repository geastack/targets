// The ESP32 station of connectivity/wifi.cpp on a simulated radio: a join that
// runs out of time leaves it connected to the network it had before, and it
// stays on it. Turning Wi-Fi off ends a join and frees the driver, but only once
// the radio's stop event has arrived.
#include "fake_wifi.h"

#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "display.h"
#include "services/network_services.h"
#include "wifi.h"

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      std::fprintf(stderr, "wifi-join.cpp:%d: %s\n", __LINE__, #condition); \
      std::exit(1); \
    } \
  } while (0)

namespace {

// When the event of the station's own disconnect arrives. The event task can
// run before esp_wifi_disconnect() returns, or later. ESP-IDF promises the
// event only for a station that is connected, so one that is still connecting
// may get none.
enum class DisconnectEvent { AtOnce, Later, OnlyWhenConnected } disconnectEvent;

struct AccessPoint {
  std::string password;
  bool givesAddress;
};
std::map<std::string, AccessPoint> inRange;

enum class Link { Idle, Connecting, Connected } station = Link::Idle;
bool started = false;
bool radioStarts = true;
int connects = 0;
int freed = 0;
wifi_config_t config{};
std::string configured() { return reinterpret_cast<const char *>(config.sta.ssid); }

struct Event {
  esp_event_base_t base;
  std::int32_t id;
  std::uint8_t reason;
};
std::deque<Event> events;
// The event task is busy with something else, so events wait in the queue.
bool eventTaskBusy = false;
struct Handler {
  esp_event_base_t base;
  std::int32_t id;
  esp_event_handler_t call;
  void *arg;
  std::uintptr_t instance;
};
std::vector<Handler> handlers;

void deliverEvents() {
  while (!eventTaskBusy && !events.empty()) {
    const Event event = events.front();
    events.pop_front();
    wifi_event_sta_disconnected_t disconnected{event.reason};
    ip_event_got_ip_t address{};
    void *data = event.base == IP_EVENT ? static_cast<void *>(&address) : &disconnected;
    for (const Handler &handler : handlers)
      if (handler.base == event.base && (handler.id == ESP_EVENT_ANY_ID || handler.id == event.id))
        handler.call(handler.arg, event.base, event.id, data);
  }
}

// Lets the radio finish what it can: an access point answers only its own
// password, and one that isn't in range never answers.
void settle() {
  deliverEvents();
  while (station == Link::Connecting) {
    const auto found = inRange.find(configured());
    if (found == inRange.end() || found->second.password != reinterpret_cast<const char *>(config.sta.password))
      return;
    station = Link::Connected;
    events.push_back({WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, 0});
    if (found->second.givesAddress)
      events.push_back({IP_EVENT, IP_EVENT_STA_GOT_IP, 0});
    deliverEvents();
  }
}

std::int64_t now = 0;

} // namespace

struct FakeTimer {
  esp_timer_create_args_t args;
  std::int64_t due = -1;
};

namespace {
std::vector<std::unique_ptr<FakeTimer>> timers;

void pass(int ms) {
  now += std::int64_t{ms} * 1000;
  for (const auto &timer : timers)
    if (timer->due >= 0 && timer->due <= now) {
      timer->due = -1;
      timer->args.callback(timer->args.arg);
    }
}

std::map<std::string, std::string> flash;
std::vector<std::string> spaces;
std::string flashKey(nvs_handle_t space, const char *key) { return spaces[space] + "/" + key; }
} // namespace

std::int64_t esp_timer_get_time() { return now; }
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer) {
  timers.push_back(std::make_unique<FakeTimer>(FakeTimer{*args}));
  *timer = timers.back().get();
  return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, std::uint64_t us) {
  timer->due = now + static_cast<std::int64_t>(us);
  return ESP_OK;
}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t, std::uint64_t) { return ESP_OK; }
esp_err_t esp_timer_stop(esp_timer_handle_t timer) {
  timer->due = -1;
  return ESP_OK;
}
bool esp_timer_is_active(esp_timer_handle_t timer) { return timer->due >= 0; }

EventBits_t xEventGroupWaitBits(EventGroupHandle_t group, EventBits_t, int, int, unsigned) {
  settle();
  return *group;
}
esp_err_t esp_event_handler_instance_register(esp_event_base_t base, std::int32_t id, esp_event_handler_t call, void *arg,
                                              esp_event_handler_instance_t *instance) {
  static std::uintptr_t registered = 0;
  handlers.push_back({base, id, call, arg, ++registered});
  *instance = reinterpret_cast<esp_event_handler_instance_t>(registered);
  return ESP_OK;
}
esp_err_t esp_event_handler_instance_unregister(esp_event_base_t, std::int32_t, esp_event_handler_instance_t instance) {
  std::erase_if(handlers, [&](const Handler &handler) {
    return handler.instance == reinterpret_cast<std::uintptr_t>(instance);
  });
  return ESP_OK;
}

esp_err_t esp_wifi_init(const wifi_init_config_t *) { return radioStarts ? ESP_OK : ESP_ERR_NO_MEM; }
esp_err_t esp_wifi_start() {
  started = true;
  events.push_back({WIFI_EVENT, WIFI_EVENT_STA_START, 0});
  return ESP_OK;
}
esp_err_t esp_wifi_stop() {
  if (!started)
    return ESP_OK;
  if (station == Link::Connected)
    events.push_back({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_ASSOC_LEAVE});
  station = Link::Idle;
  started = false;
  events.push_back({WIFI_EVENT, WIFI_EVENT_STA_STOP, 0});
  if (disconnectEvent == DisconnectEvent::AtOnce)
    deliverEvents();
  return ESP_OK;
}
esp_err_t esp_wifi_deinit() {
  // ESP-IDF's own handlers still use the driver while they handle these events.
  CHECK(!started && events.empty());
  freed++;
  return ESP_OK;
}
esp_err_t esp_wifi_connect() {
  if (!started)
    return ESP_ERR_WIFI_NOT_STARTED;
  connects++;
  station = Link::Connecting;
  return ESP_OK;
}
esp_err_t esp_wifi_disconnect() {
  if (!started)
    return ESP_ERR_WIFI_NOT_STARTED;
  const Link before = station;
  station = Link::Idle;
  if (before == Link::Connected)
    events.push_back({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_ASSOC_LEAVE});
  else if (before == Link::Connecting && disconnectEvent != DisconnectEvent::OnlyWhenConnected)
    events.push_back({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_STA_LEAVING});
  if (disconnectEvent == DisconnectEvent::AtOnce)
    deliverEvents();
  return ESP_OK;
}
esp_err_t esp_wifi_set_config(wifi_interface_t, const wifi_config_t *wanted) {
  if (station == Link::Connecting)
    return ESP_ERR_WIFI_STATE;
  config = *wanted;
  return ESP_OK;
}
esp_err_t esp_wifi_get_config(wifi_interface_t, wifi_config_t *current) {
  *current = config;
  return ESP_OK;
}
esp_err_t esp_wifi_sta_get_ap_info(wifi_ap_record_t *ap) {
  if (station != Link::Connected)
    return ESP_ERR_WIFI_NOT_CONNECT;
  std::snprintf(reinterpret_cast<char *>(ap->ssid), sizeof(ap->ssid), "%s", configured().c_str());
  return ESP_OK;
}

esp_err_t nvs_open(const char *space, int, nvs_handle_t *handle) {
  *handle = static_cast<nvs_handle_t>(spaces.size());
  spaces.push_back(space);
  return ESP_OK;
}
esp_err_t nvs_get_str(nvs_handle_t space, const char *key, char *value, std::size_t *length) {
  const auto found = flash.find(flashKey(space, key));
  if (found == flash.end())
    return ESP_ERR_NVS_NOT_FOUND;
  std::snprintf(value, *length, "%s", found->second.c_str());
  return ESP_OK;
}
esp_err_t nvs_set_str(nvs_handle_t space, const char *key, const char *value) {
  flash[flashKey(space, key)] = value;
  return ESP_OK;
}
esp_err_t nvs_get_u8(nvs_handle_t space, const char *key, std::uint8_t *value) {
  const auto found = flash.find(flashKey(space, key));
  if (found == flash.end())
    return ESP_ERR_NVS_NOT_FOUND;
  *value = static_cast<std::uint8_t>(std::stoi(found->second));
  return ESP_OK;
}
esp_err_t nvs_set_u8(nvs_handle_t space, const char *key, std::uint8_t value) {
  return nvs_set_str(space, key, std::to_string(value).c_str());
}
esp_err_t nvs_erase_key(nvs_handle_t space, const char *key) {
  flash.erase(flashKey(space, key));
  return ESP_OK;
}
esp_err_t nvs_erase_all(nvs_handle_t) {
  flash.clear();
  return ESP_OK;
}

void gea::platform::display::Display::reserveInternal(std::size_t) {}
void gea::platform::display::Display::applyPendingInternalReserve() {}
void gea::framework::services::NetworkServices::startDeferredServers() {}
namespace gea::targets::esp32::wifi {
void registerDriver();
}

int main(int count, char **arguments) {
  CHECK(count == 3);
  const std::string scenario = arguments[1], order = arguments[2];
  disconnectEvent = order == "at-once" ? DisconnectEvent::AtOnce
                    : order == "later" ? DisconnectEvent::Later
                                       : DisconnectEvent::OnlyWhenConnected;
  gea::targets::esp32::wifi::registerDriver();
  const auto wifi = gea::framework::network::wifi();

  inRange["home"] = {"home password", true};
  if (scenario == "no-radio") {
    // The join ends at once, and the next one starts the radio again.
    radioStarts = false;
    wifi.join("home", "home password", true, 20000);
    CHECK(wifi.status() == "failed" && wifi.lastError() == "unavailable");
    CHECK(!wifi.hasStoredNetwork() && flash.empty());
    radioStarts = true;
    wifi.join("home", "home password", true, 20000);
    settle();
    CHECK(wifi.status() == "connected" && wifi.ssid() == "home" && wifi.lastError().empty());
    CHECK(wifi.hasStoredNetwork());
    return 0;
  }
  wifi.configure("home", "home password");
  settle();
  CHECK(wifi.status() == "connected" && wifi.ssid() == "home");

  if (scenario == "off-and-on") {
    for (int turn = 1; turn <= 3; turn++) {
      const int before = connects;
      wifi.setEnabled(false);
      CHECK(wifi.status() == "off" && !wifi.connected() && freed == turn);
      settle();
      CHECK(!started && connects == before);
      wifi.setEnabled(true);
      settle();
      CHECK(wifi.status() == "connected" && wifi.ssid() == "home");
    }
    return 0;
  }
  if (scenario == "off-in-join") {
    // The join ends without a result, and its deadline does nothing.
    wifi.join("cafe", "cafe password", true, 20000);
    settle();
    wifi.setEnabled(false);
    for (int deadline = 0; deadline < 2; deadline++) {
      CHECK(wifi.status() == "off" && wifi.lastError().empty() && !started && freed == 1);
      CHECK(!wifi.hasStoredNetwork() && flash.empty());
      pass(20000);
      settle();
    }
    // Turned on again, the station is back on the network it had before.
    wifi.setEnabled(true);
    settle();
    CHECK(wifi.status() == "connected" && wifi.ssid() == "home");
    return 0;
  }
  if (scenario == "late-stop") {
    // The driver stays until its stop event has come, and works again after it.
    eventTaskBusy = true;
    wifi.setEnabled(false);
    CHECK(!started && freed == 0);
    eventTaskBusy = false;
    wifi.setEnabled(true);
    settle();
    CHECK(wifi.status() == "connected" && wifi.ssid() == "home");
    wifi.setEnabled(false);
    CHECK(wifi.status() == "off" && freed == 1);
    return 0;
  }

  std::string error = "timeout";
  if (scenario == "no-address") {
    inRange["cafe"] = {"cafe password", false};
    error = "no-ip";
  } else if (scenario == "in-time") {
    inRange["cafe"] = {"cafe password", true};
  }
  wifi.join("cafe", "cafe password", true, 20000);
  CHECK(wifi.status() == "connecting" && configured() == "cafe");
  settle();

  if (scenario == "in-time") {
    for (int deadline = 0; deadline < 2; deadline++) {
      CHECK(wifi.status() == "connected" && wifi.lastError().empty());
      CHECK(wifi.ssid() == "cafe" && configured() == "cafe");
      CHECK(wifi.hasStoredNetwork() && flash["gea/wifi_ssid"] == "cafe" && flash["gea/wifi_password"] == "cafe password");
      pass(20000);
      settle();
    }
    return 0;
  }

  if (scenario == "second-join") {
    // The network to go back to stays home, not the one of the first join.
    pass(15000);
    wifi.join("office", "office password", true, 20000);
    settle();
  }
  pass(19999);
  settle();
  CHECK(wifi.status() == "connecting" && configured() == (scenario == "second-join" ? "office" : "cafe"));

  const int before = connects;
  pass(1);
  CHECK(wifi.status() == "failed" && wifi.lastError() == error);
  CHECK(configured() == "home");
  settle();
  // Reached with home's password: no other pair gets an address here.
  CHECK(wifi.status() == "connected" && wifi.ssid() == "home");
  CHECK(connects == before + 1);
  CHECK(wifi.lastError() == error);
  CHECK(!wifi.hasStoredNetwork() && flash.empty());

  // The access point lets the station go right after that. It gives the same
  // reason as the station's own disconnect, but nobody else reconnects now.
  station = Link::Idle;
  events.push_back({WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, WIFI_REASON_ASSOC_LEAVE});
  settle();
  CHECK(wifi.status() == "connected" && wifi.ssid() == "home");
  return 0;
}
