#include "wifi.h"

#if __has_include("wifi_config.h")
#include "wifi_config.h"
#endif
#if __has_include("gea_embedded_app_config.h")
#include "gea_embedded_app_config.h"
#endif

#include "sdkconfig.h"

// Several boards trim SoftAP and the DHCP server out of their sdkconfig to save
// memory. There the access point and its captive portal answer "unavailable"
// instead of leaving the app with undefined references at link time.
#if (defined(CONFIG_ESP_WIFI_ENABLED) && !defined(CONFIG_ESP_WIFI_SOFTAP_SUPPORT)) || !defined(CONFIG_LWIP_DHCPS)
#define GEA_EMBEDDED_WIFI_ACCESS_POINT 0
#else
#define GEA_EMBEDDED_WIFI_ACCESS_POINT 1
#endif

#ifndef GEA_EMBEDDED_WIFI_SSID
#define GEA_EMBEDDED_WIFI_SSID ""
#endif

#ifndef GEA_EMBEDDED_WIFI_PASSWORD
#define GEA_EMBEDDED_WIFI_PASSWORD ""
#endif

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "nvs.h"
#if GEA_EMBEDDED_EXTCONN_WIRELESS
// The board's radio is a plain ESP32 on SDIO driven by esp-extconn: the host
// runs the whole WiFi stack (ESP_HOST_WIFI_ENABLED) and the coprocessor is
// booted with Espressif's firmware image before esp_wifi_init can reach it.
#include "esp_extconn.h"
#endif
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include "captive_dns.h"
#include "connectivity/wifi_task_stack.h"
#include "lwip/ip_addr.h"
#include "lwip/tcpip.h"
#include "lwip/udp.h"
#include "services/network_services.h"

#include "display.h"
#include "platform/internal_stack.h"

namespace gea::targets::esp32::wifi {

namespace {

// Not "wifi", which is the driver's own tag and only logs warnings here.
constexpr const char *kTag = "gea_wifi";
constexpr int kScanMax = 20;
constexpr EventBits_t kConnectedBit = BIT0;
constexpr EventBits_t kFailBit = BIT1;
constexpr EventBits_t kStoppedBit = BIT2;
constexpr EventBits_t kDisconnectedBit = BIT3;

// NVS keys of the network an app stored with join(). The driver's own storage
// (WIFI_STORAGE_FLASH) can't hold it: esp_wifi_set_config writes nothing, and
// still returns ESP_OK, if the station already runs that configuration.
constexpr const char *kStoreNamespace = "gea";
constexpr const char *kStoredKey = "wifi_stored";
constexpr const char *kStoredSsidKey = "wifi_ssid";
constexpr const char *kStoredPasswordKey = "wifi_password";
// A join fails after this many refusals in a row for the same reason.
constexpr int kJoinRefusals = 3;
// How long disconnectStation() waits for its disconnect event. The driver
// normally posts it at once.
constexpr std::int64_t kOwnDisconnectUs = 5 * 1000 * 1000;

enum class JoinRefusal : std::uint8_t { None, WrongPassword, NoAccessPoint, Other };

// Groups the driver's disconnect reasons by the error an app sees. A wrong
// password often shows up only as a handshake timeout.
JoinRefusal refusalFor(std::uint8_t reason) {
  switch (reason) {
  case WIFI_REASON_MIC_FAILURE:
  case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
  case WIFI_REASON_802_1X_AUTH_FAILED:
  case WIFI_REASON_AUTH_FAIL:
  case WIFI_REASON_HANDSHAKE_TIMEOUT:
    return JoinRefusal::WrongPassword;
  case WIFI_REASON_NO_AP_FOUND:
  case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
  case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
  case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD:
    return JoinRefusal::NoAccessPoint;
  case WIFI_REASON_ASSOC_LEAVE:
    // The station left, or the access point let it go. Neither is a refusal.
    return JoinRefusal::None;
  default:
    return JoinRefusal::Other;
  }
}

} // namespace

class WifiStation final : public gea::framework::network::WifiDriver {
public:
  static WifiStation &instance() {
    static WifiStation station;
    return station;
  }

  bool init() override {
    if (!eventGroup_)
      eventGroup_ = xEventGroupCreate();
    if (!eventGroup_)
      return startupFailed("event group", ESP_ERR_NO_MEM);

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK)
      return startupFailed("network stack", err);
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
      return startupFailed("event loop", err);

    // IDF's default station helper asserts on allocation failure and aborts
    // on attachment errors. A saved Wi-Fi preference must never prevent boot.
    if (!netif_) {
      esp_netif_config_t config = ESP_NETIF_DEFAULT_WIFI_STA();
      netif_ = esp_netif_new(&config);
      if (!netif_)
        return startupFailed("station interface", ESP_ERR_NO_MEM);
      err = esp_netif_attach_wifi_station(netif_);
      if (err != ESP_OK)
        return startupFailed("station attachment", err);
      err = esp_wifi_set_default_wifi_sta_handlers();
      if (err != ESP_OK)
        return startupFailed("station handlers", err);
    }

    if (!initializeRadio())
      return startupFailed("radio", static_cast<esp_err_t>(debugLastError_.load()));
    // Keep credentials set via configure() or join(). Without them, use the
    // stored network, and then the build-time defaults, which may be empty.
    if (ssid_[0] == '\0' && !loadStoredNetwork()) {
      std::snprintf(ssid_, sizeof(ssid_), "%s", GEA_EMBEDDED_WIFI_SSID);
      std::snprintf(password_, sizeof(password_), "%s",
                    GEA_EMBEDDED_WIFI_PASSWORD);
    }

    err = esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &WifiStation::eventHandler, this,
        &evtAnyId_);
    if (err != ESP_OK)
      return startupFailed("Wi-Fi events", err);
    err = esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &WifiStation::eventHandler, this,
        &evtGotIp_);
    if (err != ESP_OK)
      return startupFailed("IP events", err);

    wifi_config_t wifiConfig = {};
    setCredentials(&wifiConfig, ssid_, password_);
    if ((err = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK)
      return startupFailed("station mode", err);
    if ((err = esp_wifi_set_config(WIFI_IF_STA, &wifiConfig)) != ESP_OK)
      return startupFailed("station configuration", err);
    if ((err = esp_wifi_start()) != ESP_OK)
      return startupFailed("station start", err);
    started_ = true;
    // Disable modem power-save. The default WIFI_PS_MIN_MODEM sleeps the radio
    // between DTIM beacons; over a sustained multi-minute TLS upload the link
    // goes unreliable and the server's response is lost (the device streams all
    // 37 MB but never receives the /v1/files reply -> "upload HTTP -4"). An
    // always-on radio keeps the connection alive end-to-end. It does not cost
    // extra internal DMA RAM, so it is safe alongside the SD card's DMA reads.
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_ps(WIFI_PS_NONE));

    const EventBits_t bits =
        xEventGroupWaitBits(eventGroup_, kConnectedBit | kFailBit, pdFALSE,
                            pdFALSE, pdMS_TO_TICKS(15000));

    if (bits & kConnectedBit)
      return true;
    debugState_.store(5, std::memory_order_relaxed);
    ESP_LOGE(kTag, "WiFi connection timed out");
    return false;
  }

  bool enabled() const override { return enabled_; }

  void setEnabled(bool enabled) override {
#ifdef GEA_EMBEDDED_WIFI_DISABLED
    (void)enabled;
    enabled_ = false;
    return;
#endif
    enabled_ = enabled;

    if (!enabled_) {
      scanPending_ = false;
      connectAfterScan_ = false;
      clearJoin(true);
      if (apNetif_ || apOwnsRadio_)
        stopAccessPoint();
      if (!initialized_)
        return;
      if (scanning_) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_scan_stop());
        scanning_ = false;
      }
      stopStation();
      return;
    }

    // Enable. First time: WiFi isn't initialized yet (opt-in — it's no longer
    // brought up at boot), so kick off the async internal-stack bring-up worker
    // and return immediately; the app polls connected(). Already initialized
    // but stopped: just restart the radio. Already running: nothing to do.
    if (!initialized_) {
      ensureBringUp();
      return;
    }
    if (started_)
      return;
    if (ssid_[0] != '\0') {
      wifi_config_t wifiConfig = {};
      setCredentials(&wifiConfig, ssid_, password_);
      ESP_ERROR_CHECK_WITHOUT_ABORT(
          esp_wifi_set_config(WIFI_IF_STA, &wifiConfig));
    }
    const esp_err_t err = esp_wifi_start();
    if (err == ESP_OK)
      started_ = true;
    else
      ESP_LOGW(kTag, "esp_wifi_start failed while enabling WiFi: %s",
               esp_err_to_name(err));
    if (started_ && ssid_[0] != '\0')
      ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
  }

  bool connected() const override { return connected_; }

  int rssi() override {
    wifi_ap_record_t ap = {};
    if (connected_ && esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
      rssi_ = ap.rssi;
    return connected_ ? rssi_ : 0;
  }

  std::string ssid() override {
    wifi_ap_record_t ap = {};
    if (connected_ && esp_wifi_sta_get_ap_info(&ap) == ESP_OK &&
        ap.ssid[0] != '\0') {
      std::snprintf(ssid_, sizeof(ssid_), "%s",
                    reinterpret_cast<const char *>(ap.ssid));
    }
    return connected_ ? stringOrEmpty(ssid_) : std::string();
  }

  std::string ip() const override {
    return connected_ ? stringOrEmpty(ip_) : std::string("0.0.0.0");
  }

  std::string mac() override {
    std::uint8_t macBytes[6] = {};
    esp_err_t err = esp_wifi_get_mac(WIFI_IF_STA, macBytes);
    if (err != ESP_OK)
      err = esp_read_mac(macBytes, ESP_MAC_WIFI_STA);
    if (err != ESP_OK)
      return std::string();
    std::snprintf(mac_, sizeof(mac_), "%02X:%02X:%02X:%02X:%02X:%02X",
                  macBytes[0], macBytes[1], macBytes[2], macBytes[3],
                  macBytes[4], macBytes[5]);
    return stringOrEmpty(mac_);
  }

  bool startAccessPoint(const std::string &ssid,
                        const std::string &password) override {
#if !GEA_EMBEDDED_WIFI_ACCESS_POINT
    (void)ssid;
    (void)password;
    return false;
#else
    if (ssid.empty() || ssid.size() > 32 ||
        (!password.empty() && (password.size() < 8 || password.size() > 63))) {
      return false;
    }
    if (bringingUp_ || bringUpDeferred_) {
      return false;
    }
    gea::platform::display::Display::reserveInternal(56 * 1024);
    gea::platform::display::Display::applyPendingInternalReserve();
    bool result = false;
    gea::platform::onInternalStack(
        [&] {
          if (!initialized_) {
            esp_netif_init();
            const auto loop = esp_event_loop_create_default();
            if (loop != ESP_OK && loop != ESP_ERR_INVALID_STATE) {
              return;
            }
            if (!initializeRadio()) {
              return;
            }
            apOwnsRadio_ = true;
            previousApMode_ = WIFI_MODE_NULL;
          } else if (!apNetif_) {
            esp_wifi_get_mode(&previousApMode_);
          }
          if (!apNetif_) {
            apNetif_ = esp_netif_create_default_wifi_ap();
          }
          if (!apNetif_) {
            return;
          }
          wifi_config_t config{};
          std::copy(ssid.begin(), ssid.end(), config.ap.ssid);
          config.ap.ssid_len = ssid.size();
          std::copy(password.begin(), password.end(), config.ap.password);
          config.ap.authmode =
              password.empty() ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
          config.ap.channel = 1;
          config.ap.max_connection = 4;
          if (esp_wifi_set_mode(apOwnsRadio_ ? WIFI_MODE_AP
                                             : WIFI_MODE_APSTA) != ESP_OK ||
              esp_wifi_set_config(WIFI_IF_AP, &config) != ESP_OK) {
            return;
          }
          if (!started_ && esp_wifi_start() != ESP_OK) {
            return;
          }
          started_ = true;
          enabled_ = true;
          result = true;
        },
        10240);
    if (!result) {
      stopAccessPoint();
      return false;
    }
    // The radio and the AP netif have allocated their internal RAM. Release the
    // temporary reservation, as the station bring-up worker does: retaining it
    // for the AP's lifetime pinned the display to its two-row, one-deep staging
    // floor, and a setup-mode screen flushed a scrolling list at ~40 ms a frame.
    gea::platform::display::Display::reserveInternal(0);
    return result;
#endif
  }

  void stopAccessPoint() override {
    stopCaptivePortal();
    gea::platform::onInternalStack([&] {
      if (!apNetif_ && !apOwnsRadio_) {
        gea::platform::display::Display::reserveInternal(0);
        return;
      }
      if (apOwnsRadio_) {
        esp_wifi_stop();
        esp_wifi_deinit();
        started_ = false;
        initialized_ = false;
        enabled_ = false;
        apOwnsRadio_ = false;
      } else {
        esp_wifi_set_mode(previousApMode_);
      }
      if (apNetif_) {
        esp_netif_destroy_default_wifi(apNetif_);
        apNetif_ = nullptr;
      }
      gea::platform::display::Display::reserveInternal(0);
    });
  }

  std::string accessPointMac() override {
    std::uint8_t bytes[6]{};
    if (esp_wifi_get_mac(WIFI_IF_AP, bytes) != ESP_OK &&
        esp_read_mac(bytes, ESP_MAC_WIFI_SOFTAP) != ESP_OK)
      return {};
    char text[18]{};
    std::snprintf(text, sizeof(text), "%02X:%02X:%02X:%02X:%02X:%02X", bytes[0],
                  bytes[1], bytes[2], bytes[3], bytes[4], bytes[5]);
    return text;
  }

  bool startCaptivePortal() override {
#if !GEA_EMBEDDED_WIFI_ACCESS_POINT
    return false;
#else
    if (!apNetif_)
      return false;
    if (dnsPcb_)
      return true;
    bool ready = false;
    gea::platform::onInternalStack([&] {
      esp_netif_ip_info_t info{};
      if (esp_netif_get_ip_info(apNetif_, &info) != ESP_OK)
        return;
      dnsAddress_ = info.ip.addr;
      dnsStartResult_ = false;
      if (tcpip_callback_wait(&WifiStation::startDnsOnTcpip, this) != ERR_OK ||
          !dnsStartResult_)
        return;
      // Advertise our AP address as DNS before clients receive their leases.
      esp_netif_dhcps_stop(apNetif_);
      esp_netif_dns_info_t dns{};
      dns.ip.type = ESP_IPADDR_TYPE_V4;
      dns.ip.u_addr.ip4.addr = info.ip.addr;
      std::uint8_t offer = 1;
      ready = esp_netif_set_dns_info(apNetif_, ESP_NETIF_DNS_MAIN, &dns) ==
                  ESP_OK &&
              esp_netif_dhcps_option(apNetif_, ESP_NETIF_OP_SET,
                                     ESP_NETIF_DOMAIN_NAME_SERVER, &offer,
                                     sizeof(offer)) == ESP_OK;
      esp_netif_dhcps_start(apNetif_);
      if (!ready)
        tcpip_callback_wait(&WifiStation::stopDnsOnTcpip, this);
    });
    return ready;
#endif
  }

  void stopCaptivePortal() override {
    if (!dnsPcb_)
      return;
    gea::platform::onInternalStack([&] {
      tcpip_callback_wait(&WifiStation::stopDnsOnTcpip, this);
#if GEA_EMBEDDED_WIFI_ACCESS_POINT
      if (apNetif_) {
        esp_netif_dhcps_stop(apNetif_);
        std::uint8_t offer = 0;
        esp_netif_dhcps_option(apNetif_, ESP_NETIF_OP_SET,
                               ESP_NETIF_DOMAIN_NAME_SERVER, &offer,
                               sizeof(offer));
        esp_netif_dhcps_start(apNetif_);
      }
#endif
    });
  }

  void configure(const std::string &ssid,
                 const std::string &password) override {
    if (apOwnsRadio_) {
      stopAccessPoint();
    }
    clearJoin();
    const bool unchanged = ssid == ssid_ && password == password_;
    if (unchanged && initialized_ && connected_) {
      enabled_ = true;
      return;
    }
    debugState_.store(1, std::memory_order_relaxed);
    std::snprintf(ssid_, sizeof(ssid_), "%s", ssid.c_str());
    std::snprintf(password_, sizeof(password_), "%s", password.c_str());
    resetConnection();
    enabled_ = true;

    // WiFi not up yet (opt-in): bring it up lazily with these
    // credentials.
    if (!initialized_) {
      ensureBringUp();
      return;
    }
    if (ssid_[0] == '\0')
      return;

    wifi_config_t wifiConfig = {};
    setCredentials(&wifiConfig, ssid.c_str(), password.c_str());
    if (!started_ && esp_wifi_start() == ESP_OK)
      started_ = true;
    disconnectStation();
    ESP_ERROR_CHECK_WITHOUT_ABORT(
        esp_wifi_set_config(WIFI_IF_STA, &wifiConfig));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
  }

  void join(const std::string &ssid, const std::string &password, bool store,
            double timeoutMs) override {
#ifdef GEA_EMBEDDED_WIFI_DISABLED
    (void)ssid;
    (void)password;
    (void)store;
    (void)timeoutMs;
    recordFailure("unavailable");
    return;
#endif
    // Empty, or longer than the driver accepts. The connection stays as it is.
    if (ssid.empty() || ssid.size() > 32 || password.size() > 64) {
      recordFailure("no-ap-found");
      return;
    }
    if (apOwnsRadio_)
      stopAccessPoint();
    {
      std::lock_guard<std::mutex> lock(joinMutex_);
      // The network to go back to if this join fails. During another join,
      // ssid_ is that join's network, so keep the one saved before it.
      if (!joinActive_) {
        std::snprintf(previousSsid_, sizeof(previousSsid_), "%s", ssid_);
        std::snprintf(previousPassword_, sizeof(previousPassword_), "%s",
                      password_);
      }
      joinActive_ = true;
      joinStore_ = store;
      joinAssociated_ = false;
      joinRefusal_ = JoinRefusal::None;
      joinRefusals_ = 0;
      failed_ = false;
      lastError_.store("", std::memory_order_relaxed);
    }
    debugState_.store(1, std::memory_order_relaxed);
    std::snprintf(ssid_, sizeof(ssid_), "%s", ssid.c_str());
    std::snprintf(password_, sizeof(password_), "%s", password.c_str());
    resetConnection();
    enabled_ = true;
    startJoinTimer(timeoutMs);

    if (!initialized_) {
      ensureBringUp();
      if (!initialized_ && !bringingUp_ && !bringUpDeferred_)
        failJoin("unavailable");
      return;
    }
    // If the driver refuses the configuration, the station is still set up for
    // the old network, so the join can't succeed.
    if (!applyCredentials(true))
      failJoin("unavailable");
  }

  void forget() override {
    clearJoin();
    gea::platform::onInternalStack([&] {
      eraseStoredNetwork();
      // Also clear the driver's own storage, which loadStoredNetwork() reads.
      if (initialized_) {
        wifi_config_t empty = {};
        disconnectStation();
        esp_wifi_set_storage(WIFI_STORAGE_FLASH);
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_STA, &empty));
        esp_wifi_set_storage(WIFI_STORAGE_RAM);
      } else {
        // The driver isn't running, so its namespace can be erased directly.
        // The next esp_wifi_init starts from its defaults.
        nvs_handle_t handle;
        if (nvs_open("nvs.net80211", NVS_READWRITE, &handle) == ESP_OK) {
          nvs_erase_all(handle);
          nvs_commit(handle);
          nvs_close(handle);
        }
      }
    });
    ssid_[0] = '\0';
    password_[0] = '\0';
    resetConnection();
  }

  bool hasStoredNetwork() override {
    int stored = storedFlag_.load(std::memory_order_relaxed);
    if (stored < 0) {
      gea::platform::onInternalStack([&] { stored = readStoredFlag() ? 1 : 0; });
      storedFlag_.store(stored, std::memory_order_relaxed);
    }
    return stored == 1;
  }

  std::string status() override {
    if (connected_)
      return "connected";
    if (failed_)
      return "failed";
    if (joinActive_ || (enabled_ && (bringingUp_ || bringUpDeferred_ ||
                                     (started_ && ssid_[0] != '\0'))))
      return "connecting";
    return "off";
  }

  std::string lastError() override {
    return lastError_.load(std::memory_order_relaxed);
  }

  void scan() override {
    if (!enabled_ || scanning_)
      return;
    // Opt-in radio: enabled() is already true before the first bring-up, so a
    // scan request is what starts it. Run the scan once the station starts.
    if (!initialized_ || !started_) {
      scanPending_ = true;
      if (!initialized_)
        ensureBringUp();
      return;
    }

    wifi_scan_config_t scanConfig = {};
    scanConfig.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    scanConfig.scan_time.active.min = 100;
    scanConfig.scan_time.active.max = 300;

    if (esp_wifi_scan_start(&scanConfig, false) == ESP_OK)
      scanning_ = true;
  }

  bool scanning() const override { return scanning_ || scanPending_; }
  int scanCount() const override { return scanCount_; }

  gea::framework::network::WifiNetwork networkAt(int index) const override {
    if (index < 0 || index >= scanCount_)
      return {};
    return {
        stringOrEmpty(scanSsids_[index]),
        scanRssi_[index],
        scanSecured_[index] != 0,
    };
  }

  std::vector<gea::framework::network::WifiNetwork>
  scanResults() const override {
    std::vector<gea::framework::network::WifiNetwork> results;
    results.reserve(scanCount_ > 0 ? static_cast<std::size_t>(scanCount_) : 0);
    for (int i = 0; i < scanCount_; i++)
      results.push_back(networkAt(i));
    return results;
  }

private:
  // Gives ssid_ and password_ to the running driver and connects. Returns false,
  // without connecting, if the driver refuses the configuration.
  bool applyCredentials(bool reconnect) {
    wifi_config_t wifiConfig = {};
    setCredentials(&wifiConfig, ssid_, password_);
    // A join can fail just as the app turns Wi-Fi off. The radio stays off then.
    if (!started_ && enabled_ && esp_wifi_start() == ESP_OK)
      started_ = true;
    if (reconnect)
      disconnectStation();
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wifiConfig);
    // A lost connection the event loop handled in between can have started a
    // new attempt. Stop it and try once more.
    if (err == ESP_ERR_WIFI_STATE && reconnect) {
      disconnectStation();
      err = esp_wifi_set_config(WIFI_IF_STA, &wifiConfig);
    }
    if (err != ESP_OK) {
      ESP_LOGW(kTag, "the driver refused the station config: %s",
               esp_err_to_name(err));
      return false;
    }
    if (ssid_[0] != '\0')
      ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
    return true;
  }

  // Disconnects for a caller that then sets the station up itself. The event
  // this causes must not reconnect (see takeOwnDisconnect()).
  void disconnectStation() {
    {
      std::lock_guard<std::mutex> lock(ownDisconnectMutex_);
      ownDisconnects_++;
      ownDisconnectAtUs_ = esp_timer_get_time();
    }
    if (esp_wifi_disconnect() != ESP_OK) {
      // The station isn't started, so no event comes.
      std::lock_guard<std::mutex> lock(ownDisconnectMutex_);
      if (ownDisconnects_ > 0)
        ownDisconnects_--;
    }
  }

  // Whether a disconnect event comes from disconnectStation(). Reconnecting on
  // it would race the caller: the station would start connecting to the old
  // network, and the caller's esp_wifi_set_config would fail. An access point
  // that drops the station can cause the same reason, ASSOC_LEAVE, and then the
  // station does have to reconnect. Disconnecting an idle station may cause no
  // event at all, so a disconnect is only remembered for kOwnDisconnectUs, and
  // only until the station is connected again.
  bool takeOwnDisconnect() {
    std::lock_guard<std::mutex> lock(ownDisconnectMutex_);
    if (ownDisconnects_ > 0 &&
        esp_timer_get_time() - ownDisconnectAtUs_ > kOwnDisconnectUs)
      ownDisconnects_ = 0;
    if (ownDisconnects_ == 0)
      return false;
    ownDisconnects_--;
    return true;
  }

  // Whether the station is connected with the join's configuration, so that an
  // address that arrives now belongs to the join. The previous network's address
  // event can still be queued when a join starts. Call with joinMutex_ held.
  bool onJoinNetwork() const {
    wifi_config_t config = {};
    wifi_ap_record_t ap = {};
    if (esp_wifi_get_config(WIFI_IF_STA, &config) != ESP_OK ||
        esp_wifi_sta_get_ap_info(&ap) != ESP_OK)
      return false;
    return std::strncmp(reinterpret_cast<const char *>(config.sta.ssid), ssid_,
                        sizeof(config.sta.ssid)) == 0 &&
           std::strncmp(reinterpret_cast<const char *>(config.sta.password),
                        password_, sizeof(config.sta.password)) == 0;
  }

  static bool readStoredFlag() {
    nvs_handle_t handle;
    if (nvs_open(kStoreNamespace, NVS_READONLY, &handle) != ESP_OK)
      return false;
    std::uint8_t value = 0;
    const esp_err_t err = nvs_get_u8(handle, kStoredKey, &value);
    nvs_close(handle);
    return err == ESP_OK && value == 1;
  }

  // Call from a stack in internal RAM: NVS writes turn off the PSRAM cache.
  void eraseStoredNetwork() {
    nvs_handle_t handle;
    if (nvs_open(kStoreNamespace, NVS_READWRITE, &handle) == ESP_OK) {
      nvs_erase_key(handle, kStoredKey);
      nvs_erase_key(handle, kStoredSsidKey);
      nvs_erase_key(handle, kStoredPasswordKey);
      nvs_commit(handle);
      nvs_close(handle);
    }
    storedFlag_.store(0, std::memory_order_relaxed);
  }

  // Reads the stored network into ssid_ and password_. Returns false, and leaves
  // both empty, if there is none.
  bool readStoredCredentials() {
    nvs_handle_t handle;
    if (nvs_open(kStoreNamespace, NVS_READONLY, &handle) != ESP_OK)
      return false;
    std::size_t ssidLength = sizeof(ssid_);
    std::size_t passwordLength = sizeof(password_);
    const bool read =
        nvs_get_str(handle, kStoredSsidKey, ssid_, &ssidLength) == ESP_OK &&
        nvs_get_str(handle, kStoredPasswordKey, password_, &passwordLength) ==
            ESP_OK &&
        ssid_[0] != '\0';
    nvs_close(handle);
    if (!read) {
      ssid_[0] = '\0';
      password_[0] = '\0';
    }
    return read;
  }

  // Call after esp_wifi_init, which loads the driver's stored configuration.
  bool loadStoredNetwork() {
    const bool stored = readStoredFlag();
    storedFlag_.store(stored ? 1 : 0, std::memory_order_relaxed);
    if (!stored)
      return false;
    if (readStoredCredentials())
      return true;
    // The flag is set, but the network's name and password aren't stored next
    // to it. Use the network in the driver's own storage.
    wifi_config_t config = {};
    if (esp_wifi_get_config(WIFI_IF_STA, &config) != ESP_OK ||
        config.sta.ssid[0] == 0)
      return false;
    std::memcpy(ssid_, config.sta.ssid, sizeof(config.sta.ssid));
    ssid_[sizeof(config.sta.ssid)] = '\0';
    std::memcpy(password_, config.sta.password, sizeof(config.sta.password));
    password_[sizeof(config.sta.password)] = '\0';
    return true;
  }

  // Runs on the event loop task when a join gets its address.
  void storeNetwork() {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(kStoreNamespace, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
      err = nvs_set_str(handle, kStoredSsidKey, ssid_);
      if (err == ESP_OK)
        err = nvs_set_str(handle, kStoredPasswordKey, password_);
      if (err == ESP_OK)
        err = nvs_set_u8(handle, kStoredKey, 1);
      if (err == ESP_OK)
        err = nvs_commit(handle);
      nvs_close(handle);
    }
    if (err == ESP_OK)
      storedFlag_.store(1, std::memory_order_relaxed);
    else
      ESP_LOGW(kTag, "storing the network failed: %s", esp_err_to_name(err));
  }

  void startJoinTimer(double timeoutMs) {
    if (!joinTimer_) {
      const esp_timer_create_args_t args = {
          .callback = &WifiStation::joinTimedOut,
          .arg = this,
          .dispatch_method = ESP_TIMER_TASK,
          .name = "wifi_join",
          .skip_unhandled_events = true,
      };
      if (esp_timer_create(&args, &joinTimer_) != ESP_OK)
        return;
    }
    esp_timer_stop(joinTimer_);
    const double ms = timeoutMs > 0 ? timeoutMs : 20000;
    esp_timer_start_once(joinTimer_, static_cast<std::uint64_t>(ms) * 1000);
  }

  static void joinTimedOut(void *arg) {
    auto *self = static_cast<WifiStation *>(arg);
    const char *code = "timeout";
    {
      std::lock_guard<std::mutex> lock(self->joinMutex_);
      if (!self->joinActive_)
        return;
      if (self->joinAssociated_)
        code = "no-ip";
      else if (self->joinRefusal_ == JoinRefusal::WrongPassword)
        code = "wrong-password";
      else if (self->joinRefusal_ == JoinRefusal::NoAccessPoint)
        code = "no-ap-found";
    }
    self->failJoin(code);
  }

  // Ends a running join without a result. `goBack`: the station's network is
  // again the one from before the join.
  void clearJoin(bool goBack = false) {
    std::lock_guard<std::mutex> lock(joinMutex_);
    if (goBack && joinActive_)
      restorePreviousNetwork();
    joinActive_ = false;
    failed_ = false;
    lastError_.store("", std::memory_order_relaxed);
    if (joinTimer_)
      esp_timer_stop(joinTimer_);
  }

  void recordFailure(const char *code) {
    std::lock_guard<std::mutex> lock(joinMutex_);
    joinActive_ = false;
    failed_ = true;
    lastError_.store(code, std::memory_order_relaxed);
    if (joinTimer_)
      esp_timer_stop(joinTimer_);
  }

  // Call with joinMutex_ held, while a join is running.
  void restorePreviousNetwork() {
    std::snprintf(ssid_, sizeof(ssid_), "%s", previousSsid_);
    std::snprintf(password_, sizeof(password_), "%s", previousPassword_);
    previousSsid_[0] = '\0';
    previousPassword_[0] = '\0';
  }

  // Ends a running join with an error and goes back to the network the station
  // used before it.
  void failJoin(const char *code) {
    {
      std::lock_guard<std::mutex> lock(joinMutex_);
      if (!joinActive_)
        return;
      joinActive_ = false;
      failed_ = true;
      lastError_.store(code, std::memory_order_relaxed);
      if (joinTimer_)
        esp_timer_stop(joinTimer_);
      restorePreviousNetwork();
    }
    ESP_LOGW(kTag, "WiFi join failed: %s", code);
    if (initialized_ && started_)
      applyCredentials(true);
  }

  static void copyWifiString(std::uint8_t *destination,
                             std::size_t destinationSize, const char *source) {
    std::memset(destination, 0, destinationSize);
    if (!source)
      return;

    std::size_t length = 0;
    while (length < destinationSize && source[length] != '\0')
      length++;
    std::memcpy(destination, source, length);
  }

  static void setCredentials(wifi_config_t *config, const char *ssid,
                             const char *password) {
    copyWifiString(config->sta.ssid, sizeof(config->sta.ssid), ssid);
    copyWifiString(config->sta.password, sizeof(config->sta.password),
                   password);
  }

  static std::string stringOrEmpty(const char *value) {
    return value ? std::string(value) : std::string();
  }

  static void eventHandler(void *arg, esp_event_base_t eventBase,
                           std::int32_t eventId, void *eventData) {
    static_cast<WifiStation *>(arg)->handleEvent(eventBase, eventId, eventData);
  }

  void handleEvent(esp_event_base_t eventBase, std::int32_t eventId,
                   void *eventData) {
    if (eventBase == WIFI_EVENT && eventId == WIFI_EVENT_STA_STOP) {
      resetConnection();
      xEventGroupSetBits(eventGroup_, kStoppedBit);
    } else if (eventBase == WIFI_EVENT && eventId == WIFI_EVENT_STA_START) {
      // A scan requested before the radio was up runs first; the connect
      // follows from SCAN_DONE so the two do not contend for the radio.
      if (scanPending_) {
        scanPending_ = false;
        scan();
        if (scanning_) {
          connectAfterScan_ = true;
          return;
        }
      }
      if (enabled_ && ssid_[0] != '\0')
        esp_wifi_connect();
    } else if (eventBase == WIFI_EVENT &&
               eventId == WIFI_EVENT_STA_CONNECTED) {
      // Events come in order, so an own disconnect from before this connection
      // has had its event or gets none, and the next event is the access
      // point's. Unless the station has already disconnected itself again.
      wifi_ap_record_t ap = {};
      if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        std::lock_guard<std::mutex> ownLock(ownDisconnectMutex_);
        ownDisconnects_ = 0;
      }
      std::lock_guard<std::mutex> lock(joinMutex_);
      if (joinActive_)
        joinAssociated_ = true;
    } else if (eventBase == WIFI_EVENT &&
               eventId == WIFI_EVENT_STA_DISCONNECTED) {
      const auto *event =
          static_cast<const wifi_event_sta_disconnected_t *>(eventData);
      const std::uint8_t reason = event ? event->reason : 0;
      resetConnection();
      xEventGroupSetBits(eventGroup_, kDisconnectedBit);
      // The callers of disconnectStation() connect themselves or stay off. Its
      // disconnect has the reason ASSOC_LEAVE if the station was associated, and
      // STA_LEAVING if it was still connecting.
      if ((reason == WIFI_REASON_ASSOC_LEAVE ||
           reason == WIFI_REASON_STA_LEAVING) &&
          takeOwnDisconnect())
        return;
      if (enabled_)
        ESP_LOGW(kTag, "WiFi disconnected (reason %u), retrying...",
                 static_cast<unsigned>(reason));
      const char *refused = nullptr;
      {
        std::lock_guard<std::mutex> lock(joinMutex_);
        const JoinRefusal refusal = refusalFor(reason);
        if (joinActive_ && refusal != JoinRefusal::None) {
          joinAssociated_ = false;
          joinRefusals_ = refusal == joinRefusal_ ? joinRefusals_ + 1 : 1;
          joinRefusal_ = refusal;
          if (joinRefusals_ >= kJoinRefusals &&
              refusal == JoinRefusal::WrongPassword)
            refused = "wrong-password";
          else if (joinRefusals_ >= kJoinRefusals &&
                   refusal == JoinRefusal::NoAccessPoint)
            refused = "no-ap-found";
        }
      }
      if (refused) {
        failJoin(refused);
        return;
      }
      if (enabled_ && ssid_[0] != '\0')
        esp_wifi_connect();
    } else if (eventBase == IP_EVENT && eventId == IP_EVENT_STA_GOT_IP) {
      auto *event = static_cast<ip_event_got_ip_t *>(eventData);
      bool store = false;
      {
        std::lock_guard<std::mutex> lock(joinMutex_);
        if (joinActive_) {
          // The previous network's address. Keep waiting for the join's own.
          if (!onJoinNetwork()) {
            ESP_LOGW(kTag, "WiFi: an address from before the join, ignored");
            return;
          }
          joinActive_ = false;
          store = joinStore_;
          lastError_.store("", std::memory_order_relaxed);
          previousSsid_[0] = '\0';
          previousPassword_[0] = '\0';
          if (joinTimer_)
            esp_timer_stop(joinTimer_);
        }
        failed_ = false;
      }
      ESP_LOGI(kTag, "Connected! IP: " IPSTR, IP2STR(&event->ip_info.ip));
      if (store)
        storeNetwork();
      debugState_.store(6, std::memory_order_relaxed);
      std::snprintf(ip_, sizeof(ip_), IPSTR, IP2STR(&event->ip_info.ip));
      connected_ = true;
      xEventGroupSetBits(eventGroup_, kConnectedBit);
      // Association can finish after init()'s bounded wait has returned. Start
      // the deferred OTA/diagnostics services on the actual address event too;
      // NetworkServices ignores this until Runtime has supplied its policy.
      gea::framework::services::NetworkServices::startDeferredServers();
    } else if (eventBase == WIFI_EVENT && eventId == WIFI_EVENT_SCAN_DONE) {
      handleScanDone();
      if (connectAfterScan_) {
        connectAfterScan_ = false;
        if (enabled_ && ssid_[0] != '\0')
          esp_wifi_connect();
      }
    }
  }

  // Safe at every failed init step. A later manual enable starts clean.
  bool startupFailed(const char *step, esp_err_t err) {
    ESP_LOGE(kTag, "%s failed (%s), continuing without Wi-Fi", step, esp_err_to_name(err));
    debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);
    debugState_.store(4, std::memory_order_relaxed);
    enabled_ = false;
    scanPending_ = false;
    connectAfterScan_ = false;
    if (initialized_)
      ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_deinit());
    clearStation();
    // The station is gone, so this only reports the error to a running join.
    failJoin("unavailable");
    return false;
  }

  void stopStation() {
    xEventGroupClearBits(eventGroup_, kStoppedBit | kDisconnectedBit);
    const bool hadAddress = connected_;
    const esp_err_t disconnected = esp_wifi_disconnect();
    if (hadAddress && disconnected == ESP_OK) {
      // DHCP removes the address on the TCP/IP task. Let that finish
      // while the station is still running. A lost link may already
      // have delivered this event, so the stop fence remains mandatory.
      xEventGroupWaitBits(eventGroup_, kDisconnectedBit, pdFALSE, pdFALSE,
                          pdMS_TO_TICKS(1000));
    }
    const esp_err_t stopped = esp_wifi_stop();
    if (stopped != ESP_OK && stopped != ESP_ERR_WIFI_NOT_STARTED) {
      ESP_ERROR_CHECK_WITHOUT_ABORT(stopped);
      return;
    }
    started_ = false;
    // The default STA handlers run before ours on the event loop. Their
    // synchronous lwIP calls must finish before the driver is destroyed.
    // esp_wifi_stop() alone does not wait for those handlers.
    if (stopped == ESP_OK &&
        !(xEventGroupWaitBits(eventGroup_, kStoppedBit, pdFALSE, pdFALSE,
                              pdMS_TO_TICKS(2000)) & kStoppedBit)) {
      ESP_LOGE(kTag, "Station stop event pending; keeping driver allocated");
      return;
    }
    // Full deinit to RECLAIM WiFi's DMA-capable internal RAM — esp_wifi_stop
    // alone leaves the ~50-60 KB of buffers allocated. Tear down in reverse
    // of init() (deinit -> unregister handlers -> destroy netif -> delete
    // event group) so a later re-enable (ensureBringUp -> init()) re-creates
    // everything cleanly with no double-register/double-create.
    const esp_err_t deinit = esp_wifi_deinit();
    if (deinit != ESP_OK) {
      ESP_ERROR_CHECK_WITHOUT_ABORT(deinit);
      return;
    }
    clearStation();
    // Release the staging-budget reservation so the display grows its
    // staging buffers back now that WiFi's internal RAM is freed.
    gea::platform::display::Display::reserveInternal(0);
  }

  void clearStation() {
    if (evtAnyId_) {
      esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                            evtAnyId_);
      evtAnyId_ = nullptr;
    }
    if (evtGotIp_) {
      esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                            evtGotIp_);
      evtGotIp_ = nullptr;
    }
    if (netif_) {
      esp_netif_destroy_default_wifi(netif_);
      netif_ = nullptr;
    }
    if (eventGroup_) {
      vEventGroupDelete(eventGroup_);
      eventGroup_ = nullptr;
    }
    started_ = false;
    initialized_ = false;
    resetConnection();
  }

  void resetConnection() {
    connected_ = false;
    rssi_ = 0;
    std::snprintf(ip_, sizeof(ip_), "0.0.0.0");
  }

  void handleScanDone() {
    std::uint16_t found = 0;
    if (esp_wifi_scan_get_ap_num(&found) != ESP_OK) {
      scanning_ = false;
      return;
    }

    std::uint16_t toRead = found > kScanMax ? kScanMax : found;
    if (toRead > 0) {
      std::uint16_t actual = toRead;
      if (esp_wifi_scan_get_ap_records(&actual, scanRecords_) != ESP_OK) {
        esp_wifi_clear_ap_list();
        scanning_ = false;
        return;
      }
      toRead = actual;
    }

    for (int i = 0; i < toRead; i++) {
      std::snprintf(scanSsids_[i], sizeof(scanSsids_[i]), "%s",
                    reinterpret_cast<const char *>(scanRecords_[i].ssid));
      scanRssi_[i] = scanRecords_[i].rssi;
      scanSecured_[i] = scanRecords_[i].authmode == WIFI_AUTH_OPEN ? 0 : 1;
    }
    scanCount_ = toRead;
    scanning_ = false;
  }

  bool initializeRadio() {
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
#if CONFIG_ESP_WIFI_ENABLED
    // Keep the fixed RX DMA pool small enough to leave room for BLE, the
    // CO5300 SPI bus, and the HTTP task on this S3.
    // TCP OTA is the primary bulk receive path. Buy its receive depth with the
    // DYNAMIC frames, not the static ones: static RX frames are permanent
    // internal DMA allocations (1600 B each) taken from the same few tens of
    // KiB the display staging needs, while dynamic frames are allocated on
    // demand and land in PSRAM under CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP.
    // Sixteen dynamic frames match the widened TCP receive window. Duplex
    // streaming apps can raise both pools below: queued TCP pbufs retain
    // dynamic RX buffers, so those apps need headroom for ACK, DNS, and ARP
    // traffic too.
    cfg.static_rx_buf_num = 4;
    cfg.dynamic_rx_buf_num = 16;
#if defined(GEA_EMBEDDED_WIFI_STATIC_RX_BUFFERS)
    cfg.static_rx_buf_num = GEA_EMBEDDED_WIFI_STATIC_RX_BUFFERS;
#endif
#if defined(GEA_EMBEDDED_WIFI_DYNAMIC_RX_BUFFERS)
    cfg.dynamic_rx_buf_num = GEA_EMBEDDED_WIFI_DYNAMIC_RX_BUFFERS;
#endif
    // With AMPDU RX, ESP-IDF recommends static RX >= the block-ack window
    // for throughput and compatibility; streaming apps should use >= 8.
    cfg.rx_ba_win = 8;
    // Preserve the configured TX pools and aggregation. A one-frame DMA pool
    // plus one cached packet cannot carry microphone uploads alongside the
    // ACKs for incoming audio: wlanif returns ERR_MEM and TCP waits for retry.
    // Board sdkconfig owns these capacities, not this shared driver.
#if defined(GEA_EMBEDDED_WIFI_STATIC_TX_BUFFERS)
    cfg.static_tx_buf_num = GEA_EMBEDDED_WIFI_STATIC_TX_BUFFERS;
#endif
#if defined(GEA_EMBEDDED_WIFI_CACHE_TX_BUFFERS)
    // Duplex streams need room for uploads and receive ACKs at the same
    // time. Cache overflow otherwise drops packets into TCP's RTO path.
    cfg.cache_tx_buf_num = GEA_EMBEDDED_WIFI_CACHE_TX_BUFFERS;
#endif
    cfg.mgmt_sbuf_num = 6;
    // Give the blob's "wifi" task a stack it can authenticate on.
    applyTaskStackOverride(&cfg);
#endif // CONFIG_ESP_WIFI_ENABLED — native RX-buf/osi tuning; remote (P4/C6)
       // uses defaults esp_wifi_init wants ~50 KB of DMA-capable internal RAM.
       // The display's elastic-RAM shrink (reserveInternal in ensureBringUp)
       // frees it, but the shrink is applied by the frame task and can lose the
       // race against this first allocation — a one-shot init then leaves WiFi
       // down forever. Retry with backoff so a transiently tight heap doesn't
       // become permanent.
    ESP_LOGW(
        kTag,
        "pre-wifi-init heap: dma[free=%u largest=%u] int8[free=%u largest=%u]",
        static_cast<unsigned>(
            heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)),
        static_cast<unsigned>(heap_caps_get_largest_free_block(
            MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)),
        static_cast<unsigned>(
            heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
        static_cast<unsigned>(heap_caps_get_largest_free_block(
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
    debugDmaFree_.store(
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
        std::memory_order_relaxed);
    debugDmaLargest_.store(
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
        std::memory_order_relaxed);
    // A failed esp_wifi_init can retain partial internal allocations. Retrying
    // against the same memory state compounds pressure and cannot succeed; the
    // outer bring-up scheduler is responsible for preparing memory first.
#if GEA_EMBEDDED_EXTCONN_WIRELESS
    // Once per boot: it resets the coprocessor and loads its firmware.
    static bool coprocessorUp = false;
    if (!coprocessorUp) {
      esp_extconn_config_t extconn = ESP_EXTCONN_CONFIG_DEFAULT();
      const esp_err_t up = esp_extconn_init(&extconn);
      if (up != ESP_OK) {
        debugLastError_.store(static_cast<int>(up), std::memory_order_relaxed);
        debugState_.store(4, std::memory_order_relaxed);
        ESP_LOGE(kTag, "WiFi coprocessor did not come up (%s); continuing without WiFi",
                 esp_err_to_name(up));
        scanPending_ = false;
        return false;
      }
      coprocessorUp = true;
    }
#endif
    // At info level the driver logs the network's name whenever it connects.
    esp_log_level_set("wifi", ESP_LOG_WARN);
    const esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);
      debugState_.store(4, std::memory_order_relaxed);
      ESP_LOGE(kTag, "esp_wifi_init failed (%s); continuing without WiFi",
               esp_err_to_name(err));
      scanPending_ = false;
      return false;
    }
    // storeNetwork() stores the networks an app wants to keep, so the driver
    // doesn't write its configuration to flash.
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    initialized_ = true;
    return true;
  }

  void ensureBringUp() {
#ifdef GEA_EMBEDDED_WIFI_DISABLED
    return;
#endif
    if (initialized_ || bringingUp_ || bringUpDeferred_)
      return;
    // Always reserve display staging RAM before allocating the transient
    // worker. App-level configure() runs during generated top-level code,
    // before the frame scheduler has necessarily applied a pending display
    // resize; an immediate worker could reach esp_wifi_init with only ~8 KB DMA
    // free. The configure path runs on the app/frame task, so apply the resize
    // here before deferring the stack-hungry native initialization to its
    // worker.
    gea::platform::display::Display::reserveInternal(56 * 1024);
    gea::platform::display::Display::applyPendingInternalReserve();
    if (startBringUpWorker()) {
      // The generated app task has the top FreeRTOS priority. Yield once to the
      // equally prioritized worker so Wi-Fi claims the released DMA RAM before
      // mount() resumes and native UI allocations reuse it.
      taskYIELD();
      return;
    }
    bringUpDeferred_ = true;
    bringUpDeferFrames_ = 0;
    debugState_.store(3, std::memory_order_relaxed);
    scheduleDeferredBringUp();
  }

  // Create the transient internal-stack bring-up worker. esp_wifi_init +
  // esp_netif setup are stack-hungry (the original boot path ran them on the
  // 32 KB main task; 8 KB overflowed, 24 KB left no contiguous internal block
  // for esp_wifi_init's own driver-task stack), so 16 KB is the tuned margin,
  // freed as soon as bring-up ends. Returns false if the stack can't be
  // allocated, so the caller can free RAM and retry instead of giving up.
  bool startBringUpWorker() {
    bringingUp_ = true;
    // 10 KB (was 13/16 KB): this stack is held in internal RAM THROUGHOUT
    // esp_wifi_init, so it bounds the largest contiguous DMA block esp_wifi can
    // carve for its own buffers. On maps the static esf_buf pool now fits, but
    // the next esp_wifi alloc needs > the ~11 KB largest free block, which the
    // 16 KB worker caps. esp_wifi_init's call depth needs > 8 KB (8 KB
    // overflowed historically), so 10 KB keeps a 2 KB margin while returning
    // another 3 KB to the DMA heap for BLE + WiFi coexistence.
    const BaseType_t ok =
        xTaskCreateWithCaps(&WifiStation::bringUpTrampoline, "wifi_up", 10240,
                            this, configMAX_PRIORITIES - 1, nullptr,
                            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (ok != pdPASS) {
      bringingUp_ = false;
      return false;
    }
    bringUpDeferred_ = false;
    debugState_.store(2, std::memory_order_relaxed);
    return true;
  }

  void scheduleDeferredBringUp() {
    if (!bringUpRetryTimer_) {
      const esp_timer_create_args_t args = {
          .callback = &WifiStation::deferredBringUpTimer,
          .arg = this,
          .dispatch_method = ESP_TIMER_TASK,
          .name = "wifi_retry",
          .skip_unhandled_events = true,
      };
      if (esp_timer_create(&args, &bringUpRetryTimer_) != ESP_OK) {
        bringUpDeferred_ = false;
        enabled_ = false;
        gea::platform::display::Display::reserveInternal(0);
        ESP_LOGE(kTag, "wifi bring-up retry timer create failed");
        return;
      }
    }
    if (!esp_timer_is_active(bringUpRetryTimer_)) {
      // Keep ticking until retryDeferredBringUp() either creates the worker
      // or reaches its bounded timeout. A one-shot timer cannot safely rely on
      // re-arming itself while its callback is still considered active: the
      // active check can suppress the re-arm after the very first tick.
      if (esp_timer_start_periodic(bringUpRetryTimer_, 50 * 1000) != ESP_OK) {
        bringUpDeferred_ = false;
        enabled_ = false;
        gea::platform::display::Display::reserveInternal(0);
        ESP_LOGE(kTag, "wifi bring-up retry timer start failed");
      }
    }
  }

  static void deferredBringUpTimer(void *arg) {
    static_cast<WifiStation *>(arg)->retryDeferredBringUp();
  }

  // After a failed worker create armed the staging shrink, give the frame task
  // a few frames to apply it, then retry independently of application polling.
  // Gives up after roughly three seconds and releases the reservation.
  void retryDeferredBringUp() {
    if (!bringUpDeferred_ || initialized_ || bringingUp_) {
      if (bringUpRetryTimer_ && esp_timer_is_active(bringUpRetryTimer_)) {
        esp_timer_stop(bringUpRetryTimer_);
      }
      return;
    }
    bringUpDeferFrames_++;
    if (bringUpDeferFrames_ >= 3 && startBringUpWorker()) {
      if (bringUpRetryTimer_ && esp_timer_is_active(bringUpRetryTimer_)) {
        esp_timer_stop(bringUpRetryTimer_);
      }
      return;
    }
    if (bringUpDeferFrames_ > 60) {
      if (bringUpRetryTimer_ && esp_timer_is_active(bringUpRetryTimer_)) {
        esp_timer_stop(bringUpRetryTimer_);
      }
      bringUpDeferred_ = false;
      enabled_ = false;
      gea::platform::display::Display::reserveInternal(0);
      ESP_LOGE(kTag, "wifi bring-up worker create failed after staging shrink; "
                     "WiFi unavailable");
      failJoin("unavailable");
      return;
    }
  }

  static void bringUpTrampoline(void *arg) {
    // Runs on this transient worker's internal-RAM stack: esp_wifi_init reads
    // calibration from NVS, which disables the flash cache (PSRAM unreachable),
    // so the bring-up must not run on the app's PSRAM stack. Deferred to here
    // so WiFi is only initialized when an app actually enables it.
    auto *self = static_cast<WifiStation *>(arg);
    // Elastic-RAM arbiter: free internal RAM for esp_wifi_init's DMA buffers by
    // shrinking the display's staging buffers first, then give the frame task a
    // few frames to apply the shrink before we allocate. Released on disable.
    gea::platform::display::Display::reserveInternal(56 * 1024);
    const bool connected = self->init();
    if (connected)
      gea::framework::services::NetworkServices::startDeferredServers();
    // Bring-up has finished allocating WiFi and server resources. Release
    // the temporary reservation so display staging can grow to whatever
    // now fits; retaining it pins every connected app to two-row transfers.
    gea::platform::display::Display::reserveInternal(0);
    self->bringingUp_ = false;
    vTaskDeleteWithCaps(nullptr);
  }

public:
  int debugState() const { return debugState_.load(std::memory_order_relaxed); }
  int debugLastError() const {
    return debugLastError_.load(std::memory_order_relaxed);
  }
  std::uint32_t debugDmaFree() const {
    return debugDmaFree_.load(std::memory_order_relaxed);
  }
  std::uint32_t debugDmaLargest() const {
    return debugDmaLargest_.load(std::memory_order_relaxed);
  }

private:
  EventGroupHandle_t eventGroup_ = nullptr;
  std::atomic<bool> connected_{false};
#ifdef GEA_EMBEDDED_WIFI_DISABLED
  std::atomic<bool> enabled_{false};
#else
  std::atomic<bool> enabled_{true};
#endif
  bool initialized_ = false;
  bool bringingUp_ = false;
  // Deferred bring-up state: set when a worker create fails for lack of
  // internal RAM and we've armed a staging shrink to retry once the RAM frees
  // up.
  bool bringUpDeferred_ = false;
  int bringUpDeferFrames_ = 0;
  esp_timer_handle_t bringUpRetryTimer_ = nullptr;
  std::atomic<int> debugState_{0};
  std::atomic<int> debugLastError_{0};
  std::atomic<std::uint32_t> debugDmaFree_{0};
  std::atomic<std::uint32_t> debugDmaLargest_{0};
  bool started_ = false;
  esp_netif_t *netif_ = nullptr;
  // The running join and the result of the last one.
  std::mutex joinMutex_;
  bool joinActive_ = false;
  bool joinStore_ = false;
  bool joinAssociated_ = false;
  JoinRefusal joinRefusal_ = JoinRefusal::None;
  int joinRefusals_ = 0;
  bool failed_ = false;
  std::atomic<const char *> lastError_{""};
  std::atomic<int> storedFlag_{-1};
  esp_timer_handle_t joinTimer_ = nullptr;
  char previousSsid_[33] = "";
  char previousPassword_[65] = "";
  // Own disconnects whose event has not come yet, and the time of the last one
  // (takeOwnDisconnect()).
  std::mutex ownDisconnectMutex_;
  int ownDisconnects_ = 0;
  std::int64_t ownDisconnectAtUs_ = 0;
  // DNS uses one lwIP UDP PCB on the existing tcpip thread: no socket slot,
  // worker task, permanent packet buffer, or extra task stack.
  udp_pcb *dnsPcb_ = nullptr;
  std::uint32_t dnsAddress_ = 0;
  bool dnsStartResult_ = false;

  static void startDnsOnTcpip(void *context) {
    auto &self = *static_cast<WifiStation *>(context);
    self.dnsPcb_ = udp_new_ip_type(IPADDR_TYPE_V4);
    if (!self.dnsPcb_)
      return;
    ip_addr_t address{};
    IP_SET_TYPE_VAL(address, IPADDR_TYPE_V4);
    ip4_addr_set_u32(ip_2_ip4(&address), self.dnsAddress_);
    if (udp_bind(self.dnsPcb_, &address, 53) != ERR_OK) {
      udp_remove(self.dnsPcb_);
      self.dnsPcb_ = nullptr;
      return;
    }
    udp_recv(self.dnsPcb_, &WifiStation::receiveDns, &self);
    self.dnsStartResult_ = true;
  }

  static void stopDnsOnTcpip(void *context) {
    auto &self = *static_cast<WifiStation *>(context);
    if (self.dnsPcb_)
      udp_remove(self.dnsPcb_);
    self.dnsPcb_ = nullptr;
  }

  static void receiveDns(void *context, udp_pcb *pcb, pbuf *packet,
                         const ip_addr_t *peer, u16_t port) {
    if (!packet)
      return;
    auto &self = *static_cast<WifiStation *>(context);
    if (packet->tot_len >= 12 && packet->tot_len <= 512) {
      std::uint8_t query[512];
      pbuf_copy_partial(packet, query, packet->tot_len, 0);
      auto *response = pbuf_alloc(PBUF_TRANSPORT, 512, PBUF_RAM);
      if (response) {
        const auto count = gea::framework::network::captiveDnsReply(
            query, packet->tot_len,
            reinterpret_cast<const std::uint8_t *>(&self.dnsAddress_),
            static_cast<std::uint8_t *>(response->payload), 512);
        if (count) {
          pbuf_realloc(response, static_cast<u16_t>(count));
          udp_sendto(pcb, response, peer, port);
        }
        pbuf_free(response);
      }
    }
    pbuf_free(packet);
  }

  esp_netif_t *apNetif_ = nullptr;
  wifi_mode_t previousApMode_ = WIFI_MODE_NULL;
  bool apOwnsRadio_ = false;
  esp_event_handler_instance_t evtAnyId_ = nullptr;
  esp_event_handler_instance_t evtGotIp_ = nullptr;
  int rssi_ = 0;
  char ssid_[33] = "";
  char password_[65] = "";
  char ip_[16] = "0.0.0.0";
  char mac_[18] = "";
  bool scanning_ = false;
  bool scanPending_ = false;
  bool connectAfterScan_ = false;
  int scanCount_ = 0;
  char scanSsids_[kScanMax][33]{};
  int scanRssi_[kScanMax]{};
  int scanSecured_[kScanMax]{};
  wifi_ap_record_t scanRecords_[kScanMax]{};
};

// Explicit driver registration. MUST be called from a TU that is always linked
// (the runtime boot path). Until 2026-05-28, this lived in an anonymous-
// namespace global-ctor pattern (`WifiDriverRegistration` + static instance),
// which compiled fine but the resulting archive entry was never pulled into
// the final ELF: ESP-IDF puts every source under `main/CMakeLists.txt` into
// one `libmain.a` archive, and three different files all named `wifi.cpp`
// (this one, lib/gea-embedded/wifi.cpp, lib/gea-embedded/host/wifi.cpp) all
// archived as `wifi.cpp.obj`. Symbol-driven archive linking only pulls an obj
// in when something external references its symbols; the static-init global
// here has no external references, so this obj was dropped, leaving
// `NullWifiDriver` as the active driver — `init()` returned false instantly,
// `enabled()` always reported false, `setEnabled()` was a no-op.
void registerDriver() {
  ::gea::framework::network::WifiAdapter::setDriver(&WifiStation::instance());
}

namespace wifi_debug {
int state() { return WifiStation::instance().debugState(); }
int lastError() { return WifiStation::instance().debugLastError(); }
std::uint32_t dmaFree() { return WifiStation::instance().debugDmaFree(); }
std::uint32_t dmaLargest() { return WifiStation::instance().debugDmaLargest(); }
} // namespace wifi_debug

} // namespace gea::targets::esp32::wifi
