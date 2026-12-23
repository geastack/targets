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

constexpr const char *kTag = "wifi";
constexpr int kScanMax = 20;
constexpr EventBits_t kConnectedBit = BIT0;
constexpr EventBits_t kFailBit = BIT1;

// configure() and scan() hand their driver work to the default event loop, so
// it runs on the event task in order with the Wi-Fi events, and one task makes
// every disconnect, config, scan and connect decision. kRequestConnect is the
// event task's own: a connect queued behind the events raised before it.
// kRequestCheckAttempt comes from the attempt timer. The app cannot fill the
// queue with requests: the driver waits for room to post its events, and an
// esp_wifi_ call on the event task waits on the driver.
ESP_EVENT_DEFINE_BASE(GEA_WIFI_STATION_REQUEST);
enum : std::int32_t {
  kRequestConfigure,
  kRequestScan,
  kRequestConnect,
  kRequestCheckAttempt,
  kRequestCount
};
constexpr std::uint64_t kRefusedRequestRetryUs = 50 * 1000;
constexpr std::uint64_t kAttemptCheckUs = 10 * 1000 * 1000;
constexpr int kMaxAttemptChecks = 3;
// One value, so a reader never sees a scan between two flags.
enum class ScanState { idle, pending, running };
struct ConfigureRequest {
  char ssid[33];
  char password[65];
};

} // namespace

class WifiStation final : public gea::framework::network::WifiDriver {
public:
  static WifiStation &instance() {
    static WifiStation station;
    return station;
  }

  bool init() override {
    // init() may be re-entered after a failed esp_wifi_init (the bring-up
    // worker retries); only create what a previous attempt didn't leave behind.
    if (!eventGroup_)
      eventGroup_ = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    // The default event loop may already exist when WiFi is brought up lazily
    // after boot; tolerate ESP_ERR_INVALID_STATE rather than aborting.
    {
      const esp_err_t loopErr = esp_event_loop_create_default();
      if (loopErr != ESP_OK && loopErr != ESP_ERR_INVALID_STATE)
        ESP_ERROR_CHECK(loopErr);
    }
    if (!netif_)
      netif_ = esp_netif_create_default_wifi_sta();

    if (!initializeRadio())
      return false;

    ESP_ERROR_CHECK(createStationTimers());
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &WifiStation::eventHandler, this,
        &evtAnyId_));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &WifiStation::eventHandler, this,
        &evtGotIp_));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        GEA_WIFI_STATION_REQUEST, ESP_EVENT_ANY_ID, &WifiStation::eventHandler,
        this, &evtRequest_));

    {
      // configure() stores credentials until the station has started with
      // them, and queues requests from then on.
      std::lock_guard<std::mutex> lock(credentialsMutex_);
      // Keep credentials set via configure(); fall back to the build-time
      // defaults only when none were provided before this (deferred) bring-up.
      if (ssid_[0] == '\0') {
        std::snprintf(ssid_, sizeof(ssid_), "%s", GEA_EMBEDDED_WIFI_SSID);
        std::snprintf(password_, sizeof(password_), "%s",
                      GEA_EMBEDDED_WIFI_PASSWORD);
      }
      wifi_config_t wifiConfig = {};
      setCredentials(&wifiConfig, ssid_, password_);
      ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
      ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifiConfig));
      ESP_ERROR_CHECK(esp_wifi_start());
      started_ = true;
      requestsReady_.store(true, std::memory_order_release);
    }
    // A switch still queued when WiFi was turned off, and a scan() that found
    // the station not started after STA_START had run.
    if (switchQueued_)
      queueRequest(kRequestConfigure);
    if (scanState_ == ScanState::pending)
      queueRequest(kRequestScan);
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
      endScan(ScanState::pending);
      connectAfterScan_ = false;
      if (apNetif_ || apOwnsRadio_)
        stopAccessPoint();
      if (!initialized_)
        return;
      // Stop taking requests before the driver goes. Unregistering leaves the
      // requests already queued in the event loop. A switch still queued stays
      // queued, and the next bring-up applies it.
      requestsReady_.store(false, std::memory_order_release);
      if (evtRequest_) {
        esp_event_handler_instance_unregister(GEA_WIFI_STATION_REQUEST,
                                              ESP_EVENT_ANY_ID, evtRequest_);
        evtRequest_ = nullptr;
      }
      esp_timer_stop(requestTimer_);
      esp_timer_stop(attemptTimer_);
      refusedRequests_ = 0;
      attemptChecks_ = 0;
      attemptLive_ = false;
      associated_ = false;
      if (scanState_ == ScanState::running) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_scan_stop());
        endScan(ScanState::running);
      }
      ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_disconnect());
      ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_stop());
      // Full deinit to RECLAIM WiFi's DMA-capable internal RAM — esp_wifi_stop
      // alone leaves the ~50-60 KB of buffers allocated. Tear down in reverse
      // of init() (deinit -> unregister handlers -> destroy netif -> delete
      // event group) so a later re-enable (ensureBringUp -> init()) re-creates
      // everything cleanly with no double-register/double-create.
      ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_deinit());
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
      // Release the staging-budget reservation so the display grows its
      // staging buffers back now that WiFi's internal RAM is freed.
      gea::platform::display::Display::reserveInternal(0);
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
    // STA_START connects.
  }

  // A network switch configure() queued is not connected yet, whatever the
  // previous network still reports. The event task resets the connection
  // before it clears the request, so the request is read first.
  bool connected() const override { return !switchQueued_ && connected_; }

  int rssi() override {
    wifi_ap_record_t ap = {};
    if (connected() && esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
      rssi_ = ap.rssi;
    return connected() ? rssi_ : 0;
  }

  std::string ssid() override {
    if (!connected())
      return std::string();
    wifi_ap_record_t ap = {};
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK && ap.ssid[0] != '\0')
      return std::string(reinterpret_cast<const char *>(ap.ssid));
    std::lock_guard<std::mutex> lock(credentialsMutex_);
    return stringOrEmpty(ssid_);
  }

  std::string ip() const override {
    return connected() ? stringOrEmpty(ip_) : std::string("0.0.0.0");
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
    // The driver's buffer sizes. It judges the password itself: WEP keys are
    // shorter than WPA's 8 characters.
    if (ssid.size() > 32 || password.size() > 64) {
      ESP_LOGE(kTag, "WiFi credentials rejected: SSID up to 32 bytes, "
               "password up to 64");
      debugLastError_.store(static_cast<int>(ESP_ERR_INVALID_ARG),
                            std::memory_order_relaxed);
      return;
    }
    if (apOwnsRadio_) {
      stopAccessPoint();
    }
    enabled_ = true;

    ConfigureRequest request{};
    std::snprintf(request.ssid, sizeof(request.ssid), "%s", ssid.c_str());
    std::snprintf(request.password, sizeof(request.password), "%s",
                  password.c_str());
    bool bringUp = false;
    {
      std::lock_guard<std::mutex> lock(credentialsMutex_);
      // WiFi not up yet (opt-in): init() starts the station with these
      // credentials, so storing them is enough. They replace a switch still
      // queued from before WiFi was turned off.
      bringUp = !requestsReady_.load(std::memory_order_acquire);
      if (bringUp) {
        debugState_.store(1, std::memory_order_relaxed);
        std::snprintf(ssid_, sizeof(ssid_), "%s", request.ssid);
        std::snprintf(password_, sizeof(password_), "%s", request.password);
        switchQueued_ = false;
        resetConnection();
      } else {
        // The network the station is on changes nothing. Any other request
        // is a pending switch from here until the event task applies it. A
        // request already queued applies the newest network.
        if (connected() && std::strcmp(request.ssid, ssid_) == 0 &&
            std::strcmp(request.password, password_) == 0)
          return;
        requestedNetwork_ = request;
        if (switchQueued_.exchange(true))
          return;
      }
    }
    if (bringUp) {
      ensureBringUp();
      return;
    }
    queueRequest(kRequestConfigure);
  }

  void scan() override {
    // The setup access point's radio has no station to scan with.
    ScanState idle = ScanState::idle;
    if (!enabled_ || apOwnsRadio_ ||
        !scanState_.compare_exchange_strong(idle, ScanState::pending))
      return;
    // Opt-in radio: enabled() is already true before the first bring-up, so a
    // scan request is what starts it. STA_START or the request below runs it,
    // whichever comes first.
    if (!initialized_ || !started_) {
      if (!initialized_)
        ensureBringUp();
      return;
    }
    queueRequest(kRequestScan);
  }

  bool scanning() const override { return scanState_ != ScanState::idle; }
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
    if (eventBase == GEA_WIFI_STATION_REQUEST) {
      if (eventId == kRequestConfigure)
        applyConfigure();
      else if (eventId == kRequestScan)
        runScan();
      else if (eventId == kRequestConnect)
        resumeConnection();
      else if (eventId == kRequestCheckAttempt)
        checkAttempt();
      return;
    }
    if (eventBase == WIFI_EVENT && eventId == WIFI_EVENT_STA_START) {
      // A scan requested before the radio was up runs first; the connect
      // follows from SCAN_DONE so the two do not contend for the radio, or
      // now if the scan cannot start. scanning() stays true throughout.
      if (scanState_ == ScanState::pending) {
        if (enabled_ && startScan() == ESP_OK) {
          connectAfterScan_ = true;
          return;
        }
        endScan(ScanState::pending);
      }
      resumeConnection();
    } else if (eventBase == WIFI_EVENT &&
               eventId == WIFI_EVENT_STA_DISCONNECTED) {
      // A disconnect from another network than the one the station joins is
      // the network left's, which esp_wifi_remote can deliver after the next
      // connect.
      const auto *event =
          static_cast<wifi_event_sta_disconnected_t *>(eventData);
      if (event->ssid_len != 0 &&
          (event->ssid_len != std::strlen(ssid_) ||
           std::memcmp(event->ssid, ssid_, event->ssid_len) != 0))
        return;
      resetConnection();
      associated_ = false;
      // Only the live attempt's own disconnect reconnects. leave() ends the
      // attempt before its event, and a disconnect raised before a leave is
      // handled before the rejoin() that starts the next attempt.
      if (!attemptLive_.exchange(false))
        return;
      attemptChecks_ = 0;
      if (enabled_)
        ESP_LOGW(kTag, "WiFi disconnected, retrying...");
      resumeConnection();
    } else if (eventBase == WIFI_EVENT &&
               eventId == WIFI_EVENT_STA_CONNECTED) {
      // An association is a live attempt, whoever started it. A CONNECTED
      // raised before a leave finds the station no longer associated.
      wifi_ap_record_t ap = {};
      if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        attemptLive_ = true;
        associated_ = true;
      }
    } else if (eventBase == IP_EVENT && eventId == IP_EVENT_STA_GOT_IP) {
      // An address raised before the live attempt associated belongs to the
      // network left, even one queued after the next connect.
      if (!associated_)
        return;
      auto *event = static_cast<ip_event_got_ip_t *>(eventData);
      ESP_LOGI(kTag, "Connected! IP: " IPSTR, IP2STR(&event->ip_info.ip));
      connected_ = true;
      debugState_.store(6, std::memory_order_relaxed);
      std::snprintf(ip_, sizeof(ip_), IPSTR, IP2STR(&event->ip_info.ip));
      xEventGroupSetBits(eventGroup_, kConnectedBit);
      // Association can finish after init()'s bounded wait has returned. Start
      // the deferred OTA/diagnostics services on the actual address event too;
      // NetworkServices ignores this until Runtime has supplied its policy.
      gea::framework::services::NetworkServices::startDeferredServers();
    } else if (eventBase == WIFI_EVENT && eventId == WIFI_EVENT_SCAN_DONE) {
      handleScanDone();
      if (connectAfterScan_) {
        connectAfterScan_ = false;
        resumeConnection();
      }
    }
  }

  void resetConnection() {
    connected_ = false;
    rssi_ = 0;
    std::snprintf(ip_, sizeof(ip_), "0.0.0.0");
  }

  // Every connect goes through here, one attempt at a time: a live attempt,
  // or the association it made, owns the station until its disconnect.
  void resumeConnection() {
    if (!enabled_ || ssid_[0] == '\0' || attemptLive_)
      return;
    // esp_wifi_connect() aborts a running scan: connect once it is done.
    if (scanState_ == ScanState::running) {
      connectAfterScan_ = true;
      return;
    }
    // The driver refuses a connect while an attempt is in flight
    // (ESP_ERR_WIFI_CONN on an ESP32-S3): that attempt stays live.
    const esp_err_t err = esp_wifi_connect();
    if (err == ESP_OK || err == ESP_ERR_WIFI_CONN) {
      attemptLive_ = true;
      esp_timer_stop(attemptTimer_);
      esp_timer_start_once(attemptTimer_, kAttemptCheckUs);
    } else {
      ESP_LOGE(kTag, "esp_wifi_connect failed: %s", esp_err_to_name(err));
    }
  }

  // esp_wifi_connect() can return ESP_OK and start nothing: a C6 that has not
  // handled the last disconnect yet does. An attempt still without an event
  // when its timer fires is connected again, a bounded number of times. One in
  // flight is not disturbed: its driver refuses the connect, which a P4 sees
  // as ESP_OK.
  void checkAttempt() {
    // The timer runs again: this check is left from an attempt that ended.
    if (esp_timer_is_active(attemptTimer_))
      return;
    wifi_ap_record_t ap = {};
    if (!attemptLive_ || associated_ || esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
      return;
    if (attemptChecks_ == kMaxAttemptChecks) {
      ESP_LOGE(kTag, "WiFi connect got no answer after %d retries",
               kMaxAttemptChecks);
      return;
    }
    ++attemptChecks_;
    attemptLive_ = false;
    resumeConnection();
  }

  // The event task writes the credentials; configure() reads them from the
  // app task.
  void storeCredentials(const char *ssid, const char *password) {
    std::lock_guard<std::mutex> lock(credentialsMutex_);
    std::snprintf(ssid_, sizeof(ssid_), "%s", ssid);
    std::snprintf(password_, sizeof(password_), "%s", password);
  }

  // A disconnect we ask for ends the live attempt, so its own event, raised
  // only for an associated station, reconnects nothing.
  void leave() {
    esp_timer_stop(attemptTimer_);
    attemptChecks_ = 0;
    attemptLive_ = false;
    associated_ = false;
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_disconnect());
  }

  // The connect after a leave() in the same handler, queued so the leave's
  // event and any disconnect raised before it are handled first.
  void rejoin() { queueRequest(kRequestConnect); }

  esp_err_t startScan() {
    wifi_scan_config_t scanConfig = {};
    scanConfig.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    scanConfig.scan_time.active.min = 100;
    scanConfig.scan_time.active.max = 300;
    const esp_err_t err = esp_wifi_scan_start(&scanConfig, false);
    if (err == ESP_OK)
      scanState_ = ScanState::running;
    return err;
  }

  // Ends the scan only in the state the caller handled, so a scan() requested
  // meanwhile is kept.
  void endScan(ScanState handled) {
    scanState_.compare_exchange_strong(handled, ScanState::idle);
  }

  esp_err_t createStationTimers() {
    if (!requestTimer_) {
      const esp_timer_create_args_t args = {
          .callback = &WifiStation::requestTimerFired,
          .arg = this,
          .dispatch_method = ESP_TIMER_TASK,
          .name = "wifi_request",
          .skip_unhandled_events = true,
      };
      const esp_err_t err = esp_timer_create(&args, &requestTimer_);
      if (err != ESP_OK)
        return err;
    }
    if (attemptTimer_)
      return ESP_OK;
    const esp_timer_create_args_t args = {
        .callback = &WifiStation::attemptTimerFired,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "wifi_attempt",
        .skip_unhandled_events = true,
    };
    return esp_timer_create(&args, &attemptTimer_);
  }

  static void requestTimerFired(void *arg) {
    static_cast<WifiStation *>(arg)->retryRefusedRequests();
  }

  static void attemptTimerFired(void *arg) {
    auto *self = static_cast<WifiStation *>(arg);
    if (self->requestsReady_)
      self->queueRequest(kRequestCheckAttempt);
  }

  // Hand a request to the event task without waiting. One that a full queue
  // refuses stays pending, and the timer queues it again.
  void queueRequest(std::int32_t request) {
    if (esp_event_post(GEA_WIFI_STATION_REQUEST, request, nullptr, 0, 0) ==
        ESP_OK)
      return;
    refusedRequests_.fetch_or(1u << request);
    esp_timer_start_once(requestTimer_, kRefusedRequestRetryUs);
  }

  // Each request is cleared before it is queued again, so one refused
  // meanwhile is kept. Once WiFi is off, the next bring-up queues what is
  // still pending.
  void retryRefusedRequests() {
    if (!requestsReady_)
      return;
    for (std::int32_t request = 0; request < kRequestCount; request++) {
      const std::uint32_t refused = 1u << request;
      if (refusedRequests_.fetch_and(~refused) & refused)
        queueRequest(request);
    }
  }

  // configure() on the event task, for the newest network requested.
  // ssid_/password_ are what the driver holds: a request it rejected is not
  // stored, so repeating it applies it again. The switch stops pending here:
  // connected_ now describes the network the driver holds, and only an attempt
  // started after this sets it again. A configure() from here on queues again.
  void applyConfigure() {
    // A request queued before WiFi was turned off can arrive during or after
    // the next bring-up, which applies a switch still pending itself. init()
    // holds the lock while the driver starts, so do not wait for it here.
    if (!requestsReady_)
      return;
    ConfigureRequest request;
    {
      std::lock_guard<std::mutex> lock(credentialsMutex_);
      if (!switchQueued_)
        return;
      request = requestedNetwork_;
      const bool unchanged = connected_ &&
                             std::strcmp(request.ssid, ssid_) == 0 &&
                             std::strcmp(request.password, password_) == 0;
      if (!unchanged)
        resetConnection();
      switchQueued_ = false;
      if (unchanged)
        return;
    }
    switchTo(request);
  }

  void switchTo(const ConfigureRequest &request) {
    debugState_.store(1, std::memory_order_relaxed);
    if (request.ssid[0] == '\0') {
      leave();
      storeCredentials(request.ssid, request.password);
      return;
    }
    wifi_config_t wifiConfig = {};
    setCredentials(&wifiConfig, request.ssid, request.password);
    if (!started_ && esp_wifi_start() == ESP_OK)
      started_ = true;
    // The driver rejects a config while the station is connecting.
    leave();
    const esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wifiConfig);
    if (err == ESP_OK) {
      storeCredentials(request.ssid, request.password);
    } else {
      // The driver still holds the previous network: go back to it.
      ESP_LOGE(kTag, "WiFi config for \"%s\" not applied: %s", request.ssid,
               esp_err_to_name(err));
      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);
    }
    rejoin();
  }

  // scan() on the event task. The driver refuses to scan while the station is
  // connecting, as it does in a reconnect loop to a network that is gone.
  // Pause the loop for the scan and resume it once: after the scan, or now if
  // it still cannot start. The request stays pending until the scan started
  // or failed, so scanning() stays true from scan() to SCAN_DONE.
  void runScan() {
    if (scanState_ != ScanState::pending)
      return;
    if (enabled_ && startScan() == ESP_ERR_WIFI_STATE && ssid_[0] != '\0') {
      leave();
      if (startScan() == ESP_OK)
        connectAfterScan_ = true;
      else
        rejoin();
    }
    endScan(ScanState::pending);
  }

  void handleScanDone() {
    std::uint16_t found = 0;
    if (esp_wifi_scan_get_ap_num(&found) != ESP_OK) {
      endScan(ScanState::running);
      return;
    }

    std::uint16_t toRead = found > kScanMax ? kScanMax : found;
    if (toRead > 0) {
      std::uint16_t actual = toRead;
      if (esp_wifi_scan_get_ap_records(&actual, scanRecords_) != ESP_OK) {
        esp_wifi_clear_ap_list();
        endScan(ScanState::running);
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
    endScan(ScanState::running);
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
        endScan(ScanState::pending);
        return false;
      }
      coprocessorUp = true;
    }
#endif
    const esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
      debugLastError_.store(static_cast<int>(err), std::memory_order_relaxed);
      debugState_.store(4, std::memory_order_relaxed);
      ESP_LOGE(kTag, "esp_wifi_init failed (%s); continuing without WiFi",
               esp_err_to_name(err));
      endScan(ScanState::pending);
      return false;
    }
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
        ESP_LOGE(kTag, "wifi bring-up retry timer create failed");
        return;
      }
    }
    if (!esp_timer_is_active(bringUpRetryTimer_)) {
      // Keep ticking until retryDeferredBringUp() either creates the worker
      // or reaches its bounded timeout. A one-shot timer cannot safely rely on
      // re-arming itself while its callback is still considered active: the
      // active check can suppress the re-arm after the very first tick.
      esp_timer_start_periodic(bringUpRetryTimer_, 50 * 1000);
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
      endScan(ScanState::pending);
      gea::platform::display::Display::reserveInternal(0);
      ESP_LOGE(kTag, "wifi bring-up worker create failed after staging shrink; "
                     "WiFi unavailable");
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
  bool enabled_ = false;
#else
  bool enabled_ = true;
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
  esp_event_handler_instance_t evtRequest_ = nullptr;
  std::atomic<bool> requestsReady_{false};
  // A configure() request is queued and not yet applied.
  std::atomic<bool> switchQueued_{false};
  int rssi_ = 0;
  std::mutex credentialsMutex_;
  char ssid_[33] = "";
  char password_[65] = "";
  // The newest network configure() requested. Guarded by credentialsMutex_.
  ConfigureRequest requestedNetwork_{};
  char ip_[16] = "0.0.0.0";
  char mac_[18] = "";
  // The app task and the event task both read and write these.
  std::atomic<ScanState> scanState_{ScanState::idle};
  std::atomic<bool> connectAfterScan_{false};
  // An esp_wifi_connect() or association whose disconnect has not arrived.
  std::atomic<bool> attemptLive_{false};
  // The live attempt associated, and its disconnect has not arrived.
  std::atomic<bool> associated_{false};
  // Connects the attempt timer repeated for the live attempt.
  std::atomic<int> attemptChecks_{0};
  esp_timer_handle_t attemptTimer_ = nullptr;
  // Requests a full event queue refused, one bit each.
  std::atomic<std::uint32_t> refusedRequests_{0};
  esp_timer_handle_t requestTimer_ = nullptr;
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
