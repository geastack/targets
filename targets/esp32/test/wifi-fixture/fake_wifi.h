// The part of ESP-IDF that connectivity/wifi.cpp uses, for wifi-join.cpp.
// Functions without a body here are the simulated radio, timers and flash.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using esp_err_t = int;
inline constexpr esp_err_t ESP_OK = 0, ESP_ERR_NO_MEM = 0x101, ESP_ERR_INVALID_STATE = 0x103, ESP_ERR_NVS_NOT_FOUND = 0x1102;
inline constexpr esp_err_t ESP_ERR_WIFI_NOT_STARTED = 0x3002, ESP_ERR_WIFI_STATE = 0x3006, ESP_ERR_WIFI_NOT_CONNECT = 0x300f;
inline const char *esp_err_to_name(esp_err_t) { return "error"; }
#define ESP_ERROR_CHECK(x) do { if ((x) != ESP_OK) std::abort(); } while (0)
#define ESP_ERROR_CHECK_WITHOUT_ABORT(x) ((void)(x))

enum { ESP_LOG_WARN = 2 };
inline void esp_log_level_set(const char *, int) {}
#define FAKE_LOG(tag, format, ...) do { if (std::getenv("GEA_TEST_LOG")) std::printf("%s: " format "\n", tag __VA_OPT__(, ) __VA_ARGS__); } while (0)
#define ESP_LOGE FAKE_LOG
#define ESP_LOGW FAKE_LOG
#define ESP_LOGI FAKE_LOG

enum { MALLOC_CAP_INTERNAL = 1, MALLOC_CAP_8BIT = 2, MALLOC_CAP_DMA = 4 };
inline std::size_t heap_caps_get_free_size(unsigned) { return 0; }
inline std::size_t heap_caps_get_largest_free_block(unsigned) { return 0; }
enum { ESP_MAC_WIFI_STA, ESP_MAC_WIFI_SOFTAP };
inline esp_err_t esp_read_mac(std::uint8_t *, int) { return ESP_OK; }

// FreeRTOS. A created task runs at once, on the caller's stack.
using BaseType_t = int;
using EventBits_t = std::uint32_t;
using EventGroupHandle_t = EventBits_t *;
inline constexpr EventBits_t BIT0 = 1, BIT1 = 2, BIT2 = 4, BIT3 = 8;
inline constexpr int pdFALSE = 0, pdPASS = 1, configMAX_PRIORITIES = 25;
#define pdMS_TO_TICKS(ms) (ms)
#define taskYIELD() ((void)0)
inline BaseType_t xTaskCreateWithCaps(void (*task)(void *), const char *, unsigned, void *arg, int, void *, unsigned) {
  task(arg);
  return pdPASS;
}
inline void vTaskDeleteWithCaps(void *) {}
inline EventGroupHandle_t xEventGroupCreate() { return new EventBits_t(0); }
inline void vEventGroupDelete(EventGroupHandle_t group) { delete group; }
inline void xEventGroupSetBits(EventGroupHandle_t group, EventBits_t bits) { *group |= bits; }
inline void xEventGroupClearBits(EventGroupHandle_t group, EventBits_t bits) { *group &= ~bits; }
EventBits_t xEventGroupWaitBits(EventGroupHandle_t, EventBits_t, int, int, unsigned);

using esp_timer_handle_t = struct FakeTimer *;
enum { ESP_TIMER_TASK };
struct esp_timer_create_args_t {
  void (*callback)(void *);
  void *arg;
  int dispatch_method;
  const char *name;
  bool skip_unhandled_events;
};
std::int64_t esp_timer_get_time();
esp_err_t esp_timer_create(const esp_timer_create_args_t *, esp_timer_handle_t *);
esp_err_t esp_timer_start_once(esp_timer_handle_t, std::uint64_t us);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t, std::uint64_t us);
esp_err_t esp_timer_stop(esp_timer_handle_t);
bool esp_timer_is_active(esp_timer_handle_t);

using esp_event_base_t = const char *;
using esp_event_handler_instance_t = void *;
using esp_event_handler_t = void (*)(void *, esp_event_base_t, std::int32_t, void *);
inline constexpr char WIFI_EVENT[] = "WIFI_EVENT", IP_EVENT[] = "IP_EVENT";
inline constexpr std::int32_t ESP_EVENT_ANY_ID = -1;
enum { WIFI_EVENT_SCAN_DONE = 1, WIFI_EVENT_STA_START, WIFI_EVENT_STA_STOP, WIFI_EVENT_STA_CONNECTED, WIFI_EVENT_STA_DISCONNECTED };
enum { IP_EVENT_STA_GOT_IP };
inline esp_err_t esp_event_loop_create_default() { return ESP_OK; }
esp_err_t esp_event_handler_instance_register(esp_event_base_t, std::int32_t, esp_event_handler_t, void *arg,
                                              esp_event_handler_instance_t *);
esp_err_t esp_event_handler_instance_unregister(esp_event_base_t, std::int32_t, esp_event_handler_instance_t);

struct esp_netif_t {};
struct esp_ip4_addr_t { std::uint32_t addr; };
struct ip_event_got_ip_t { struct { esp_ip4_addr_t ip; } ip_info; };
#define IPSTR "%d.%d.%d.%d"
#define IP2STR(ip) int((ip)->addr & 255), int((ip)->addr >> 8 & 255), int((ip)->addr >> 16 & 255), int((ip)->addr >> 24)
inline esp_err_t esp_netif_init() { return ESP_OK; }
struct esp_netif_config_t {};
#define ESP_NETIF_DEFAULT_WIFI_STA() {}
inline esp_netif_t *esp_netif_new(const esp_netif_config_t *) { static esp_netif_t station; return &station; }
inline esp_err_t esp_netif_attach_wifi_station(esp_netif_t *) { return ESP_OK; }
inline esp_err_t esp_wifi_set_default_wifi_sta_handlers() { return ESP_OK; }
inline void esp_netif_destroy_default_wifi(void *) {}

enum wifi_mode_t { WIFI_MODE_NULL, WIFI_MODE_STA };
enum wifi_interface_t { WIFI_IF_STA, WIFI_IF_AP };
enum { WIFI_PS_NONE, WIFI_STORAGE_FLASH, WIFI_STORAGE_RAM, WIFI_SCAN_TYPE_ACTIVE, WIFI_AUTH_OPEN };
enum { // esp_wifi_types_generic.h
  WIFI_REASON_ASSOC_LEAVE = 8, WIFI_REASON_MIC_FAILURE = 14, WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT = 15,
  WIFI_REASON_802_1X_AUTH_FAILED = 23, WIFI_REASON_STA_LEAVING = 36, WIFI_REASON_NO_AP_FOUND = 201,
  WIFI_REASON_AUTH_FAIL = 202, WIFI_REASON_HANDSHAKE_TIMEOUT = 204, WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY = 210,
  WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD = 211, WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD = 212,
};
struct wifi_init_config_t {};
#define WIFI_INIT_CONFIG_DEFAULT() {}
struct wifi_config_t { struct { std::uint8_t ssid[32], password[64]; } sta; };
struct wifi_ap_record_t { std::uint8_t ssid[33]; int rssi; int authmode; };
struct wifi_scan_config_t { int scan_type; struct { struct { unsigned min, max; } active; } scan_time; };
struct wifi_event_sta_disconnected_t { std::uint8_t reason; };
esp_err_t esp_wifi_init(const wifi_init_config_t *);
esp_err_t esp_wifi_deinit();
esp_err_t esp_wifi_stop();
inline esp_err_t esp_wifi_set_mode(wifi_mode_t) { return ESP_OK; }
inline esp_err_t esp_wifi_set_ps(int) { return ESP_OK; }
inline esp_err_t esp_wifi_set_storage(int) { return ESP_OK; }
inline esp_err_t esp_wifi_get_mac(wifi_interface_t, std::uint8_t *) { return ESP_OK; }
inline esp_err_t esp_wifi_scan_start(const wifi_scan_config_t *, bool) { return ESP_OK; }
inline esp_err_t esp_wifi_scan_stop() { return ESP_OK; }
inline esp_err_t esp_wifi_scan_get_ap_num(std::uint16_t *count) { *count = 0; return ESP_OK; }
inline esp_err_t esp_wifi_scan_get_ap_records(std::uint16_t *, wifi_ap_record_t *) { return ESP_OK; }
inline esp_err_t esp_wifi_clear_ap_list() { return ESP_OK; }
esp_err_t esp_wifi_start();
esp_err_t esp_wifi_connect();
esp_err_t esp_wifi_disconnect();
esp_err_t esp_wifi_set_config(wifi_interface_t, const wifi_config_t *);
esp_err_t esp_wifi_get_config(wifi_interface_t, wifi_config_t *);
esp_err_t esp_wifi_sta_get_ap_info(wifi_ap_record_t *);

using nvs_handle_t = std::uint32_t;
enum { NVS_READONLY, NVS_READWRITE };
esp_err_t nvs_open(const char *space, int mode, nvs_handle_t *);
esp_err_t nvs_get_str(nvs_handle_t, const char *key, char *value, std::size_t *length);
esp_err_t nvs_set_str(nvs_handle_t, const char *key, const char *value);
esp_err_t nvs_get_u8(nvs_handle_t, const char *key, std::uint8_t *value);
esp_err_t nvs_set_u8(nvs_handle_t, const char *key, std::uint8_t value);
esp_err_t nvs_erase_key(nvs_handle_t, const char *key);
esp_err_t nvs_erase_all(nvs_handle_t);
inline esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
inline void nvs_close(nvs_handle_t) {}

// lwIP, only for the captive portal's name server, which no test starts.
using u16_t = std::uint16_t;
struct ip_addr_t { std::uint32_t addr; };
struct pbuf { void *payload; u16_t tot_len; };
struct udp_pcb {};
enum { ERR_OK, PBUF_TRANSPORT, PBUF_RAM, IPADDR_TYPE_V4 };
#define IP_SET_TYPE_VAL(address, type) ((void)(address))
inline ip_addr_t *ip_2_ip4(ip_addr_t *address) { return address; }
inline void ip4_addr_set_u32(ip_addr_t *address, std::uint32_t value) { address->addr = value; }
inline udp_pcb *udp_new_ip_type(int) { return nullptr; }
inline int udp_bind(udp_pcb *, const ip_addr_t *, u16_t) { return ERR_OK; }
inline void udp_recv(udp_pcb *, void (*)(void *, udp_pcb *, pbuf *, const ip_addr_t *, u16_t), void *) {}
inline void udp_remove(udp_pcb *) {}
inline int udp_sendto(udp_pcb *, pbuf *, const ip_addr_t *, u16_t) { return ERR_OK; }
inline pbuf *pbuf_alloc(int, u16_t, int) { return nullptr; }
inline void pbuf_realloc(pbuf *, u16_t) {}
inline void pbuf_free(pbuf *) {}
inline u16_t pbuf_copy_partial(const pbuf *, void *, u16_t, u16_t) { return 0; }
inline int tcpip_callback_wait(void (*callback)(void *), void *arg) { callback(arg); return ERR_OK; }
