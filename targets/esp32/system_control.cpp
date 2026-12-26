// The app's `System` API on ESP32: version, device id, restart, factory reset.
#include "host/system_control.h"

#include "host/storage.h"
#include "platform/internal_stack.h"
#include "services/storage_service.h"
#include "wifi.h"

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"

#include <cstdint>
#include <cstdio>

// Set by the gea_framework component from the app's package.json.
#ifndef GEA_EMBEDDED_APP_VERSION
#define GEA_EMBEDDED_APP_VERSION ""
#endif

namespace gea::host::system_control {

namespace {
constexpr const char *kTag = "gea_system";
}

std::string firmwareVersion() { return GEA_EMBEDDED_APP_VERSION; }

std::string deviceId() {
  std::uint8_t mac[6] = {};
  if (esp_efuse_mac_get_default(mac) != ESP_OK)
    return {};
  char text[13] = {};
  std::snprintf(text, sizeof(text), "%02x%02x%02x%02x%02x%02x", mac[0], mac[1],
                mac[2], mac[3], mac[4], mac[5]);
  return text;
}

bool restart() {
  // localStorage writes are normally saved at the next frame.
  gea::host::Storage.flushPending();
  esp_restart();
  return false;
}

bool factoryReset(bool formatStorage) {
  // Stop Wi-Fi first: its driver keeps NVS handles open.
  gea::framework::network::wifi().setEnabled(false);
  bool ok = false;
  gea::platform::onInternalStack([&] {
    ok = gea::framework::services::StorageService::factoryReset(formatStorage);
  });
  if (!ok)
    ESP_LOGE(kTag, "factory reset incomplete; restarting anyway");
  // Restart without flushing: localStorage's copy in RAM still has the old
  // values, and the next frame would write them back.
  esp_restart();
  return false;
}

} // namespace gea::host::system_control
