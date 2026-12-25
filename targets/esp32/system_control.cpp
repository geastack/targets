// The app's `System` API on ESP32: restart and factory reset.
#include "host/system_control.h"

#include "host/storage.h"
#include "platform/internal_stack.h"
#include "services/storage_service.h"
#include "wifi.h"

#include "esp_log.h"
#include "esp_system.h"

namespace gea::host::system_control {

namespace {
constexpr const char *kTag = "gea_system";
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
