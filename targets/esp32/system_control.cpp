// The app's `System` API on ESP32: restart and factory reset.
#include "host/system_control.h"

#include "host/storage.h"
#include "platform/internal_stack.h"
#include "services/storage_service.h"
#include "wifi.h"

#include "esp_log.h"
#include "esp_system.h"

#include <exception>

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
  bool ok = false;
  try {
    // Stop Wi-Fi first: its driver keeps NVS handles open.
    gea::framework::network::wifi().setEnabled(false);
    gea::platform::onInternalStack([&] {
      ok = gea::framework::services::StorageService::factoryReset(formatStorage);
    });
  } catch (const std::exception &error) {
    // No internal RAM for the flash worker. localStorage stays as it is:
    // saving a change needs the same worker.
    ESP_LOGE(kTag, "factory reset: %s", error.what());
    return false;
  }
  // Restart without flushing: localStorage's copy in RAM still has the old
  // values.
  if (ok)
    esp_restart();
  // The app runs on. Its next localStorage write would save the old values
  // with the new one.
  gea::host::Storage.clear();
  return false;
}

} // namespace gea::host::system_control
