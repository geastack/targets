// The factory reset on a fake flash. factory-reset.test.mjs writes the two .inc
// files: the real sources without their ESP-IDF includes, and with localStorage
// in a file next to the program.
#include "platform/internal_stack.h"
#define ESP_PLATFORM 1
#include "host/storage.h"
#include "host/system_control.h"
#include "wifi.h"

#include <cassert>
#include <cerrno>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

using esp_err_t = int;
enum : esp_err_t {
  ESP_FAIL = -1,
  ESP_OK = 0,
  ESP_ERR_INVALID_STATE = 0x103,
  ESP_ERR_NOT_SUPPORTED = 0x106,
  ESP_ERR_NVS_NOT_INITIALIZED = 0x1101,
  ESP_ERR_NVS_NOT_FOUND = 0x1102,
  ESP_ERR_NVS_NO_FREE_PAGES = 0x110d,
  ESP_ERR_NVS_NEW_VERSION_FOUND = 0x1110,
};
enum {
  ESP_PARTITION_TYPE_DATA,
  ESP_PARTITION_SUBTYPE_ANY,
  ESP_PARTITION_SUBTYPE_DATA_FAT,
  ESP_PARTITION_SUBTYPE_DATA_SPIFFS,
  ESP_PARTITION_SUBTYPE_DATA_LITTLEFS,
  NVS_READONLY,
  NVS_READWRITE,
};
struct esp_partition_t {
  int subtype;
};

namespace {
const std::string kFile = "ls_kv.blob";

struct Flash {
  const esp_partition_t *storage = nullptr;
  bool nvsFails = false, mountFails = false, formatFails = false;
  bool noWorker = false;
  bool nvsOpen = false, nvsErased = false;
  bool registered = false, formatted = false;
  bool wifi = true;
} flash;

struct Restarted {};

template <class... Args> void espLog(const Args &...) {}

esp_err_t mountStorage(int subtype) {
  assert(flash.storage->subtype == subtype);
  flash.registered = !flash.mountFails;
  return flash.registered ? ESP_OK : ESP_FAIL;
}

esp_err_t unmountStorage(int subtype) {
  assert(flash.storage->subtype == subtype);
  if (!flash.registered)
    return ESP_ERR_INVALID_STATE;
  flash.registered = false;
  return ESP_OK;
}

esp_err_t eraseStorage(int subtype) {
  assert(flash.storage->subtype == subtype);
  // On a registered partition, a failed format leaves /storage on freed memory.
  assert(!flash.registered);
  if (flash.formatFails)
    return ESP_FAIL;
  std::filesystem::remove_all(kFile);
  flash.formatted = true;
  return ESP_OK;
}
} // namespace

#define ESP_LOGI(...) espLog(__VA_ARGS__)
#define ESP_LOGW(...) espLog(__VA_ARGS__)
#define ESP_LOGE(...) espLog(__VA_ARGS__)
#define ESP_ERROR_CHECK(call) assert((call) == ESP_OK)
const char *esp_err_to_name(esp_err_t) { return "error"; }

esp_err_t nvs_flash_init() {
  flash.nvsOpen = true;
  return ESP_OK;
}
esp_err_t nvs_flash_erase() {
  // The task that writes to flash is created on its first use, and
  // onInternalStack() throws when there is no memory for it.
  if (flash.noWorker)
    throw std::runtime_error("no worker");
  flash.nvsOpen = false;
  flash.nvsErased = !flash.nvsFails;
  return flash.nvsFails ? ESP_FAIL : ESP_OK;
}

using nvs_handle_t = int;
esp_err_t nvs_open(const char *, int, nvs_handle_t *) {
  return flash.nvsOpen ? ESP_OK : ESP_ERR_NVS_NOT_INITIALIZED;
}
void nvs_close(nvs_handle_t) {}
esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
esp_err_t nvs_erase_key(nvs_handle_t, const char *) { return ESP_OK; }
esp_err_t nvs_set_str(nvs_handle_t, const char *, const char *) { return ESP_OK; }
esp_err_t nvs_get_str(nvs_handle_t, const char *, char *, std::size_t *) {
  return ESP_ERR_NVS_NOT_FOUND;
}
esp_err_t nvs_set_blob(nvs_handle_t, const char *, const void *, std::size_t) {
  return ESP_OK;
}
esp_err_t nvs_get_blob(nvs_handle_t, const char *, void *, std::size_t *) {
  return ESP_ERR_NVS_NOT_FOUND;
}

const esp_partition_t *esp_partition_find_first(int, int, const char *) {
  return flash.storage;
}

struct esp_vfs_littlefs_conf_t {
  const char *base_path, *partition_label;
  bool format_if_mount_failed, dont_mount;
};
esp_err_t esp_vfs_littlefs_register(const esp_vfs_littlefs_conf_t *) {
  return mountStorage(ESP_PARTITION_SUBTYPE_DATA_LITTLEFS);
}
esp_err_t esp_vfs_littlefs_unregister(const char *) {
  return unmountStorage(ESP_PARTITION_SUBTYPE_DATA_LITTLEFS);
}
esp_err_t esp_littlefs_format(const char *) {
  return eraseStorage(ESP_PARTITION_SUBTYPE_DATA_LITTLEFS);
}
esp_err_t esp_littlefs_info(const char *, std::size_t *, std::size_t *) {
  return ESP_OK;
}

struct esp_vfs_spiffs_conf_t {
  const char *base_path, *partition_label;
  std::size_t max_files;
  bool format_if_mount_failed;
};
esp_err_t esp_vfs_spiffs_register(const esp_vfs_spiffs_conf_t *) {
  return mountStorage(ESP_PARTITION_SUBTYPE_DATA_SPIFFS);
}
esp_err_t esp_vfs_spiffs_unregister(const char *) {
  return unmountStorage(ESP_PARTITION_SUBTYPE_DATA_SPIFFS);
}
esp_err_t esp_spiffs_format(const char *) {
  return eraseStorage(ESP_PARTITION_SUBTYPE_DATA_SPIFFS);
}
esp_err_t esp_spiffs_info(const char *, std::size_t *, std::size_t *) {
  return ESP_OK;
}

void esp_restart() { throw Restarted{}; }

namespace gea::platform::storage {
void setFallbackMountProvider(bool (*)()) {}
} // namespace gea::platform::storage

namespace gea::framework::network {
void WifiAdapter::setEnabled(bool enabled) const { flash.wifi = enabled; }
} // namespace gea::framework::network

#include "storage_service.inc"
#include "system_control.inc"

using gea::framework::services::StorageService;
using gea::host::Storage;

// Starts the device with a token in localStorage.
void boot(const esp_partition_t *storage, bool mountFails = false) {
  flash = {};
  flash.storage = storage;
  flash.mountFails = mountFails;
  std::filesystem::remove_all(kFile);
  assert(StorageService::init());
  Storage.clear();
  Storage.setItem("token", "old");
  Storage.flushPending();
  assert(std::filesystem::exists(kFile) == flash.registered);
}

bool restartsAfterReset(bool formatStorage) {
  try {
    assert(!gea::host::SystemControl.factoryReset(formatStorage));
  } catch (const Restarted &) {
    assert(!flash.wifi && !flash.nvsOpen);
    return true;
  }
  return false;
}

// The app saves something after a failed reset, then the frame ends.
bool oldTokenComesBack() {
  Storage.setItem("note", "new");
  Storage.flushPending();
  std::ifstream file(kFile, std::ios::binary);
  const std::string saved((std::istreambuf_iterator<char>(file)), {});
  return saved.find("old") != std::string::npos;
}

int main() {
  // Nothing to format: no storage partition, or one that is not GeaStack's.
  const esp_partition_t fat{ESP_PARTITION_SUBTYPE_DATA_FAT};
  for (const esp_partition_t *storage : {(const esp_partition_t *)nullptr, &fat}) {
    boot(storage);
    assert(restartsAfterReset(true));
    assert(flash.nvsErased && !flash.formatted);
  }

  const esp_partition_t littlefs{ESP_PARTITION_SUBTYPE_DATA_LITTLEFS};
  const esp_partition_t spiffs{ESP_PARTITION_SUBTYPE_DATA_SPIFFS};
  for (const esp_partition_t *storage : {&littlefs, &spiffs}) {
    for (const bool formatStorage : {false, true}) {
      // Everything is erased.
      boot(storage);
      assert(restartsAfterReset(formatStorage));
      assert(flash.nvsErased && flash.formatted == formatStorage);
      assert(!std::filesystem::exists(kFile));

      // NVS can't be erased. The rest is erased, and a second try succeeds.
      boot(storage);
      flash.nvsFails = true;
      assert(!restartsAfterReset(formatStorage));
      assert(!std::filesystem::exists(kFile));
      assert(!oldTokenComesBack());
      flash.nvsFails = false;
      assert(restartsAfterReset(formatStorage));

      // There is no memory for the task that writes to flash.
      boot(storage);
      flash.noWorker = true;
      assert(!restartsAfterReset(formatStorage));
      assert(Storage.getItem("token") == "old");
    }

    // localStorage's file can't be deleted: a folder with a file has its name.
    boot(storage);
    std::filesystem::remove(kFile);
    std::filesystem::create_directory(kFile);
    std::ofstream(kFile + "/file") << "old";
    assert(!restartsAfterReset(false));
    assert(flash.nvsErased);
    // Formatting the partition removes it.
    assert(restartsAfterReset(true));

    // The storage partition can't be formatted, also not the second time.
    boot(storage);
    flash.formatFails = true;
    assert(!restartsAfterReset(true));
    assert(flash.nvsErased);
    assert(!oldTokenComesBack());
    assert(!restartsAfterReset(true));
    flash.formatFails = false;
    assert(restartsAfterReset(true));

    // It could not be mounted, so an older localStorage file may be on it.
    boot(storage, true);
    assert(!restartsAfterReset(false));
    assert(restartsAfterReset(true));
    assert(flash.formatted);
  }

  std::puts("A factory reset restarts only when everything was erased");
}
