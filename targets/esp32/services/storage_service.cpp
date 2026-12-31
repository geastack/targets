#include "services/storage_service.h"
#include "platform/file_cache.h"

#include "esp_err.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <string>

#if defined(GEA_STORAGE_SPIFFS)
#include "esp_partition.h"
#include "esp_spiffs.h"
// A board whose `storage` partition is LittleFS links joltwallet/littlefs.
#if __has_include("esp_littlefs.h")
#include "esp_littlefs.h"
#define GEA_STORAGE_HAS_LITTLEFS 1
#endif
#endif

namespace gea::framework::services {

namespace {

constexpr const char *kTag = "gea_esp32_storage";
constexpr const char *kNamespace = "gea";
// Single NVS blob holding the whole app-facing localStorage set. A blob (not a
// str) so values may be arbitrary length and contain NUL. Distinct key from any
// device-setting string (e.g. "default_app"), so they coexist in one namespace.
constexpr const char *kLocalStorageKey = "ls_kv";

#if defined(GEA_STORAGE_SPIFFS)
// Persist the whole localStorage blob to a file on a dedicated `storage`
// partition (LittleFS or SPIFFS) on the main flash. The stock NVS partition is
// only 24KB (shared with BLE bonds) and fills up, silently dropping saved
// config/profiles on reboot; a flash filesystem has real room. Targets without a `storage`
// partition (or without GEA_STORAGE_SPIFFS) keep using the NVS blob below.
constexpr const char *kStorageBase = "/storage";
constexpr const char *kStoragePartition = "storage";
constexpr const char *kKvPath = "/storage/ls_kv.blob";
bool g_storage_ok = false;

bool flashStorageMounted() { return g_storage_ok; }
#endif

} // namespace

bool StorageService::init() {
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  if (ret != ESP_OK) {
    ESP_LOGE(kTag, "NVS init failed: %s", esp_err_to_name(ret));
    return false;
  }
#if defined(GEA_STORAGE_SPIFFS)
  // A base shared by several boards compiles this in for all of them; only a
  // partition table that carries `storage` gets the mount. Its subtype picks
  // the filesystem: LittleFS where the board's table says so, else SPIFFS.
  // SPIFFS on a 16MB partition took ~3s to rewrite a small file (the AMOLED
  // 2.06 relay config); LittleFS is the faster choice for new tables.
  const esp_partition_t *partition =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, kStoragePartition);
  if (!partition)
    return true;
  const char *fsName = "SPIFFS";
  esp_err_t sret = ESP_ERR_NOT_SUPPORTED;
  if (partition->subtype == ESP_PARTITION_SUBTYPE_DATA_LITTLEFS) {
    fsName = "LittleFS";
#if defined(GEA_STORAGE_HAS_LITTLEFS)
    esp_vfs_littlefs_conf_t conf = {};
    conf.base_path = kStorageBase;
    conf.partition_label = kStoragePartition;
    conf.format_if_mount_failed = true;
    conf.dont_mount = false;
    sret = esp_vfs_littlefs_register(&conf);
#else
    ESP_LOGE(kTag, "storage partition is LittleFS but this build has no esp_littlefs");
#endif
  } else if (partition->subtype == ESP_PARTITION_SUBTYPE_DATA_SPIFFS) {
    esp_vfs_spiffs_conf_t conf = {};
    conf.base_path = kStorageBase;
    conf.partition_label = kStoragePartition;
    conf.max_files = 4;
    conf.format_if_mount_failed = true;
    sret = esp_vfs_spiffs_register(&conf);
  } else {
    return true;
  }
  g_storage_ok = (sret == ESP_OK);
  gea::platform::storage::setFallbackMountProvider(&flashStorageMounted);
  if (g_storage_ok) {
    std::size_t total = 0, used = 0;
    esp_err_t info = ESP_FAIL;
#if defined(GEA_STORAGE_HAS_LITTLEFS)
    if (partition->subtype == ESP_PARTITION_SUBTYPE_DATA_LITTLEFS)
      info = esp_littlefs_info(kStoragePartition, &total, &used);
    else
#endif
      info = esp_spiffs_info(kStoragePartition, &total, &used);
    if (info == ESP_OK)
      ESP_LOGI(kTag, "%s mounted: %u/%u bytes used", fsName,
               static_cast<unsigned>(used), static_cast<unsigned>(total));
  } else {
    ESP_LOGW(kTag, "%s mount failed: %s (localStorage falls back to NVS)", fsName,
             esp_err_to_name(sret));
  }
#endif
  return true;
}

bool StorageService::getString(const char *key, char *buf, unsigned capacity) {
  if (!key || !buf || capacity == 0)
    return false;
  nvs_handle_t handle;
  if (nvs_open(kNamespace, NVS_READONLY, &handle) != ESP_OK)
    return false;
  std::size_t len = capacity;
  const esp_err_t err = nvs_get_str(handle, key, buf, &len);
  nvs_close(handle);
  return err == ESP_OK;
}

bool StorageService::setString(const char *key, const char *value) {
  if (!key || !value)
    return false;
  nvs_handle_t handle;
  if (nvs_open(kNamespace, NVS_READWRITE, &handle) != ESP_OK)
    return false;
  esp_err_t err = nvs_set_str(handle, key, value);
  if (err == ESP_OK)
    err = nvs_commit(handle);
  nvs_close(handle);
  if (err != ESP_OK)
    ESP_LOGW(kTag, "setString(%s) failed: %s", key, esp_err_to_name(err));
  return err == ESP_OK;
}

bool StorageService::loadKv(std::string &out) {
  out.clear();
#if defined(GEA_STORAGE_SPIFFS)
  if (g_storage_ok) {
    FILE *f = std::fopen(kKvPath, "rb");
    if (!f)
      return true; // no file yet == empty store (not an error)
    std::fseek(f, 0, SEEK_END);
    const long n = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (n > 0) {
      out.resize(static_cast<std::size_t>(n));
      const std::size_t rd =
          std::fread(out.data(), 1, static_cast<std::size_t>(n), f);
      if (rd != static_cast<std::size_t>(n))
        out.resize(rd);
    }
    std::fclose(f);
    return true;
  }
#endif
  nvs_handle_t handle;
  if (nvs_open(kNamespace, NVS_READONLY, &handle) != ESP_OK)
    return false;
  std::size_t len = 0;
  esp_err_t err = nvs_get_blob(handle, kLocalStorageKey, nullptr, &len);
  if (err == ESP_OK && len > 0) {
    out.resize(len);
    err = nvs_get_blob(handle, kLocalStorageKey, out.data(), &len);
    if (err != ESP_OK)
      out.clear();
  }
  nvs_close(handle);
  return err == ESP_OK;
}

void StorageService::saveKv(const std::string &blob) {
#if defined(GEA_STORAGE_SPIFFS)
  if (g_storage_ok) {
    if (blob.empty()) {
      std::remove(kKvPath);
      return;
    }
    FILE *f = std::fopen(kKvPath, "wb");
    if (!f) {
      ESP_LOGW(kTag, "saveKv: fopen(%s) failed", kKvPath);
      return;
    }
    const std::size_t wr = std::fwrite(blob.data(), 1, blob.size(), f);
    std::fclose(f);
    if (wr != blob.size())
      ESP_LOGW(kTag, "saveKv: short write %u/%u", static_cast<unsigned>(wr),
               static_cast<unsigned>(blob.size()));
    return;
  }
#endif
  nvs_handle_t handle;
  if (nvs_open(kNamespace, NVS_READWRITE, &handle) != ESP_OK)
    return;
  esp_err_t err = blob.empty() ? nvs_erase_key(handle, kLocalStorageKey)
                               : nvs_set_blob(handle, kLocalStorageKey,
                                              blob.data(), blob.size());
  // Erasing a never-written key is fine — still commit so the store is durable.
  if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND)
    err = nvs_commit(handle);
  nvs_close(handle);
  if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
    ESP_LOGW(kTag, "saveKv failed: %s", esp_err_to_name(err));
}

bool StorageService::factoryReset(bool formatStorage) {
  // This also deinitializes NVS, and nothing opens it again before a restart.
  esp_err_t err = nvs_flash_erase();
  bool ok = err == ESP_OK;
  if (!ok)
    ESP_LOGE(kTag, "factory reset: NVS erase failed: %s", esp_err_to_name(err));
#if defined(GEA_STORAGE_SPIFFS)
  const esp_partition_t *partition = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, kStoragePartition);
  const bool spiffs =
      partition && partition->subtype == ESP_PARTITION_SUBTYPE_DATA_SPIFFS;
#if defined(GEA_STORAGE_HAS_LITTLEFS)
  const bool littlefs =
      partition && partition->subtype == ESP_PARTITION_SUBTYPE_DATA_LITTLEFS;
#else
  constexpr bool littlefs = false;
#endif
  if (spiffs || littlefs) {
    // When the partition could not be mounted, localStorage's file from an
    // earlier boot may still be on it.
    bool erased =
        g_storage_ok && (std::remove(kKvPath) == 0 || errno == ENOENT);
    if (formatStorage) {
      // Unmount first. A format that fails on a mounted partition leaves
      // /storage on memory that is already freed.
      g_storage_ok = false;
#if defined(GEA_STORAGE_HAS_LITTLEFS)
      if (littlefs) {
        esp_vfs_littlefs_unregister(kStoragePartition);
        err = esp_littlefs_format(kStoragePartition);
      }
#endif
      if (spiffs) {
        esp_vfs_spiffs_unregister(kStoragePartition);
        err = esp_spiffs_format(kStoragePartition);
      }
      erased = err == ESP_OK;
    }
    if (!erased) {
      ESP_LOGE(kTag, "factory reset: files may remain in %s", kStorageBase);
      ok = false;
    }
  }
#else
  (void)formatStorage;
#endif
  return ok;
}

} // namespace gea::framework::services
