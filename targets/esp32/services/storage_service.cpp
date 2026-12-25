#include "services/storage_service.h"
#include "platform/file_cache.h"
#include "nvs_virtual_hmac.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#if defined(GEA_STORAGE_SPIFFS)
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
// The app's secure byte store (gea::host::SecureStore) has a namespace of its
// own, so clear() can drop it without touching device settings.
constexpr const char *kSecureNamespace = "gea_secure";
bool g_nvs_up = false;

// Counts the entries NVS holds in flash from the raw pages. Each 4096-byte page
// starts with a 32-byte header (state, sequence number, version, CRC-32 in its
// last word) and a 32-byte table of two bits per entry. Neither is encrypted,
// even with NVS encryption. ESP-IDF's NVS documentation describes them under
// "Structure of a Page".
constexpr std::size_t kNvsPageSize = 4096;
constexpr std::size_t kNvsEntriesPerPage = 126;

bool countStoredEntries(const esp_partition_t &partition, std::size_t &count) {
  constexpr std::uint32_t kActive = 0xfffffffe, kFull = 0xfffffffc, kFreeing = 0xfffffff8;
  constexpr unsigned kWritten = 0b10;
  count = 0;
  for (std::size_t page = 0; page + kNvsPageSize <= partition.size; page += kNvsPageSize) {
    std::uint8_t head[64];
    if (esp_partition_read_raw(&partition, page, head, sizeof(head)) != ESP_OK)
      return false;
    std::uint32_t state = 0, crc = 0;
    std::memcpy(&state, head, sizeof(state));
    std::memcpy(&crc, head + 28, sizeof(crc));
    if (state != kActive && state != kFull && state != kFreeing)
      continue;
    if (crc != esp_rom_crc32_le(0xffffffff, head + 4, 24))
      continue;
    for (std::size_t entry = 0; entry < kNvsEntriesPerPage; ++entry)
      if (((head[32 + entry / 4] >> (entry % 4 * 2)) & 0b11) == kWritten)
        ++count;
  }
  return true;
}

// NVS can drop a page it failed to read and still report a successful mount.
// The values on that page then look as if they were never stored, and new data
// may be written over them. So a mount is complete only when NVS counts as many
// entries as the flash holds; `entries` is that number.
bool mountIsComplete(const esp_partition_t &partition, std::size_t &entries) {
  // A task started by the app's boot hook may write between the two counts.
  for (int attempt = 0; attempt < 3; ++attempt) {
    nvs_stats_t stats;
    if (nvs_get_stats(nullptr, &stats) == ESP_OK && countStoredEntries(partition, entries) &&
        entries == stats.used_entries)
      return true;
  }
  return false;
}

// NVS stops using a page once it fails to read or write it, and doesn't report
// that. The values on the page are then "not found", and a new value is written
// beside the old one, which can lose both at the next mount. nvs_get_stats()
// fails while there is such a page.
bool everyPageIsUsable() {
  nvs_stats_t stats;
  return g_nvs_up && nvs_get_stats(nullptr, &stats) == ESP_OK;
}

#if CONFIG_NVS_ENCRYPTION
// Whether every byte of the partition reads as erased flash.
bool isBlank(const esp_partition_t &partition) {
  std::uint8_t bytes[256];
  for (std::size_t at = 0; at < partition.size; at += sizeof(bytes)) {
    if (esp_partition_read_raw(&partition, at, bytes, sizeof(bytes)) != ESP_OK)
      return false;
    for (std::uint8_t byte : bytes)
      if (byte != 0xff)
        return false;
  }
  return true;
}
#endif

// False leaves NVS unmounted, so nothing writes over values the mount missed.
bool mountNvs() {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
      err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "NVS init failed: %s", esp_err_to_name(err));
    return false;
  }
  const esp_partition_t *partition = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, NVS_DEFAULT_PART_NAME);
  std::size_t entries = 0;
  if (!partition || !mountIsComplete(*partition, entries)) {
    ESP_LOGE(kTag, "NVS did not read every entry it holds");
    nvs_flash_deinit();
    return false;
  }
#if CONFIG_NVS_ENCRYPTION
  // The mount drops entries that do not decrypt with the keys. If none are left
  // and the partition is not blank, it was written before encryption was turned
  // on, or with other keys. Erase it, so that no plain text stays in flash.
  if (entries == 0 && !isBlank(*partition)) {
    ESP_LOGW(kTag, "NVS: nothing here reads under the encryption keys, erasing the partition");
    ESP_ERROR_CHECK(nvs_flash_erase()); // unmounts it first
    err = nvs_flash_init();
    if (err != ESP_OK) {
      ESP_LOGE(kTag, "NVS init failed after the encryption erase: %s",
               esp_err_to_name(err));
      return false;
    }
  }
#endif
  return true;
}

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
#if CONFIG_NVS_ENCRYPTION && CONFIG_NVS_SEC_KEY_PROTECT_USING_HMAC && CONFIG_EFUSE_VIRTUAL
  // ESP-IDF can't derive the NVS keys from a virtual eFuse block.
  if (!gea_nvs_register_virtual_hmac_scheme())
    ESP_LOGE(kTag, "NVS: the virtual-eFuse key scheme did not register");
#endif
  // One failed flash read should not cost the app its storage until the next
  // restart.
  g_nvs_up = false;
  for (int attempt = 0; !g_nvs_up && attempt < 3; ++attempt)
    g_nvs_up = mountNvs();
  if (!g_nvs_up)
    return false;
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

StorageService::SecureRead StorageService::secureGet(const char *key,
                                                     std::vector<std::uint8_t> &out) {
  out.clear();
  bool found = false;
  nvs_handle_t handle;
  esp_err_t err = nvs_open(kSecureNamespace, NVS_READONLY, &handle);
  if (err == ESP_OK) {
    std::size_t length = 0;
    err = nvs_get_blob(handle, key, nullptr, &length);
    found = err == ESP_OK;
    if (found && length > 0) {
      out.resize(length);
      err = nvs_get_blob(handle, key, out.data(), &length);
    }
    nvs_close(handle);
  }
  if (err == ESP_OK)
    return SecureRead::Found;
  out.clear();
  // Before the first value is set, the namespace isn't there either.
  if (err == ESP_ERR_NVS_NOT_FOUND && !found && everyPageIsUsable())
    return SecureRead::Absent;
  ESP_LOGE(kTag, "secure store read failed: %s", esp_err_to_name(err));
  return SecureRead::Failed;
}

bool StorageService::secureSet(const char *key, const std::uint8_t *data,
                               std::size_t size) {
  if (!everyPageIsUsable()) {
    ESP_LOGW(kTag, "secure store unavailable: NVS failed to read or write a page");
    return false;
  }
  nvs_handle_t handle;
  esp_err_t err = nvs_open(kSecureNamespace, NVS_READWRITE, &handle);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "secure store unavailable: %s", esp_err_to_name(err));
    return false;
  }
  err = nvs_set_blob(handle, key, data, size);
  if (err == ESP_OK)
    err = nvs_commit(handle);
  nvs_close(handle);
  if (err == ESP_OK && !everyPageIsUsable())
    err = ESP_ERR_INVALID_STATE;
  if (err != ESP_OK)
    ESP_LOGW(kTag, "secure store write failed: %s", esp_err_to_name(err));
  return err == ESP_OK;
}

bool StorageService::secureRemove(const char *key) {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(kSecureNamespace, NVS_READWRITE, &handle);
  if (err != ESP_OK)
    return false;
  err = nvs_erase_key(handle, key);
  if (err == ESP_OK)
    err = nvs_commit(handle);
  nvs_close(handle);
  return err == ESP_OK || (err == ESP_ERR_NVS_NOT_FOUND && everyPageIsUsable());
}

bool StorageService::secureClear() {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(kSecureNamespace, NVS_READWRITE, &handle);
  if (err != ESP_OK)
    return false;
  err = nvs_erase_all(handle);
  if (err == ESP_OK)
    err = nvs_commit(handle);
  nvs_close(handle);
  return err == ESP_OK && everyPageIsUsable();
}

bool StorageService::secureEncrypted() {
#if CONFIG_NVS_ENCRYPTION
  return g_nvs_up;
#else
  return false;
#endif
}

} // namespace gea::framework::services
