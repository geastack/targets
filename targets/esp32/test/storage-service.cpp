// StorageService over the real NVS and a flash in memory whose reads and writes
// can fail: a start never erases what it could not read, and a value that could
// not be read is never reported as one that was never set.
#include "services/storage_service.h"

#include "esp_err.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "nvs_flash.h"
#include "spi_flash_mmap.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <utility>
#include <vector>

using gea::framework::services::StorageService;
using Read = StorageService::SecureRead;
using Bytes = std::vector<std::uint8_t>;

namespace {

constexpr std::size_t kPartitionSize = 0x6000;
constexpr std::size_t kSector = 4096;
constexpr long kSectors = kPartitionSize / kSector;

struct Flash {
  Bytes bytes = Bytes(kPartitionSize, 0xff);
  long reads = 0, writes = 0, erasedSectors = 0;
  long failRead = -1;   // the read with this number fails
  long failWrite = -1;  // the write or sector erase with this number fails
  bool failAllReads = false;

  void heal() {
    reads = writes = erasedSectors = 0;
    failRead = failWrite = -1;
    failAllReads = false;
  }
  bool refusesWrite() { return writes++ == failWrite; }
} flash;

const esp_partition_t kNvsPartition = {
    ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, 0x9000, kPartitionSize, kSector, "nvs", false, false};

}  // namespace

extern "C" {

const esp_partition_t *esp_partition_find_first(esp_partition_type_t type, esp_partition_subtype_t subtype,
                                                const char *label) {
  const bool matches = type == ESP_PARTITION_TYPE_DATA && subtype == ESP_PARTITION_SUBTYPE_DATA_NVS &&
                       (!label || !std::strcmp(label, kNvsPartition.label));
  return matches ? &kNvsPartition : nullptr;
}

esp_err_t esp_partition_read_raw(const esp_partition_t *, std::size_t offset, void *out, std::size_t length) {
  if (offset + length > flash.bytes.size()) return ESP_ERR_INVALID_SIZE;
  if (flash.reads++ == flash.failRead || flash.failAllReads) return ESP_ERR_FLASH_OP_TIMEOUT;
  std::memcpy(out, flash.bytes.data() + offset, length);
  return ESP_OK;
}

esp_err_t esp_partition_read(const esp_partition_t *partition, std::size_t offset, void *out, std::size_t length) {
  return esp_partition_read_raw(partition, offset, out, length);
}

esp_err_t esp_partition_write_raw(const esp_partition_t *, std::size_t offset, const void *data, std::size_t length) {
  if (offset + length > flash.bytes.size()) return ESP_ERR_INVALID_SIZE;
  if (flash.refusesWrite()) return ESP_ERR_FLASH_OP_FAIL;
  for (std::size_t i = 0; i < length; ++i)
    flash.bytes[offset + i] &= static_cast<const std::uint8_t *>(data)[i];
  return ESP_OK;
}

esp_err_t esp_partition_write(const esp_partition_t *partition, std::size_t offset, const void *data,
                              std::size_t length) {
  return esp_partition_write_raw(partition, offset, data, length);
}

esp_err_t esp_partition_erase_range(const esp_partition_t *, std::size_t offset, std::size_t length) {
  if (offset + length > flash.bytes.size() || offset % kSector || length % kSector) return ESP_ERR_INVALID_ARG;
  for (std::size_t at = offset; at < offset + length; at += kSector) {
    if (flash.refusesWrite()) return ESP_ERR_FLASH_OP_FAIL;
    ++flash.erasedSectors;
    std::memset(flash.bytes.data() + at, 0xff, kSector);
  }
  return ESP_OK;
}

std::uint32_t esp_rom_crc32_le(std::uint32_t crc, const std::uint8_t *bytes, std::uint32_t length) {
  crc = ~crc;
  while (length--) {
    crc ^= *bytes++;
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ (crc & 1 ? 0xedb88320u : 0);
  }
  return ~crc;
}

const char *esp_err_to_name(esp_err_t) { return "error"; }

// ESP_ERROR_CHECK restarts a device; here it ends the start under test.
void _esp_error_check_failed(esp_err_t err, const char *, int, const char *, const char *) { throw err; }

}  // extern "C"

namespace {

bool start() {
  nvs_flash_deinit();
  try {
    return StorageService::init();
  } catch (esp_err_t) {
    return false;
  }
}

// Everything one device keeps between two starts.
struct Device {
  Bytes flash;
};
Device save() { return {flash.bytes}; }
void load(const Device &device) {
  nvs_flash_deinit();
  flash.heal();
  flash.bytes = device.flash;
}
const Device kNewDevice = {Bytes(kPartitionSize, 0xff)};

bool set(const char *key, const Bytes &value) { return StorageService::secureSet(key, value.data(), value.size()); }
Read get(const char *key) {
  Bytes value;
  return StorageService::secureGet(key, value);
}
bool holds(const char *key, const Bytes &expected) {
  Bytes value;
  return StorageService::secureGet(key, value) == Read::Found && value == expected;
}

const Bytes kToken = {1, 2, 3, 4, 5, 6, 7, 8, 9};
const Bytes kKey(100, 0x5a);

bool allThere() {
  char setting[8] = "";
  return holds("token", kToken) && holds("deviceKey", kKey) && holds("empty", {}) &&
         StorageService::getString("setting", setting, sizeof(setting)) && !std::strcmp(setting, "home");
}

// A device in use. The replaced values fill several pages, as they do in time.
Device usedDevice(int replaced) {
  load(kNewDevice);
  assert(start());
  assert(StorageService::setString("setting", "home"));
  assert(set("deviceKey", kKey) && set("empty", {}));
  for (int i = 0; i < replaced; ++i)
    assert(set("token", Bytes(60, static_cast<std::uint8_t>(i))));
  assert(set("token", kToken));
  assert(allThere());
  return save();
}

// How many reads or writes `work` takes from `device` on when nothing fails.
long count(const Device &device, long Flash::*operations, const std::function<void()> &work) {
  load(device);
  work();
  return flash.*operations;
}

void aStartKeepsWhatIsStored(const Device &device) {
  load(device);
  assert(start() && allThere());
  assert(flash.erasedSectors == 0);

  const long reads = count(device, &Flash::reads, [] { start(); });
  assert(reads > 0);
  for (long failing = 0; failing < reads; ++failing) {
    load(device);
    flash.failRead = failing;
    assert(start() && allThere());
    assert(flash.erasedSectors < kSectors);
  }

  // No read works: the start fails, erases nothing, and says "failed" for every
  // value. The next one has them all.
  load(device);
  flash.failAllReads = true;
  assert(!start());
  assert(flash.erasedSectors == 0);
  assert(get("token") == Read::Failed && get("never set") == Read::Failed);
  assert(!set("token", {7}) && !StorageService::secureRemove("token") && !StorageService::secureClear());
  flash.heal();
  assert(start() && allThere());
}

void damageCostsOnlyWhatItHits(const Device &device) {
  for (std::size_t at = 64; at < kSector; at += 32) {
    if (device.flash[at] == 0xff && device.flash[at + 1] == 0xff) continue;
    load(device);
    flash.bytes[at + 24] ^= 1;
    assert(start());
    assert(flash.erasedSectors == 0);
    char setting[8];
    const int left = holds("token", kToken) + holds("deviceKey", kKey) +
                     StorageService::getString("setting", setting, sizeof(setting));
    // The entries of the namespaces are the first ones; one of them holds two values.
    assert(left >= 1);
  }
}

void aReadThatFailedIsNotAbsence(const Device &device) {
  load(device);
  assert(start());
  assert(get("never set") == Read::Absent && holds("empty", {}));

  for (const char *key : {"token", "deviceKey", "empty"}) {
    load(device);
    assert(start());
    flash.heal();
    get(key);
    const long reads = flash.reads;
    assert(reads > 0);
    for (long failing = 0; failing < reads; ++failing) {
      load(device);
      assert(start());
      flash.heal();
      flash.failRead = failing;
      assert(get(key) == Read::Failed);
      // From here on NVS leaves out a page. What the store answers still holds
      // after a restart, and an old value is there unless it said otherwise.
      flash.heal();
      const bool replaced = set(key, {42});
      assert(start());
      assert(replaced ? holds(key, {42}) : allThere());
    }
  }

  load(kNewDevice);
  assert(start() && get("token") == Read::Absent);
}

void aValueDamagedInUseIsNotAbsent(const Device &device) {
  // NVS still finds the value and its size, and only then sees that one of the
  // four entries with its bytes is damaged.
  int failed = 0;
  for (std::size_t at = 64; at < kSector; at += 32) {
    if (device.flash[at] == 0xff && device.flash[at + 1] == 0xff) continue;
    load(device);
    assert(start());
    flash.bytes[at + 5] ^= 0x10;
    failed += get("deviceKey") == Read::Failed;
  }
  assert(failed >= 4);
}

void storedMeansThereAfterARestart(const Device &device) {
  const Bytes value(200, 0x33);
  for (const char *key : {"token", "deviceKey"}) {
    load(device);
    assert(start());
    flash.heal();
    assert(set(key, value));
    const long reads = flash.reads, writes = flash.writes;
    for (const auto &[fault, operations] : {std::pair{&Flash::failRead, reads}, {&Flash::failWrite, writes}})
      for (long failing = 0; failing < operations; ++failing) {
        load(device);
        assert(start());
        flash.heal();
        flash.*fault = failing;
        const bool stored = set(key, value);
        flash.heal();
        assert(start());
        if (stored) assert(holds(key, value));
      }
  }
}

void removedMeansGone(const Device &device) {
  const auto remove = [] { return StorageService::secureRemove("token"); };
  const auto clear = [] { return StorageService::secureClear(); };
  for (const std::function<bool()> &drop : {std::function<bool()>(remove), std::function<bool()>(clear)}) {
    load(device);
    assert(start());
    flash.heal();
    assert(drop());
    const long reads = flash.reads;
    assert(start() && get("token") == Read::Absent);
    for (long failing = 0; failing < reads; ++failing) {
      for (bool readFirst : {false, true}) {
        load(device);
        assert(start());
        flash.heal();
        flash.failRead = failing;
        if (readFirst) {
          get("token");
          flash.heal();
        }
        const bool gone = drop();
        flash.heal();
        assert(start());
        if (gone) assert(get("token") == Read::Absent);
      }
    }
  }
}

void anEmptyStoreIsNotErased() {
  load(kNewDevice);
  assert(start() && start());
  assert(flash.erasedSectors == 0);
}

}  // namespace

int main() {
  const Device oneFreshPage = usedDevice(0), severalPages = usedDevice(120);
  for (const Device *device : {&oneFreshPage, &severalPages}) {
    aStartKeepsWhatIsStored(*device);
    aReadThatFailedIsNotAbsence(*device);
    storedMeansThereAfterARestart(*device);
    removedMeansGone(*device);
  }
  damageCostsOnlyWhatItHits(oneFreshPage);
  aValueDamagedInUseIsNotAbsent(oneFreshPage);
  anEmptyStoreIsNotErased();
  std::puts("Storage service checks passed");
}
