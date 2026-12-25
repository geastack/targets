#pragma once
#include <cstddef>
#include <cstdint>
#include "esp_err.h"

enum esp_partition_type_t { ESP_PARTITION_TYPE_APP = 0, ESP_PARTITION_TYPE_DATA = 1 };
enum esp_partition_subtype_t {
  ESP_PARTITION_SUBTYPE_DATA_NVS = 2,
  ESP_PARTITION_SUBTYPE_DATA_NVS_KEYS = 4,
  ESP_PARTITION_SUBTYPE_ANY = 0xff
};
struct esp_partition_t {
  esp_partition_type_t type;
  esp_partition_subtype_t subtype;
  std::uint32_t address, size, erase_size;
  char label[17];
  bool encrypted, readonly;
};
using esp_blockdev_handle_t = void *;

extern "C" {
const esp_partition_t *esp_partition_find_first(esp_partition_type_t, esp_partition_subtype_t, const char *);
esp_err_t esp_partition_read(const esp_partition_t *, std::size_t, void *, std::size_t);
esp_err_t esp_partition_read_raw(const esp_partition_t *, std::size_t, void *, std::size_t);
esp_err_t esp_partition_write(const esp_partition_t *, std::size_t, const void *, std::size_t);
esp_err_t esp_partition_write_raw(const esp_partition_t *, std::size_t, const void *, std::size_t);
esp_err_t esp_partition_erase_range(const esp_partition_t *, std::size_t, std::size_t);
}
