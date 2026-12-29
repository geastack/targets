#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "framebuffer_panel.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "i2c.h"
#include "ink.h"
#include <cstring>
#include <initializer_list>

namespace gea::platform::storage {
void installSdCardFileCache();
}
namespace gea::platform::rtc {
void restoreSystemTime();
}

namespace {
constexpr char tag[] = "er2";
constexpr auto busy = GPIO_NUM_6, reset = GPIO_NUM_7, dc = GPIO_NUM_8,
               cs0 = GPIO_NUM_9, cs1 = GPIO_NUM_10, clk = GPIO_NUM_11,
               data = GPIO_NUM_12, ms = GPIO_NUM_13;
i2c_master_dev_handle_t pmic;
bool update(uint8_t reg, uint8_t mask, uint8_t value) {
  uint8_t old;
  if (!pmic ||
      i2c_master_transmit_receive(pmic, &reg, 1, &old, 1, 100) != ESP_OK)
    return false;
  uint8_t payload[] = {reg, uint8_t((old & ~mask) | value)};
  return i2c_master_transmit(pmic, payload, 2, 100) == ESP_OK;
}
void delay(int ms) { vTaskDelay(pdMS_TO_TICKS(ms) + 1); }
bool ready() {
  auto deadline = esp_timer_get_time() + 60000000;
  while (!gpio_get_level(busy)) {
    if (esp_timer_get_time() >= deadline)
      return false;
    delay(10);
  }
  delay(10);
  return true;
}
void pulse() {
  gpio_set_level(reset, 1);
  delay(30);
  gpio_set_level(reset, 0);
  delay(30);
  gpio_set_level(reset, 1);
  delay(10);
}
enum Select { primary = 1, secondary = 2, both = 3 };
void selectChip(int mask) {
  gpio_set_level(cs0, !(mask & primary));
  gpio_set_level(cs1, !(mask & secondary));
}
void send(int mask, bool payload, uint8_t byte) {
  gpio_set_level(dc, payload);
  selectChip(mask);
  for (int bit = 7; bit >= 0; --bit) {
    gpio_set_level(clk, 0);
    gpio_set_level(data, (byte >> bit) & 1);
    gpio_set_level(clk, 1);
  }
  gpio_set_level(clk, 0);
  selectChip(0);
}
void cmd(uint8_t op, std::initializer_list<uint8_t> args = {},
         int mask = both) {
  send(mask, false, op);
  for (auto v : args)
    send(mask, true, v);
}
uint8_t readByte() {
  gpio_set_level(dc, 1);
  selectChip(primary);
  gpio_set_direction(data, GPIO_MODE_INPUT);
  uint8_t value = 0;
  for (int i = 0; i < 8; ++i) {
    gpio_set_level(clk, 0);
    value = (value << 1) | gpio_get_level(data);
    gpio_set_level(clk, 1);
  }
  gpio_set_level(clk, 0);
  gpio_set_direction(data, GPIO_MODE_OUTPUT);
  selectChip(0);
  return value;
}

// Waveshare 06_E-Paper_Test, epaper_port.c. Read this panel's OTP on
// every cold start. Only the primary controller may enable the booster.
bool refresh(const uint8_t *frame) {
  gpio_set_level(ms, 0);
  if (!update(0x90, 2, 2))
    return false;
  delay(100);
  pulse();
  if (!ready())
    return false;
  gpio_set_level(ms, 1);
  pulse();
  gpio_set_level(ms, 0);
  if (!ready())
    return false;
  cmd(0, {15, 0x69});
  cmd(0x40, {}, primary);
  delay(100);
  if (!ready())
    return false;
  auto temp = readByte();
  readByte();
  gpio_set_level(ms, 1);
  cmd(0, {15, 0x69});
  cmd(1, {0});
  cmd(0xe0, {3});
  cmd(0xe5, {temp});
  if (!ready())
    return false;
  cmd(4);
  if (!ready())
    return false;
  delay(10);
  cmd(2, {0});
  if (!ready())
    return false;
  delay(10);
  gpio_set_level(ms, 0);
  cmd(0xf0);
  for (int i = 0; i < 208; ++i)
    readByte();
  auto vcom = readByte();
  cmd(0xf5, {0xa5});
  cmd(0x94);
  readByte();
  uint8_t power[5];
  for (auto &v : power)
    v = readByte();
  cmd(0xf5, {0});
  ESP_LOGI(tag, "panel temp=%u VCOM=%02x OTP=%02x %02x %02x %02x %02x", temp,
           vcom, power[0], power[1], power[2], power[3], power[4]);
  if (temp == 255 ||
      (power[0] == power[1] && power[1] == power[2] && power[2] == power[3] &&
       power[3] == power[4] && (power[0] == 0 || power[0] == 255)))
    return false;
  gpio_set_level(ms, 1);
  pulse();
  gpio_set_level(ms, 0);
  cmd(0x66, {0x49, 0x55, 0x13, 0x5d, 5, 0x10});
  cmd(0x13, {0, 0});
  cmd(0xe0, {1});
  cmd(0, {0x13, 0xe9});
  cmd(1, {15, power[0], power[1], power[2], power[3], power[4]}, primary);
  cmd(1, {0, 0}, secondary);
  cmd(6, {0xd7, 0xde, 0x12});
  cmd(0x61, {0, 0xc8, 1, 0x90});
  cmd(0x82, {vcom});
  cmd(0xe3, {1});
  cmd(0xe9, {1});
  auto start = esp_timer_get_time();
  for (auto chip : {primary, secondary}) {
    cmd(0, {uint8_t(chip == primary ? 0x13 : 0x17), 0xe9}, chip);
    cmd(0x10, {}, chip);
    delay(10);
    for (int i = 0; i < ink::bytes / 2; ++i)
      send(chip, true, *frame++);
  }
  cmd(4);
  if (!ready())
    return false;
  delay(10);
  auto trigger = esp_timer_get_time();
  cmd(0x12, {0});
  delay(10);
  if (gpio_get_level(busy)) {
    ESP_LOGE(tag, "BUSY did not assert after DRF");
    return false;
  }
  while (!gpio_get_level(busy)) {
    if (esp_timer_get_time() - trigger > 60000000)
      return false;
    vTaskDelay(1);
  }
  auto complete = esp_timer_get_time();
  ESP_LOGI(tag,
           "upload + power on %ld ms, refresh command to BUSY release %ld ms",
           long((trigger - start) / 1000), long((complete - trigger) / 1000));
  delay(10);
  cmd(2, {0});
  if (!ready())
    return false;
  delay(20);
  gpio_set_level(reset, 0);
  esp_rom_delay_us(1000);
  gpio_set_level(reset, 1);
  delay(10);
  cmd(7, {0xa5}, secondary);
  delay(50);
  cmd(7, {0xa5}, primary);
  delay(100);
  return true;
}
SemaphoreHandle_t lock;
TaskHandle_t worker;
uint8_t *pending, *active;
uint16_t *previous;
bool havePrevious;
void run(void *) {
  bool valid = false;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    xSemaphoreTake(lock, portMAX_DELAY);
    bool changed = !valid || std::memcmp(active, pending, ink::bytes);
    if (changed)
      std::memcpy(active, pending, ink::bytes);
    xSemaphoreGive(lock);
    if (!changed)
      continue;
    valid = refresh(active);
    if (!update(0x90, 2, 0) || !valid) {
      ESP_LOGE(tag, "refresh failed, stopping panel worker");
      vTaskSuspend(nullptr);
    }
    ESP_LOGI(tag, "refresh complete");
    delay(2000);
  }
}
} // namespace

void initEr2() {
  uint32_t flashBytes = 0;
  ESP_ERROR_CHECK(esp_flash_get_physical_size(nullptr, &flashBytes));
  ESP_LOGI(tag, "physical flash %lu MiB, PSRAM %u KiB",
           (unsigned long)(flashBytes >> 20),
           unsigned(heap_caps_get_total_size(MALLOC_CAP_SPIRAM) >> 10));
  gea::platform::storage::installSdCardFileCache();
  auto bus = gea::platform::i2c::Bus::primary();
  i2c_device_config_t cfg{};
  cfg.device_address = 0x34;
  cfg.scl_speed_hz = 100000;
  ESP_ERROR_CHECK(i2c_master_bus_add_device(
      static_cast<i2c_master_bus_handle_t>(bus.nativeHandle()), &cfg, &pmic));
  // ALDO1 audio, ALDO2 panel. Preserve all unrelated regulator bits.
  ESP_ERROR_CHECK(update(0x92, 31, 28) && update(0x93, 31, 28) &&
                          update(0x90, 3, 1)
                      ? ESP_OK
                      : ESP_FAIL);
  gea::platform::rtc::restoreSystemTime();
}

bool framebuffer_panel::init() {
  for (auto pin : {reset, dc, cs0, cs1, clk, data, ms})
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
  selectChip(0);
  gpio_set_direction(busy, GPIO_MODE_INPUT);
  lock = xSemaphoreCreateMutex();
  pending = static_cast<uint8_t *>(
      heap_caps_malloc(2 * ink::bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  previous = static_cast<uint16_t *>(
      heap_caps_malloc(4 * ink::bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!pending || !previous || !lock)
    return false;
  active = pending + ink::bytes;
  return xTaskCreate(run, "er2-panel", 4096, nullptr, 4, &worker) == pdPASS;
}

void framebuffer_panel::present(const uint16_t *pixels) {
  xSemaphoreTake(lock, portMAX_DELAY);
  // The host can present an unchanged surface every tick. Skip the full
  // palette search in that case, even while the panel is still busy.
  if (havePrevious && std::memcmp(previous, pixels, 4 * ink::bytes) == 0) {
    xSemaphoreGive(lock);
    return;
  }
  std::memcpy(previous, pixels, 4 * ink::bytes);
  havePrevious = true;
  ink::pack(pixels, pending);
  xSemaphoreGive(lock);
  xTaskNotifyGive(worker);
}
