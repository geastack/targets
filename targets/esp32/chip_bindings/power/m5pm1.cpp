// M5Stack M5PM1 power-management controller (I2C 0x6E), as on the CoreP4X.
//
// Out of reset it may run a watchdog that power-cycles the board unless it is
// fed, and it naps between I2C transactions (the first one after a nap wakes it
// and can be NAKed). init() turns both off, as M5Stack's factory firmware
// (wdtSet(0)) and M5GFX's power-on sequence do. Register map from M5Stack's
// M5PM1 library (M5PM1.h):
//
//   0x00/01  device ID, 0x2050 little-endian
//   0x09     I2C_CFG: [4] 400kHz, [3:0] idle seconds before sleeping (0 = never)
//   0x0A     WDT_CNT: watchdog countdown in seconds (0 = off)
//   0x22/23  VBAT in mV (12 bits)

#include "power.h"

#include "i2c.h"

#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace gea::platform::power {
namespace {

constexpr char kTag[] = "m5pm1";
constexpr std::uint8_t kAddress = 0x6e;
constexpr std::uint16_t kDeviceId = 0x2050;
constexpr std::uint8_t kRegDeviceId = 0x00;
constexpr std::uint8_t kRegI2cConfig = 0x09;
constexpr std::uint8_t kRegWatchdog = 0x0a;
constexpr std::uint8_t kRegBatteryMv = 0x22;
constexpr int kTimeoutMs = 50;
constexpr int kAttempts = 4;

i2c_master_dev_handle_t g_device = nullptr;

bool transmit(const std::uint8_t *bytes, std::size_t length) {
	for (int attempt = 0; attempt < kAttempts; ++attempt) {
		if (i2c_master_transmit(g_device, bytes, length, kTimeoutMs) == ESP_OK) return true;
		vTaskDelay(pdMS_TO_TICKS(2));
	}
	return false;
}

bool readRegister16(std::uint8_t reg, std::uint16_t &value) {
	std::uint8_t raw[2]{};
	for (int attempt = 0; attempt < kAttempts; ++attempt) {
		if (i2c_master_transmit_receive(g_device, &reg, 1, raw, sizeof(raw), kTimeoutMs) == ESP_OK) {
			value = static_cast<std::uint16_t>(raw[0] | (raw[1] << 8));
			return true;
		}
		vTaskDelay(pdMS_TO_TICKS(2));
	}
	return false;
}

bool attach() {
	if (g_device) return true;
	auto bus = gea::platform::i2c::Bus::primary();
	if (!bus.available()) return false;
	auto handle = static_cast<i2c_master_bus_handle_t>(bus.nativeHandle());
	i2c_device_config_t config{};
	config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
	config.device_address = kAddress;
	config.scl_speed_hz = 100000;
	return i2c_master_bus_add_device(handle, &config, &g_device) == ESP_OK;
}

}  // namespace

bool Power::init() {
	if (!attach()) return false;
	std::uint16_t id = 0;
	if (!readRegister16(kRegDeviceId, id) || id != kDeviceId) {
		ESP_LOGE(kTag, "M5PM1 not found at 0x%02x (id 0x%04x)", kAddress, id);
		return false;
	}
	const std::uint8_t noSleep[] = {kRegI2cConfig, 0x00};
	const std::uint8_t noWatchdog[] = {kRegWatchdog, 0x00};
	const bool ok = transmit(noSleep, sizeof(noSleep)) && transmit(noWatchdog, sizeof(noWatchdog));
	if (!ok) ESP_LOGE(kTag, "M5PM1 did not take its configuration");
	return ok;
}

int Power::batteryPercent() {
	if (!g_device) return -1;
	std::uint16_t raw = 0;
	if (!readRegister16(kRegBatteryMv, raw)) return -1;
	const int millivolts = raw & 0x0fff;
	// No cell fitted reads as (almost) no voltage: report "no battery".
	if (millivolts < 2500) return -1;
	// A single Li-ion cell, linear between 3.3V (empty) and 4.15V (full).
	const int percent = (millivolts - 3300) * 100 / (4150 - 3300);
	return percent < 0 ? 0 : percent > 100 ? 100 : percent;
}

}  // namespace gea::platform::power
