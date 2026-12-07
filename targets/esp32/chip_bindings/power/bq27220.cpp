#include "power.h"

#include "i2c.h"
#include "power/bq27220/bq27220.h"

#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"

// A BQ27220 fuel gauge on the primary I2C bus, as on the Waveshare ESP32-S31
// Touch-LCD-4.3C. The gauge is powered from the cell, so on USB power with no
// battery fitted every read fails and the board reports no battery (-1).
namespace {

constexpr const char *kTag = "bq27220";
constexpr int kI2cTimeoutMs = 50;

class EspI2cWordBus final : public gea::chips::bq27220::WordBus {
public:
	bool attach() {
		if (device_) return true;
		auto bus = gea::platform::i2c::Bus::primary();
		if (!bus.available()) return false;
		i2c_device_config_t cfg = {};
		cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
		cfg.device_address = gea::chips::bq27220::kI2cAddress;
		cfg.scl_speed_hz = gea::chips::bq27220::kI2cFrequencyHz;
		return i2c_master_bus_add_device(static_cast<i2c_master_bus_handle_t>(bus.nativeHandle()), &cfg, &device_) == ESP_OK;
	}

	bool readWord(std::uint8_t command, std::uint16_t &value) override {
		if (!attach()) return false;
		std::uint8_t raw[2] = {0, 0};
		if (i2c_master_transmit_receive(device_, &command, 1, raw, sizeof(raw), kI2cTimeoutMs) != ESP_OK) return false;
		value = static_cast<std::uint16_t>(raw[0] | (raw[1] << 8));
		return true;
	}

private:
	i2c_master_dev_handle_t device_ = nullptr;
};

EspI2cWordBus &bus() {
	static EspI2cWordBus instance;
	return instance;
}

gea::chips::bq27220::FuelGauge &gauge() {
	static gea::chips::bq27220::FuelGauge instance(bus());
	return instance;
}

}  // namespace

// Absent is not a failure: a board running on USB with no cell fitted is
// normal, and the gauge answers as soon as one is connected.
bool gea::platform::power::Power::init() {
	if (!bus().attach()) return false;
	std::uint16_t millivolts = 0;
	if (gauge().voltageMv(millivolts)) ESP_LOGI(kTag, "gauge answers: %u mV, %d%%", millivolts, gauge().batteryPercent());
	else ESP_LOGI(kTag, "gauge silent: no battery fitted");
	return true;
}

int gea::platform::power::Power::batteryPercent() {
	return gauge().batteryPercent();
}

bool gea::platform::power::Power::charging() {
	return gauge().charging();
}
