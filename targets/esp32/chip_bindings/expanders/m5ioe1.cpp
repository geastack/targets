// M5Stack M5IOE1: a PY32 MCU that M5Stack boards use as an I2C I/O expander.
// It has 14 lines (P1-P14, numbered 0-13 here) and 4 PWM channels, each tied
// to one line: PWM1 -> P9, PWM2 -> P8, PWM3 -> P11, PWM4 -> P10. The register
// map (M5Stack's M5IOE1 library, M5IOE1.h) is little-endian 16-bit pairs:
//
//   0x03/04  GPIO_MODE  1 = output          0x05/06  GPIO_OUT
//   0x07/08  GPIO_IN                        0x13/14  GPIO_DRV  1 = open drain
//   0x1B+2n  PWMn duty: 12-bit duty, high byte bit 7 = enable, bit 6 = polarity
//   0x23     I2C_CFG: [4] 400kHz, [3:0] idle seconds before the chip sleeps
//   0x25/26  PWM frequency in Hz
//
// Its address is 0x6F (the library default) or 0x4F (the CoreP4X, per M5GFX);
// init() tries the configured one, then the other.
// The chip answers at 100kHz out of reset, and it may sleep between
// transactions (the first one after a nap wakes it and can be NAKed), so every
// transfer is retried. init() turns the sleep timer off, as M5GFX does.
//
// A line that carries a PWM channel takes setLevel (a dimmable backlight);
// writePin on it switches the channel on at the last level, or off.

#include "chip_bindings/expanders/io_expander.h"
#include "board.h"
#include "i2c.h"

#include <algorithm>
#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace gea::platform::esp32::chip_bindings::expanders {
namespace {

constexpr char kTag[] = "m5ioe1";
constexpr std::uint8_t kRegMode = 0x03;
constexpr std::uint8_t kRegOut = 0x05;
constexpr std::uint8_t kRegIn = 0x07;
constexpr std::uint8_t kRegDrive = 0x13;
constexpr std::uint8_t kRegPwm1Duty = 0x1b;
constexpr std::uint8_t kRegI2cConfig = 0x23;
constexpr std::uint8_t kRegPwmFrequency = 0x25;
constexpr std::uint8_t kPwmEnable = 0x80;
constexpr int kLineCount = 14;
constexpr std::uint16_t kLineMask = (1u << kLineCount) - 1u;
// M5Stack's factory firmware for the CoreP4X drives its backlight at 50kHz,
// above anything audible from the inductor.
constexpr std::uint16_t kPwmFrequencyHz = 50000;
constexpr int kTimeoutMs = 50;
constexpr int kAttempts = 4;

// The PWM channel tied to each line, or -1.
constexpr int pwmChannelFor(int pin) {
	return pin == 8 ? 0 : pin == 7 ? 1 : pin == 10 ? 2 : pin == 9 ? 3 : -1;
}

class M5Ioe1 final : public IoExpander {
public:
	bool init() override {
		Guard guard(lock_);
		if (ready_) return true;
		if (failed_) return false;
		auto bus = gea::platform::i2c::Bus::primary();
		if (!bus.available()) return false;
		auto handle = static_cast<i2c_master_bus_handle_t>(bus.nativeHandle());
		// The chip answers at 0x6F or 0x4F depending on the product (M5Stack's
		// library tries the other one when the asked-for address is silent).
		const auto configured = static_cast<std::uint8_t>(gea::platform::board::expander.address);
		const std::uint8_t candidates[] = {configured, static_cast<std::uint8_t>(configured == 0x4f ? 0x6f : 0x4f)};
		std::uint8_t address = configured;
		esp_err_t err = ESP_FAIL;
		for (int attempt = 0; attempt < 5 && err != ESP_OK; ++attempt) {
			for (std::uint8_t candidate : candidates) {
				err = i2c_master_probe(handle, candidate, kTimeoutMs);
				if (err == ESP_OK) {
					address = candidate;
					break;
				}
			}
			if (err != ESP_OK) vTaskDelay(pdMS_TO_TICKS(20));
		}
		if (err != ESP_OK) {
			ESP_LOGE(kTag, "M5IOE1 did not answer at 0x%02x or 0x%02x", candidates[0], candidates[1]);
			failed_ = true;
			return false;
		}
		i2c_device_config_t config{};
		config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
		config.device_address = address;
		config.scl_speed_hz = 100000;
		if (i2c_master_bus_add_device(handle, &config, &device_) != ESP_OK) {
			failed_ = true;
			return false;
		}

		const auto inputs = static_cast<std::uint16_t>(gea::platform::board::expander.initialDirections & kLineMask);
		const auto outputs = static_cast<std::uint16_t>(gea::platform::board::expander.initialOutputs & kLineMask);
		const auto backlight = gea::platform::board::expander.backlight;
		// No sleeping between transactions; levels latched
		// before the lines turn into outputs so nothing glitches.
		// A PWM backlight line idles high as M5GFX leaves it; the channel's
		// enable bit decides whether it is driven.
		const auto latched = static_cast<std::uint16_t>(outputs | (pwmChannelFor(backlight) >= 0 ? (1u << backlight) : 0u));
		bool ok = writeRegister(kRegI2cConfig, 0x00);
		// Reset lines are open drain, as M5Stack's BSP drives them (a powered-down
		// peripheral must not be back-fed through its reset pin); the rest push-pull.
		std::uint16_t openDrain = 0;
		if (gea::platform::board::expander.touchReset >= 0) openDrain |= 1u << gea::platform::board::expander.touchReset;
		if (gea::platform::board::expander.displayReset >= 0) openDrain |= 1u << gea::platform::board::expander.displayReset;
		ok = writeRegister16(kRegDrive, openDrain) && ok;
		ok = writeRegister16(kRegOut, latched) && ok;
		ok = writeRegister16(kRegMode, static_cast<std::uint16_t>(~inputs & kLineMask)) && ok;
		if (pwmChannelFor(backlight) >= 0) {
			ok = writeRegister16(kRegPwmFrequency, kPwmFrequencyHz) && ok;
			ok = writePwm(pwmChannelFor(backlight), 0) && ok;
		}
		if (!ok) {
			ESP_LOGE(kTag, "M5IOE1 at 0x%02x did not take its configuration", address);
			failed_ = true;
			return false;
		}
		outputs_ = latched;
		ready_ = true;
		// The rails the boot levels switch on (the panel's, the touch
		// controller's) need a moment before anything talks to them.
		vTaskDelay(pdMS_TO_TICKS(50));
		std::uint16_t mode = 0, out = 0, drive = 0, frequency = 0;
		readRegister16(kRegMode, mode);
		readRegister16(kRegOut, out);
		readRegister16(kRegDrive, drive);
		readRegister16(kRegPwmFrequency, frequency);
		ESP_LOGI(kTag, "M5IOE1 at 0x%02x: mode 0x%04x out 0x%04x drive 0x%04x pwm %u Hz", address, mode, out, drive,
		         static_cast<unsigned>(frequency));
		return true;
	}

	bool writePin(int pin, bool high) override {
		if (pin < 0 || pin >= kLineCount || !init()) return false;
		Guard guard(lock_);
		if (const int channel = pwmChannelFor(pin); channel >= 0 && pin == gea::platform::board::expander.backlight) {
			return writePwm(channel, high ? level_ : 0);
		}
		const std::uint16_t next = high ? (outputs_ | (1u << pin)) : (outputs_ & ~(1u << pin));
		if (!writeRegister16(kRegOut, next)) return false;
		outputs_ = next;
		return true;
	}

	bool readPin(int pin, bool &high) override {
		if (pin < 0 || pin >= kLineCount || !init()) return false;
		Guard guard(lock_);
		std::uint16_t value = 0;
		if (!readRegister16(kRegIn, value)) return false;
		high = (value >> pin) & 1u;
		return true;
	}

	bool setLevel(int pin, int percent) override {
		const int channel = pwmChannelFor(pin);
		if (channel < 0 || !init()) return false;
		Guard guard(lock_);
		level_ = std::clamp(percent, 0, 100);
		return writePwm(channel, level_);
	}

private:
	struct Guard {
		explicit Guard(SemaphoreHandle_t mutex) : mutex_(mutex) { xSemaphoreTakeRecursive(mutex_, portMAX_DELAY); }
		~Guard() { xSemaphoreGiveRecursive(mutex_); }
		SemaphoreHandle_t mutex_;
	};

	bool writePwm(int channel, int percent) {
		const auto duty = static_cast<std::uint16_t>(percent * 0x0fff / 100);
		const std::uint8_t bytes[] = {static_cast<std::uint8_t>(kRegPwm1Duty + channel * 2), static_cast<std::uint8_t>(duty & 0xff),
		                              static_cast<std::uint8_t>(((duty >> 8) & 0x0f) | (percent > 0 ? kPwmEnable : 0))};
		return transmit(bytes, sizeof(bytes));
	}

	bool transmit(const std::uint8_t *bytes, std::size_t length) {
		for (int attempt = 0; attempt < kAttempts; ++attempt) {
			if (i2c_master_transmit(device_, bytes, length, kTimeoutMs) == ESP_OK) return true;
			vTaskDelay(pdMS_TO_TICKS(2));
		}
		return false;
	}

	bool writeRegister(std::uint8_t reg, std::uint8_t value) {
		const std::uint8_t bytes[] = {reg, value};
		return transmit(bytes, sizeof(bytes));
	}

	bool writeRegister16(std::uint8_t reg, std::uint16_t value) {
		const std::uint8_t bytes[] = {reg, static_cast<std::uint8_t>(value & 0xff), static_cast<std::uint8_t>(value >> 8)};
		return transmit(bytes, sizeof(bytes));
	}

	bool readRegister16(std::uint8_t reg, std::uint16_t &value) {
		std::uint8_t raw[2]{};
		for (int attempt = 0; attempt < kAttempts; ++attempt) {
			if (i2c_master_transmit_receive(device_, &reg, 1, raw, sizeof(raw), kTimeoutMs) == ESP_OK) {
				value = static_cast<std::uint16_t>(raw[0] | (raw[1] << 8));
				return true;
			}
			vTaskDelay(pdMS_TO_TICKS(2));
		}
		return false;
	}

	StaticSemaphore_t mutexStorage_{};
	SemaphoreHandle_t lock_ = xSemaphoreCreateRecursiveMutexStatic(&mutexStorage_);
	i2c_master_dev_handle_t device_ = nullptr;
	std::uint16_t outputs_ = 0;
	int level_ = 100;
	bool ready_ = false;
	bool failed_ = false;
};

M5Ioe1 &instance() {
	static M5Ioe1 driver;
	return driver;
}

}  // namespace

IoExpander &ioExpander() { return instance(); }
const char *ioExpanderDriverName() { return "m5ioe1"; }

}  // namespace gea::platform::esp32::chip_bindings::expanders
