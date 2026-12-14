// ESP-IDF binding for the Hynitron CST3530 touch controller (the M5Stack
// CoreP4X's), answering the Touchscreen surface itself.
//
// The protocol is M5Stack's: its factory firmware's esp_lcd_touch_cst3xx and
// M5GFX's Touch_CST3530 agree on it. Registers are 32-bit, sent big-endian:
//
//   D0000400 x2, D0000000, D0000C00, D0000100   wake the controller into its
//                                              normal reporting mode
//   D0030000                                   50-byte info block (resolution
//                                              at [28..31], chip ID at [0..3])
//   D0070000                                   report: 9 bytes, then 5 more
//                                              per extra finger or key
//   D00002AB                                   acknowledge the report
//
// A report's byte 3 holds the finger count (low nibble) and key count (high
// nibble); records are 5 bytes from byte 4, keys first. A record's X is
// [4] | ([7] & 0x0F) << 8 and Y is [5] | ([7] & 0xF0) << 4. Byte 8's high
// nibble is zero when nothing is down. INT pulses low for every report.

#include "touch.h"

#include "board.h"
#include "display.h"
#include "i2c.h"
#if GEA_BOARD_HAS_EXPANDER
#include "chip_bindings/expanders/io_expander.h"
#endif

#include <algorithm>
#include <atomic>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

using gea::platform::touch::Phase;
using gea::platform::touch::Touchscreen;

constexpr char kTag[] = "cst3530";
constexpr std::uint8_t kAddress = 0x58;
constexpr std::uint32_t kI2cHz = 400000;
constexpr int kTimeoutMs = 50;
constexpr gpio_num_t kResetPin = gea::platform::board::touch.reset;
constexpr gpio_num_t kInterruptPin = gea::platform::board::touch.interrupt;
#if GEA_BOARD_HAS_EXPANDER
constexpr int kExpanderResetPin = gea::platform::board::expander.touchReset;
#else
constexpr int kExpanderResetPin = -1;
#endif
constexpr int kWidth = gea::platform::display::kWidth;
constexpr int kHeight = gea::platform::display::kHeight;
constexpr int kMaxFingers = 2;
constexpr int kPollIntervalMs = 10;
#ifndef GEA_EMBEDDED_TOUCH_TASK_PRIORITY
// Sample the controller before the render worker can occupy its core for a frame.
#define GEA_EMBEDDED_TOUCH_TASK_PRIORITY (configMAX_PRIORITIES - 1)
#endif

struct Sample {
	bool touching = false;
	int x = 0;
	int y = 0;
};

class Cst3530 {
public:
	static Cst3530 &instance() {
		static Cst3530 controller;
		return controller;
	}

	void setObserver(Touchscreen::Observer observer) { observer_ = observer; }
	void setPointerObserver(Touchscreen::PointerObserver observer) { pointerObserver_ = observer; }

	bool begin() {
		if (initialized_) return true;
		auto bus = gea::platform::i2c::Bus::primary();
		if (!bus.available()) return false;
		reset();
		i2c_device_config_t config{};
		config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
		config.device_address = kAddress;
		config.scl_speed_hz = kI2cHz;
		if (i2c_master_bus_add_device(static_cast<i2c_master_bus_handle_t>(bus.nativeHandle()), &config, &device_) != ESP_OK) return false;
		if (!wake()) {
			ESP_LOGE(kTag, "CST3530 did not answer at 0x%02x", kAddress);
			return false;
		}
		std::uint8_t info[50]{};
		if (readRegister(0xD0030000, info, sizeof(info))) {
			const int resX = info[28] | (info[29] << 8);
			const int resY = info[30] | (info[31] << 8);
			const std::uint32_t chip = (std::uint32_t(info[3]) << 24) | (std::uint32_t(info[2]) << 16) | (std::uint32_t(info[1]) << 8) | info[0];
			const std::uint32_t firmware = (std::uint32_t(info[35]) << 24) | (std::uint32_t(info[34]) << 16) | (std::uint32_t(info[33]) << 8) | info[32];
			ESP_LOGI(kTag, "CST3530 chip 0x%08lx, firmware 0x%08lx, %dx%d", static_cast<unsigned long>(chip),
			         static_cast<unsigned long>(firmware), resX, resY);
		}
		if (xTaskCreatePinnedToCore(taskEntry, "cst3530-touch", 4096, this, GEA_EMBEDDED_TOUCH_TASK_PRIORITY, &task_, 1) != pdPASS) return false;
		if constexpr (kInterruptPin >= 0) {
			gpio_config_t interrupt{};
			interrupt.pin_bit_mask = 1ULL << static_cast<unsigned>(kInterruptPin);
			interrupt.mode = GPIO_MODE_INPUT;
			interrupt.pull_up_en = GPIO_PULLUP_ENABLE;
			interrupt.intr_type = GPIO_INTR_NEGEDGE;
			gpio_config(&interrupt);
			const esp_err_t err = gpio_install_isr_service(0);
			if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;
			gpio_isr_handler_add(kInterruptPin, interruptEntry, this);
		}
		initialized_ = true;
		ESP_LOGI(kTag, "touch ready (%s)", kInterruptPin >= 0 ? "interrupt-driven" : "polled");
		return true;
	}

	bool read(Sample &out) {
		Sample samples[kMaxFingers];
		const int count = readReport(samples);
		out = count > 0 ? samples[0] : Sample{false, current_.x, current_.y};
		current_ = out;
		return out.touching;
	}

	Sample cached() const { return current_; }

	void consumeLatestMove(int *x, int *y) {
		latestMoveQueued_.store(false, std::memory_order_release);
		if (x) *x = latestMove_.x;
		if (y) *y = latestMove_.y;
	}

	void injectEvent(Phase phase, bool touching, int x, int y) {
		current_ = Sample{touching, x, y};
		if (phase == Phase::Move) {
			latestMove_ = current_;
			if (latestMoveQueued_.exchange(true, std::memory_order_acq_rel)) return;
		}
		notify(phase, touching, x, y, 0);
	}

private:
	void reset() {
		bool pulsed = false;
		if constexpr (kResetPin >= 0) {
			gpio_config_t config{};
			config.pin_bit_mask = 1ULL << static_cast<unsigned>(kResetPin);
			config.mode = GPIO_MODE_OUTPUT;
			gpio_config(&config);
			gpio_set_level(kResetPin, 0);
			vTaskDelay(pdMS_TO_TICKS(10));
			gpio_set_level(kResetPin, 1);
			pulsed = true;
		}
#if GEA_BOARD_HAS_EXPANDER
		if (!pulsed && kExpanderResetPin >= 0) {
			auto &expander = gea::platform::esp32::chip_bindings::expanders::ioExpander();
			if (expander.writePin(kExpanderResetPin, false)) {
				vTaskDelay(pdMS_TO_TICKS(10));
				pulsed = expander.writePin(kExpanderResetPin, true);
			}
		}
#endif
		vTaskDelay(pdMS_TO_TICKS(pulsed ? 60 : 20));
	}

	bool wake() {
		bool ok = writeRegister(0xD0000400);
		vTaskDelay(pdMS_TO_TICKS(20));
		ok = writeRegister(0xD0000400) || ok;
		vTaskDelay(pdMS_TO_TICKS(20));
		ok = writeRegister(0xD0000000) && ok;
		ok = writeRegister(0xD0000C00) && ok;
		ok = writeRegister(0xD0000100) && ok;
		return ok;
	}

	bool writeRegister(std::uint32_t reg) {
		const std::uint8_t bytes[4] = {std::uint8_t(reg >> 24), std::uint8_t(reg >> 16), std::uint8_t(reg >> 8), std::uint8_t(reg)};
		return i2c_master_transmit(device_, bytes, sizeof(bytes), kTimeoutMs) == ESP_OK;
	}

	bool readRegister(std::uint32_t reg, std::uint8_t *data, std::size_t length) {
		const std::uint8_t bytes[4] = {std::uint8_t(reg >> 24), std::uint8_t(reg >> 16), std::uint8_t(reg >> 8), std::uint8_t(reg)};
		return i2c_master_transmit_receive(device_, bytes, sizeof(bytes), data, length, kTimeoutMs) == ESP_OK;
	}

	// Fills up to kMaxFingers samples in display coordinates; returns how many.
	int readReport(Sample *out) {
		std::uint8_t data[9 + 4 * 5]{};
		if (!readRegister(0xD0070000, data, 9)) return -1;
		const int fingers = data[3] & 0x0f;
		const int keys = data[3] >> 4;
		const int records = std::min(fingers + keys, 5);
		bool ok = true;
		if (records > 1) ok = i2c_master_receive(device_, &data[9], static_cast<std::size_t>(records - 1) * 5, kTimeoutMs) == ESP_OK;
		writeRegister(0xD00002AB);
		if (!ok) return -1;
		if (fingers == 0 || (data[8] >> 4) == 0) return 0;
		const int points = std::min({fingers, records - keys, kMaxFingers});
		for (int i = 0; i < points; ++i) {
			const int at = (keys + i) * 5;
			int x = data[at + 4] | ((data[at + 7] & 0x0f) << 8);
			int y = data[at + 5] | ((data[at + 7] & 0xf0) << 4);
			if (gea::platform::board::touch.swapXy) std::swap(x, y);
			if (gea::platform::board::touch.mirrorX) x = kWidth - 1 - x;
			if (gea::platform::board::touch.mirrorY) y = kHeight - 1 - y;
			out[i] = Sample{true, std::clamp(x, 0, kWidth - 1), std::clamp(y, 0, kHeight - 1)};
		}
		return points;
	}

	static void IRAM_ATTR interruptEntry(void *arg) {
		auto *self = static_cast<Cst3530 *>(arg);
		BaseType_t woken = pdFALSE;
		if (self->task_) vTaskNotifyGiveFromISR(self->task_, &woken);
		portYIELD_FROM_ISR(woken);
	}

	static void taskEntry(void *arg) { static_cast<Cst3530 *>(arg)->loop(); }

	// Per-finger slots, as the GT911 and CST9217 bindings track them: each
	// emits its own Down/Move/Up tagged with its pointer ID.
	void loop() {
		bool active[kMaxFingers] = {};
		int lastX[kMaxFingers] = {};
		int lastY[kMaxFingers] = {};
		bool anyActive = false;
		int readFailures = 0;
		while (true) {
			constexpr bool kInterruptDriven = kInterruptPin >= 0;
			// An acknowledged report is not a new sample. Wait for INT during
			// motion too, retaining a watchdog read for a missed release.
			ulTaskNotifyTake(pdTRUE, !kInterruptDriven ? pdMS_TO_TICKS(kPollIntervalMs)
			    : anyActive ? pdMS_TO_TICKS(50) : portMAX_DELAY);
			Sample samples[kMaxFingers];
			int count = readReport(samples);
			if (count < 0 && ++readFailures < 3) continue;
			readFailures = 0;
			if (count < 0) count = 0;
			current_ = count > 0 ? samples[0] : Sample{false, current_.x, current_.y};
			for (int slot = 0; slot < kMaxFingers; ++slot) {
				const bool now = slot < count;
				const int x = now ? samples[slot].x : lastX[slot];
				const int y = now ? samples[slot].y : lastY[slot];
				if (now && !active[slot]) {
					if (slot == 0) latestMove_ = Sample{true, x, y};
					notify(Phase::Down, true, x, y, slot);
				} else if (now && (x != lastX[slot] || y != lastY[slot])) {
					if (slot == 0) {
						latestMove_ = Sample{true, x, y};
						if (!latestMoveQueued_.exchange(true, std::memory_order_acq_rel)) notify(Phase::Move, true, x, y, slot);
					} else {
						notify(Phase::Move, true, x, y, slot);
					}
				} else if (!now && active[slot]) {
					notify(Phase::Up, false, x, y, slot);
				}
				if (now) {
					lastX[slot] = x;
					lastY[slot] = y;
				}
				active[slot] = now;
			}
			anyActive = count > 0;
		}
	}

	void notify(Phase phase, bool touching, int x, int y, int pointerId) {
		if (pointerObserver_) pointerObserver_(phase, touching, x, y, pointerId);
		else if (observer_ && pointerId == 0) observer_(phase, touching, x, y);
	}

	i2c_master_dev_handle_t device_ = nullptr;
	TaskHandle_t task_ = nullptr;
	Touchscreen::Observer observer_ = nullptr;
	Touchscreen::PointerObserver pointerObserver_ = nullptr;
	Sample current_{};
	Sample latestMove_{};
	std::atomic<bool> latestMoveQueued_{false};
	bool initialized_ = false;
};

}  // namespace

void gea::platform::touch::Touchscreen::setObserver(Observer observer) { Cst3530::instance().setObserver(observer); }

// Strong override of the runtime's weak no-op: the CST3530 reports several
// fingers, so every contact reaches the app.
void gea::platform::touch::Touchscreen::setPointerObserver(PointerObserver observer) {
	Cst3530::instance().setPointerObserver(observer);
}

bool gea::platform::touch::Touchscreen::init() { return Cst3530::instance().begin(); }

int gea::platform::touch::Touchscreen::read(int *x, int *y) {
	Sample sample;
	const bool touching = Cst3530::instance().read(sample);
	if (x) *x = sample.x;
	if (y) *y = sample.y;
	return touching ? 1 : 0;
}

int gea::platform::touch::Touchscreen::readCached(int *x, int *y) {
	const Sample sample = Cst3530::instance().cached();
	if (x) *x = sample.x;
	if (y) *y = sample.y;
	return sample.touching ? 1 : 0;
}

void gea::platform::touch::Touchscreen::consumeLatestMove(int *x, int *y) { Cst3530::instance().consumeLatestMove(x, y); }

void gea::platform::touch::Touchscreen::injectEvent(Phase phase, bool touching, int x, int y) {
	Cst3530::instance().injectEvent(phase, touching, x, y);
}
