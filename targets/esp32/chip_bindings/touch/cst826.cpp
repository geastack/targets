// ESP-IDF binding for the Hynitron CST826 touch controller (the VIEWE
// DesKnob's), answering the Touchscreen surface itself.
//
// Register use follows VIEWE's esp_lcd_touch_cst826 1.0.0 (Apache-2.0): one
// finger at 0x02..0x06 -- count, then X high/low and Y high/low, with the
// contact's ID in the top nibble of Y high (0x0F once it has lifted). 0xAA
// reads 0x11 on this chip and 0xA6 its firmware version. INT falls for every
// report; only a hardware reset wakes the controller from sleep.

#include "touch.h"

#include "board.h"
#include "display.h"
#include "i2c.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <utility>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

using gea::platform::touch::Phase;
using gea::platform::touch::Touchscreen;

constexpr char kTag[] = "cst826";
constexpr std::uint8_t kAddress = 0x15;
constexpr std::uint32_t kI2cHz = 400000;
constexpr int kTimeoutMs = 50;
constexpr std::uint8_t kReportRegister = 0x02;
constexpr std::uint8_t kChipTypeRegister = 0xAA;
constexpr std::uint8_t kFirmwareRegister = 0xA6;
constexpr std::uint8_t kChipType = 0x11;
constexpr std::uint8_t kLiftedId = 0x0F;
constexpr gpio_num_t kResetPin = gea::platform::board::touch.reset;
constexpr gpio_num_t kInterruptPin = gea::platform::board::touch.interrupt;
constexpr bool kInterruptDriven = kInterruptPin != GPIO_NUM_NC;
constexpr int kWidth = gea::platform::display::kWidth;
constexpr int kHeight = gea::platform::display::kHeight;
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

class Cst826 {
public:
	static Cst826 &instance() {
		static Cst826 controller;
		return controller;
	}

	void setObserver(Touchscreen::Observer observer) { observer_ = observer; }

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
		std::uint8_t type = 0;
		std::uint8_t firmware = 0;
		if (!readRegister(kChipTypeRegister, &type, 1)) {
			ESP_LOGE(kTag, "CST826 did not answer at 0x%02x", kAddress);
			return false;
		}
		readRegister(kFirmwareRegister, &firmware, 1);
		if (type != kChipType) ESP_LOGW(kTag, "unexpected chip type 0x%02x (a CST826 reads 0x%02x)", type, kChipType);
		if (xTaskCreatePinnedToCore(taskEntry, "cst826-touch", 4096, this, GEA_EMBEDDED_TOUCH_TASK_PRIORITY, &task_, 1) != pdPASS) return false;
		if constexpr (kInterruptDriven) {
			gpio_config_t interrupt{};
			interrupt.pin_bit_mask = 1ULL << (static_cast<unsigned>(kInterruptPin) & 63u);
			interrupt.mode = GPIO_MODE_INPUT;
			interrupt.pull_up_en = GPIO_PULLUP_ENABLE;
			interrupt.intr_type = GPIO_INTR_NEGEDGE;
			gpio_config(&interrupt);
			const esp_err_t err = gpio_install_isr_service(0);
			if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;
			gpio_isr_handler_add(kInterruptPin, interruptEntry, this);
		}
		initialized_ = true;
		ESP_LOGI(kTag, "touch ready, firmware 0x%02x (%s)", firmware, kInterruptDriven ? "interrupt-driven" : "polled");
		return true;
	}

	bool read(Sample &out) {
		Sample sample{false, current_.x, current_.y};
		readReport(sample);
		current_ = out = sample;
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
		if (observer_) observer_(phase, touching, x, y);
	}

private:
	void reset() {
		if constexpr (kResetPin == GPIO_NUM_NC) return;
		gpio_config_t config{};
		config.pin_bit_mask = 1ULL << (static_cast<unsigned>(kResetPin) & 63u);
		config.mode = GPIO_MODE_OUTPUT;
		gpio_config(&config);
		gpio_set_level(kResetPin, 0);
		vTaskDelay(pdMS_TO_TICKS(10));
		gpio_set_level(kResetPin, 1);
		vTaskDelay(pdMS_TO_TICKS(50));
	}

	bool readRegister(std::uint8_t reg, std::uint8_t *data, std::size_t length) {
		return i2c_master_transmit_receive(device_, &reg, 1, data, length, kTimeoutMs) == ESP_OK;
	}

	// False when the bus failed; otherwise `out` holds the contact, in display
	// coordinates, or keeps its last position with touching cleared.
	bool readReport(Sample &out) {
		std::uint8_t data[5]{};
		if (!readRegister(kReportRegister, data, sizeof(data))) return false;
		out.touching = (data[0] & 0x0F) == 1 && (data[3] >> 4) != kLiftedId;
		if (!out.touching) return true;
		int x = ((data[1] & 0x0F) << 8) | data[2];
		int y = ((data[3] & 0x0F) << 8) | data[4];
		if (gea::platform::board::touch.swapXy) std::swap(x, y);
		if (gea::platform::board::touch.mirrorX) x = kWidth - 1 - x;
		if (gea::platform::board::touch.mirrorY) y = kHeight - 1 - y;
		out.x = std::clamp(x, 0, kWidth - 1);
		out.y = std::clamp(y, 0, kHeight - 1);
		return true;
	}

	static void IRAM_ATTR interruptEntry(void *arg) {
		auto *self = static_cast<Cst826 *>(arg);
		BaseType_t woken = pdFALSE;
		if (self->task_) vTaskNotifyGiveFromISR(self->task_, &woken);
		portYIELD_FROM_ISR(woken);
	}

	static void taskEntry(void *arg) { static_cast<Cst826 *>(arg)->loop(); }

	void loop() {
		Sample last;
		int readFailures = 0;
		while (true) {
			// While a finger is down a read follows even without an interrupt,
			// so a release whose pulse was missed still ends the gesture.
			ulTaskNotifyTake(pdTRUE, !kInterruptDriven ? pdMS_TO_TICKS(kPollIntervalMs)
			    : last.touching ? pdMS_TO_TICKS(50) : portMAX_DELAY);
			Sample sample = last;
			if (!readReport(sample)) {
				if (++readFailures < 3) continue;
				sample.touching = false;
			}
			readFailures = 0;
			current_ = sample;
			if (sample.touching && !last.touching) {
				latestMove_ = sample;
				notify(Phase::Down, sample);
			} else if (sample.touching && (sample.x != last.x || sample.y != last.y)) {
				latestMove_ = sample;
				if (!latestMoveQueued_.exchange(true, std::memory_order_acq_rel)) notify(Phase::Move, sample);
			} else if (!sample.touching && last.touching) {
				notify(Phase::Up, sample);
			}
			last = sample;
		}
	}

	void notify(Phase phase, const Sample &sample) {
		if (observer_) observer_(phase, sample.touching, sample.x, sample.y);
	}

	i2c_master_dev_handle_t device_ = nullptr;
	TaskHandle_t task_ = nullptr;
	Touchscreen::Observer observer_ = nullptr;
	Sample current_{};
	Sample latestMove_{};
	std::atomic<bool> latestMoveQueued_{false};
	bool initialized_ = false;
};

}  // namespace

void gea::platform::touch::Touchscreen::setObserver(Observer observer) { Cst826::instance().setObserver(observer); }

bool gea::platform::touch::Touchscreen::init() { return Cst826::instance().begin(); }

int gea::platform::touch::Touchscreen::read(int *x, int *y) {
	Sample sample;
	const bool touching = Cst826::instance().read(sample);
	if (x) *x = sample.x;
	if (y) *y = sample.y;
	return touching ? 1 : 0;
}

int gea::platform::touch::Touchscreen::readCached(int *x, int *y) {
	const Sample sample = Cst826::instance().cached();
	if (x) *x = sample.x;
	if (y) *y = sample.y;
	return sample.touching ? 1 : 0;
}

void gea::platform::touch::Touchscreen::consumeLatestMove(int *x, int *y) { Cst826::instance().consumeLatestMove(x, y); }

void gea::platform::touch::Touchscreen::injectEvent(Phase phase, bool touching, int x, int y) {
	Cst826::instance().injectEvent(phase, touching, x, y);
}
