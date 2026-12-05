// Vibration motor of the Waveshare ESP32-S3-Touch-AMOLED-2.06 (`Haptics`).
//
// GPIO18 drives the motor through an MMBT3904 transistor: high runs it, low
// stops it. There is no PWM stage on the board, so strength only decides on
// or off. Same drive as Waveshare's factory VibrationTest: latch the pin low
// before the driver takes it, so enabling the output never kicks the motor.

#include "power.h"

#include <cstdint>
#include <mutex>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace {

constexpr gpio_num_t kMotorGpio = GPIO_NUM_18;
constexpr char kTag[] = "vibration";
// Long enough for any alert pattern; a stuck motor drains the battery.
constexpr double kMaxDurationMs = 5000;

std::mutex motorMutex;
bool motorReady = false;
esp_timer_handle_t stopTimer = nullptr;

void stopMotor(void *) {
	gpio_set_level(kMotorGpio, 0);
}

bool ensureMotor() {
	if (motorReady) return true;
	esp_err_t err = gpio_set_level(kMotorGpio, 0);
	if (err == ESP_OK) {
		const gpio_config_t config = {
			.pin_bit_mask = 1ULL << kMotorGpio,
			.mode = GPIO_MODE_OUTPUT,
			.pull_up_en = GPIO_PULLUP_DISABLE,
			.pull_down_en = GPIO_PULLDOWN_DISABLE,
			.intr_type = GPIO_INTR_DISABLE,
		};
		err = gpio_config(&config);
	}
	if (err == ESP_OK) err = gpio_set_level(kMotorGpio, 0);
	if (err == ESP_OK && !stopTimer) {
		const esp_timer_create_args_t args = {
			.callback = stopMotor,
			.arg = nullptr,
			.dispatch_method = ESP_TIMER_TASK,
			.name = "vibration_stop",
			.skip_unhandled_events = true,
		};
		err = esp_timer_create(&args, &stopTimer);
	}
	if (err != ESP_OK) {
		ESP_LOGE(kTag, "motor GPIO%d setup failed: %s", static_cast<int>(kMotorGpio), esp_err_to_name(err));
		return false;
	}
	motorReady = true;
	return true;
}

}  // namespace

bool gea::platform::power::Power::vibrate(double durationMs, int strength) {
	std::lock_guard<std::mutex> lock(motorMutex);
	if (!ensureMotor()) return false;
	esp_timer_stop(stopTimer);  // ESP_ERR_INVALID_STATE when idle is fine
	if (!(durationMs > 0) || strength <= 0) {
		gpio_set_level(kMotorGpio, 0);
		return true;
	}
	if (durationMs > kMaxDurationMs) durationMs = kMaxDurationMs;
	if (gpio_set_level(kMotorGpio, 1) != ESP_OK) return false;
	return esp_timer_start_once(stopTimer, static_cast<uint64_t>(durationMs * 1000)) == ESP_OK;
}

bool gea::platform::power::Power::canVibrate() { return true; }
