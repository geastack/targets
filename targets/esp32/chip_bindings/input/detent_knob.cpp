#include "chip_bindings/input/detent_knob.h"

#include "board.h"
#include "input.h"

#include <cstdint>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Same scheme as Waveshare's factory knob service: every edge only restarts a
// settle time, and the task reads the level once it has held. Measured by
// Waveshare on this knob: a detent holds its switch closed for 5 ms or more
// and detents are at least 12 ms apart, while contact bounce and the brief
// touch of the opposite switch as a detent releases last well under 1 ms.
// A step counts once, when its switch is first confirmed down.

namespace gea::platform::esp32::input {

namespace {

constexpr const char *kTag = "knob";
constexpr int kTaskStackBytes = 3072;
constexpr UBaseType_t kTaskPriority = 10;

struct KnobPin {
	gpio_num_t gpio;
	int step;
	std::uint32_t lastEdgeUs;  // guarded by g_pinLock
	bool settling;             // guarded by g_pinLock
	bool pressed;              // owned by the task
};

KnobPin g_pins[2] = {
	{gea::platform::board::knob.clockwise, 1, 0, false, false},
	{gea::platform::board::knob.counterClockwise, -1, 0, false, false},
};

portMUX_TYPE g_pinLock = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t g_task = nullptr;

void IRAM_ATTR onEdge(void *arg)
{
	auto *pin = static_cast<KnobPin *>(arg);
	const auto now = static_cast<std::uint32_t>(esp_timer_get_time());
	portENTER_CRITICAL_ISR(&g_pinLock);
	pin->lastEdgeUs = now;
	pin->settling = true;
	portEXIT_CRITICAL_ISR(&g_pinLock);
	BaseType_t woken = pdFALSE;
	if (g_task) vTaskNotifyGiveFromISR(g_task, &woken);
	portYIELD_FROM_ISR(woken);
}

// Confirms the pins whose level has held for the settle time; returns how long
// to wait before the next check.
TickType_t confirmPins(int &steps)
{
	const auto settleUs = static_cast<std::uint32_t>(gea::platform::board::knob.settleUs);
	std::uint32_t waitUs = UINT32_MAX;
	for (auto &pin : g_pins) {
		portENTER_CRITICAL(&g_pinLock);
		const bool settling = pin.settling;
		const std::uint32_t heldUs = static_cast<std::uint32_t>(esp_timer_get_time()) - pin.lastEdgeUs;
		const bool ready = settling && heldUs >= settleUs;
		bool pressed = false;
		if (ready) {
			pin.settling = false;
			pressed = gpio_get_level(pin.gpio) == 0;
		}
		portEXIT_CRITICAL(&g_pinLock);
		if (settling && !ready) {
			const std::uint32_t left = settleUs - heldUs;
			if (left < waitUs) waitUs = left;
			continue;
		}
		if (!ready) continue;
		if (pressed && !pin.pressed) steps += pin.step;
		pin.pressed = pressed;
	}
	if (waitUs == UINT32_MAX) return portMAX_DELAY;
	const TickType_t ticks = pdMS_TO_TICKS((waitUs + 999) / 1000);
	return ticks > 0 ? ticks : 1;
}

void runTask(void *)
{
	TickType_t wait = portMAX_DELAY;
	while (true) {
		ulTaskNotifyTake(pdTRUE, wait);
		int steps = 0;
		wait = confirmPins(steps);
		if (steps != 0) {
			ESP_LOGI(kTag, "step %+d", steps);
			gea::framework::input::queueRotaryDelta(steps);
		}
	}
}

}  // namespace

void startDetentKnobTask()
{
	if (g_task) return;
	for (auto &pin : g_pins) {
		gpio_config_t config = {};
		config.pin_bit_mask = 1ULL << pin.gpio;
		config.mode = GPIO_MODE_INPUT;
		config.pull_up_en = GPIO_PULLUP_ENABLE;
		config.pull_down_en = GPIO_PULLDOWN_DISABLE;
		config.intr_type = GPIO_INTR_ANYEDGE;
		const esp_err_t err = gpio_config(&config);
		if (err != ESP_OK) {
			ESP_LOGE(kTag, "GPIO%d setup failed: %s", static_cast<int>(pin.gpio), esp_err_to_name(err));
			return;
		}
		pin.pressed = gpio_get_level(pin.gpio) == 0;
	}
	if (xTaskCreate(runTask, "knob", kTaskStackBytes, nullptr, kTaskPriority, &g_task) != pdPASS) {
		ESP_LOGE(kTag, "failed to start the knob task");
		return;
	}
	// The shared GPIO ISR service; ESP_ERR_INVALID_STATE means another driver installed it.
	if (const esp_err_t err = gpio_install_isr_service(0); err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
		ESP_LOGE(kTag, "GPIO ISR service failed: %s", esp_err_to_name(err));
		return;
	}
	for (auto &pin : g_pins) {
		const esp_err_t err = gpio_isr_handler_add(pin.gpio, onEdge, &pin);
		if (err != ESP_OK) {
			ESP_LOGE(kTag, "GPIO%d interrupt failed: %s", static_cast<int>(pin.gpio), esp_err_to_name(err));
			return;
		}
	}
	ESP_LOGI(kTag, "knob on GPIO%d (clockwise) and GPIO%d (counter-clockwise)", static_cast<int>(g_pins[0].gpio),
	         static_cast<int>(g_pins[1].gpio));
}

}  // namespace gea::platform::esp32::input
