// Vibration motor behind a DRV8837 H-bridge (`Haptics`), as on Waveshare's
// ESP32-P4 knob: IN1 high with IN2 low spins the motor, both high brakes it
// through the bridge's low sides, both low lets it coast. Strength is a PWM
// duty on IN1 (the DRV8837 takes PWM on its inputs up to 250 kHz): IN1
// alternates drive and coast at 20 kHz, above hearing. An ERM motor will not
// start below about a third of full drive, so 1..100 maps onto 30..100 %
// duty and every pulse from rest opens with a short full-drive kick to spin
// it up. A pulse ends with a short brake so it stops instead of humming down,
// as in Waveshare's factory haptics.
//
// board::haptics.systimerGuard: on that board a spinning motor disturbs the
// ESP32-P4 enough that the SYSTIMER counters now and then jump back by
// seconds. The FreeRTOS tick alarm then waits seconds away and the interrupt
// watchdog resets the chip. While the motor runs (and for a moment after, as
// it spins down) a GPTimer checks every 500 us that the counters only move
// forward and puts one that went back where the CPU cycle count says it
// belongs. Ported from Waveshare's haptic_service.c.

#include "board.h"
#include "power.h"

#include <cinttypes>
#include <cstdint>
#include <mutex>

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/ledc.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "hal/systimer_ll.h"
#include "soc/soc_caps.h"

namespace {

using gea::platform::board::haptics;

constexpr char kTag[] = "haptics";
constexpr std::uint64_t kBrakeUs = 15 * 1000;
constexpr std::uint64_t kKickUs = 15 * 1000;
// LEDC timer 3 / channel 5: the display backlights use timers 0-1, channels 0-1.
constexpr ledc_mode_t kPwmMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kPwmTimer = LEDC_TIMER_3;
constexpr ledc_channel_t kPwmChannel = LEDC_CHANNEL_5;
constexpr std::uint32_t kPwmHz = 20000;
constexpr ledc_timer_bit_t kPwmBits = LEDC_TIMER_10_BIT;
constexpr std::uint32_t kPwmFull = (1u << 10) - 1;
constexpr std::uint32_t kPwmMinDuty = kPwmFull * 30 / 100;
// The motor keeps spinning down, and disturbing the board, after it is cut.
constexpr std::uint64_t kGuardTailUs = 200 * 1000;
constexpr std::uint64_t kGuardPeriodUs = 500;
// SYSTIMER counts the 40 MHz XTAL through its fixed 2.5 divider.
constexpr std::uint64_t kSystimerTicksPerUs = 16;

enum class Phase : std::uint8_t { Idle, Kick, Run, Brake, Tail };

std::mutex g_mutex;
bool g_ready = false;
esp_timer_handle_t g_timer = nullptr;
portMUX_TYPE g_phaseLock = portMUX_INITIALIZER_UNLOCKED;
Phase g_phase = Phase::Idle;
std::uint32_t g_runDuty = kPwmFull;
std::uint64_t g_runUs = 0;  // what is left of the pulse after the kick

gptimer_handle_t g_guard = nullptr;
bool g_guardRunning = false;
std::uint64_t g_guardLast[SOC_SYSTIMER_COUNTER_NUM];
std::uint32_t g_guardLastCycles = 0;
std::uint32_t g_cpuCyclesPerUs = 1;
volatile std::uint32_t g_guardRepairs = 0;

void setIn1(std::uint32_t duty)
{
	ledc_set_duty(kPwmMode, kPwmChannel, duty);
	ledc_update_duty(kPwmMode, kPwmChannel);
}

void motorCoast()
{
	gpio_set_level(haptics.in2, 0);
	setIn1(0);
}

void motorRun(std::uint32_t duty)
{
	gpio_set_level(haptics.in2, 0);
	setIn1(duty);
}

void motorBrake()
{
	setIn1(kPwmFull);
	gpio_set_level(haptics.in2, 1);
}

std::uint32_t dutyFor(int strength)
{
	if (strength >= 100) return kPwmFull;
	return kPwmMinDuty + (kPwmFull - kPwmMinDuty) * static_cast<std::uint32_t>(strength) / 100;
}

std::uint64_t IRAM_ATTR readSystimer(std::uint32_t unit)
{
	systimer_ll_counter_snapshot(&SYSTIMER, unit);
	while (!systimer_ll_is_counter_value_valid(&SYSTIMER, unit)) {
	}
	// LO, HI, then LO again: another reader may take a new snapshot in between.
	std::uint32_t lo;
	std::uint32_t hi;
	std::uint32_t loStart = systimer_ll_get_counter_value_low(&SYSTIMER, unit);
	do {
		lo = loStart;
		hi = systimer_ll_get_counter_value_high(&SYSTIMER, unit);
		loStart = systimer_ll_get_counter_value_low(&SYSTIMER, unit);
	} while (loStart != lo);
	return (static_cast<std::uint64_t>(hi) << 32) | lo;
}

bool IRAM_ATTR onGuardAlarm(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *)
{
	// The CPU cycle counter runs from the CPU PLL and keeps the true elapsed time.
	const std::uint32_t cycles = esp_cpu_get_cycle_count();
	const std::uint64_t elapsed =
		static_cast<std::uint64_t>(cycles - g_guardLastCycles) * kSystimerTicksPerUs / g_cpuCyclesPerUs;
	g_guardLastCycles = cycles;
	for (std::uint32_t unit = 0; unit < SOC_SYSTIMER_COUNTER_NUM; ++unit) {
		std::uint64_t value = readSystimer(unit);
		if (value < g_guardLast[unit]) {
			// A missed alarm fires as soon as the counter passes it again.
			value = g_guardLast[unit] + elapsed;
			systimer_ll_set_counter_value(&SYSTIMER, unit, value);
			systimer_ll_apply_counter_value(&SYSTIMER, unit);
			g_guardRepairs = g_guardRepairs + 1;
		}
		g_guardLast[unit] = value;
	}
	return false;
}

esp_err_t initGuard()
{
	g_cpuCyclesPerUs = esp_rom_get_cpu_ticks_per_us();
	const gptimer_config_t config = {
		.clk_src = GPTIMER_CLK_SRC_DEFAULT,
		.direction = GPTIMER_COUNT_UP,
		.resolution_hz = 1000 * 1000,
		.intr_priority = 0,
		.flags = {},
	};
	esp_err_t err = gptimer_new_timer(&config, &g_guard);
	if (err != ESP_OK) return err;
	gptimer_alarm_config_t alarm = {};
	alarm.alarm_count = kGuardPeriodUs;
	alarm.flags.auto_reload_on_alarm = true;
	gptimer_event_callbacks_t callbacks = {};
	callbacks.on_alarm = onGuardAlarm;
	err = gptimer_set_alarm_action(g_guard, &alarm);
	if (err == ESP_OK) err = gptimer_register_event_callbacks(g_guard, &callbacks, nullptr);
	if (err == ESP_OK) err = gptimer_enable(g_guard);
	if (err != ESP_OK) {
		gptimer_del_timer(g_guard);
		g_guard = nullptr;
	}
	return err;
}

// Both called with g_mutex held, or from the timer task where the phase
// machine serializes them.
void startGuard()
{
	if (!g_guard || g_guardRunning) return;
	g_guardLastCycles = esp_cpu_get_cycle_count();
	for (std::uint32_t unit = 0; unit < SOC_SYSTIMER_COUNTER_NUM; ++unit) g_guardLast[unit] = readSystimer(unit);
	g_guardRunning = gptimer_start(g_guard) == ESP_OK;
}

void stopGuard()
{
	if (!g_guard || !g_guardRunning) return;
	gptimer_stop(g_guard);
	g_guardRunning = false;
	const std::uint32_t repairs = g_guardRepairs;
	g_guardRepairs = 0;
	if (repairs) ESP_LOGW(kTag, "put the system timer back %" PRIu32 " time(s) while vibrating", repairs);
}

void onStep(void *)
{
	std::lock_guard<std::mutex> lock(g_mutex);
	portENTER_CRITICAL(&g_phaseLock);
	const Phase phase = g_phase;
	portEXIT_CRITICAL(&g_phaseLock);
	switch (phase) {
	case Phase::Kick:
		motorRun(g_runDuty);
		portENTER_CRITICAL(&g_phaseLock);
		g_phase = Phase::Run;
		portEXIT_CRITICAL(&g_phaseLock);
		esp_timer_start_once(g_timer, g_runUs);
		break;
	case Phase::Run:
		motorBrake();
		portENTER_CRITICAL(&g_phaseLock);
		g_phase = Phase::Brake;
		portEXIT_CRITICAL(&g_phaseLock);
		esp_timer_start_once(g_timer, kBrakeUs);
		break;
	case Phase::Brake:
		motorCoast();
		portENTER_CRITICAL(&g_phaseLock);
		g_phase = g_guard ? Phase::Tail : Phase::Idle;
		portEXIT_CRITICAL(&g_phaseLock);
		if (g_guard) esp_timer_start_once(g_timer, kGuardTailUs);
		break;
	case Phase::Tail:
		stopGuard();
		portENTER_CRITICAL(&g_phaseLock);
		g_phase = Phase::Idle;
		portEXIT_CRITICAL(&g_phaseLock);
		break;
	case Phase::Idle:
		break;
	}
}

bool ensureReady()
{
	if (g_ready) return true;
	// Latch both inputs low before the pins become outputs so setup never kicks the motor.
	gpio_set_level(haptics.in1, 0);
	gpio_set_level(haptics.in2, 0);
	gpio_config_t config = {};
	config.pin_bit_mask = (1ULL << haptics.in1) | (1ULL << haptics.in2);
	config.mode = GPIO_MODE_OUTPUT;
	config.pull_up_en = GPIO_PULLUP_DISABLE;
	config.pull_down_en = GPIO_PULLDOWN_DISABLE;
	config.intr_type = GPIO_INTR_DISABLE;
	esp_err_t err = gpio_config(&config);
	if (err == ESP_OK) {
		ledc_timer_config_t timer = {};
		timer.speed_mode = kPwmMode;
		timer.duty_resolution = kPwmBits;
		timer.timer_num = kPwmTimer;
		timer.freq_hz = kPwmHz;
		timer.clk_cfg = LEDC_AUTO_CLK;
		err = ledc_timer_config(&timer);
	}
	if (err == ESP_OK) {
		ledc_channel_config_t channel = {};
		channel.gpio_num = haptics.in1;
		channel.speed_mode = kPwmMode;
		channel.channel = kPwmChannel;
		channel.timer_sel = kPwmTimer;
		channel.duty = 0;
		err = ledc_channel_config(&channel);
	}
	if (err == ESP_OK) {
		motorCoast();
		esp_timer_create_args_t args = {};
		args.callback = onStep;
		args.dispatch_method = ESP_TIMER_TASK;
		args.name = "haptics";
		args.skip_unhandled_events = true;
		err = esp_timer_create(&args, &g_timer);
	}
	if (err != ESP_OK) {
		ESP_LOGE(kTag, "motor GPIO%d/GPIO%d setup failed: %s", static_cast<int>(haptics.in1),
		         static_cast<int>(haptics.in2), esp_err_to_name(err));
		return false;
	}
	if (haptics.systimerGuard && initGuard() != ESP_OK) {
		ESP_LOGW(kTag, "system timer guard unavailable; vibration may reset the board");
	}
	ESP_LOGI(kTag, "vibration motor on GPIO%d/GPIO%d%s", static_cast<int>(haptics.in1),
	         static_cast<int>(haptics.in2), g_guard ? ", system timer guard on" : "");
	g_ready = true;
	return true;
}

}  // namespace

bool gea::platform::power::Power::vibrate(double durationMs, int strength)
{
	std::lock_guard<std::mutex> lock(g_mutex);
	if (!ensureReady()) return false;
	esp_timer_stop(g_timer);  // ESP_ERR_INVALID_STATE when idle is fine
	if (!(durationMs > 0) || strength <= 0) {
		// Cut it now; keep the guard on while it spins down.
		motorBrake();
		portENTER_CRITICAL(&g_phaseLock);
		g_phase = Phase::Brake;
		portEXIT_CRITICAL(&g_phaseLock);
		return esp_timer_start_once(g_timer, kBrakeUs) == ESP_OK;
	}
	if (durationMs > haptics.maxOnMs) durationMs = haptics.maxOnMs;
	const auto pulseUs = static_cast<std::uint64_t>(durationMs * 1000);
	g_runDuty = dutyFor(strength);
	portENTER_CRITICAL(&g_phaseLock);
	const bool spinning = g_phase == Phase::Kick || g_phase == Phase::Run;
	portEXIT_CRITICAL(&g_phaseLock);
	startGuard();
	// From rest, a reduced duty first gets the full-drive kick; a motor that
	// is already turning just changes speed.
	if (!spinning && g_runDuty < kPwmFull && pulseUs > kKickUs) {
		g_runUs = pulseUs - kKickUs;
		motorRun(kPwmFull);
		portENTER_CRITICAL(&g_phaseLock);
		g_phase = Phase::Kick;
		portEXIT_CRITICAL(&g_phaseLock);
		return esp_timer_start_once(g_timer, kKickUs) == ESP_OK;
	}
	motorRun(g_runDuty);
	portENTER_CRITICAL(&g_phaseLock);
	g_phase = Phase::Run;
	portEXIT_CRITICAL(&g_phaseLock);
	return esp_timer_start_once(g_timer, pulseUs) == ESP_OK;
}

bool gea::platform::power::Power::canVibrate() { return true; }
