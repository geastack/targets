// Battery level for a board with no fuel gauge: the battery rail behind a
// divider on an ADC pin (`chips.power.interface: "adc"`).
//
// The estimate follows VIEWE's viewe_desknob 0.1.2 battery driver
// (Apache-2.0). The rail reads high while USB feeds it, so a level at or above
// a full cell, or a jump over the last battery reading, means the charger is
// connected: the percentage then climbs slowly from where it stood instead of
// following the rail, and is measured again once the rail falls back.

#include "power.h"

#include "board.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <iterator>

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"

#if !CONFIG_IDF_TARGET_ESP32S31
#error "adc_battery.cpp converts raw codes with the ESP32-S31's ADC range; add this chip's conversion"
#endif

namespace {

constexpr char kTag[] = "adc_battery";
constexpr std::int64_t kSamplePeriodUs = 2'000'000;
constexpr int kSamples = 8;
// ESP-IDF has no calibration scheme for the ESP32-S31 yet. A single-ended pin
// reads the upper half of a differential range: 0..4393 spans -2 V..+2 V.
constexpr int kCodeSpan = 4393;
constexpr int kFullScaleMv = 2000;

constexpr int kChargerMv = 4150;
constexpr int kChargerStepMv = 80;
constexpr int kSettleSamples = 3;
constexpr std::int64_t kChargeUsPerPercent = 120'000'000;

// Open-circuit points of a 3.7 V lithium cell under a light load.
struct Point {
	int millivolts;
	int percent;
};
constexpr Point kCurve[] = {
    {4200, 100}, {4100, 91}, {4000, 76}, {3930, 62}, {3870, 50}, {3820, 40},
    {3780, 30},  {3740, 22}, {3680, 14}, {3600, 8},  {3500, 4},  {3300, 0},
};

int percentAt(int millivolts) {
	if (millivolts >= kCurve[0].millivolts) return kCurve[0].percent;
	for (std::size_t i = 1; i < std::size(kCurve); ++i) {
		const Point &high = kCurve[i - 1];
		const Point &low = kCurve[i];
		if (millivolts < low.millivolts) continue;
		return low.percent + (millivolts - low.millivolts) * (high.percent - low.percent) / (high.millivolts - low.millivolts);
	}
	return 0;
}

class BatteryMonitor {
public:
	bool start() {
		if (timer_) return true;
		constexpr gpio_num_t pin = gea::platform::board::battery.sense;
		adc_unit_t unit = ADC_UNIT_1;
		if (adc_oneshot_io_to_channel(pin, &unit, &channel_) != ESP_OK) {
			ESP_LOGE(kTag, "GPIO%d is not an ADC pin", static_cast<int>(pin));
			return false;
		}
		adc_oneshot_unit_init_cfg_t unitConfig = {};
		unitConfig.unit_id = unit;
		esp_err_t err = adc_oneshot_new_unit(&unitConfig, &adc_);
		adc_oneshot_chan_cfg_t channelConfig = {};
		channelConfig.atten = ADC_ATTEN_DB_0;
		channelConfig.bitwidth = ADC_BITWIDTH_DEFAULT;
		if (err == ESP_OK) err = adc_oneshot_config_channel(adc_, channel_, &channelConfig);
		if (err != ESP_OK) {
			ESP_LOGE(kTag, "ADC setup failed: %s", esp_err_to_name(err));
			return false;
		}
		gpio_set_pull_mode(pin, GPIO_FLOATING);
		sample();
		esp_timer_create_args_t timer = {};
		timer.callback = [](void *self) { static_cast<BatteryMonitor *>(self)->sample(); };
		timer.arg = this;
		timer.name = "battery";
		err = esp_timer_create(&timer, &timer_);
		if (err == ESP_OK) err = esp_timer_start_periodic(timer_, kSamplePeriodUs);
		ESP_LOGI(kTag, "battery rail %d mV on GPIO%d (uncalibrated)", rail_, static_cast<int>(pin));
		return err == ESP_OK;
	}

	int percent() const { return percent_.load(std::memory_order_relaxed); }
	bool charging() const { return charging_.load(std::memory_order_relaxed); }

private:
	bool readRail(int &millivolts) {
		int sum = 0;
		for (int i = 0; i < kSamples; ++i) {
			int raw = 0;
			if (adc_oneshot_read(adc_, channel_, &raw) != ESP_OK) return false;
			sum += std::clamp(raw, 0, kCodeSpan);
		}
		const int pin = std::clamp(sum / kSamples * (kFullScaleMv * 2) / kCodeSpan - kFullScaleMv, 0, kFullScaleMv);
		millivolts = pin * gea::platform::board::battery.dividerMilli / 1000;
		return true;
	}

	void sample() {
		int millivolts = 0;
		if (!readRail(millivolts)) return;
		rail_ = millivolts;
		const std::int64_t now = esp_timer_get_time();
		if (!charging()) {
			if (millivolts >= kChargerMv || (battery_ > 0 && millivolts >= battery_ + kChargerStepMv)) {
				chargerPeak_ = millivolts;
				chargerSince_ = now;
				chargerEntry_ = percent();
				charging_.store(true, std::memory_order_relaxed);
				ESP_LOGI(kTag, "charger connected (rail %d mV)", millivolts);
			}
		} else {
			chargerPeak_ = std::max(chargerPeak_, millivolts);
			// The radio's load dips the rail as far, but not below what a cell can give.
			if (millivolts < kChargerMv && millivolts + kChargerStepMv <= chargerPeak_) {
				charging_.store(false, std::memory_order_relaxed);
				settle_ = kSettleSamples;
				filtered_ = 0;
				ESP_LOGI(kTag, "charger removed (rail %d mV)", millivolts);
			}
		}
		if (charging()) {
			// Unknown until the board has once run from the battery alone.
			if (chargerEntry_ < 0) return;
			const int gained = static_cast<int>((now - chargerSince_) / kChargeUsPerPercent);
			percent_.store(std::max(chargerEntry_, std::min(chargerEntry_ + gained, 99)), std::memory_order_relaxed);
			return;
		}
		const int weight = settle_ > 0 ? 1 : 3;
		filtered_ = filtered_ == 0 ? millivolts : (filtered_ * weight + millivolts) / (weight + 1);
		if (settle_ > 0 && --settle_ > 0) return;
		battery_ = filtered_;
		percent_.store(percentAt(filtered_), std::memory_order_relaxed);
	}

	adc_oneshot_unit_handle_t adc_ = nullptr;
	adc_channel_t channel_ = ADC_CHANNEL_0;
	esp_timer_handle_t timer_ = nullptr;
	int rail_ = 0;
	int filtered_ = 0;
	int battery_ = 0;
	int settle_ = 0;
	int chargerPeak_ = 0;
	int chargerEntry_ = -1;
	std::int64_t chargerSince_ = 0;
	std::atomic<int> percent_{-1};
	std::atomic<bool> charging_{false};
};

BatteryMonitor &monitor() {
	static BatteryMonitor instance;
	return instance;
}

}  // namespace

namespace gea::platform::power {

// A failed gauge must not keep the board from starting.
bool Power::init() {
	monitor().start();
	return true;
}

int Power::batteryPercent() { return monitor().percent(); }

bool Power::charging() { return monitor().charging(); }

}  // namespace gea::platform::power
