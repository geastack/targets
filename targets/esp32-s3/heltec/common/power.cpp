#include "power.h"
#include "services/device_control.h"
#include "host/display_orientation.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>
#include "vision_master.h"
#include "board.h"
#ifdef GEA_FRAMEBUFFER_PANEL
#include "framebuffer_panel.h"
#endif
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

namespace gea::platform::heltec {
namespace {
adc_oneshot_unit_handle_t adc;
adc_cali_handle_t calibration;
#ifdef GEA_VISION_MASTER_RADIO
VisionRadio *availableRadio;
int radioStatus = RADIOLIB_ERR_CHIP_NOT_FOUND;
#endif
// Retain the disabled rails and radio chip select until the next boot.
constexpr gpio_num_t retainedPins[] = {
	GPIO_NUM_8, GPIO_NUM_46, board::externalPower,
#ifdef GEA_FRAMEBUFFER_PANEL
	GPIO_NUM_45,
#else
	GPIO_NUM_7,
#endif
};
constexpr auto channel = static_cast<adc_channel_t>(board::batteryPin - 1);

void output(gpio_num_t pin, bool high)
{
	ESP_ERROR_CHECK(gpio_set_level(pin, high));
	ESP_ERROR_CHECK(gpio_set_direction(pin, GPIO_MODE_OUTPUT));
}

void initBattery()
{
	adc_oneshot_unit_init_cfg_t unit{};
	unit.unit_id = ADC_UNIT_1;
	adc_oneshot_chan_cfg_t config{};
	config.atten = ADC_ATTEN_DB_0;
	config.bitwidth = ADC_BITWIDTH_12;
	adc_cali_curve_fitting_config_t curve{};
	curve.unit_id = unit.unit_id;
	curve.chan = channel;
	curve.atten = config.atten;
	curve.bitwidth = config.bitwidth;
	if (adc_oneshot_new_unit(&unit, &adc) != ESP_OK ||
	    adc_oneshot_config_channel(adc, channel, &config) != ESP_OK ||
	    adc_cali_create_scheme_curve_fitting(&curve, &calibration) != ESP_OK)
		ESP_LOGW("vision_master", "Battery ADC unavailable");
}

#ifdef GEA_VISION_MASTER_RADIO
void initRadio()
{
	static EspHal hal(9, 11, 10, SPI2_HOST);
	static Module module(&hal, 8, 14, 12, 13);
	static VisionRadio chip(&module);
	chip.tcxoVoltage = Voltage1V8;
	ConfigLoRa_t config{};
	config.frequency = 868500000;
	config.spreadingFactor = 7;
	config.codingRate = 5;
	int &status = radioStatus;
	status = chip.begin(config);
	if (!status) status = chip.setDio2AsRfSwitch();
	if (status) {
		ESP_LOGW("vision_master", "HT-RA62 unavailable (%d)", status);
		return;
	}
	// RadioLib's blocking scan waits indefinitely for DIO1. Bound the probe
	// so a missing IRQ connection cannot prevent the app from booting.
	status = chip.startChannelScan();
	if (!status) {
		for (int i = 0; i < 50 && !gpio_get_level(GPIO_NUM_14); ++i) vTaskDelay(pdMS_TO_TICKS(2));
		status = gpio_get_level(GPIO_NUM_14) ? chip.getChannelScanResult() : RADIOLIB_ERR_RX_TIMEOUT;
	}
	if (chip.standby() == RADIOLIB_ERR_NONE &&
	    (status == RADIOLIB_CHANNEL_FREE || status == RADIOLIB_LORA_DETECTED))
		availableRadio = &chip;
	ESP_LOGI("vision_master", "SX1262 receive-only CAD=%d", status);
}
#endif
}

#ifdef GEA_VISION_MASTER_RADIO
VisionRadio *radio() { return availableRadio; }
#endif
void setExternalPower(bool enabled) { output(board::externalPower, enabled); }

int batteryMillivolts()
{
	if (!calibration) return -1;
	int sum = 0;
	for (int i = 0; i < 16; ++i) {
		int raw;
		if (adc_oneshot_read(adc, channel, &raw) != ESP_OK) return -1;
		sum += raw;
	}
	int mv;
	if (adc_cali_raw_to_voltage(calibration, sum / 16, &mv) != ESP_OK) return -1;
	return mv * 49 / 10; // schematic divider, 390k over 100k
}
}

void initVisionMaster()
{
	using namespace gea::platform::heltec;
	for (auto pin : retainedPins) gpio_hold_dis(pin);
	gpio_deep_sleep_hold_dis();
	setExternalPower(true);
	output(GPIO_NUM_46, true); // ADC_CTRL
	gea::platform::board::initPanelPower();
	initBattery();
#ifdef GEA_VISION_MASTER_RADIO
	initRadio();
	registerLoRa();
#else
	output(GPIO_NUM_8, true); // Keep the unclaimed SX1262 deselected.
#endif
	using Orientation = gea::framework::display::detail::DisplayOrientationState;
	Orientation::setSupportedOrientations("all");
	Orientation::setOrientation("landscape-primary");
	gea::platform::esp32::services::addCommand("BOARDINFO", [](char *) {
		std::printf("GEADEV:BOARDINFO model=%s radio=%s cad=%d battery_mv=%d boot=%d user=%d orientation=%s",
		            gea::platform::board::model,
#ifdef GEA_VISION_MASTER_RADIO
		            radio() ? "SX1262" : "unavailable", radioStatus,
#else
		            "disabled", 0,
#endif
		            batteryMillivolts(),
		            !gpio_get_level(GPIO_NUM_0), !gpio_get_level(GPIO_NUM_21), Orientation::orientationString().c_str());
#ifdef GEA_FRAMEBUFFER_PANEL
		std::printf(" refreshes=%d panel_errors=%d busy=%d", framebuffer_panel::refreshCount(),
		            framebuffer_panel::errorCount(), gpio_get_level(gea::platform::board::display.busy));
		framebuffer_panel::printRefreshStats();
#endif
#ifdef GEA_VISION_MASTER_RADIO
		printRadioStats();
#endif
		std::printf("\n");
	}, false);
	ESP_LOGI("vision_master", "VBAT sense %d mV", batteryMillivolts());
}

namespace gea::platform::power {
bool Power::init() { return true; }
int Power::batteryPercent()
{
	const int mv = heltec::batteryMillivolts();
	if (mv < 2500 || mv > 4350) return -1;
	if (mv <= 3300) return 0;
	if (mv >= 4200) return 100;
	return (mv - 3300) / 9;
}
}

extern "C" void gea_display_set_powered(int);
extern "C" int gea_display_powered();
#ifdef GEA_VISION_MASTER_RADIO
extern "C" bool gea_board_radio_sleep() __attribute__((weak));
#endif

extern "C" bool gea_board_external_power(bool on)
{
#ifdef GEA_FRAMEBUFFER_PANEL
	// EPD shares Vext. Never remove its supply during a waveform.
	if (!on) {
		gea_display_set_powered(0);
		if (gea_display_powered()) return false;
	}
#endif
	gea::platform::heltec::setExternalPower(on);
	return true;
}

extern "C" bool gea_board_prepare_sleep()
{
	using namespace gea::platform::heltec;
#ifdef GEA_VISION_MASTER_RADIO
	if (radio() && (!gea_board_radio_sleep || !gea_board_radio_sleep())) return false;
#endif
	gea_display_set_powered(0);
	if (gea_display_powered()) return false;
	setExternalPower(false);
	output(GPIO_NUM_46, false);
#ifdef GEA_FRAMEBUFFER_PANEL
	output(GPIO_NUM_45, false);
#else
	output(GPIO_NUM_7, true);
#endif
	output(GPIO_NUM_8, true);
	for (auto pin : retainedPins) gpio_hold_en(pin);
	gpio_deep_sleep_hold_en();
	return true;
}
