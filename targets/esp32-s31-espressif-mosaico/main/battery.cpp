// The BQ27220 fuel gauge (0x55 on the onboard I2C bus): battery charge and
// whether the board is on external power.
//
// Espressif's own BSP (esp-mosaico-bsp, onboard/battery.c) drives the gauge
// through the espressif/bq27220 component and loads a CEDV profile for the
// board's cell into the gauge's RAM data memory on every start; without it the
// gauge reports charge against its 3000 mAh default and the percentage means
// nothing. The profile below is the BSP's, value for value.
//
// Attaching can take seconds (unseal, CONFIG UPDATE, reinit when the stored
// profile differs), so it runs on its own task; Power::batteryPercent() answers
// -1 ("no reading") until the first measurement is in.

#include "power.h"

#include "board.h"
#include "i2c.h"

#include <algorithm>
#include <atomic>

#include "bq27220.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

namespace {

constexpr const char *kTag = "battery";
// The BSP's port for the onboard bus; the board pins the primary bus to it
// (GEA_BOARD_PRIMARY_I2C_PORT) so i2c_bus wraps that bus instead of opening
// a second one on the same pins.
constexpr i2c_port_t kPort = I2C_NUM_0;
constexpr std::uint32_t kGaugeSpeedHz = 400000;
// The gauge updates once a second and allows two reads of a command a second;
// every two seconds keeps the charging icon close behind a plug or unplug.
constexpr TickType_t kPollTicks = pdMS_TO_TICKS(2000);

std::atomic<int> g_percent{-1};
std::atomic<bool> g_charging{false};

// Interim fixed-EDV profile Espressif characterized on two 80 mAh cells at 25 C.
parameter_cedv_t cellProfile()
{
	parameter_cedv_t p{};
	p.full_charge_cap = 80;
	p.design_cap = 80;
	p.reserve_cap = 0;
	p.near_full = 5;
	p.self_discharge_rate = 20;
	p.EDV0 = 3000;
	p.EDV1 = 3410;
	p.EDV2 = 3530;
	p.EMF = 3670;
	p.C0 = 115;
	p.R0 = 968;
	p.T0 = 4547;
	p.R1 = 4764;
	p.TC = 11;
	p.C1 = 0;
	p.DOD0 = 4147;
	p.DOD10 = 4002;
	p.DOD20 = 3969;
	p.DOD30 = 3938;
	p.DOD40 = 3880;
	p.DOD50 = 3824;
	p.DOD60 = 3794;
	p.DOD70 = 3753;
	p.DOD80 = 3677;
	p.DOD90 = 3574;
	p.DOD100 = 3490;
	return p;
}

gauging_config_t gaugingConfig()
{
	gauging_config_t c{};
	c.CCT = true;
	c.SC = true;
	c.FCC_LIM = true;
	c.FC_FOR_VDQ = true;
	c.IGNORE_SD = true;
	return c;
}

bq27220_handle_t attach()
{
	gea::platform::board::powerOnRails();
	if (!gea::platform::i2c::Bus::primary().available()) return nullptr;

	i2c_config_t bus{};
	bus.mode = I2C_MODE_MASTER;
	bus.sda_io_num = gea::platform::board::i2c.sda;
	bus.scl_io_num = gea::platform::board::i2c.scl;
	bus.sda_pullup_en = GPIO_PULLUP_ENABLE;
	bus.scl_pullup_en = GPIO_PULLUP_ENABLE;
	bus.master.clk_speed = kGaugeSpeedHz;
	i2c_bus_handle_t wrapped = i2c_bus_create(kPort, &bus);
	if (!wrapped) return nullptr;

	static const parameter_cedv_t profile = cellProfile();
	static const gauging_config_t gauging = gaugingConfig();
	bq27220_config_t config{};
	config.i2c_bus = wrapped;
	config.cfg = &gauging;
	config.cedv = &profile;
	bq27220_handle_t gauge = bq27220_create(&config);
	if (!gauge) return nullptr;
	if (bq27220_seal(gauge) != ESP_OK) {
		bq27220_delete(gauge);
		return nullptr;
	}
	return gauge;
}

void gaugeTask(void *)
{
	bq27220_handle_t gauge = attach();
	if (!gauge) {
		ESP_LOGW(kTag, "BQ27220 did not answer; no battery reading");
		vTaskDelete(nullptr);
		return;
	}
	ESP_LOGI(kTag, "BQ27220 online");
	for (;;) {
		battery_status_t status{};
		if (bq27220_get_battery_status(gauge, &status) == ESP_OK) {
			if (status.BATTPRES) {
				const int soc = static_cast<int>(bq27220_get_state_of_charge(gauge));
				g_percent.store(std::clamp(soc, 0, 100));
			} else {
				g_percent.store(-1);
			}
			// On external power: current flowing into the cell, or the gauge out
			// of discharge mode (charging or topped up). DSG alone lags a plug-in
			// by about a percent: the gauge leaves discharge mode only once the
			// charge current has stayed above its threshold for a while, and
			// this cell charges at ~60 mA, barely over the 50 mA default.
			g_charging.store(bq27220_get_current(gauge) > 0 || !status.DSG);
		}
		vTaskDelay(kPollTicks);
	}
}

}  // namespace

namespace gea::platform::power {

bool Power::init()
{
	static bool started = false;
	if (started) return true;
	started = xTaskCreate(gaugeTask, "battery", 4096, nullptr, 2, nullptr) == pdPASS;
	return started;
}

int Power::batteryPercent() { return g_percent.load(); }

bool Power::charging() { return g_charging.load(); }

}  // namespace gea::platform::power
