#include "i2c.h"

#include "board.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {

constexpr gpio_num_t kSdaPin = gea::platform::board::i2c.sda;
constexpr gpio_num_t kSclPin = gea::platform::board::i2c.scl;
constexpr const char *TAG = "i2c";

// The primary bus takes whichever controller the driver hands out (-1) unless
// the chip family pins one: the P4 layer sets GEA_BOARD_PRIMARY_I2C_PORT to
// I2C_NUM_1, which is what every P4 board used before this file was shared.
#ifndef GEA_BOARD_PRIMARY_I2C_PORT
#define GEA_BOARD_PRIMARY_I2C_PORT -1
#endif

i2c_master_bus_handle_t primary_bus = nullptr;

}  // namespace

gea::platform::i2c::Bus gea::platform::i2c::Bus::primary() {
	if (primary_bus) return Bus(primary_bus);

	i2c_master_bus_config_t bus_cfg = {};
	bus_cfg.i2c_port = static_cast<i2c_port_num_t>(GEA_BOARD_PRIMARY_I2C_PORT);
	bus_cfg.sda_io_num = kSdaPin;
	bus_cfg.scl_io_num = kSclPin;
	bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
	bus_cfg.flags.enable_internal_pullup = true;

	const esp_err_t err = i2c_new_master_bus(&bus_cfg, &primary_bus);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(err));
		primary_bus = nullptr;
		return Bus(nullptr);
	}

	ESP_LOGI(TAG, "I2C bus ready (SDA=%d, SCL=%d)", static_cast<int>(kSdaPin), static_cast<int>(kSclPin));
	return Bus(primary_bus);
}

#if GEA_BOARD_HAS_AUX_I2C
namespace gea::platform::esp32::i2c {

// The board's second bus, opened by whoever first asks for its pins.
i2c_master_bus_handle_t auxiliaryBus() {
	static i2c_master_bus_handle_t bus = [] {
		i2c_master_bus_config_t config = {};
		config.i2c_port = -1;
		config.sda_io_num = board::auxiliaryI2c.sda;
		config.scl_io_num = board::auxiliaryI2c.scl;
		config.clk_source = I2C_CLK_SRC_DEFAULT;
		config.flags.enable_internal_pullup = true;
		i2c_master_bus_handle_t handle = nullptr;
		const esp_err_t err = i2c_new_master_bus(&config, &handle);
		if (err != ESP_OK) ESP_LOGE(TAG, "second I2C bus init failed: %s", esp_err_to_name(err));
		return err == ESP_OK ? handle : nullptr;
	}();
	return bus;
}

}  // namespace gea::platform::esp32::i2c
#define GEA_AUX_I2C_BUS gea::platform::esp32::i2c::auxiliaryBus
#endif

#include "i2c_routes.h"
