#pragma once
#include "driver/gpio.h"
#include "driver/spi_master.h"

namespace gea::platform::board {
inline constexpr char model[] = "E290";
inline constexpr int batteryPin = 7;
inline constexpr auto externalPower = GPIO_NUM_18;
inline constexpr auto led = GPIO_NUM_45;
inline void initPanelPower() {
	// Vext also powers the EPD. Keep the indicator dark until requested.
	gpio_set_level(led, 0);
	gpio_set_direction(led, GPIO_MODE_OUTPUT);
}
inline constexpr struct {
	gpio_num_t sda, scl;
} i2c{GPIO_NUM_39, GPIO_NUM_38};
inline constexpr struct {
	spi_host_device_t spiHost;
	gpio_num_t mosi, sclk, cs, dc, reset, busy;
} display{SPI3_HOST, GPIO_NUM_1, GPIO_NUM_2, GPIO_NUM_3, GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6};
}
