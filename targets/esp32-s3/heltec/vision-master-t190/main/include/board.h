#pragma once
#include "driver/spi_master.h"
#include "driver/gpio.h"

namespace gea::platform::board {
inline constexpr char model[] = "T190";
inline constexpr int batteryPin = 6;
inline constexpr auto externalPower = GPIO_NUM_5;
inline void initPanelPower() { gpio_set_level(GPIO_NUM_7, 0); gpio_set_direction(GPIO_NUM_7, GPIO_MODE_OUTPUT); }
inline constexpr struct {
	gpio_num_t sda, scl;
} i2c{GPIO_NUM_2, GPIO_NUM_1};

inline constexpr struct {
	spi_host_device_t spiHost;
	gpio_num_t mosi, sclk, cs, dc, reset, backlight;
} display{SPI3_HOST, GPIO_NUM_48, GPIO_NUM_38, GPIO_NUM_39, GPIO_NUM_47, GPIO_NUM_40, GPIO_NUM_17};
}
