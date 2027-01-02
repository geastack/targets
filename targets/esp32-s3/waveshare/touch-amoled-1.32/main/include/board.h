#pragma once

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "driver/spi_master.h"

namespace gea::platform::board {

struct I2cBusConfig { gpio_num_t sda, scl; };
struct Co5300DisplayConfig {
  spi_host_device_t spiHost;
  gpio_num_t cs, pclk, data0, data1, data2, data3, reset, te;
};
struct Cst820TouchConfig { gpio_num_t reset, interrupt; };
struct Es8311AudioConfig {
  int i2sPort;
  gpio_num_t mclk, bclk, ws, dout, din, powerAmplifier;
  int micGainDb;
};
struct BatteryConfig { gpio_num_t sense; int divider; };

inline constexpr I2cBusConfig i2c{GPIO_NUM_47, GPIO_NUM_48};
inline constexpr Co5300DisplayConfig display{SPI2_HOST, GPIO_NUM_10, GPIO_NUM_11,
    GPIO_NUM_12, GPIO_NUM_13, GPIO_NUM_14, GPIO_NUM_15, GPIO_NUM_8, GPIO_NUM_9};
inline constexpr Cst820TouchConfig touch{GPIO_NUM_7, GPIO_NUM_6};
inline constexpr Es8311AudioConfig audio{I2S_NUM_AUTO, GPIO_NUM_38, GPIO_NUM_39,
    GPIO_NUM_41, GPIO_NUM_42, GPIO_NUM_40, GPIO_NUM_46, 20};
inline constexpr BatteryConfig battery{GPIO_NUM_4, 2};
inline constexpr gpio_num_t powerKey = GPIO_NUM_17;
inline constexpr gpio_num_t batteryEnable = GPIO_NUM_18;
inline constexpr gpio_num_t codecEnable = GPIO_NUM_16;

void resetTouchPanel();

}
