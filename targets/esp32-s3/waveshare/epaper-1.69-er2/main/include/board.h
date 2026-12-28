#pragma once

#include "driver/gpio.h"
#include "driver/spi_master.h"

namespace gea::platform::board {

struct I2cBusConfig {
  gpio_num_t sda;
  gpio_num_t scl;
};

struct Es8311AudioConfig {
  // ESP-IDF 6.0 removed the legacy I2S driver and its i2s_port_t enum; the new
  // channel API's i2s_chan_config_t.id is a plain int (I2S_NUM_AUTO/_0 are now
  // int macros). Keep this an int so I2S_NUM_AUTO assigns cleanly.
  int i2sPort;
  gpio_num_t mclk;
  gpio_num_t bclk;
  gpio_num_t ws;
  gpio_num_t dout;
  gpio_num_t din;
  gpio_num_t powerAmplifier;
  // The microphones are on an ES7210 ADC (I2C 0x40) sharing the I2S bus; the
  // ES8311's own input is not wired to a mic on this board.
  int es7210Address;
  // Physical ES7210 input wired to the ES8311 analog playback reference.
  int es7210ReferenceMic;
  // Calibrate the cancelled near-end signal without clipping the ADC on echo.
  float aecOutputGain;
  bool aecAggressiveNlp;
};

struct Board {
  static constexpr I2cBusConfig i2c{GPIO_NUM_18, GPIO_NUM_17};
  struct Storage {
    gpio_num_t clk, cmd, d0;
  };
  static constexpr Storage storage{GPIO_NUM_3, GPIO_NUM_4, GPIO_NUM_2};
  static constexpr Es8311AudioConfig audio{
      .i2sPort = -1,
      .mclk = GPIO_NUM_39,
      .bclk = GPIO_NUM_42,
      .ws = GPIO_NUM_45,
      .dout = GPIO_NUM_41,
      .din = GPIO_NUM_40,
      .powerAmplifier = GPIO_NUM_46,
      .es7210Address = 0x40,
      .es7210ReferenceMic = 3,
      .aecOutputGain = 1.0f,
      .aecAggressiveNlp = false,
  };
};
inline constexpr auto i2c = Board::i2c;
inline constexpr auto audio = Board::audio;
struct LauncherButtonConfig {
  gpio_num_t pin;
  int activeLevel;
};
inline constexpr LauncherButtonConfig launcherButton{GPIO_NUM_0, 0};
} // namespace gea::platform::board
