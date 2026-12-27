#pragma once

#include <array>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/spi_master.h"

// Espressif ESP-Mosaico, hardware V1.2 (V1.1 shares the mapping).
//
// ESP32-S31 (dual-core RISC-V, 320 MHz) with 16 MB in-package octal PSRAM,
// 16 MB quad NOR flash, a 480x480 CO5300 QSPI AMOLED with a CST9220 touch
// controller, ES8311 codec + NS4150B amplifier, BMI270 IMU, two BMM150
// magnetometers, a BQ27220 fuel gauge and 128 MB SPI NAND.
//
// The chips and their pins are in ../../mosaico.json, which the shared ESP32-S31
// base builds from; this header adds what only this board has. Pins come from
// the board's own BSP (esp-mosaico-bsp, bsp/esp_mosaico.h) and
// the esp-dev-kits V1.2 user guide. V1.0 is NOT interchangeable: it swaps the
// LCD clock and reset (GPIO44/42) and puts the onboard I2C on GPIO0/1. Getting
// the swap wrong is silent -- every QSPI write reports success into a panel
// still held in reset.
//
// Everything on the panel side sits behind VCC_3V3, a high-side switch whose
// enable (GPIO60) is ACTIVE LOW. Nothing on that rail answers until the board
// power code has opened it; see board_power.cpp.

namespace gea::platform::board {

struct PowerConfig {
	// VCC_3V3 high-side switch enable, active low.
	gpio_num_t vcc3v3Enable;
	// Power-off request to the SAM8108 controller, open drain, asserted low.
	// Released (high impedance) for as long as the board should stay on.
	gpio_num_t powerOffRequest;
};

// The 1 Gbit SPI NAND (GD5F1GM7UEYIGR) on SPI3, pins per the esp-dev-kits V1.2
// user guide. nand_mount.cpp mounts it as the board's file storage. SPI2 is
// the panel's.
struct NandConfig {
	spi_host_device_t spiHost;
	gpio_num_t clk;
	gpio_num_t mosi;
	gpio_num_t miso;
	gpio_num_t cs;
	gpio_num_t wp;
	gpio_num_t hold;
};

inline constexpr NandConfig nand{
	.spiHost = SPI3_HOST,
	.clk = GPIO_NUM_20,
	.mosi = GPIO_NUM_21,
	.miso = GPIO_NUM_22,
	.cs = GPIO_NUM_23,
	.wp = GPIO_NUM_25,
	.hold = GPIO_NUM_24,
};

inline constexpr PowerConfig power{
	.vcc3v3Enable = GPIO_NUM_60,
	.powerOffRequest = GPIO_NUM_57,
};

// Physical positions used by the magnetic edge classifier: right, left.
inline constexpr std::array<std::uint8_t, 2> magnetometerAddresses{0x11, 0x12};

// Opens VCC_3V3 (soft-started) and releases the power-off request. Safe to
// call more than once; display init calls it through prepareDisplayPanel().
void powerOnRails();

}  // namespace gea::platform::board
