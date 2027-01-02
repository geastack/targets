#pragma once
#include <cstdint>
extern "C" std::uint32_t esp_rom_crc32_le(std::uint32_t crc, const std::uint8_t *bytes, std::uint32_t length);
