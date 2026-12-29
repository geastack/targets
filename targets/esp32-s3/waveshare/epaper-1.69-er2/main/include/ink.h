#pragma once
#include <cstdint>

namespace ink {
constexpr int bytes = 400 * 400 / 2;

// Nearest nominal ink in RGB565. Codes 4 and 7 are reserved.
constexpr uint8_t color(uint16_t pixel) {
  constexpr uint16_t palette[] = {0, 0xffff, 0xffe0, 0xf800, 0x001f, 0x07e0};
  constexpr uint8_t code[] = {0, 1, 2, 3, 5, 6};
  int best = 100000;
  uint8_t result = 0;
  for (int i = 0; i < 6; ++i) {
    int r = (pixel >> 11) - (palette[i] >> 11);
    int g = ((pixel >> 5) & 63) - ((palette[i] >> 5) & 63);
    int b = (pixel & 31) - (palette[i] & 31);
    int d = 4 * r * r + g * g + 4 * b * b;
    if (d < best) {
      best = d;
      result = code[i];
    }
  }
  return result;
}

// Primary drives odd columns. Each controller receives two pixels per byte.
inline void pack(const uint16_t *src, uint8_t *dst) {
  for (int i = 0; i < bytes / 2; ++i, src += 4) {
    dst[i] = (color(src[1]) << 4) | color(src[3]);
    dst[i + bytes / 2] = (color(src[0]) << 4) | color(src[2]);
  }
}
} // namespace ink
