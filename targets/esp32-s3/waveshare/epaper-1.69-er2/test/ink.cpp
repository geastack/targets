#include "../main/include/ink.h"
#include <cassert>
#include <array>

int main() {
  static_assert(ink::bytes == 80000);
  static_assert(ink::color(0) == 0 && ink::color(0xffff) == 1);
  static_assert(ink::color(0xffe0) == 2 && ink::color(0xf800) == 3);
  static_assert(ink::color(0x001f) == 5 && ink::color(0x07e0) == 6);

  std::array<uint16_t, 400 * 400> pixels{};
  std::array<uint8_t, ink::bytes> data{};
  pixels[0] = 0xffe0;
  pixels[1] = 0xf800;
  pixels[2] = 0x001f;
  pixels[3] = 0x07e0;
  pixels[399] = 0xffff;
  pixels[400] = 0xffff;
  pixels.back() = 0xf800;
  ink::pack(pixels.data(), data.data());
  assert(data[0] == 0x36 && data[40000] == 0x25);
  assert(data[99] == 1 && data[40100] == 0x10);
  assert(data[39999] == 3 && data.back() == 0);
  for (int i = 0; i <= 65535; ++i) {
    auto code = ink::color(i);
    assert(code <= 6 && code != 4);
  }
}
