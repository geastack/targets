#pragma once
#include <cstdint>
namespace framebuffer_panel {
constexpr int width = 296, height = 128, bytes = width * height / 8;

// Heltec ANGLE_0_DEGREE sends vertical bytes LSB-first after inversion.
// Pack the same wire order for IDF's MSB-first SPI. One means white.
enum class Rotation { Landscape, Inverted, Portrait, ReversePortrait };
inline int offset(int x, int y, Rotation rotation)
{
	switch (rotation) {
	case Rotation::Portrait: return (width - 1 - x) * height + y;
	case Rotation::ReversePortrait: return x * height + height - 1 - y;
	case Rotation::Inverted: return (height - 1 - y) * width + width - 1 - x;
	default: return y * width + x;
	}
}
inline void pack(const uint16_t *pixels, uint8_t *frame, Rotation rotation = Rotation::Landscape)
{
	for (int x = 0; x < width; ++x) {
		for (int y = 0; y < height; y += 8) {
			uint8_t bits = 0;
			for (int bit = 0; bit < 8; ++bit) {
				const unsigned p = pixels[offset(x, y + bit, rotation)];
				const unsigned luminance = 60 * (p >> 11) + 59 * ((p >> 5) & 63) + 22 * (p & 31);
				if (luminance >= 3130) bits |= 0x80 >> bit;
			}
			*frame++ = bits;
		}
	}
}
}

namespace framebuffer_panel {
// A landscape column occupies one contiguous controller RAM row.
constexpr int stride = height / 8;
struct Window {
	int first, end, top, bottom;
	int size() const { return (end - first) * (bottom - top); }
};
constexpr Window full{0, width, 0, stride};
inline Window changedWindow(const uint8_t *oldFrame, const uint8_t *next, int &bits)
{
	Window w{width, 0, stride, 0};
	bits = 0;
	for (int i = 0; i < bytes; ++i) {
		const unsigned diff = oldFrame[i] ^ next[i];
		if (!diff) continue;
		bits += __builtin_popcount(diff);
		const int column = i / stride, row = i % stride;
		if (column < w.first) w.first = column;
		w.end = column + 1;
		if (row < w.top) w.top = row;
		if (row >= w.bottom) w.bottom = row + 1;
	}
	return bits ? w : Window{};
}
inline bool usePartial(int consecutive, int changedBits)
{
	return consecutive < 20 && changedBits < width * height / 3;
}
}
