#include "epaper_pixels.h"
#include <cassert>
#include <array>
using namespace framebuffer_panel;

int main()
{
	std::array<uint16_t, width * height> pixels{};
	std::array<uint8_t, bytes> result{};
	pixels[0] = 0xffff;
	pixels[width * 7] = 0xffff;
	pixels[width * 8 + 1] = 0xffff;
	pixels.back() = 0xffff;
	pack(pixels.data(), result.data());
	assert(result.size() == 4736 && result[0] == 0x81);
	assert(result[17] == 0x80 && result.back() == 1);
	for (int i = 1; i < bytes - 1; ++i) if (i != 17) assert(result[i] == 0);
	for (auto rotation : {Rotation::Portrait, Rotation::ReversePortrait, Rotation::Landscape, Rotation::Inverted}) {
		std::array<bool, width * height> seen{};
		for (int y = 0; y < height; ++y) {
			for (int x = 0; x < width; ++x) {
				const int at = offset(x, y, rotation);
				assert(at >= 0 && at < width * height && !seen[at]);
				seen[at] = true;
			}
		}
	}
	pixels.fill(0xffff);
	pack(pixels.data(), result.data());
	for (auto b : result) assert(b == 0xff);
	auto next = result;
	int bits = 0;
	assert(changedWindow(result.data(), next.data(), bits).size() == 0);
	for (int i = 0; i < bytes; ++i) {
		next[i] ^= 1;
		const auto span = changedWindow(result.data(), next.data(), bits);
		assert(span.first == i / stride && span.top == i % stride && span.size() == 1 && bits == 1);
		next[i] ^= 1;
	}
	next[258 * stride + 5] ^= 0x03;
	next[279 * stride + 7] ^= 0x80;
	const auto icon = changedWindow(result.data(), next.data(), bits);
	assert(icon.first == 258 && icon.end == 280 && icon.top == 5 && icon.bottom == 8);
	assert(icon.size() == 66 && bits == 3);
	next[0] = next.back() = 0;
	assert(changedWindow(result.data(), next.data(), bits).size() == bytes);
	assert(usePartial(19, 100) && !usePartial(20, 100));
	assert(!usePartial(0, width * height / 3));
}
