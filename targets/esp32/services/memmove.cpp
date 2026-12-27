// SPDX-License-Identifier: Apache-2.0
// The ESP32-S3 links memmove from its mask ROM, which moves one byte at a time:
// about eleven cycles each, 20 ms for a 466x466 frame. The ROM's memcpy moves
// whole words, and is right wherever the two ranges do not meet, which is
// nearly always: the standard library calls memmove for every plain copy.
// Wrapped in at link time (-Wl,--wrap=memmove, gea_framework.cmake), and in
// internal RAM because drivers copy while the flash cache is off.
#include "esp_attr.h"

#include <cstddef>
#include <cstdint>
#include <cstring>

extern "C" {
void *__real_memmove(void *to, const void *from, std::size_t count);

IRAM_ATTR void *__wrap_memmove(void *to, const void *from, std::size_t count)
{
	const auto into = reinterpret_cast<std::uintptr_t>(to);
	const auto out = reinterpret_cast<std::uintptr_t>(from);
	// Both differences wrap, so this holds only when neither range starts
	// inside the other.
	if (into - out >= count && out - into >= count) return std::memcpy(to, from, count);
	return __real_memmove(to, from, count);
}
}
