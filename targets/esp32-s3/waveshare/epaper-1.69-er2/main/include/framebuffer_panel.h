#pragma once
#include <cstdint>
namespace framebuffer_panel {
bool init();
void present(const uint16_t *pixels);
} // namespace framebuffer_panel
