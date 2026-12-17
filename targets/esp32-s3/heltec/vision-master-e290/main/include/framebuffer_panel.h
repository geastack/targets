#pragma once
#include <cstdint>
namespace framebuffer_panel {
bool init();
int refreshCount();
int errorCount();
void printRefreshStats();
void present(const uint16_t *pixels);
}
