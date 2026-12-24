// SPDX-License-Identifier: Apache-2.0
#pragma once

// Keeps the code that the running app is busy with in PSRAM, which refills the
// instruction cache faster than flash does. ESP32-S3 only; nothing elsewhere.
namespace gea::platform::esp32::services {

// Looks at what both cores execute for a while, then moves the busiest pages.
// To be called on the task that runs the app.
void keepHotCode();

// Goes back to flash and returns the memory.
void dropHotCode();

} // namespace gea::platform::esp32::services
