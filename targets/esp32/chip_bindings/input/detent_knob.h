#pragma once

// A knob whose detents pull one of two switches low, one per direction
// (board::knob.clockwise / counterClockwise), as on Waveshare's ESP32-P4 knob.
// Each detent posts one step through the input facade's rotary delta, the same
// `rotary` event a quadrature encoder produces.
namespace gea::platform::esp32::input {

void startDetentKnobTask();

}  // namespace gea::platform::esp32::input
