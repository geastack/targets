#pragma once

// Pins the board's own drivers own: its buttons (rp2350_gea_platform.cpp).
// The Gpio and Digital classes can still open such a pin as an input.
// Gpio::configure() then leaves the owner's setup alone, and Gpio::watch()
// declines, so the framework polls the pin instead of taking its interrupt.
namespace gea::platform::rp2350::gpio {

void claimPin(int pin);

}  // namespace gea::platform::rp2350::gpio
