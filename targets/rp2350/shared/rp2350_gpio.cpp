// RP2350 digital pins, through the Pico SDK.
//
// This is the platform half of the Gpio and Digital classes; the handle table,
// polling and edge delivery live in core's host/gpio.cpp, shared with ESP32.
// Edges come from the bank-0 GPIO interrupt: the handler only sets the pin's
// slot bit, and the callback runs on the app thread at the next frame.
//
// RP2350 has no addressable-LED peripheral the framework drives, so the
// AddressableLed calls report failure, as on platforms without the hardware.

#include "gpio.h"
#include "rp2350_gpio.h"

#include "hardware/gpio.h"
#include "hardware/irq.h"

#include <atomic>
#include <cstdint>

namespace {

using gea::platform::gpio::Gpio;

bool validPin(int pin) { return pin >= 0 && pin < static_cast<int>(NUM_BANK0_GPIOS); }

constexpr std::uint32_t kEdgeEvents = GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL;

// One bit per open Gpio slot, set from the edge interrupt, taken by the app thread.
std::atomic<unsigned> gEdges{0};
// One more than the slot a watched pin reports to; 0 when the pin is not
// watched, so the zero-initialised table needs no start-up code.
std::atomic<std::uint8_t> gWatchSlot[NUM_BANK0_GPIOS];
std::atomic<bool> gClaimed[NUM_BANK0_GPIOS];
// Open-drain pins: the chip has no open-drain output, so a high level is the
// pin released to input and a low level is the pin driven low.
bool gOpenDrain[NUM_BANK0_GPIOS];
bool gHandlerInstalled = false;

bool claimed(int pin) { return gClaimed[pin].load(std::memory_order_acquire); }

void edgeInterrupt()
{
	for (int pin = 0; pin < static_cast<int>(NUM_BANK0_GPIOS); ++pin) {
		const int slot = gWatchSlot[pin].load(std::memory_order_relaxed) - 1;
		if (slot < 0) continue;
		const std::uint32_t events = gpio_get_irq_event_mask(pin) & kEdgeEvents;
		if (!events) continue;
		gpio_acknowledge_irq(pin, events);
		gEdges.fetch_or(1u << slot, std::memory_order_relaxed);
	}
}

}  // namespace

namespace gea::platform::gpio {

bool Gpio::configureOutput(int pin) { return configure(pin, Output); }

bool Gpio::configureInput(int pin, bool pull_up) { return configure(pin, pull_up ? InputPullUp : InputPullDown); }

bool Gpio::write(int pin, bool level)
{
	if (!validPin(pin) || claimed(pin)) return false;
	if (gOpenDrain[pin]) {
		gpio_set_dir(pin, level ? GPIO_IN : GPIO_OUT);
		return true;
	}
	gpio_put(pin, level);
	return true;
}

bool Gpio::read(int pin)
{
	if (!validPin(pin)) return false;
	return gpio_get(pin);
}

bool Gpio::configure(int pin, int mode)
{
	if (!validPin(pin)) return false;
	const bool input = mode == Input || mode == InputPullUp || mode == InputPullDown || mode == InputPullUpDown;
	if (claimed(pin)) return input;
	if (!input && mode != Output && mode != OutputOpenDrain) return false;
	gpio_init(pin);
	gOpenDrain[pin] = false;
	if (input) {
		gpio_set_pulls(pin, (mode & InputPullUp) != 0, (mode & InputPullDown) != 0);
		gpio_set_dir(pin, GPIO_IN);
		return true;
	}
	gpio_disable_pulls(pin);
	if (mode == OutputOpenDrain) {
		// Released (high) until written low; the output latch stays low.
		gOpenDrain[pin] = true;
		gpio_put(pin, false);
		gpio_set_dir(pin, GPIO_IN);
		return true;
	}
	gpio_put(pin, false);
	gpio_set_dir(pin, GPIO_OUT);
	return true;
}

bool Gpio::watch(int pin, int edges, int slot)
{
	if (!validPin(pin) || slot < 0 || slot > 31 || claimed(pin)) return false;
	std::uint32_t events = 0;
	if (edges & kRising) events |= GPIO_IRQ_EDGE_RISE;
	if (edges & kFalling) events |= GPIO_IRQ_EDGE_FALL;
	if (!events) return false;
	if (!gHandlerInstalled) {
		// One handler for every bank-0 pin; it acknowledges only pins it watches.
		// Exclusive, not shared: the SDK's few shared-handler slots are taken by
		// USB, stdio and the panel's DMA, and nothing else here uses this
		// interrupt. If something does own it, the caller polls instead.
		if (irq_has_handler(IO_IRQ_BANK0)) return false;
		irq_set_exclusive_handler(IO_IRQ_BANK0, edgeInterrupt);
		irq_set_enabled(IO_IRQ_BANK0, true);
		gHandlerInstalled = true;
	}
	gpio_acknowledge_irq(pin, kEdgeEvents);
	gWatchSlot[pin].store(static_cast<std::uint8_t>(slot + 1), std::memory_order_release);
	gpio_set_irq_enabled(pin, events, true);
	return true;
}

void Gpio::unwatch(int pin)
{
	if (!validPin(pin) || claimed(pin)) return;
	gpio_set_irq_enabled(pin, kEdgeEvents, false);
	gWatchSlot[pin].store(0, std::memory_order_release);
	gpio_acknowledge_irq(pin, kEdgeEvents);
}

unsigned Gpio::takeEdges() { return gEdges.exchange(0, std::memory_order_acquire); }

bool AddressableLed::set(int, int, int, int) { return false; }
bool AddressableLed::off(int) { return false; }
bool AddressableLed::attach(int, int) { return false; }
bool AddressableLed::setPixel(int, int, int, int) { return false; }
bool AddressableLed::show() { return false; }
void AddressableLed::detach() {}

}  // namespace gea::platform::gpio

namespace gea::platform::rp2350::gpio {

void claimPin(int pin)
{
	if (validPin(pin)) gClaimed[pin].store(true, std::memory_order_release);
}

}  // namespace gea::platform::rp2350::gpio
