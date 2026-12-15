#pragma once

// Included by the board bus implementation. An explicit pin pair must reuse
// the controller already owned by the display, touch or other board devices.
// A partial match is reserved, and cannot be rerouted to a second controller.
extern "C" void *gea_board_i2c_bus(int data, int clock, bool *reserved)
{
	using namespace gea::platform;
	const auto overlaps = [&](const auto &pins) {
		return pins.sda == data || pins.scl == clock || pins.sda == clock || pins.scl == data;
	};
	*reserved = true;
	if (data == board::i2c.sda && clock == board::i2c.scl)
		return i2c::Bus::primary().nativeHandle();
	if (overlaps(board::i2c)) return nullptr;
#ifdef GEA_AUX_I2C_BUS
	if (data == board::auxiliaryI2c.sda && clock == board::auxiliaryI2c.scl)
		return GEA_AUX_I2C_BUS();
	if (overlaps(board::auxiliaryI2c)) return nullptr;
#endif
	*reserved = false;
	return nullptr;
}
