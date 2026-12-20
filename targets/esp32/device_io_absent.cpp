// The app-facing I2C bus and deep sleep for an app that uses neither.
//
// Same shape as audio_absent.cpp: @geastack/core's I2C and Power wrappers are
// compiled into every app that imports the package, so their host calls stay
// referenced even when the CLI's analysis proved the app never constructs an
// I2C device or calls Power. Linking these answers instead of device_io.cpp
// keeps the I2C master driver and the bus out of the firmware; every call
// reports the device as unavailable, which is what the wrappers already
// handle ("I2C unavailable").
#include "host/device_io.h"

namespace gea::host::device_io {

bool submit(int, const uint8_t *, size_t, size_t, bool, int, Completion) { return false; }
int open(int, int, int, int, int) { return 0; }
void close(int) {}
bool transfer(int, const uint8_t *, size_t, uint8_t *, size_t, bool, int) { return false; }
bool sleep(double, int, bool) { return false; }
int reason() { return 0; }
bool external(bool) { return false; }
bool radioSleep() { return false; }

}  // namespace gea::host::device_io
