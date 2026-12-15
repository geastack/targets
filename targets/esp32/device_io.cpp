#include "host/device_io.h"
#include "i2c.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include <mutex>

extern "C" void *gea_board_i2c_bus(int, int, bool *) __attribute__((weak));

namespace gea::host::device_io {
namespace {
struct Device {
	i2c_master_dev_handle_t dev{};
	i2c_master_bus_handle_t bus{};
	int data{}, clock{}, address{};
	bool owned{};
};
Device devices[32];
std::mutex busLock;
Device *lookup(int id) {
	return id > 0 && id <= 32 && devices[id-1].dev ? &devices[id-1] : nullptr;
}
}

int open(int address, int data, int clock, int hz) {
	std::lock_guard guard(busLock);
	bool primary = data == -1 && clock == -1;
	void *native = nullptr;
	if (primary) native = platform::i2c::Bus::primary().nativeHandle();
	else if (gea_board_i2c_bus) native = gea_board_i2c_bus(data, clock, &primary);
	if (!primary && (data < 0 || clock < 0 || data >= GPIO_NUM_MAX || clock >= GPIO_NUM_MAX ||
	    !GPIO_IS_VALID_OUTPUT_GPIO(data) || !GPIO_IS_VALID_OUTPUT_GPIO(clock) || data == clock)) return 0;
	Device *slot = nullptr;
	auto bus = static_cast<i2c_master_bus_handle_t>(native);
	if (primary && !bus) return 0;
	for (auto &d : devices) {
		if (!d.dev) { if (!slot) slot = &d; continue; }
		if (!primary && d.owned) {
			if (d.data == data && d.clock == clock) bus = d.bus;
			else if (d.data == data || d.clock == clock || d.data == clock || d.clock == data) return 0;
		}
		if (bus == d.bus && address == d.address) return 0;
	}
	if (!slot) return 0;
	const bool fresh = !bus;
	if (fresh) {
		i2c_master_bus_config_t cfg{};
		cfg.i2c_port = -1;
		cfg.sda_io_num = static_cast<gpio_num_t>(data);
		cfg.scl_io_num = static_cast<gpio_num_t>(clock);
		cfg.clk_source = I2C_CLK_SRC_DEFAULT;
		cfg.flags.enable_internal_pullup = true;
		if (i2c_new_master_bus(&cfg, &bus) != ESP_OK) return 0;
	}
	i2c_device_config_t cfg{};
	cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
	cfg.device_address = address;
	cfg.scl_speed_hz = hz;
	i2c_master_dev_handle_t dev{};
	if (i2c_master_bus_add_device(bus, &cfg, &dev) != ESP_OK) {
		if (fresh) i2c_del_master_bus(bus);
		return 0;
	}
	*slot = {dev, bus, data, clock, address, !primary};
	return 1 + (slot - devices);
}

void close(int handle) {
	std::lock_guard guard(busLock);
	auto *slot = lookup(handle);
	if (!slot || i2c_master_bus_rm_device(slot->dev) != ESP_OK) return;
	const auto old = *slot;
	*slot = {};
	if (!old.owned) return;
	for (const auto &d : devices) if (d.bus == old.bus) return;
	i2c_del_master_bus(old.bus);
}

bool transfer(int handle, const uint8_t *tx, size_t n, uint8_t *rx, size_t m) {
	std::lock_guard guard(busLock);
	auto *d = lookup(handle);
	if (!d) return false;
	constexpr int timeout = 250;
	if (n && m) return i2c_master_transmit_receive(d->dev, tx, n, rx, m, timeout) == ESP_OK;
	if (n) return i2c_master_transmit(d->dev, tx, n, timeout) == ESP_OK;
	if (m) return i2c_master_receive(d->dev, rx, m, timeout) == ESP_OK;
	return i2c_master_probe(d->bus, d->address, timeout) == ESP_OK;
}
}
