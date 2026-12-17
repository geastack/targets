#include "host/device_io.h"
#include "i2c.h"
#include "i2c_transaction.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_sleep.h"
#include "soc/soc_caps.h"
#include <mutex>
#include <memory>
#include <utility>
#include <cstring>
#include "host/worker.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

extern "C" void *gea_board_i2c_bus(int, int, bool *) __attribute__((weak));
extern "C" bool gea_board_prepare_sleep() __attribute__((weak));
extern "C" bool gea_board_radio_sleep() __attribute__((weak));
extern "C" bool gea_board_external_power(bool) __attribute__((weak));

namespace gea::host::device_io {
namespace {
struct Device {
	i2c_master_dev_handle_t dev{};
	i2c_master_bus_handle_t bus{};
	int data{}, clock{}, address{};
	bool owned{};
	int64_t until{};
	bool expired{}, closing{};
};
Device devices[32];
std::mutex busLock;
Device *lookup(int id) {
	return id > 0 && id <= 32 && devices[id-1].dev ? &devices[id-1] : nullptr;
}

Device *owner(i2c_master_bus_handle_t bus) {
	for (auto &d : devices) if (d.until && d.bus == bus) return &d;
	return nullptr;
}

void removeDevice(Device &slot) {
	if (i2c_master_bus_rm_device(slot.dev) != ESP_OK) return;
	const auto old = slot;
	slot = {};
	if (!old.owned) return;
	for (const auto &d : devices) if (d.bus == old.bus) return;
	i2c_del_master_bus(old.bus);
}

esp_timer_handle_t watchdog{};
void releaseBus(Device &slot, bool aborting) {
	gea_i2c_release(slot.dev, aborting);
	slot.until = 0;
	for (auto &d : devices) if (d.closing && d.bus == slot.bus) removeDevice(d);
	for (auto &d : devices) if (d.until) return;
	esp_timer_stop(watchdog);
}

void expireTransactions(void *) {
	std::unique_lock lock(busLock, std::try_to_lock);
	if (!lock) return;
	const auto now = esp_timer_get_time();
	for (auto &d : devices) {
		if (!d.until || d.until > now) continue;
		releaseBus(d, true);
		// The next call must not silently become an unrelated START.
		d.expired = true;
	}
}

bool armWatchdog() {
	if (!watchdog) {
		esp_timer_create_args_t args{};
		args.callback = expireTransactions;
		args.name = "i2c_hold";
		if (esp_timer_create(&args, &watchdog) != ESP_OK) return false;
	}
	return esp_timer_is_active(watchdog) || esp_timer_start_periodic(watchdog, 10000) == ESP_OK;
}
}

int open(int address, int data, int clock, int hz, int port) {
	if (port < -1 || port >= SOC_I2C_NUM) return 0;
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
	if (bus && port >= 0 && gea_i2c_port(bus) != port) return 0;
	if (!slot || owner(bus)) return 0;
	const bool fresh = !bus;
	if (fresh) {
		i2c_master_bus_config_t cfg{};
		cfg.i2c_port = static_cast<i2c_port_num_t>(port);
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
	if (!slot) return;
	if (slot->until) releaseBus(*slot, true);
	if (owner(slot->bus)) slot->closing = true;
	else removeDevice(*slot);
}

bool transfer(int handle, const uint8_t *tx, size_t n, uint8_t *rx, size_t m, bool stop, int operation) {
	std::lock_guard guard(busLock);
	auto *d = lookup(handle);
	if (!d || d->closing || std::exchange(d->expired, false)) return false;
	auto *held = owner(d->bus);
	if (held && held != d) return false;
	// A zero count alone cannot distinguish a read probe from a write
	// probe. Keep the operation kind even when both spans are empty.
	if (held || !stop || (operation == 1 && !m) ||
	    (operation == 2 && (!n || !m)) || operation == 3) {
		if (!held) {
			if (!gea_i2c_acquire(d->dev)) return false;
			if (!armWatchdog()) {
				gea_i2c_release(d->dev, true);
				return false;
			}
		} else if (esp_timer_get_time() >= d->until) {
			releaseBus(*d, true);
			return false;
		}
		const bool ok = gea_i2c_segment(d->dev, tx, n, rx, m, stop, operation);
		if (!ok || stop) releaseBus(*d, !ok);
		else d->until = esp_timer_get_time() + 250000;
		return ok;
	}
	constexpr int timeout = 250;
	if (n && m) return i2c_master_transmit_receive(d->dev, tx, n, rx, m, timeout) == ESP_OK;
	if (n) return i2c_master_transmit(d->dev, tx, n, timeout) == ESP_OK;
	if (m) return i2c_master_receive(d->dev, rx, m, timeout) == ESP_OK;
	return i2c_master_probe(d->bus, d->address, timeout) == ESP_OK;
}

namespace {
// An admission owns a slot until delivery on the application thread. Only
// copied bytes and a slot identity cross to the worker, never JS handles.
constexpr unsigned depth = 8;
struct Request {
    int handle;
    size_t n, m;
    unsigned slot, generation;
    bool stop;
    int operation;
    std::unique_ptr<uint8_t[]> bytes;
};
QueueHandle_t requests{};
Completion callbacks[depth];
unsigned epoch = 0;
bool registered = false;

void runTransfers(void *) {
    for (;;) {
        Request *raw = nullptr;
        xQueueReceive(requests, &raw, portMAX_DELAY);
        std::shared_ptr<Request> job(raw);
        auto *bytes = job->bytes.get();
        const bool ok = transfer(job->handle, bytes, job->n, bytes + job->n, job->m, job->stop, job->operation);
        auto main = workers::Context::main();
        // Preserve FIFO under event-loop backpressure. Posting wakes the
        // main task even if no animation frame is due.
        while (!main->stopped() && !main->post([job, ok] {
            if (job->generation != epoch) return;
            auto done = std::exchange(callbacks[job->slot], {});
            if (done) done(ok, job->bytes.get() + job->n);
        })) vTaskDelay(1);
    }
}
}

bool submit(int handle, const uint8_t *tx, size_t n, size_t m, bool stop, int operation, Completion done) {
    if (workers::Context::isWorkerCurrent() || !done) return false;
    unsigned slot = 0;
    while (slot < depth && callbacks[slot]) ++slot;
    if (slot == depth) return false;
    if (!requests) {
        requests = xQueueCreate(depth, sizeof(Request *));
        if (!requests) return false;
        if (xTaskCreate(runTransfers, "gea_i2c", 4096, nullptr, 5, nullptr) != pdPASS) {
            vQueueDelete(requests);
            requests = nullptr;
            return false;
        }
    }
    if (!registered) {
        workers::Context::main()->addCleanup([] {
            ++epoch;
            for (auto &callback : callbacks) callback = {};
            registered = false;
        });
        registered = true;
    }
    std::unique_ptr<Request> job(new (std::nothrow) Request{handle, n, m, slot, epoch, stop, operation, {}});
    if (!job || n > SIZE_MAX - m) return false;
    job->bytes.reset(new (std::nothrow) uint8_t[n + m]);
    if (!job->bytes) return false;
    if (n) std::memcpy(job->bytes.get(), tx, n);
    callbacks[slot] = std::move(done);
    auto *raw = job.release();
    if (xQueueSend(requests, &raw, 0) == pdTRUE) return true;
    delete raw;
    callbacks[slot] = {};
    return false;
}

bool external(bool on) { return gea_board_external_power && gea_board_external_power(on); }
bool radioSleep() { return gea_board_radio_sleep && gea_board_radio_sleep(); }
int reason() {
	switch (esp_sleep_get_wakeup_cause()) {
	case ESP_SLEEP_WAKEUP_UNDEFINED: return 0;
	case ESP_SLEEP_WAKEUP_TIMER: return 1;
	case ESP_SLEEP_WAKEUP_EXT0:
	case ESP_SLEEP_WAKEUP_EXT1:
	case ESP_SLEEP_WAKEUP_GPIO: return 2;
	default: return 3;
	}
}

bool sleep(double seconds, int pin, bool high) {
	if (pin < 0 && seconds <= 0) return false;
	if (pin >= 0) {
#if SOC_PM_SUPPORT_EXT1_WAKEUP
		if (pin >= 64 || !esp_sleep_is_valid_wakeup_gpio(static_cast<gpio_num_t>(pin))) return false;
		const auto level = high ? ESP_EXT1_WAKEUP_ANY_HIGH : static_cast<esp_sleep_ext1_wakeup_mode_t>(0);
		if (esp_sleep_enable_ext1_wakeup_io(1ULL << pin, level) != ESP_OK) return false;
#elif SOC_GPIO_SUPPORT_HP_PERIPH_PD_SLEEP_WAKEUP
		if (pin >= 64 || !esp_sleep_is_valid_wakeup_gpio(static_cast<gpio_num_t>(pin))) return false;
		if (esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(1ULL << pin,
		    high ? ESP_GPIO_WAKEUP_GPIO_HIGH : ESP_GPIO_WAKEUP_GPIO_LOW) != ESP_OK) return false;
#else
		return false;
#endif
	}
	const bool timer = seconds > 0;
	if ((!timer || esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(seconds * 1e6)) == ESP_OK) &&
	    (!gea_board_prepare_sleep || gea_board_prepare_sleep())) esp_deep_sleep_start();
	if (timer) esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
#if SOC_PM_SUPPORT_EXT1_WAKEUP
	if (pin >= 0) esp_sleep_disable_ext1_wakeup_io(1ULL << pin);
#elif SOC_GPIO_SUPPORT_HP_PERIPH_PD_SLEEP_WAKEUP
	if (pin >= 0) esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
#endif
	return false;
}
}
