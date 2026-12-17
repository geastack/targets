#include "board.h"
#include "../../common/vision_master.h"
#include "host/display_orientation.h"
#include "framebuffer_panel.h"
#include "epaper_pixels.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <atomic>
#include <array>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <initializer_list>

namespace framebuffer_panel {
namespace {
constexpr auto pins = gea::platform::board::display;
spi_device_handle_t spi;
TaskHandle_t worker;
std::mutex lock, panelLock;
std::atomic<bool> awake{true};
std::atomic<bool> powered{false};
bool needsReset = false, queued = false;
uint8_t pending[bytes], active[bytes];
std::atomic<int> updates{}, failures{}, partials{}, fullMs{}, partialMs{}, changedPixels{}, planeBytes{};

bool transfer(bool data, const uint8_t *src, size_t count)
{
	gpio_set_level(pins.dc, data);
	spi_transaction_t t{};
	t.length = count * 8;
	t.tx_buffer = src;
	return spi_device_polling_transmit(spi, &t) == ESP_OK;
}

bool command(uint8_t value) { return transfer(false, &value, 1); }

bool idle(bool partial = false)
{
	const auto deadline = esp_timer_get_time() + 8000000;
	vTaskDelay(pdMS_TO_TICKS(5));
	while (gpio_get_level(pins.busy)) {
		if (esp_timer_get_time() >= deadline) return false;
		vTaskDelay(pdMS_TO_TICKS(partial ? 1 : 10));
	}
	vTaskDelay(pdMS_TO_TICKS(partial ? 2 : 100));
	return true;
}

bool reset()
{
	gpio_set_level(pins.reset, 1);
	vTaskDelay(pdMS_TO_TICKS(100));
	gpio_set_level(pins.reset, 0);
	vTaskDelay(pdMS_TO_TICKS(100));
	gpio_set_level(pins.reset, 1);
	return idle() && command(0x12) && idle();
}

bool reg(uint8_t cmd, std::initializer_list<uint8_t> data)
{
	return command(cmd) && transfer(true, data.begin(), data.size());
}

bool writePlane(uint8_t plane, Window w)
{
	const int start = width - 1 - w.first;
	if (!reg(0x4e, {uint8_t(w.top)}) || !reg(0x4f, {uint8_t(start), uint8_t(start >> 8)})
	    || !command(plane)) return false;
	if (w.bottom - w.top == stride) return transfer(true, active + w.first * stride, w.size());
	for (int col = w.first; col < w.end; ++col)
		if (!transfer(true, active + col * stride + w.top, w.bottom - w.top)) return false;
	return true;
}

bool activate(uint8_t stages)
{
	return reg(0x22, {stages}) && command(0x20) && idle(true);
}

#ifdef GEA_E290_FAST_LUT
// SSD1680 register 32h, volatile waveform bytes only. No voltage or OTP commands.
// Opposite, equal-duration transitions. Stationary pixels and VCOM stay neutral.
constexpr auto iconWaveform = [] {
	std::array<uint8_t, 153> lut{};
	lut[12] = 0x80;
	lut[24] = 0x40;
	lut[60] = 8;
	for (int i = 144; i < 150; ++i) lut[i] = 0x22;
	return lut;
}();
std::atomic<int> iconCount{}, iconMs{}, burstFrames{}, burstMs{};
#endif

bool refresh(Window w, bool fast, bool powered, bool icon)
{
	if (!fast) {
		// After reset, use Heltec's native full update and seed the previous plane.
		return command(0x24) && transfer(true, active, bytes) && command(0x20) && idle()
		       && command(0x26) && transfer(true, active, bytes) && command(0x7f);
	}
	// Landscape columns run downwards in controller Y address order (295..0).
	// Controller X increments in bytes, eight vertical pixels at a time.
	const int start = width - 1 - w.first, last = width - w.end;
#ifdef GEA_E290_FAST_LUT
	if (icon && !powered && !(command(0x32) && transfer(true, iconWaveform.data(), iconWaveform.size())))
		return false;
#endif
	if (!reg(0x11, {1}) || !reg(0x44, {uint8_t(w.top), uint8_t(w.bottom - 1)})
	    || !reg(0x45, {uint8_t(start), uint8_t(start >> 8), uint8_t(last), uint8_t(last >> 8)})
	    || !reg(0x3c, {0x60}) || !reg(0x18, {0x80}) || !writePlane(0x24, w)
	    || !activate(powered ? 0x0c : (icon ? 0xcc : 0xfc))) return false;
	// Resynchronize both differential planes only inside the addressed window.
	return writePlane(0x24, w) && writePlane(0x26, w) && command(0x7f);
}

void run(void *)
{
	bool ready = false;
	bool enabled = true;
#ifdef GEA_E290_FULL_ONLY
	enabled = false;
#endif
	int consecutive = 0, retries = 0;
	bool usingIcon = false;
#ifdef GEA_E290_FAST_LUT
	int64_t firstIcon = 0;
#endif
	for (;;) {
		// 03 switches off the analog supply and clock between bursts.
		const auto notified = ulTaskNotifyTake(pdTRUE, powered ? pdMS_TO_TICKS(usingIcon ? 230 : 40) : portMAX_DELAY);
		std::lock_guard panelGuard(panelLock);
		if (!awake) continue;
		if (needsReset) {
			needsReset = ready = false;
			retries = consecutive = 0;
		} else if (!notified) {
			powered = false;
			if (activate(0x03)) continue;
			++failures;
			ready = enabled = false;
		}
		if (!ready) vTaskDelay(pdMS_TO_TICKS(100));
		Window window = full;
		int bits = 0;
		bool fast = false;
		{
			std::lock_guard guard(lock);
			ulTaskNotifyTake(pdTRUE, 0);
			queued = false;
			if (ready) {
				const auto changed = changedWindow(active, pending, bits);
				if (!bits && !powered) continue;
				fast = bits && enabled && usePartial(consecutive, bits);
#ifdef GEA_E290_FAST_LUT
				fast = bits && enabled && consecutive < 60 && usePartial(0, bits);
#endif
				if (fast) window = changed;
			}
			std::memcpy(active, pending, bytes);
		}
		const auto start = esp_timer_get_time();
		bool icon = false;
#ifdef GEA_E290_FAST_LUT
		icon = fast && window.size() <= 512;
#endif
		if (powered && (!fast || usingIcon != icon)) {
			powered = false;
			if (!activate(0x03)) {
				++failures;
				ready = enabled = false;
			} else if (!bits) continue;
		}
		// FC loads the factory waveform. CC uses the volatile table. 0C repeats.
		ready = (fast || reset()) && refresh(window, fast, powered, icon);
		usingIcon = icon;
		powered = ready && fast;
		if (!ready) {
			++failures;
			if (fast) {
				enabled = false;
				if (!gpio_get_level(pins.busy)) activate(0x03);
			}
			ESP_LOGE("e290", "Panel SPI or BUSY timeout");
			if (++retries <= 2) xTaskNotifyGive(worker);
			continue;
		}
		retries = 0;
		const int ms = (esp_timer_get_time() - start) / 1000;
		if (fast) {
#ifdef GEA_E290_FAST_LUT
			if (icon) {
				const auto end = esp_timer_get_time();
				if (!firstIcon) {
					firstIcon = end;
					burstFrames = 0;
				}
				++iconCount;
				++burstFrames;
				burstMs = (end - firstIcon) / 1000;
				iconMs = ms;
			} else firstIcon = 0;
			consecutive += icon ? 1 : 3;
#else
			++consecutive;
#endif
			++partials;
			partialMs = ms;
		} else {
			consecutive = 0;
			fullMs = ms;
		}
		planeBytes = window.size();
		changedPixels = fast ? bits : width * height;
		++updates;
	}
}
}

extern "C" int gea_display_powered() { return awake.load(); }
extern "C" void gea_display_set_powered(int on)
{
	std::lock_guard guard(panelLock);
	if (!worker || awake == bool(on)) return;
	if (on) {
		gea::platform::heltec::setExternalPower(true);
		needsReset = true;
		awake = true;
		xTaskNotifyGive(worker);
		return;
	}
	// Preserve the final frame if present() beat the worker to the panel lock.
	bool flush = false;
	{
		std::lock_guard frameGuard(lock);
		flush = queued && (needsReset || !updates || std::memcmp(active, pending, bytes));
		if (flush) std::memcpy(active, pending, bytes);
		queued = false;
	}
	if ((powered && !activate(0x03)) ||
	    (flush && (!reset() || !refresh(full, false, false, false))) ||
	    !idle(true) || !reg(0x10, {0x01})) {
		++failures;
		needsReset = true;
		return;
	}
	if (flush) ++updates;
	powered = false;
	awake = false;
}

int refreshCount() { return updates.load(); }
int errorCount() { return failures.load(); }
void printRefreshStats()
{
#ifdef GEA_E290_FAST_LUT
	std::printf(" lut=%d lut_ms=%d frames=%d span_ms=%d", iconCount.load(), iconMs.load(), burstFrames.load(), burstMs.load());
#endif
	std::printf(" partial=%d full_ms=%d partial_ms=%d update_pixels=%d plane_bytes=%d",
	            partials.load(), fullMs.load(), partialMs.load(), changedPixels.load(), planeBytes.load());
}

bool init()
{
	gpio_set_direction(pins.dc, GPIO_MODE_OUTPUT);
	gpio_set_direction(pins.reset, GPIO_MODE_OUTPUT);
	gpio_set_direction(pins.busy, GPIO_MODE_INPUT);
	spi_bus_config_t bus{};
	bus.mosi_io_num = pins.mosi;
	bus.miso_io_num = -1;
	bus.sclk_io_num = pins.sclk;
	bus.quadwp_io_num = bus.quadhd_io_num = -1;
	bus.max_transfer_sz = bytes;
	spi_device_interface_config_t dev{};
	dev.clock_speed_hz = 6000000;
	dev.spics_io_num = pins.cs;
	dev.queue_size = 1;
	return spi_bus_initialize(pins.spiHost, &bus, SPI_DMA_CH_AUTO) == ESP_OK &&
	       spi_bus_add_device(pins.spiHost, &dev, &spi) == ESP_OK &&
	       xTaskCreate(run, "e290-panel", 4096, nullptr, 3, &worker) == pdPASS;
}

void present(const uint16_t *pixels)
{
	if (!worker) return;
	std::lock_guard guard(lock);
	using Orientation = gea::framework::display::DisplayOrientation;
	Rotation rotation = Rotation::Landscape;
	switch (gea::framework::display::detail::DisplayOrientationState::orientation()) {
	case Orientation::PortraitPrimary: rotation = Rotation::Portrait; break;
	case Orientation::PortraitSecondary: rotation = Rotation::ReversePortrait; break;
	case Orientation::LandscapeSecondary: rotation = Rotation::Inverted; break;
	default: break;
	}
	pack(pixels, pending, rotation);
	queued = true;
	xTaskNotifyGive(worker);
}
}
