// Touchscreen for a board that has no touch panel.
//
// The same shape as connectivity/wifi_debug_offline.cpp: the framework and the
// host facades reference Touchscreen unconditionally, so a board without the
// hardware still has to provide the symbols. Reporting "nothing is touching"
// forever is the accurate answer, and it keeps every caller — the runtime's
// event loop, the host touch facade, the debug FIFO — on its normal path
// instead of needing a display-less special case.
//
// Compiled in place of a controller binding when a composed board selects no
// `chips.touch`. Input on such a board arrives through buttons (GPIO) or over
// the wire, both of which go through their own facades.
//
// One exception: under Espressif's QEMU with the touch-capable virtual display
// (esp_rgb version 0.3+, the patch in geastack/espressif-qemu), the mouse over
// the QEMU window is a single-finger touch panel. The headless display already
// mirrors its canvas to that window (display_headless.cpp); this makes the
// window clickable. On silicon the QEMU signature register reads something
// else and nothing below runs.

#include "touch.h"

#include <atomic>
#include <cstdint>

#if CONFIG_IDF_TARGET_ESP32S3
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#endif

namespace gea::platform::touch {

namespace {

Touchscreen::Observer gObserver = nullptr;
Touchscreen::PointerObserver gPointerObserver = nullptr;

struct Sample {
	bool touching = false;
	int x = 0;
	int y = 0;
};

Sample gCurrent;
Sample gLatestMove;
std::atomic<bool> gLatestMoveQueued{false};

void notify(Phase phase, bool touching, int x, int y)
{
	if (gPointerObserver) gPointerObserver(phase, touching, x, y, 0);
	else if (gObserver) gObserver(phase, touching, x, y);
}

void notifyMove(int x, int y)
{
	gLatestMove = Sample{true, x, y};
	// One Move in flight at a time; the consumer reads the newest position.
	if (gLatestMoveQueued.exchange(true, std::memory_order_acq_rel)) return;
	notify(Phase::Move, true, x, y);
}

#if CONFIG_IDF_TARGET_ESP32S3
namespace qemu_touch {

constexpr const char *kTag = "touch.qemu";
constexpr std::uintptr_t kRegs = 0x21000000;
constexpr std::uintptr_t kOriginReg = 0x60026000 + 0x3F8;  // SYSCON_DATE_REG - 4
constexpr std::uint32_t kOrigin = 0x51454d55;
constexpr std::uint32_t kStatePressed = 1u << 0;
constexpr std::uint32_t kStateLatched = 1u << 1;
constexpr int kPollIntervalMs = 10;

volatile std::uint32_t &reg(std::uintptr_t offset) { return *reinterpret_cast<volatile std::uint32_t *>(kRegs + offset); }

int posX(std::uint32_t pos) { return static_cast<int>(pos >> 16); }
int posY(std::uint32_t pos) { return static_cast<int>(pos & 0xffff); }

bool available()
{
	if (*reinterpret_cast<volatile std::uint32_t *>(kOriginReg) != kOrigin) return false;
	const std::uint32_t version = reg(0x00);
	const std::uint32_t major = version >> 16;
	const std::uint32_t minor = version & 0xffff;
	return major > 0 || minor >= 3;
}

void pollTask(void *)
{
	bool down = false;
	int lastX = 0;
	int lastY = 0;
	while (true) {
		vTaskDelay(pdMS_TO_TICKS(kPollIntervalMs));
		const std::uint32_t state = reg(0x1c);  // reading clears LATCHED
		const std::uint32_t pos = reg(0x20);
		const bool pressed = (state & kStatePressed) != 0;
		const int x = posX(pos);
		const int y = posY(pos);

		if (!down && (state & kStateLatched)) {
			// A press began since the last poll. It may already be over (a click
			// shorter than the poll interval): start it where it began either way.
			const std::uint32_t at = reg(0x28);
			down = true;
			lastX = posX(at);
			lastY = posY(at);
			gCurrent = Sample{true, lastX, lastY};
			gLatestMove = gCurrent;
			notify(Phase::Down, true, lastX, lastY);
		}
		if (down && pressed && (x != lastX || y != lastY)) {
			lastX = x;
			lastY = y;
			gCurrent = Sample{true, x, y};
			notifyMove(x, y);
		}
		if (down && !pressed) {
			down = false;
			if (x != lastX || y != lastY) {
				lastX = x;
				lastY = y;
			}
			gCurrent = Sample{false, lastX, lastY};
			notify(Phase::Up, false, lastX, lastY);
		}
	}
}

void start()
{
	static bool started = false;
	if (started || !available()) return;
	started = true;
	xTaskCreatePinnedToCore(pollTask, "qemu-touch", 3072, nullptr, 5, nullptr, 1);
	ESP_LOGI(kTag, "QEMU touch: the mouse over the QEMU window is a touch panel");
}

}  // namespace qemu_touch
#endif

}  // namespace

void Touchscreen::setObserver(Observer observer) { gObserver = observer; }
void Touchscreen::setPointerObserver(PointerObserver observer) { gPointerObserver = observer; }

// Reporting success keeps boot on the normal path: there is no hardware to
// fail, and an init() that returns false reads as a panel that did not answer.
bool Touchscreen::init()
{
#if CONFIG_IDF_TARGET_ESP32S3
	qemu_touch::start();
#endif
	return true;
}

int Touchscreen::read(int *x, int *y) { return readCached(x, y); }

int Touchscreen::readCached(int *x, int *y)
{
	const Sample sample = gCurrent;
	if (x) *x = sample.x;
	if (y) *y = sample.y;
	return sample.touching ? 1 : 0;
}

void Touchscreen::consumeLatestMove(int *x, int *y)
{
	gLatestMoveQueued.store(false, std::memory_order_release);
	if (x) *x = gLatestMove.x;
	if (y) *y = gLatestMove.y;
}

// Injection is how the debug FIFO drives synthetic drags: the same path a real
// sample takes, so an injected drag behaves like the QEMU pointer.
void Touchscreen::injectEvent(Phase phase, bool touching, int x, int y)
{
	gCurrent = Sample{touching, x, y};
	if (phase == Phase::Move) notifyMove(x, y);
	else notify(phase, touching, x, y);
}

}  // namespace gea::platform::touch
