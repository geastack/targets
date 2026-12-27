#include "gea_embedded_app_config.h"

#include "board.h"
#if GEA_BOARD_HAS_KNOB
#include "chip_bindings/input/detent_knob.h"
#endif

#ifndef GEA_EMBEDDED_BLE_DISABLED
#include "connectivity/ble_hid.h"
#endif
#include "display.h"
#include "host/display_orientation.h"

// Forward-declare here instead of through a header — there's already a
// `wifi.h` in `lib/gea-embedded/include/` defining WifiAdapter/WifiDriver,
// and adding a second `wifi.h` under `targets/esp32/connectivity/` shadows
// it in the include search path, breaking the WifiStation TU which needs
// the base class.
namespace gea::targets::esp32::wifi {
void registerDriver();
}

// Registers the platform camera backend (host/camera.cpp) with the runtime's
// board-independent <camera> preview seam. Forward-declared here for the same
// reason as wifi::registerDriver() above.
namespace gea::framework::camera {
void registerCameraSurface();
}

// Wires the microSD card as the persistent file-cache backend (sdcard_mount.cpp).
// Forward-declared for the same reason as the registrations above. A board with
// file storage of its own (GEA_BOARD_OWNS_FILE_STORAGE, set by its extension)
// installs that instead and leaves sdcard_mount.cpp out.
#if !GEA_BOARD_OWNS_FILE_STORAGE
namespace gea::platform::storage {
void installSdCardFileCache();
}
#endif
#include "memory_config.h"
#include "runtime.h"
#include "services/buttons.h"
#include "services/device_control.h"
#include "services/launcher_button.h"

#if GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG
#include "esp_heap_caps.h"
#endif
#include "esp_log.h"
#include "sdkconfig.h"

#include <string>
#include <vector>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr const char *kTag = "gea_embedded";

void runRuntime();

#if GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG
void logHeapProbe(const char *stage)
{
	ESP_LOGI(kTag,
		"heap probe [%s] internal_free=%u internal_largest=%u internal_min=%u psram_free=%u",
		stage ? stage : "?",
		static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
		static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
		static_cast<unsigned>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
		static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
}
#endif

constexpr int kAppMainTaskStack = CONFIG_ESP_MAIN_TASK_STACK_SIZE;
// An app whose own realtime tasks must outrank the render loop (audio DSP, a USB
// isochronous host) sets gea.defines.GEA_EMBEDDED_RUNTIME_TASK_PRIORITY to place
// this below them; the default is what this board needs on its own.
#ifndef GEA_EMBEDDED_RUNTIME_TASK_PRIORITY
#define GEA_EMBEDDED_RUNTIME_TASK_PRIORITY 5
#endif
constexpr UBaseType_t kRuntimeTaskPriority = GEA_EMBEDDED_RUNTIME_TASK_PRIORITY;

#if GEA_EMBEDDED_FRAME_SCHEDULER_PERF_LOG
void logCurrentTaskStack(const char *stage, int stackBytes)
{
	TaskHandle_t currentTask = xTaskGetCurrentTaskHandle();
	ESP_LOGI(kTag,
		"stack probe [%s] task=%s core=%d stack_arg=%d hwm=%u",
		stage ? stage : "?",
		currentTask ? pcTaskGetName(currentTask) : "?",
		static_cast<int>(xPortGetCoreID()),
		stackBytes,
		static_cast<unsigned>(uxTaskGetStackHighWaterMark(currentTask)));
}
#endif

void runRuntime()
{
	using OrientationState = gea::framework::display::detail::DisplayOrientationState;
	gea::framework::RuntimeOptions options{};
	// A board whose canvas the app may turn in software (its extension sets
	// these when the app asks for a landscape canvas).
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
	OrientationState::setSupportedOrientations(
		std::vector<std::string>{"portrait-primary", "landscape-primary"});
#if GEA_EMBEDDED_DISPLAY_DEFAULT_PORTRAIT_PRIMARY
	OrientationState::setOrientation("portrait-primary");
#else
	OrientationState::setOrientation("landscape-primary");
#endif
#elif GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
	OrientationState::setSupportedOrientations("landscape-primary");
#endif
	options.width = OrientationState::width();
	options.height = OrientationState::height();
	gea::framework::Runtime::run(options);
}

}  // namespace

// The app's stylesheet registration (--cpp-prelude-symbol). Weak: a
// canvas-only build emits none.
void gea_plugin_cpp_register_prelude() __attribute__((weak));

// A board's own first step, before anything else runs (its extension names the
// function: GEA_BOARD_EARLY_INIT=<name>).
#ifdef GEA_BOARD_EARLY_INIT
extern void GEA_BOARD_EARLY_INIT();
#endif

extern "C" void app_main(void)
{
#ifdef GEA_BOARD_EARLY_INIT
	GEA_BOARD_EARLY_INIT();
#endif
	if (gea_plugin_cpp_register_prelude) gea_plugin_cpp_register_prelude();
	// A static-archive trap: a TU whose only effect is a static initializer is
	// dropped by the linker unless something references it. Three different
	// `wifi.cpp` files all archive as `wifi.cpp.obj` in `libmain.a`; symbol-
	// driven archive linking pulls in `lib/gea-embedded/wifi.cpp` (WifiAdapter
	// + NullWifiDriver) and `lib/gea-embedded/host/wifi.cpp` (WifiBackend
	// shim) because external code references them, but the ESP32 driver's
	// only side effect was an anonymous-namespace static-init global with no
	// external references — so the obj was dropped, leaving NullWifiDriver
	// (whose enabled()/setEnabled() are silent no-ops) as the active driver.
	// `wifi().init()` returned false in <1ms at boot ("WiFi failed; OTA not
	// available") and the Settings panel WiFi toggle did nothing.
	//
	// Note: wifi.cpp itself wraps `wifi_init_config_t.osi_funcs` to bump the
	// closed-source wifi blob's hardcoded 3584-byte task stack to 8192,
	// avoiding a stack overflow during WPA2 auth on this firmware.
	//
	// GEA_EMBEDDED_WIFI_DISABLED skips driver registration entirely, leaving the
	// no-op NullWifiDriver active (no esp_wifi_init/start, no WiFi DMA/ISR bus
	// traffic). Used to isolate whether WiFi PSRAM/cache-bus contention is what
	// starves the direct-PSRAM SPI flush FIFO.
#ifndef GEA_EMBEDDED_WIFI_DISABLED
	gea::targets::esp32::wifi::registerDriver();
#endif

	// Wire the microSD card as the persistent file-cache backend (used by the
	// runtime image host's loadFile/writeFile — e.g. the maps OSM tile cache).
	// This call also forces sdcard_mount.cpp into the link.
#if !GEA_BOARD_OWNS_FILE_STORAGE
	gea::platform::storage::installSdCardFileCache();
#endif

	// Wire the platform camera backend to the runtime preview seam so a
	// <camera> element / the Camera facade can stream. No hardware is touched
	// until the camera is actually opened.
	gea::framework::camera::registerCameraSurface();

	// Same static-archive trap as `wifi::registerDriver()`
	// above. Reference the HID driver explicitly so its TU is pulled in and
	// `HidServer` replaces the board-independent `NullBleDriver`. Originally
	// gated on `GEA_EMBEDDED_APP_USES_BLE`, but `geatsc analyze` only detects
	// BLE usage when the import literal is `from 'gea-embedded'` — the
	// internal `runtime-surface` re-export chain that `gea-embedded`'s
	// Settings panel uses (`import { BLE, ... } from '../../runtime-surface'`)
	// gets a false negative, the macro never lands, the driver never
	// registers, and the BLUETOOTH toggle is a silent no-op (NullBleDriver's
	// `setEnabled` ignores its argument; `enabled()` always returns false).
	// We can't just define the macro unconditionally either — it also gates
	// `gea_init`'s SPIRAM-vs-DRAM placement in `app_runner.cpp`, and forcing
	// DRAM there fails (64 KB stack > 32 KB largest contiguous block at
	// init time). So: register the driver here unconditionally, leave the
	// macro narrow.
#ifndef GEA_EMBEDDED_BLE_DISABLED
	gea::targets::esp32::ble::registerHidDriver();
#endif

	vTaskPrioritySet(nullptr, kRuntimeTaskPriority);
#if GEA_EMBEDDED_FRAME_SCHEDULER_PERF_LOG
	logCurrentTaskStack("main_task:before_runtime", kAppMainTaskStack);
#endif
#if GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG
	logHeapProbe("app_main:before_device_control_task");
#endif
	gea::platform::esp32::services::startDeviceControlTask();
	gea::platform::esp32::apps::startLauncherButtonTask();
	gea::platform::esp32::buttons::start();
#if GEA_BOARD_HAS_KNOB
	gea::platform::esp32::input::startDetentKnobTask();
#endif
#if GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG
	logHeapProbe("app_main:before_runtime");
#endif
	runRuntime();

	ESP_LOGE(kTag, "Runtime returned unexpectedly; parking main task");
	while (true) {
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
}
