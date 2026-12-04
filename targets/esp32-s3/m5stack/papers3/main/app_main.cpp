#include "gea_embedded_app_config.h"

#if GEA_GEAOS
#include "apps/app_manager.h"
#endif
#include "board.h"
#include "buttons.h"
#include "connectivity/ble_hid.h"
#include "display.h"
#include "memory_config.h"
#include "runtime.h"
#include "services/device_control.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <cstdlib>

namespace gea::targets::esp32::wifi {
void registerDriver();
}
namespace gea::platform::storage {
void installSdCardFileCache();
}

namespace {

constexpr char kTag[] = "gea_papers3";

#ifndef GEA_EMBEDDED_RUNTIME_TASK_STACK_BYTES
#define GEA_EMBEDDED_RUNTIME_TASK_STACK_BYTES (32 * 1024)
#endif

constexpr int kRuntimeTaskStackBytes = GEA_EMBEDDED_RUNTIME_TASK_STACK_BYTES;

[[noreturn]] void runGeaRuntime()
{
	// Unlike the M5Paper there is no battery soft-latch to assert here: power
	// on this board is owned by a PMS150G companion MCU, and the two panel
	// rails (PWR_EN / BST_EN) are raised inside the display engine itself
	// (papers3_epd_power_on), so display init owns panel power sequencing.
	gea::platform::papers3::buttons::init();
	gea::platform::storage::installSdCardFileCache();

	// These explicit references keep registration-only translation units alive
	// when the component archive is linked with --gc-sections.
#if GEA_GEAOS  // only GeaOS (Home) has an app host to register
	(void)gea::platform::esp32::apps::launcherPlatform();
#endif
#ifndef GEA_EMBEDDED_WIFI_DISABLED
	gea::targets::esp32::wifi::registerDriver();
#endif
#ifndef GEA_EMBEDDED_BLE_DISABLED
	gea::targets::esp32::ble::registerHidDriver();
#endif

	gea::platform::esp32::services::startDeviceControlTask();

	gea::framework::RuntimeOptions options{};
	options.width = gea::platform::display::kWidth;
	options.height = gea::platform::display::kHeight;
	gea::framework::Runtime::run(options);

	ESP_LOGE(kTag, "Runtime returned unexpectedly; parking runtime task");
	for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}

void runtimeTask(void *)
{
	ESP_LOGI(kTag, "Gea runtime task started stack=%d hwm=%u", kRuntimeTaskStackBytes,
	         static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
	runGeaRuntime();
}

}  // namespace

// The app's stylesheet registration (--cpp-prelude-symbol). Weak: a
// canvas-only build emits none.
void gea_plugin_cpp_register_prelude() __attribute__((weak));

extern "C" void app_main(void)
{
	if (gea_plugin_cpp_register_prelude) gea_plugin_cpp_register_prelude();
	// Keep the ROM-startup bootstrap stack small, then allocate the real Gea
	// runtime stack from the large contiguous internal block that ESP-IDF frees
	// after startup. Returning deletes the bootstrap task and reclaims its stack.
	TaskHandle_t runtime = nullptr;
	const BaseType_t created = xTaskCreateWithCaps(
		&runtimeTask,
		"gea_runtime",
		kRuntimeTaskStackBytes,
		nullptr,
		5,
		&runtime,
		MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if (created != pdPASS) {
		ESP_LOGE(kTag, "Failed to allocate %d-byte Gea runtime stack", kRuntimeTaskStackBytes);
		std::abort();
	}
	ESP_LOGI(kTag, "Bootstrap complete; Gea runtime task=%p stack=%d", runtime, kRuntimeTaskStackBytes);
}
