// Mounts the microSD at /sdcard for the persistent file cache (e.g. the maps
// OSM tile cache): a composed board's storage.microSD. Lazy + idempotent
// (mounts on first use).
//
// The ESP32-S31 has its own radio, so the SDMMC host belongs to the card alone
// (unlike the P4, whose hosted coprocessor shares it): the normal
// esp_vfs_fat_sdmmc_mount path brings the host up and mounts in one call.
#include "platform/file_cache.h"

#include <sys/stat.h>

#include "board.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"

namespace gea::platform::storage {

namespace {
constexpr char kTag[] = "sdcard";
bool g_attempted = false;
bool g_mounted = false;
sdmmc_card_t *g_card = nullptr;

bool mountSdCard()
{
	if (g_attempted) return g_mounted;
	g_attempted = true;
#if !GEA_BOARD_HAS_MICROSD
	return false;
#else
	struct stat st {};
	if (stat("/sdcard", &st) == 0) {
		g_mounted = true;
		return true;
	}

	// A slot whose supply is switched by a GPIO (the Waveshare 4.3C's, active
	// low): power the card and let it settle before the host clocks it.
	constexpr gpio_num_t kPower = gea::platform::board::storage.power;
	if (kPower != GPIO_NUM_NC) {
		const gpio_config_t power = {
			.pin_bit_mask = 1ULL << kPower,
			.mode = GPIO_MODE_OUTPUT,
			.pull_up_en = GPIO_PULLUP_DISABLE,
			.pull_down_en = GPIO_PULLDOWN_DISABLE,
			.intr_type = GPIO_INTR_DISABLE,
		};
		gpio_config(&power);
		gpio_set_level(kPower, gea::platform::board::storage.powerActiveLevel);
		vTaskDelay(pdMS_TO_TICKS(20));
	}

	esp_vfs_fat_sdmmc_mount_config_t mountConfig = {};
	mountConfig.format_if_mount_failed = false;
	mountConfig.max_files = 8;

	sdmmc_host_t host = SDMMC_HOST_DEFAULT();
	host.slot = SDMMC_HOST_SLOT_0;
	host.flags = SDMMC_HOST_FLAG_1BIT;
	sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
	slot.width = 1;
	slot.clk = gea::platform::board::storage.clk;
	slot.cmd = gea::platform::board::storage.cmd;
	slot.d0 = gea::platform::board::storage.data0;
	slot.d1 = GPIO_NUM_NC;
	slot.d2 = GPIO_NUM_NC;
	slot.d3 = GPIO_NUM_NC;
	slot.cd = SDMMC_SLOT_NO_CD;
	slot.wp = SDMMC_SLOT_NO_WP;
	slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

	const esp_err_t err = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mountConfig, &g_card);
	if (err != ESP_OK) {
		ESP_LOGW(kTag, "no card mounted on SDMMC slot 0 (%s); file cache disabled", esp_err_to_name(err));
		return false;
	}
	g_mounted = true;
	ESP_LOGI(kTag, "mounted /sdcard on SDMMC slot 0 (1-bit) for file cache");
	return true;
#endif
}

// The file store an app reads and writes by absolute path: the card when one is
// in the slot, otherwise the `storage` SPIFFS partition the storage service
// mounts at /storage when the partition table has one.
bool mountFileStore()
{
	if (mountSdCard()) return true;
	return esp_spiffs_mounted("storage");
}

}  // namespace

// Called once from app_main; that reference is what links this translation
// unit, so the SD provider replaces the default (no-storage) one.
void installSdCardFileCache()
{
	setMountProvider(&mountFileStore);
}

}  // namespace gea::platform::storage
