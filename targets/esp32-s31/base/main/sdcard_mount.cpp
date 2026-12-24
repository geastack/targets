// Mounts the microSD at /sdcard for the persistent file cache (e.g. the maps
// OSM tile cache): a composed board's storage.microSD. Lazy + idempotent
// (mounts on first use).
//
// The ESP32-S31 has its own radio, so the SDMMC host belongs to the card alone
// (unlike the P4, whose hosted coprocessor shares it): the normal
// esp_vfs_fat_sdmmc_mount path brings the host up and mounts in one call.
#include "platform/file_cache.h"

#include <mutex>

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

// While UsbDrive runs the card is the computer's: nothing here may mount it.
bool g_lent = false;
// Files are used from the app's task and from the file worker.
std::mutex g_lock;

#if GEA_BOARD_HAS_MICROSD
sdmmc_host_t cardHost()
{
	sdmmc_host_t host = SDMMC_HOST_DEFAULT();
	host.slot = SDMMC_HOST_SLOT_0;
	// Only the width bits change: the others say, among them, how to call deinit.
	host.flags &= ~(SDMMC_HOST_FLAG_1BIT | SDMMC_HOST_FLAG_4BIT | SDMMC_HOST_FLAG_8BIT);
#if GEA_BOARD_MICROSD_4BIT
	host.flags |= SDMMC_HOST_FLAG_4BIT;
	host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;
#else
	host.flags |= SDMMC_HOST_FLAG_1BIT;
#endif
	return host;
}

sdmmc_slot_config_t cardSlot()
{
	sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
	slot.clk = gea::platform::board::storage.clk;
	slot.cmd = gea::platform::board::storage.cmd;
	slot.d0 = gea::platform::board::storage.data0;
#if GEA_BOARD_MICROSD_4BIT
	slot.width = 4;
	slot.d1 = gea::platform::board::storage.data1;
	slot.d2 = gea::platform::board::storage.data2;
	slot.d3 = gea::platform::board::storage.data3;
#else
	slot.width = 1;
	slot.d1 = GPIO_NUM_NC;
	slot.d2 = GPIO_NUM_NC;
	slot.d3 = GPIO_NUM_NC;
#endif
	slot.cd = SDMMC_SLOT_NO_CD;
	slot.wp = SDMMC_SLOT_NO_WP;
	slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
	return slot;
}

// A slot whose supply is switched by a GPIO (the Waveshare 4.3C's, active
// low): power the card and let it settle before the host clocks it.
void powerCard()
{
	constexpr gpio_num_t kPower = gea::platform::board::storage.power;
	if (kPower == GPIO_NUM_NC) return;
	const gpio_config_t power = {
		.pin_bit_mask = 1ULL << (static_cast<unsigned>(kPower) & 63u),
		.mode = GPIO_MODE_OUTPUT,
		.pull_up_en = GPIO_PULLUP_DISABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_DISABLE,
	};
	gpio_config(&power);
	gpio_set_level(kPower, gea::platform::board::storage.powerActiveLevel);
	vTaskDelay(pdMS_TO_TICKS(20));
}

// The chip cannot divide its clock down to 40 or 20 MHz exactly, and as long as
// the rate asked for is not the real one, the driver sets the clock anew before
// every command. It stops the clock for that; a card still storing the last block
// then never finishes, and hangs until its power is cut. Ask for the real rate.
void settleClock(const sdmmc_card_t &card)
{
	card.host.set_card_clk(card.host.slot, card.real_freq_khz);
}

void releaseHost(const sdmmc_host_t &host)
{
	if (host.flags & SDMMC_HOST_FLAG_DEINIT_ARG) host.deinit_p(host.slot);
	else host.deinit();
}
#endif

bool mountSdCard()
{
	std::lock_guard<std::mutex> lock(g_lock);
	if (g_lent) return false;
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

	powerCard();
	esp_vfs_fat_sdmmc_mount_config_t mountConfig = {};
	mountConfig.format_if_mount_failed = false;
	mountConfig.max_files = 8;
	const sdmmc_host_t host = cardHost();
	const sdmmc_slot_config_t slot = cardSlot();
	const esp_err_t err = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mountConfig, &g_card);
	if (err != ESP_OK) {
		ESP_LOGW(kTag, "no card mounted on SDMMC slot 0 (%s); file cache disabled", esp_err_to_name(err));
		return false;
	}
	settleClock(*g_card);
	g_mounted = true;
	ESP_LOGI(kTag, "mounted /sdcard on SDMMC slot 0 (%d-bit, %d kHz) for file cache", slot.width, g_card->real_freq_khz);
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

// For usb_drive.cpp: takes /sdcard away from the app and brings the bare card up
// in `card`. False without a card; the app then has its files back.
bool lendSdCard(sdmmc_card_t &card)
{
#if !GEA_BOARD_HAS_MICROSD
	return false;
#else
	std::lock_guard<std::mutex> lock(g_lock);
	if (g_lent) return false;
	if (g_mounted && g_card) {
		const esp_err_t err = esp_vfs_fat_sdcard_unmount("/sdcard", g_card);
		if (err != ESP_OK) {
			ESP_LOGE(kTag, "/sdcard not released (%s)", esp_err_to_name(err));
			return false;
		}
		g_card = nullptr;
	}
	// Whatever happens next, the app's next file operation mounts afresh.
	g_mounted = g_attempted = false;

	powerCard();
	const sdmmc_host_t host = cardHost();
	const sdmmc_slot_config_t slot = cardSlot();
	esp_err_t err = host.init();
	if (err == ESP_OK) {
		err = sdmmc_host_init_slot(host.slot, &slot);
		if (err == ESP_OK) err = sdmmc_card_init(&host, &card);
		if (err != ESP_OK) releaseHost(host);
	}
	if (err != ESP_OK) {
		ESP_LOGW(kTag, "no card to share on SDMMC slot 0 (%s)", esp_err_to_name(err));
		return false;
	}
	settleClock(card);
	g_lent = true;
	return true;
#endif
}

void takeSdCardBack(const sdmmc_card_t &card)
{
#if GEA_BOARD_HAS_MICROSD
	std::lock_guard<std::mutex> lock(g_lock);
	if (!g_lent) return;
	releaseHost(card.host);
	g_lent = false;
#endif
}

// Called once from app_main; that reference is what links this translation
// unit, so the SD provider replaces the default (no-storage) one.
void installSdCardFileCache()
{
	setMountProvider(&mountFileStore);
}

}  // namespace gea::platform::storage
