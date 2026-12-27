// SPDX-License-Identifier: Apache-2.0
// Both cores share 32 KB of instruction cache. When they are busy with more code
// than that, a core can spend a third of its time waiting for flash, and octal
// PSRAM answers sooner. ESP-IDF can run code from PSRAM, but only all of it,
// which is more than what apps leave free. Of the 4 MB, though, an app keeps
// only some twenty pages of 64 KB busy.
//
// So this samples where the two cores are, a thousand times a second for two
// seconds, copies the pages they are found in and maps the copies in their
// place. Addresses stay the same, and so does every byte, so nothing that runs
// takes notice.
#include "hot_code.h"

#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32S3 && CONFIG_SPIRAM && !CONFIG_SPIRAM_FETCH_INSTRUCTIONS && !CONFIG_FREERTOS_UNICORE

#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mmu_map.h"
#include "esp_partition.h"
#include "esp_private/esp_cache_private.h"
#include "esp_timer.h"
#include "esp32s3/rom/cache.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/freertos_debug.h"
#include "soc/assist_debug_reg.h"
#include "soc/ext_mem_defs.h"
#include "soc/soc.h"
#include "soc/system_reg.h"
#include "xtensa_context.h"

#include <algorithm>
#include <cstdint>
#include <mutex>

extern "C" int _instruction_reserved_start;
extern "C" int _instruction_reserved_end;
// Only there in an app that updates itself.
extern "C" const esp_partition_t *esp_ota_get_running_partition(void) __attribute__((weak));

namespace {
constexpr char kTag[] = "gea_hot_code";
constexpr std::uint32_t kPageBytes = 65536;
constexpr int kMostPages = 128;
constexpr int kMostMoved = 32;
// An app is busy with other things while it starts.
constexpr int kSettleTicks = 1500;
constexpr int kSampleTicks = 2000;
// Copying a page takes some 3 ms. One at a time costs an app no frame.
constexpr int kTicksPerPage = 24;
// What apps still find free in PSRAM, and in one piece: a picture of the whole
// screen takes 424 KB on a 466x466 panel.
constexpr std::size_t kKeptFree = 1024 * 1024;
constexpr std::size_t kKeptWhole = 512 * 1024;

struct Moved {
	std::uint8_t page;
	std::uint32_t entry;
	void *copy;
};

std::mutex gLock;
esp_timer_handle_t gTimer = nullptr;
bool gRunning = false;
bool gWanted = false;
bool gRestart = false;
TaskHandle_t gApp = nullptr;

// Only the timer's task touches these.
int gTicks = 0;
int gSamples = 0;
int gMovedCount = 0;
bool gChosen = false;
std::uint16_t gCounts[kMostPages];
Moved gMoved[kMostMoved];

std::uint32_t codeStart()
{
	return reinterpret_cast<std::uint32_t>(&_instruction_reserved_start) & ~(kPageBytes - 1);
}

// Neither core can fetch from flash or PSRAM while the cache stands still, so
// this must not be inlined into a caller that lives there.
void IRAM_ATTR NOINLINE_ATTR mapPage(std::uint32_t address, std::uint32_t entry)
{
	const std::uint32_t slot = (address & SOC_MMU_VADDR_MASK) / kPageBytes;
	esp_cache_freeze_caches_disable_interrupts();
	reinterpret_cast<volatile std::uint32_t *>(DR_REG_MMU_TABLE)[slot] = entry;
	Cache_Invalidate_Addr(address, kPageBytes);
	esp_cache_unfreeze_caches_enable_interrupts();
}

std::uint32_t entryOf(std::uint32_t address)
{
	return reinterpret_cast<volatile std::uint32_t *>(DR_REG_MMU_TABLE)[(address & SOC_MMU_VADDR_MASK) / kPageBytes];
}

void note(std::uint32_t pc)
{
	const std::uint32_t start = codeStart();
	if (pc < start || pc >= reinterpret_cast<std::uint32_t>(&_instruction_reserved_end)) return;
	const std::uint32_t page = (pc - start) / kPageBytes;
	if (page >= kMostPages) return;
	gCounts[page]++;
	gSamples++;
}

void sample()
{
	// The other core's program counter can be read as it runs. On this one the
	// app has been interrupted, and left its own behind.
	const int here = xPortGetCoreID();
	note(REG_READ(here == 0 ? ASSIST_DEBUG_CORE_1_RCD_PDEBUGPC_REG : ASSIST_DEBUG_CORE_0_RCD_PDEBUGPC_REG));
	TaskSnapshot_t app{};
	vTaskSuspendAll();
	const bool known = xTaskGetCoreID(gApp) == here && vTaskGetSnapshot(gApp, &app) == pdTRUE;
	if (known) {
		const auto *frame = reinterpret_cast<const XtExcFrame *>(app.pxTopOfStack);
		// A task that waits left a shorter frame, with nothing here.
		if (frame->exit != 0) note(frame->pc);
	}
	xTaskResumeAll();
}

bool movePage(int page)
{
	const std::uint32_t address = codeStart() + page * kPageBytes;
	if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < kKeptFree + kPageBytes) return false;
	auto *copy = static_cast<std::uint32_t *>(heap_caps_aligned_alloc(kPageBytes, kPageBytes, MALLOC_CAP_SPIRAM));
	esp_paddr_t physical = 0;
	mmu_target_t target{};
	if (!copy) return false;
	if (heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) < kKeptWhole) {
		heap_caps_free(copy);
		return false;
	}
	if (esp_mmu_vaddr_to_paddr(copy, &physical, &target) != ESP_OK || target != MMU_TARGET_PSRAM0) {
		heap_caps_free(copy);
		return false;
	}
	// The instruction bus reads whole words only.
	const auto *code = reinterpret_cast<const volatile std::uint32_t *>(address);
	for (std::uint32_t i = 0; i < kPageBytes / 4; i++) copy[i] = code[i];
	if (esp_cache_msync(copy, kPageBytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M) != ESP_OK) {
		heap_caps_free(copy);
		return false;
	}
	gMoved[gMovedCount++] = {static_cast<std::uint8_t>(page), entryOf(address), copy};
	mapPage(address, physical / kPageBytes | SOC_MMU_ACCESS_SPIRAM | SOC_MMU_VALID);
	return true;
}

void restorePage()
{
	const Moved &last = gMoved[--gMovedCount];
	mapPage(codeStart() + last.page * kPageBytes, last.entry);
	heap_caps_free(last.copy);
	if (gMovedCount == 0) ESP_LOGI(kTag, "All code runs from flash again");
}

void tick(void *)
{
	bool wanted;
	{
		std::lock_guard lock(gLock);
		wanted = gWanted;
		if (wanted && gRestart && gMovedCount == 0) {
			gRestart = false;
			gChosen = false;
			gTicks = 0;
			gSamples = 0;
			std::fill(gCounts, gCounts + kMostPages, 0);
		}
		// What another app left moved goes back first.
		wanted = wanted && !gRestart;
		if ((wanted && gChosen) || (!wanted && gMovedCount == 0)) {
			gRunning = false;
			esp_timer_stop(gTimer);
			return;
		}
	}
	if (!wanted) {
		restorePage();
		return;
	}
	const int at = gTicks++ - kSettleTicks;
	if (at < 0) return;
	if (at < kSampleTicks) {
		sample();
		return;
	}
	if ((at - kSampleTicks) % kTicksPerPage != 0) return;
	const auto *busiest = std::max_element(gCounts, gCounts + kMostPages);
	const int count = *busiest;
	// Below half a percent, a page is not worth its memory.
	if (gMovedCount < kMostMoved && count * 200 >= gSamples && count > 0 && movePage(busiest - gCounts)) {
		gCounts[busiest - gCounts] = 0;
		return;
	}
	gChosen = true;
	ESP_LOGI(kTag, "%d of %lu KB of code run from PSRAM, %u KB of it free, %u in one piece", gMovedCount * 64,
	         (reinterpret_cast<std::uint32_t>(&_instruction_reserved_end) - codeStart()) / 1024,
	         static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
	         static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024));
}
} // namespace

namespace gea::platform::esp32::services {

void keepHotCode()
{
	std::lock_guard lock(gLock);
	if (gWanted) return;
	if (!gTimer) {
		const esp_timer_create_args_t args = {
			.callback = tick, .arg = nullptr, .dispatch_method = ESP_TIMER_TASK, .name = "gea_hot_code", .skip_unhandled_events = true};
		if (esp_timer_create(&args, &gTimer) != ESP_OK) return;
	}
	// Looks up the partition by the address its own code has in flash, and
	// remembers it.
	if (esp_ota_get_running_partition) esp_ota_get_running_partition();
	// The bootloader has the first core's program counter recorded, for resets.
	REG_SET_BIT(SYSTEM_CPU_PERI_CLK_EN_REG, SYSTEM_CLK_EN_ASSIST_DEBUG);
	REG_CLR_BIT(SYSTEM_CPU_PERI_RST_EN_REG, SYSTEM_RST_EN_ASSIST_DEBUG);
	for (const std::uint32_t enable : {ASSIST_DEBUG_CORE_0_RCD_PDEBUGENABLE_REG, ASSIST_DEBUG_CORE_1_RCD_PDEBUGENABLE_REG}) REG_WRITE(enable, 1);
	for (const std::uint32_t record : {ASSIST_DEBUG_CORE_0_RCD_RECORDING_REG, ASSIST_DEBUG_CORE_1_RCD_RECORDING_REG}) REG_WRITE(record, 1);
	gApp = xTaskGetCurrentTaskHandle();
	gWanted = true;
	gRestart = true;
	if (!gRunning) gRunning = esp_timer_start_periodic(gTimer, 1000) == ESP_OK;
}

void dropHotCode()
{
	std::lock_guard lock(gLock);
	if (!gWanted) return;
	gWanted = false;
	if (!gRunning) gRunning = esp_timer_start_periodic(gTimer, 1000) == ESP_OK;
}

} // namespace gea::platform::esp32::services

#else

namespace gea::platform::esp32::services {
void keepHotCode() {}
void dropHotCode() {}
} // namespace gea::platform::esp32::services

#endif
