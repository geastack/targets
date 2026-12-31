// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include "gea_raster_scale.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_freertos_hooks.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#ifndef GEA_THREE_DIAG
#define GEA_THREE_DIAG 0
#endif
#include "riscv/csr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#define GEA_THREE_ASYNC_PRESENT 1
// The per-vertex and per-triangle path, resident in internal RAM: the ESP32
// I-cache is 16 KB and this path alone outgrows it, so from flash every call
// across it refilled lines evicted by the call before.
// IRAM and internal DMA RAM share a budget. A skinned-only scene can
// keep the general material and geometry paths in flash to leave space
// for the depth band and scaler without disabling any of those paths.
#if GEA_THREE_SKINNED_IRAM
#define GEA_THREE_HOT
#else
#define GEA_THREE_HOT IRAM_ATTR
#endif
#define GEA_THREE_SKIN_HOT IRAM_ATTR

#if defined(CONFIG_IDF_TARGET_ESP32S31)
#define GEA_RASTER_BAND_ASSIST 1
#endif
#define GEA_RASTER_RAM IRAM_ATTR
#define GEA_RASTER_INFO ESP_LOGI
#define GEA_RASTER_WARN ESP_LOGW
#define GEA_RASTER_ERROR ESP_LOGE
namespace gea::platform::raster {
using Signal = SemaphoreHandle_t;
using SignalStorage = StaticSemaphore_t;
using Worker = TaskHandle_t;
using Priority = UBaseType_t;
using Core = BaseType_t;
constexpr auto cores = portNUM_PROCESSORS;
constexpr auto forever = portMAX_DELAY;
constexpr auto external = MALLOC_CAP_SPIRAM;
constexpr auto internal = MALLOC_CAP_INTERNAL;
constexpr auto dma = MALLOC_CAP_DMA;
constexpr auto bytes = MALLOC_CAP_8BIT;
inline auto micros() { return esp_timer_get_time(); }
inline auto cycles() { return esp_cpu_get_cycle_count(); }
inline auto currentWorker() { return xTaskGetCurrentTaskHandle(); }
inline auto currentCore() { return xPortGetCoreID(); }
inline auto largest(unsigned caps) { return heap_caps_get_largest_free_block(caps); }
inline auto available(unsigned caps) { return heap_caps_get_free_size(caps); }
inline auto isInternal(const void *p) { return esp_ptr_internal(p); }
inline auto allocate(size_t n, unsigned caps) { return heap_caps_malloc(n,caps); }
inline auto aligned(size_t alignment, size_t n, unsigned caps) { return heap_caps_aligned_alloc(alignment,n,caps); }
inline void release(void *p) { heap_caps_free(p); }
inline Signal signal() { return xSemaphoreCreateBinary(); }
inline Signal signal(SignalStorage *s) { return xSemaphoreCreateBinaryStatic(s); }
inline auto wait(Signal s, TickType_t timeout) { return xSemaphoreTake(s, timeout) == pdTRUE; }
inline auto post(Signal s) { return xSemaphoreGive(s); }
inline auto pending(Signal s) { return uxSemaphoreGetCount(s); }
inline void notify(Worker w) { xTaskNotifyGive(w); }
inline void awaitWork() { ulTaskNotifyTake(pdTRUE, portMAX_DELAY); }
inline void delay(TickType_t ticks) { vTaskDelay(ticks); }
inline void sleepMs(unsigned ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
inline bool start(TaskFunction_t entry, const char *name, unsigned stack, Priority priority, Worker *worker, Core core, unsigned caps) {
	return xTaskCreatePinnedToCoreWithCaps(entry, name, stack, nullptr, priority, worker, core, caps) == pdPASS;
}
namespace {
constexpr int kProfileSamples = 12000;  // 8 s of 1 kHz ticks; three of these must fit in play's PSRAM
std::uint32_t *g_profilePcs = nullptr;
std::uint32_t *g_profileRas = nullptr;
volatile int g_profileCount = 0;
int g_profileCore = 0;
// The other core (the present task's): its own histogram, GEAPROF1 lines.
std::uint32_t *g_profilePcs1 = nullptr;
volatile int g_profileCount1 = 0;
// Callers of the present core's samples that landed in ROM (memset, memcpy, soft-float).
std::uint32_t *g_profileRas1 = nullptr;
volatile int g_profileCalls1 = 0;
volatile bool g_profileOn = false;
std::int64_t g_profileEndUs = 0;

// Mask ROM (libgcc soft-float, memset, ...): the ESP32-S31's and the ESP32-P4's.
inline bool IRAM_ATTR inRom(std::uint32_t pc) { return (pc >= 0x2f800000u && pc < 0x2f900000u) || (pc >= 0x4fc00000u && pc < 0x4fc40000u); }

void IRAM_ATTR profileTick()
{
	if (!g_profileOn) return;
	const int n = g_profileCount;
	if (n >= kProfileSamples) return;
	// rtos_int_enter stored the interrupted task's register frame (RvExcFrame:
	// mepc, ra, ...) in its TCB's first word: the PC and, for a leaf routine
	// such as a ROM soft-float helper, its caller.
	const auto *frame = *static_cast<std::uint32_t *const *>(static_cast<void *>(xTaskGetCurrentTaskHandleForCore(g_profileCore)));
	g_profilePcs[n] = frame ? frame[0] : static_cast<std::uint32_t>(RV_READ_CSR(mepc));
	g_profileRas[n] = frame ? frame[1] : 0;
	g_profileCount = n + 1;
}

void IRAM_ATTR profileTick1()
{
	if (!g_profileOn) return;
	const int n = g_profileCount1;
	if (n >= kProfileSamples) return;
	const auto *frame = *static_cast<std::uint32_t *const *>(static_cast<void *>(xTaskGetCurrentTaskHandleForCore(1 - g_profileCore)));
	const std::uint32_t pc = frame ? frame[0] : static_cast<std::uint32_t>(RV_READ_CSR(mepc));
	g_profilePcs1[n] = pc;
	g_profileCount1 = n + 1;
	if (frame && g_profileRas1 && inRom(pc)) {
		const int c = g_profileCalls1;
		g_profileRas1[c] = frame[1];
		g_profileCalls1 = c + 1;
	}
}

inline void profileDump(std::atomic<bool> &g_rasterTiming)
{
	g_profileOn = false;
	g_rasterTiming = false;
	const int n = g_profileCount;
	// Callers of the samples that landed in ROM (soft-float, memcpy, ...), and
	// of those parked on a critical-section exit (the tick lands on the
	// instruction that unmasks it: the time was spent inside the section).
	const auto unmask = reinterpret_cast<std::uint32_t>(&vPortClearInterruptMaskFromISR);
	int callers = 0;
	for (int i = 0; i < n; i++) {
		const std::uint32_t pc = g_profilePcs[i];
		if (inRom(pc) || (pc >= unmask && pc < unmask + 64u)) g_profileRas[callers++] = g_profileRas[i];
	}
	std::sort(g_profileRas, g_profileRas + callers);
	printf("GEACALL begin samples=%d\n", callers);
	for (int i = 0; i < callers;) {
		int j = i;
		while (j < callers && g_profileRas[j] == g_profileRas[i]) j++;
		if (j - i >= 2) printf("GEACALL %08lx %d\n", static_cast<unsigned long>(g_profileRas[i]), j - i);
		i = j;
	}
	std::sort(g_profilePcs, g_profilePcs + n);
	printf("GEAPROF begin samples=%d\n", n);
	for (int i = 0; i < n;) {
		int j = i;
		while (j < n && g_profilePcs[j] == g_profilePcs[i]) j++;
		if (j - i >= 2) printf("GEAPROF %08lx %d\n", static_cast<unsigned long>(g_profilePcs[i]), j - i);
		i = j;
	}
	printf("GEAPROF end\n");
	if (g_profilePcs1) {
		const int n1 = g_profileCount1;
		std::sort(g_profilePcs1, g_profilePcs1 + n1);
		printf("GEAPROF1 begin samples=%d\n", n1);
		for (int i = 0; i < n1;) {
			int j = i;
			while (j < n1 && g_profilePcs1[j] == g_profilePcs1[i]) j++;
			if (j - i >= 2) printf("GEAPROF1 %08lx %d\n", static_cast<unsigned long>(g_profilePcs1[i]), j - i);
			i = j;
		}
		printf("GEAPROF1 end\n");
		const int c1 = g_profileCalls1;
		std::sort(g_profileRas1, g_profileRas1 + c1);
		printf("GEACALL1 begin samples=%d\n", c1);
		for (int i = 0; i < c1;) {
			int j = i;
			while (j < c1 && g_profileRas1[j] == g_profileRas1[i]) j++;
			if (j - i >= 2) printf("GEACALL1 %08lx %d\n", static_cast<unsigned long>(g_profileRas1[i]), j - i);
			i = j;
		}
		printf("GEACALL1 end\n");
	}
}
inline void startProfile(double durationMs, std::atomic<bool> &g_rasterTiming) {
	if (g_profileOn) return;
	if (!g_profilePcs) {
		g_profilePcs = static_cast<std::uint32_t *>(heap_caps_malloc(kProfileSamples * sizeof(std::uint32_t), MALLOC_CAP_SPIRAM));
		g_profileRas = static_cast<std::uint32_t *>(heap_caps_malloc(kProfileSamples * sizeof(std::uint32_t), MALLOC_CAP_SPIRAM));
		g_profilePcs1 = static_cast<std::uint32_t *>(heap_caps_malloc(kProfileSamples * sizeof(std::uint32_t), MALLOC_CAP_SPIRAM));
		g_profileRas1 = static_cast<std::uint32_t *>(heap_caps_malloc(kProfileSamples * sizeof(std::uint32_t), MALLOC_CAP_SPIRAM));
		if (!g_profilePcs || !g_profileRas || !g_profilePcs1 || !g_profileRas1) {
			printf("GEAPROF refused: no PSRAM for %d samples\n", kProfileSamples);
			return;
		}
		g_profileCore = xPortGetCoreID();
		esp_register_freertos_tick_hook_for_cpu(profileTick, g_profileCore);
		if (portNUM_PROCESSORS > 1) esp_register_freertos_tick_hook_for_cpu(profileTick1, 1 - g_profileCore);
	}
	g_profileCount = 0;
	g_profileCount1 = 0;
	g_profileCalls1 = 0;
	g_profileEndUs = micros() + static_cast<std::int64_t>(durationMs * 1000.0);
	g_rasterTiming = true;
	g_profileOn = true;
}
inline void updateProfile(std::atomic<bool> &timing) {
	if (g_profileOn && micros() >= g_profileEndUs) profileDump(timing);
}
}
}
