// SPDX-License-Identifier: GPL-3.0-only
#pragma once

// The ESP32-S31 board component links esp_driver_ppa. Keep the software
// doubler for targets whose build does not provide the SRM driver.
#if defined(CONFIG_IDF_TARGET_ESP32S31) && __has_include("driver/ppa.h") && !defined(GEA_THREE_DISABLE_PPA)
#define GEA_THREE_PPA 1
#include "driver/ppa.h"
#include "esp_cache.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "gea_raster_spans.h"

namespace gea::three {

// Only accessed by the presenter. PPA SRM interpolates in native RGB565,
// so panel-order input needs byte swapping before interpolation and the
// output needs swapping back before the display takes the DMA buffer.
struct PpaScale {
	ppa_client_handle_t client = nullptr;
	bool failed = false;
	StaticSemaphore_t doneStorage{};
	SemaphoreHandle_t done = nullptr;

	static bool IRAM_ATTR complete(ppa_client_handle_t, ppa_event_data_t *, void *data)
	{
		BaseType_t wake = pdFALSE;
		xSemaphoreGiveFromISR(static_cast<SemaphoreHandle_t>(data), &wake);
		return wake == pdTRUE;
	}

	bool ready()
	{
		if (failed) return false;
		if (client) return true;
		ppa_client_config_t config{};
		config.oper_type = PPA_OPERATION_SRM;
		config.max_pending_trans_num = 1;
		config.data_burst_length = PPA_DATA_BURST_LENGTH_128;
		if (!check(ppa_register_client(&config, &client))) return false;
		done = xSemaphoreCreateBinaryStatic(&doneStorage);
		ppa_event_callbacks_t callbacks{};
		callbacks.on_trans_done = complete;
		return check(ppa_client_register_event_callbacks(client, &callbacks));
	}

	bool check(esp_err_t status)
	{
		if (status == ESP_OK) return true;
		ESP_LOGW("gea_three", "PPA 2x unavailable (%s), using software doubling", esp_err_to_name(status));
		failed = true;
		return false;
	}

	template <class Work>
	bool scale(std::uint16_t *dst, const std::uint16_t *src, int width, int rows, int skip, int outRows,
	           void *scratch, std::size_t scratchBytes, Work &&renderNext)
	{
		ppa_srm_oper_config_t op{};
		op.in.buffer = src;
		op.in.pic_w = op.in.block_w = width;
		op.in.pic_h = op.in.block_h = rows;
		op.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
		// The panel driver can allocate a word-aligned DMA slot. Give the
		// scaled image matching alignment, so after at most seven leading
		// pixels both sides of the PIE copy land on 16-byte boundaries.
		const auto lead = reinterpret_cast<std::uintptr_t>(dst) & 15u;
		const auto alignment = esp_cache_get_line_size_by_addr(scratch);
		if (lead && (lead & 3u) == 0 && (alignment == 0 || lead % alignment == 0) &&
		    scratchBytes >= static_cast<std::size_t>(width) * rows * 8 + lead) {
			scratch = static_cast<std::uint8_t *>(scratch) + lead;
			scratchBytes -= lead;
		}
		op.out.buffer = scratch;
		op.out.buffer_size = scratchBytes;
		op.out.pic_w = width * 2;
		op.out.pic_h = rows * 2;
		op.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
		op.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
		op.scale_x = op.scale_y = 2.0f;
		op.mode = PPA_TRANS_MODE_NON_BLOCKING;
		op.user_data = done;
#if GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
		op.byte_swap = true;
#endif
		if (!check(ppa_do_scale_rotate_mirror(client, &op))) return false;
		renderNext();
		xSemaphoreTake(done, portMAX_DELAY);
		const auto *startRow = static_cast<std::uint16_t *>(scratch) + skip * width * 2;
		const auto count = static_cast<std::size_t>(outRows) * width * 2;
#if GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
		pie::swapPixels(dst, startRow, count);
#else
		pie::copy(dst, startRow, count * sizeof(*dst));
#endif
		return true;
	}
};

}  // namespace gea::three
#else
#define GEA_THREE_PPA 0
#endif
