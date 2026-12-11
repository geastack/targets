#pragma once

// An opaque RGB565 image scaled straight into the framebuffer by the PPA
// (ESP32-P4 / ESP32-S31): a CPU scale of a full-screen frame reads and writes
// hundreds of KB of PSRAM per present, the PPA does it by DMA.
//
// Any scale the hardware hits exactly is taken, whole or fractional: the PPA
// scales in steps of 1/PPA_LL_SRM_SCALING_FRAG_MAX (1/16), and a destination
// of floor(src * k / 16) pixels for some k is drawn by it -- 320 -> 480 (1.5x),
// 200 -> 350 (1.75x), 240 -> 480 (2x). Other sizes, and anything but the plain
// case, return false: "draw it yourself".
//
// The direct case: the canvas is the whole framebuffer (fbWidth x fbHeight),
// opaque, no rotation or scroll region, and the destination wholly inside the
// clip. One SRM pass writes the framebuffer; flipRows becomes the PPA's
// vertical mirror, placed at the rows the flip maps the destination to.
//
// Two passes otherwise (blendedBlit): a global alpha below 255, or a replay
// window -- the stage strips a dirty region is replayed into, which is how an
// image under a fading layer is drawn. SRM scales the source rows the window
// shows into a scratch block, and a blend lays the window's part of it over
// the window's pixels at the alpha, in place. The CPU's scale-and-blend of the
// CoreP4X fractal (240x240 at 480x480, under the app's fade-in) cost ~38 ms a
// frame; whole factors only here, so a window's rows map to whole source rows.

#include "soc/soc_caps.h"

#if SOC_PPA_SUPPORTED

#include <cstddef>
#include <cstdint>

#include "canvas.h"
#include "driver/ppa.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "hal/ppa_ll.h"

namespace gea::platform::display::ppa {

// The k of a scale k / FRAG_MAX that maps `src` pixels to exactly `dst`, or 0.
inline std::uint32_t exactScaleSteps(int src, int dst)
{
	constexpr std::uint32_t kFrag = PPA_LL_SRM_SCALING_FRAG_MAX;
	if (src <= 0 || dst <= 0) return 0;
	const std::uint64_t k = (static_cast<std::uint64_t>(dst) * kFrag + static_cast<std::uint64_t>(src) - 1) / static_cast<std::uint64_t>(src);
	if (k == 0 || k >= static_cast<std::uint64_t>(PPA_LL_SRM_SCALING_INT_MAX) * kFrag) return 0;
	if (static_cast<std::uint64_t>(src) * k / kFrag != static_cast<std::uint64_t>(dst)) return 0;
	return static_cast<std::uint32_t>(k);
}

namespace detail {

struct Clients {
	ppa_client_handle_t srm = nullptr;
	ppa_client_handle_t blend = nullptr;
	bool srmUnavailable = false;
	bool blendUnavailable = false;
	std::uint16_t *scratch = nullptr;
	std::size_t scratchBytes = 0;
};

inline Clients &clients()
{
	static Clients state;
	return state;
}

inline ppa_client_handle_t client(ppa_operation_t operation)
{
	auto &state = clients();
	auto &handle = operation == PPA_OPERATION_SRM ? state.srm : state.blend;
	auto &unavailable = operation == PPA_OPERATION_SRM ? state.srmUnavailable : state.blendUnavailable;
	if (handle || unavailable) return handle;
	ppa_client_config_t config{};
	config.oper_type = operation;
	config.max_pending_trans_num = 1;
	config.data_burst_length = PPA_DATA_BURST_LENGTH_128;
	if (ppa_register_client(&config, &handle) != ESP_OK) {
		handle = nullptr;
		unavailable = true;
	}
	return handle;
}

// The scaled block, in PSRAM, aligned and padded to whole cache lines as a PPA
// output buffer must be. Grown, never shrunk.
inline std::uint16_t *scratch(std::size_t bytes)
{
	auto &state = clients();
	const std::size_t need = (bytes + 127) & ~static_cast<std::size_t>(127);
	if (need > state.scratchBytes) {
		heap_caps_free(state.scratch);
		state.scratch = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(128, need, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
		state.scratchBytes = state.scratch ? need : 0;
	}
	return state.scratch;
}

inline void writeBackSource(const std::uint16_t *src, int srcWidth, int srcHeight)
{
	esp_cache_msync(const_cast<std::uint16_t *>(src), static_cast<std::size_t>(srcWidth) * srcHeight * sizeof(std::uint16_t),
	                ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

inline bool directBlit(gea::framework::graphics::Canvas &canvas, int fbHeight, int stridePx, const std::uint16_t *src, int srcWidth, int srcHeight, int dx, int dy,
                       int dstWidth, int dstHeight, std::uint32_t stepsX, std::uint32_t stepsY)
{
	ppa_client_handle_t srm = client(PPA_OPERATION_SRM);
	if (!srm) return false;
	auto *pixels = canvas.pixels();
	const bool flip = canvas.flipRows();
	const int physicalY0 = flip ? fbHeight - (dy + dstHeight) : dy;
	// The PPA reads and writes memory, not the cache: the CPU-written source
	// goes out first, and the destination rows are written back (so a dirty
	// line can't later overwrite the PPA's pixels) and dropped afterwards (so
	// the CPU reads them). The span is widened to whole 128-byte lines.
	writeBackSource(src, srcWidth, srcHeight);
	const auto rowsStart = reinterpret_cast<std::uintptr_t>(pixels + static_cast<std::size_t>(physicalY0) * stridePx);
	const std::size_t rowsBytes = static_cast<std::size_t>(dstHeight) * stridePx * sizeof(std::uint16_t);
	const std::uintptr_t spanStart = rowsStart & ~static_cast<std::uintptr_t>(127);
	const std::uintptr_t spanEnd = (rowsStart + rowsBytes + 127) & ~static_cast<std::uintptr_t>(127);
	void *span = reinterpret_cast<void *>(spanStart);
	esp_cache_msync(span, spanEnd - spanStart, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
	ppa_srm_oper_config_t config{};
	config.in.buffer = const_cast<std::uint16_t *>(src);
	config.in.pic_w = static_cast<std::uint32_t>(srcWidth);
	config.in.pic_h = static_cast<std::uint32_t>(srcHeight);
	config.in.block_w = static_cast<std::uint32_t>(srcWidth);
	config.in.block_h = static_cast<std::uint32_t>(srcHeight);
	config.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
	config.out.buffer = pixels;
	config.out.buffer_size = static_cast<std::uint32_t>(static_cast<std::size_t>(stridePx) * fbHeight * sizeof(std::uint16_t));
	config.out.pic_w = static_cast<std::uint32_t>(stridePx);
	config.out.pic_h = static_cast<std::uint32_t>(fbHeight);
	config.out.block_offset_x = static_cast<std::uint32_t>(dx);
	config.out.block_offset_y = static_cast<std::uint32_t>(physicalY0);
	config.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
	config.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
	// k / 16 is exact in a float, so the driver recovers k.
	config.scale_x = static_cast<float>(stepsX) / static_cast<float>(PPA_LL_SRM_SCALING_FRAG_MAX);
	config.scale_y = static_cast<float>(stepsY) / static_cast<float>(PPA_LL_SRM_SCALING_FRAG_MAX);
	config.mirror_y = flip;
	config.mode = PPA_TRANS_MODE_BLOCKING;
	const bool done = ppa_do_scale_rotate_mirror(srm, &config) == ESP_OK;
	esp_cache_msync(span, spanEnd - spanStart, ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
	if (done) canvas.markDirty(dx, dy, dx + dstWidth - 1, dy + dstHeight - 1);
	return done;
}

// The part of the image inside the clip, [x0..x1] x [y0..y1] in canvas
// coordinates; the clip starts at column 0 and the rows are not flipped.
inline bool blendedBlit(gea::framework::graphics::Canvas &canvas, int stridePx, const std::uint16_t *src, int srcWidth, int srcHeight, int dx, int dy,
                        int dstWidth, int dstHeight, int x0, int y0, int x1, int y1, std::uint8_t alpha)
{
	ppa_client_handle_t srm = client(PPA_OPERATION_SRM);
	ppa_client_handle_t blend = client(PPA_OPERATION_BLEND);
	if (!srm || !blend) return false;
	const int scaleX = dstWidth / srcWidth;
	const int scaleY = dstHeight / srcHeight;
	// The source rows the window shows, scaled whole: the window's first row may
	// fall inside a scaled row, so the block starts that many rows down.
	const int srcRow0 = (y0 - dy) / scaleY;
	const int srcRow1 = (y1 - dy) / scaleY;
	const int srcRows = srcRow1 - srcRow0 + 1;
	const int blockRows = srcRows * scaleY;
	std::uint16_t *block = scratch(static_cast<std::size_t>(dstWidth) * blockRows * sizeof(std::uint16_t));
	if (!block) return false;
	writeBackSource(src, srcWidth, srcHeight);
	ppa_srm_oper_config_t scale{};
	scale.in.buffer = const_cast<std::uint16_t *>(src);
	scale.in.pic_w = static_cast<std::uint32_t>(srcWidth);
	scale.in.pic_h = static_cast<std::uint32_t>(srcHeight);
	scale.in.block_w = static_cast<std::uint32_t>(srcWidth);
	scale.in.block_h = static_cast<std::uint32_t>(srcRows);
	scale.in.block_offset_y = static_cast<std::uint32_t>(srcRow0);
	scale.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
	scale.out.buffer = block;
	scale.out.buffer_size = static_cast<std::uint32_t>(clients().scratchBytes);
	scale.out.pic_w = static_cast<std::uint32_t>(dstWidth);
	scale.out.pic_h = static_cast<std::uint32_t>(blockRows);
	scale.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
	scale.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
	scale.scale_x = static_cast<float>(scaleX);
	scale.scale_y = static_cast<float>(scaleY);
	scale.mode = PPA_TRANS_MODE_BLOCKING;
	if (ppa_do_scale_rotate_mirror(srm, &scale) != ESP_OK) return false;
	// The window's rows as one picture: from its first clipped row, stride wide.
	// The driver writes the background window back and drops the output window
	// from the cache around the transfer, so they meet the PPA's pixels.
	auto *rows = canvas.pixels() + static_cast<std::size_t>(y0) * stridePx;
	const int width = x1 - x0 + 1;
	const int height = y1 - y0 + 1;
	// The output must start on a cache line and span whole lines; a window that
	// does not (a narrow stride, a buffer allocated otherwise) is the CPU's.
	const std::size_t cacheLine = esp_cache_get_line_size_by_addr(rows);
	const std::size_t line = cacheLine ? cacheLine : std::size_t(128);
	const std::size_t rowsBytes = static_cast<std::size_t>(stridePx) * height * sizeof(std::uint16_t);
	if ((reinterpret_cast<std::uintptr_t>(rows) & (line - 1)) != 0 || (rowsBytes & (line - 1)) != 0) return false;
	ppa_blend_oper_config_t config{};
	config.in_bg.buffer = rows;
	config.in_bg.pic_w = static_cast<std::uint32_t>(stridePx);
	config.in_bg.pic_h = static_cast<std::uint32_t>(height);
	config.in_bg.block_w = static_cast<std::uint32_t>(width);
	config.in_bg.block_h = static_cast<std::uint32_t>(height);
	config.in_bg.block_offset_x = static_cast<std::uint32_t>(x0);
	config.in_bg.blend_cm = PPA_BLEND_COLOR_MODE_RGB565;
	config.in_fg.buffer = block;
	config.in_fg.pic_w = static_cast<std::uint32_t>(dstWidth);
	config.in_fg.pic_h = static_cast<std::uint32_t>(blockRows);
	config.in_fg.block_w = static_cast<std::uint32_t>(width);
	config.in_fg.block_h = static_cast<std::uint32_t>(height);
	config.in_fg.block_offset_x = static_cast<std::uint32_t>(x0 - dx);
	config.in_fg.block_offset_y = static_cast<std::uint32_t>((y0 - dy) - srcRow0 * scaleY);
	config.in_fg.blend_cm = PPA_BLEND_COLOR_MODE_RGB565;
	config.out.buffer = rows;
	config.out.buffer_size = static_cast<std::uint32_t>(rowsBytes);
	config.out.pic_w = static_cast<std::uint32_t>(stridePx);
	config.out.pic_h = static_cast<std::uint32_t>(height);
	config.out.block_offset_x = static_cast<std::uint32_t>(x0);
	config.out.blend_cm = PPA_BLEND_COLOR_MODE_RGB565;
	// RGB565 carries no alpha: the background is opaque and the image takes the canvas's.
	config.bg_alpha_update_mode = PPA_ALPHA_FIX_VALUE;
	config.bg_alpha_fix_val = 255;
	config.fg_alpha_update_mode = PPA_ALPHA_FIX_VALUE;
	config.fg_alpha_fix_val = alpha;
	config.mode = PPA_TRANS_MODE_BLOCKING;
	if (ppa_do_blend(blend, &config) != ESP_OK) return false;
	canvas.markDirty(x0, y0, x1, y1);
	return true;
}

}  // namespace detail


inline bool scaledBlit(gea::framework::graphics::Canvas &canvas, int fbWidth, int fbHeight, const std::uint16_t *src, int srcWidth, int srcHeight, int dx, int dy,
                       int dstWidth, int dstHeight)
{
	// A byte-swapped framebuffer holds pixels the PPA cannot read as RGB565.
	if (GEA_EMBEDDED_PIXEL_PANEL_ENDIAN) return false;
	if (!src || srcWidth <= 0 || srcHeight <= 0) return false;
	// A 1:1 copy is a row memcpy on the CPU; the PPA is for scaling.
	if (dstWidth == srcWidth && dstHeight == srcHeight) return false;
	const std::uint32_t stepsX = exactScaleSteps(srcWidth, dstWidth);
	const std::uint32_t stepsY = exactScaleSteps(srcHeight, dstHeight);
	if (!stepsX || !stepsY) return false;
	auto *pixels = canvas.pixels();
	if (!pixels || canvas.width() != fbWidth || canvas.strideBytes() % 2 != 0) return false;
	const int stridePx = canvas.strideBytes() / 2;
	if (stridePx < fbWidth || canvas.scrollRegionH() != 0) return false;
#if GEA_EMBEDDED_DISPLAY_ROTATE_LANDSCAPE
	if (canvas.isLandscapeRotated()) return false;
#endif
	const std::uint8_t alpha = canvas.globalAlpha();
	if (alpha == 0) return true;
	int clipX0 = 0, clipY0 = 0, clipX1 = 0, clipY1 = 0;
	canvas.currentClip(&clipX0, &clipY0, &clipX1, &clipY1);
	if (canvas.height() == fbHeight && alpha == 255) {
		if (dx < 0 || dy < 0 || dx + dstWidth > fbWidth || dy + dstHeight > fbHeight) return false;
		if (dx < clipX0 || dy < clipY0 || dx + dstWidth - 1 > clipX1 || dy + dstHeight - 1 > clipY1) return false;
		return detail::directBlit(canvas, fbHeight, stridePx, src, srcWidth, srcHeight, dx, dy, dstWidth, dstHeight, stepsX, stepsY);
	}
	// A window (fbWidth wide, rows up to its last) or a translucent draw. The
	// window must start at column 0: the driver keeps the cache coherent over
	// whole rows from the picture's start, and a window rewound by its first
	// column would reach memory before it.
	if (canvas.flipRows() || clipX0 != 0 || dstWidth % srcWidth != 0 || dstHeight % srcHeight != 0) return false;
	const int x0 = dx > clipX0 ? dx : clipX0;
	const int y0 = dy > clipY0 ? dy : clipY0;
	const int x1 = dx + dstWidth - 1 < clipX1 ? dx + dstWidth - 1 : clipX1;
	const int y1 = dy + dstHeight - 1 < clipY1 ? dy + dstHeight - 1 : clipY1;
	if (x0 > x1 || y0 > y1) return true;
	if (y1 >= canvas.height() || x1 >= fbWidth) return false;
	return detail::blendedBlit(canvas, stridePx, src, srcWidth, srcHeight, dx, dy, dstWidth, dstHeight, x0, y0, x1, y1, alpha);
}

}  // namespace gea::platform::display::ppa

#endif
