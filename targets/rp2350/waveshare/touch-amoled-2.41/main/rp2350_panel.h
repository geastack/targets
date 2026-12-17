#pragma once

#include <cstdint>

namespace gea::rp2350 {

#ifndef GEA_RP2350_RM690B0_LANDSCAPE
#define GEA_RP2350_RM690B0_LANDSCAPE 0
#endif
inline constexpr bool kPanelLandscape = GEA_RP2350_RM690B0_LANDSCAPE != 0;
inline constexpr int kPanelWidth = kPanelLandscape ? 600 : 450;
inline constexpr int kPanelHeight = kPanelLandscape ? 450 : 600;
#if defined(GEA_EMBEDDED_DISPLAY_WIDTH) && defined(GEA_EMBEDDED_DISPLAY_HEIGHT)
static_assert(kPanelWidth == GEA_EMBEDDED_DISPLAY_WIDTH && kPanelHeight == GEA_EMBEDDED_DISPLAY_HEIGHT);
#endif

// FT6336 reports portrait coordinates, even after MADCTR exchanges the
// display axes. Only transform raw contacts. GEADEV uses viewport pixels.
#define GEA_RP2350_PANEL_MAP_TOUCH 1
inline constexpr void panelMapTouch(int &x, int &y)
{
	if constexpr (kPanelLandscape) {
		const int nativeX = x;
		x = kPanelWidth - 1 - y;
		y = nativeX;
	}
}

struct PanelFlushStats {
	std::int64_t totalUs = 0;
	std::int64_t setWindowUs = 0;
	std::int64_t copyUs = 0;
	std::int64_t txWaitUs = 0;
	int callCount = 0;
	int chunkCount = 0;
	int pixelCount = 0;
};

using PanelStreamRasterFn = void (*)(std::uint16_t *pixels,
                                     int width,
                                     int height,
                                     int originX,
                                     int originY,
                                     void *user);

bool panelInit();
void panelSetBrightness(int percent);
void panelSetFlushConfig(int rows, int depth);
// Hardware scrolling moves physical rows, which are columns in landscape.
#if !GEA_RP2350_RM690B0_LANDSCAPE
#define GEA_RP2350_PANEL_HAS_VERTICAL_SCROLL 1
// DCS vertical scroll (VSCRDEF/VSCSAD): the panel scans out GRAM row
// (startRow + displayRow) % kPanelHeight, so a scroll becomes a 2-byte
// register write instead of a full-GRAM re-stream. startRow 0 = identity.
void panelSetVerticalScroll(int startRow);
#elif GEA_RP2350_PANEL_HW_VSCROLL
#error "RM690B0 hardware vertical scrolling requires portrait scanout"
#endif
void panelFlushRect(const std::uint16_t *pixels, int stridePixels, int x0, int y0, int x1, int y1);
// Streams full-width GRAM rows starting at gramY0 from up to two contiguous
// full-width framebuffer row spans, DMA'd directly from PSRAM (no SRAM chunk
// bounce, no CPU copies). Cleans the XIP cache first so pending CPU writes are
// visible to the DMA read. Used by the software scroll register: a circularly
// remapped full-width flush is exactly two contiguous spans in display order.
#define GEA_RP2350_PANEL_HAS_FULL_WIDTH_SPANS 1
void panelFlushFullWidthSpans(const std::uint16_t *span0, int rows0,
                              const std::uint16_t *span1, int rows1,
                              int gramY0);
void panelStreamRect(int x0, int y0, int x1, int y1, PanelStreamRasterFn raster, void *user);
void panelClear(std::uint16_t color);
void panelSpanFlushComplete();
PanelFlushStats panelFlushStatsRead();
void panelFlushStatsReset();

}  // namespace gea::rp2350
