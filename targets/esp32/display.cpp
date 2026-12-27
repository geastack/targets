#ifndef GEA_EMBEDDED_DISPLAY_BANDED_UI
#define GEA_EMBEDDED_DISPLAY_BANDED_UI 0
#endif
#include "display.h"
#ifndef GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
#define GEA_EMBEDDED_DISPLAY_COHERENT_BANDS 0
#endif
#include "render_worker_join.h"

#include "board.h"
#include "canvas.h"
#include "image.h"
#include "chip_bindings/displays/qspi_panel.h"
#include "chip_bindings/displays/ppa_scaled_blit.h"
#include "display_present.h"
#include "graphics/font.h"
#include "memory_config.h"
#include "services/comparison_benchmark.h"
#include "services/frame_task_loans.h"
#include "services/hot_code.h"
#include "services/frame_scheduler.h" // setVSync → FrameScheduler::setVsyncDriven (TE single-clock)
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
#include "host/display_orientation.h"
#endif

#include <algorithm>
#include <numeric>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <utility>

#include "esp_async_memcpy.h"
#include "soc/soc_caps.h"
#if __has_include("hal/axi_dma_ll.h") && __has_include("hal/gdma_channel.h")
#include "hal/axi_dma_ll.h"
#include "hal/gdma_channel.h"
#if defined(SOC_GDMA_TRIG_PERIPH_SPI2_BUS) && defined(SOC_GDMA_BUS_AXI) && \
    SOC_GDMA_TRIG_PERIPH_SPI2_BUS == SOC_GDMA_BUS_AXI && defined(GDMA_LL_AXI_PAIRS_PER_GROUP)
#define GEA_EMBEDDED_DISPLAY_SPI2_ON_AXI_GDMA 1
#endif
#endif
#if __has_include("esp_cache.h")
#include "esp_cache.h"
#define GEA_EMBEDDED_DISPLAY_HAS_ESP_CACHE 1
#else
#define GEA_EMBEDDED_DISPLAY_HAS_ESP_CACHE 0
#endif
#include "esp_err.h"
#include "esp_heap_caps.h"
// esp_ptr_external_ram/esp_ptr_dma_capable; reached transitively on Xtensa only.
#include "esp_memory_utils.h"
#if GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG && CONFIG_HEAP_TRACING_STANDALONE
#include "esp_attr.h"
#include "esp_heap_trace.h"
#include "esp_memory_utils.h"
#include "esp_rom_sys.h"
#endif
#include "esp_lcd_panel_commands.h"
#include "esp_log.h"
#include "esp_timer.h"
#if GEA_EMBEDDED_DISPLAY_PANEL_POWER && CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "ui/state_init.h"
#include "ui/dirty_regions.h"
#include "ui/tree_internal.h"
#include "ui/tree_state.h"
#if GEA_EMBEDDED_GEAPP_HOST && !GEA_EMBEDDED_DISPLAY_BANDED_UI && GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM
#include "display_underlay.h"
#define GEA_UPLOAD_UNDERLAY 1
#else
#define GEA_UPLOAD_UNDERLAY 0
#endif

#if GEA_BOARD_PREPARE_DISPLAY_PANEL
namespace gea::platform::board
{
  // Most boards route the panel reset to a GPIO (or leave it to power-on
  // reset) and the panel driver already owns it. A board whose reset sits
  // behind an I2C expander cannot say so through board::display.reset; it
  // defines GEA_BOARD_PREPARE_DISPLAY_PANEL and supplies this instead, and
  // display init calls it just before the panel takes its init sequence.
  // A weak default here would not work: defined in this same translation unit,
  // the call binds to it directly and the board's definition never gets a say.
  void prepareDisplayPanel();
}  // namespace gea::platform::board
#endif

namespace platform_display = gea::platform::display;
namespace pixel = gea::framework::graphics::pixel;
namespace qspi_panel = gea::platform::esp32::chip_bindings::displays;
namespace present = gea::framework::display_present;
static present::ColumnSource gColumnSource;
using ColumnRange = void (*)(std::uint16_t *, int, int, int);
static ColumnRange gColumnRange = nullptr;
static int gLastWorkerSkewUs = 0;

static std::atomic<bool> gColumnFrameDone{false};

// Persistent transfer evidence, independent of serial logging or perf builds.
static std::atomic<uint32_t> gCompletedDisplayChunks{0};
extern "C" bool gea_display_vertical_runs() { return true; }
extern "C" bool gea_display_paints_rows() { return true; }

extern "C" uint32_t gea_display_completed_chunks() {
  return gCompletedDisplayChunks.load(std::memory_order_relaxed);
}

// Cross-core raster: run a chunk's fill on the idle CPU (both the app frame task
// and the present task are pinned to APP_FRAME_TASK_CORE) while the present task
// streams the previous chunk. Defined later in this file. submit() returns false
// if the worker couldn't start, so callers must fall back to rastering inline.
extern "C" bool gea_render_parallel_submit(void (*fn)(void *, int, int), void *ctx, int y0, int y1);
extern "C" void gea_render_parallel_wait();
extern "C" void gea_render_parallel_wait_blocking();
extern "C" void gea_render_parallel_release();

// gea3d full-frame continuous-DMA experiment: DISABLED. Measured on-device — a
// 411KB frame can't sit in internal SRAM (dma_capable) because the whole DRAM
// data segment is only 334KB (dram0_0_seg=0x53700); free internal was 95KB, the
// biggest contiguous DMA block 54KB. PSRAM holds it but isn't SPI-DMA-capable
// (dma_capable=0). So a full frame can't be streamed in one shot on this board.
constexpr bool kGea3dTryFullFramePsram = false;

namespace gea::platform::esp32::display
{


#ifndef GEA_EMBEDDED_DISPLAY_QSPI_PCLK_HZ
#define GEA_EMBEDDED_DISPLAY_QSPI_PCLK_HZ (80 * 1000 * 1000)
#endif
#ifndef GEA_EMBEDDED_DISPLAY_SPI_TRANSACTION_QUEUE_DEPTH
#define GEA_EMBEDDED_DISPLAY_SPI_TRANSACTION_QUEUE_DEPTH 32
#endif
#ifndef GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
#define GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
#define GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION 0
#endif
// Stream-mode flush: set the panel window once, then send chunks via
// RAMWR/RAMWRC. Keep it under target-display control; app-generated display
// defaults may request it, but the CO5300 QSPI transport has shown panel-io
// stalls when polling parameter transactions mix with queued color transfers.
#ifndef GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
#define GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH
#define GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_CO5300_RAMWRC_CONTINUE
#define GEA_EMBEDDED_DISPLAY_CO5300_RAMWRC_CONTINUE 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_CO5300_ALLOW_STREAM_FLUSH
#undef GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
#define GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH 0
#undef GEA_EMBEDDED_DISPLAY_CO5300_RAMWRC_CONTINUE
#define GEA_EMBEDDED_DISPLAY_CO5300_RAMWRC_CONTINUE 0
#endif
// Drain DMA after every LCD chunk in the framebuffer rect path. This is a
// transport invariant, not a shape heuristic: queued rect updates can leave
// the next panel command blocked in esp_lcd_panel_draw_bitmap/tx_color even
// when the app heap and UI state are stable. The Display::present path keeps
// its end-of-region drain so canvas-style apps retain the old throughput.
#ifndef GEA_EMBEDDED_DISPLAY_CO5300_RECT_PER_CHUNK_DRAIN
#define GEA_EMBEDDED_DISPLAY_CO5300_RECT_PER_CHUNK_DRAIN 1
#endif
// CS-held present stream: window+RAMWR framed ONCE per present region, then
// every chunk queues as a data-only continuation (CS stays low, no RAMWRC).
// The per-chunk txColor/drawBitmap paths send a command per chunk, and
// esp_lcd_panel_io_tx_color drains ALL in-flight DMA before any command —
// which serializes raster against the wire (measured ~18MB/s effective vs
// the 40MB/s link). With no commands mid-stream there is nothing to drain,
// so chunk raster overlaps the previous chunk's DMA. The historic CO5300
// wedge (commands issued behind in-flight color DMA) cannot occur: the only
// command is the opening RAMWR on an idle queue.
#ifndef GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
#define GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM
#define GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
#define GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS
#define GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE 1
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGNMENT_BYTES
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGNMENT_BYTES 64
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_MAX_TRANSFER_BYTES
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_MAX_TRANSFER_BYTES 4032
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_EDGE_GUARD_BYTES
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_EDGE_GUARD_BYTES 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STAGED_PREFIX_ROWS
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STAGED_PREFIX_ROWS 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGN_TRANSFERS
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGN_TRANSFERS 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_REQUIRE_LENGTH_ALIGNMENT
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_REQUIRE_LENGTH_ALIGNMENT 1
#endif
#ifndef GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_PADDED_STRIDE
#define GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_PADDED_STRIDE 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_PADDED_ROW_STREAM
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_PADDED_ROW_STREAM 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE 0
#endif

#ifndef GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE_IDLE_FLUSH
#define GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE_IDLE_FLUSH 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_FLUSH_ASYNC_MEMCPY
#define GEA_EMBEDDED_DISPLAY_FLUSH_ASYNC_MEMCPY 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_ASYNC_MEMCPY_BURST_BYTES
#define GEA_EMBEDDED_DISPLAY_ASYNC_MEMCPY_BURST_BYTES 32
#endif
// Some AXS15231B glass accepts sequential full-frame QSPI writes but cannot
// reliably restart at a nonzero native row. Keep damage-based rasterization,
// while sending the retained framebuffer from its origin on these panels.
#ifndef GEA_EMBEDDED_DISPLAY_FULL_FRAME_TRANSFERS
#define GEA_EMBEDDED_DISPLAY_FULL_FRAME_TRANSFERS 0
#endif

// The panel is mounted upside down: its controller mirrors both axes, but the
// glass is still scanned from its own first row, which is now the picture's last.
// Send every region's strips bottom first so the upload runs the way the scan
// does; top first, the two would meet mid-picture and tear on every frame.
#ifndef GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP
#define GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP 0
#endif
#if GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP
#if GEA_EMBEDDED_DISPLAY_BANDED_UI || GEA_EMBEDDED_DISPLAY_COHERENT_BANDS || GEA_EMBEDDED_DISPLAY_FULL_FRAME_TRANSFERS || \
    GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
#error "This display mode orders its own strips top first"
#endif
// One window written continuously can only be filled downwards.
#undef GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
#define GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH 0
#undef GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH
#define GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH 0
#undef GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM
#define GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM 0
#undef GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
#define GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM 0
#endif

#ifndef GEA_BOARD_DISPLAY_TE_PULLUP
#define GEA_BOARD_DISPLAY_TE_PULLUP 0
#endif

// DIAGNOSTIC: collapse all dirty flush windows into a single bounding box, so a
// frame flushes as one window's worth of row-chunks instead of N fragmented
// windows. Used to A/B whether per-chunk transaction overhead (not pixel
// bandwidth) dominates the flush for scattered-mover scenes. Default off.
#ifndef GEA_EMBEDDED_FLUSH_UNITE_ALL
#define GEA_EMBEDDED_FLUSH_UNITE_ALL 0
#endif
// Adaptive coalesce: collapse the dirty windows into their bounding box ONLY when
// they are both numerous and densely cover that box. Many small scattered windows
// flush at a poor per-pixel rate (per-chunk node-walk + DMA-slot overhead amortized
// over few pixels); merging them into one box flushes ~the same pixels far more
// efficiently. The density gate avoids over-flushing sparse scenes, where the box
// would be mostly unchanged gap pixels. Default off; tune via the MIN_WINDOWS /
// COVERAGE_PCT knobs below.
#ifndef GEA_EMBEDDED_FLUSH_ADAPTIVE_COALESCE
#define GEA_EMBEDDED_FLUSH_ADAPTIVE_COALESCE 0
#endif
#ifndef GEA_EMBEDDED_FLUSH_ADAPTIVE_MIN_WINDOWS
#define GEA_EMBEDDED_FLUSH_ADAPTIVE_MIN_WINDOWS 6
#endif
#ifndef GEA_EMBEDDED_FLUSH_ADAPTIVE_COVERAGE_PCT
#define GEA_EMBEDDED_FLUSH_ADAPTIVE_COVERAGE_PCT 25
#endif
#ifndef GEA_EMBEDDED_DISPLAY_FLUSH_CHUNK_LIMIT
#if GEA_EMBEDDED_DISPLAY_FLUSH_CHUNK_MAX > 32
#define GEA_EMBEDDED_DISPLAY_FLUSH_CHUNK_LIMIT GEA_EMBEDDED_DISPLAY_FLUSH_CHUNK_MAX
#else
#define GEA_EMBEDDED_DISPLAY_FLUSH_CHUNK_LIMIT 32
#endif
#endif
#ifndef GEA_EMBEDDED_DISPLAY_FLUSH_QUEUE_DEPTH_LIMIT
#if GEA_EMBEDDED_DISPLAY_FLUSH_QUEUE_DEPTH > 4
#define GEA_EMBEDDED_DISPLAY_FLUSH_QUEUE_DEPTH_LIMIT GEA_EMBEDDED_DISPLAY_FLUSH_QUEUE_DEPTH
#else
#define GEA_EMBEDDED_DISPLAY_FLUSH_QUEUE_DEPTH_LIMIT 4
#endif
#endif

// Async present (app opt-in: gea.targets.esp32.display.present = "async"). A
// second PSRAM framebuffer, and flush() hands the finished one to a present
// task that streams it to the panel while the app draws the next frame into
// the other: the QSPI upload (~11.5 ms for 480x480 at 80 MHz, all of it spent
// copying chunks and spinning on DMA slots) leaves the frame's critical path.
// The frame being drawn starts as the one before last, so the app must repaint
// every pixel it shows each frame. Every other panel access waits for the
// present task to go idle (see panel()), so panel commands stay serialized
// behind the colour DMA exactly as on the synchronous path.
// Optional three-plane RGB565 cache. Async presentation alone must not
// reserve its six bytes per screen pixel or its internal overlap mask.
#ifndef GEA_EMBEDDED_DISPLAY_LAYER_CACHE
#define GEA_EMBEDDED_DISPLAY_LAYER_CACHE 0
#endif
#if GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP
// Its presenter blends the strip below while the current one is sent.
#undef GEA_EMBEDDED_DISPLAY_LAYER_CACHE
#define GEA_EMBEDDED_DISPLAY_LAYER_CACHE 0
#endif
#ifndef GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
#define GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT 0
#endif

// Panel power (Display.sleep()/wake()/awake()). A board turns it on by
// defining GEA_EMBEDDED_DISPLAY_PANEL_POWER=1 for a panel binding that
// implements QspiPanel::setSleep (the amoled 2.06's CO5300). Asleep, the panel
// is dark (brightness 0, DISPOFF, SLPIN) and every panel write is skipped: the
// app keeps running, rendering into the framebuffer, and wake() repaints what
// changed. Every other board compiles none of this.
#ifndef GEA_EMBEDDED_DISPLAY_PANEL_POWER
#define GEA_EMBEDDED_DISPLAY_PANEL_POWER 0
#endif
#if GEA_EMBEDDED_DISPLAY_PANEL_POWER
// Frame interval while the panel sleeps. The frame loop still runs the app's
// timers, animation frames and key input on this cadence (touch is
// event-driven and does not wait for it), so it bounds how late a timer or a
// button-driven wake() runs. 100 ms keeps notification-to-visible inside
// ~250 ms with the 120 ms Sleep Out settle.
#ifndef GEA_EMBEDDED_DISPLAY_SLEEP_FRAME_INTERVAL_MS
#define GEA_EMBEDDED_DISPLAY_SLEEP_FRAME_INTERVAL_MS 100
#endif
// Sleep In -> Sleep Out and Sleep Out -> Display On minimums. 120 ms is what
// Waveshare's own CO5300 driver for this board (Arduino_GFX
// CO5300_SLPIN_DELAY / CO5300_SLPOUT_DELAY) and esp_lcd_co5300
// (CO5300_SLEEP_SETTLE_TIME_MS) wait.
#ifndef GEA_EMBEDDED_DISPLAY_SLEEP_SETTLE_MS
#define GEA_EMBEDDED_DISPLAY_SLEEP_SETTLE_MS 120
#endif
// One panel frame (~60 Hz) between DISPOFF and SLPIN, so the off frame has
// been scanned before the scan stops.
#ifndef GEA_EMBEDDED_DISPLAY_OFF_SETTLE_MS
#define GEA_EMBEDDED_DISPLAY_OFF_SETTLE_MS 17
#endif
// CPU floor while the panel sleeps, with CONFIG_PM_ENABLE. The display holds
// a CPU_FREQ_MAX lock while awake, so rendering never runs below the default
// clock; asleep the lock is released and DFS may drop to this.
#ifndef GEA_EMBEDDED_DISPLAY_SLEEP_CPU_MHZ
#define GEA_EMBEDDED_DISPLAY_SLEEP_CPU_MHZ 80
#endif
// Skip a panel write while asleep: note it, so wake() knows to repaint, and
// return the given value.
#define GEA_DISPLAY_SKIP_WHILE_ASLEEP(...)                    \
  do                                                         \
  {                                                          \
    if (!panelPowered_.load(std::memory_order_acquire))      \
    {                                                        \
      panelWriteSkipped_ = true;                             \
      return __VA_ARGS__;                                    \
    }                                                        \
  } while (0)
#else
#define GEA_DISPLAY_SKIP_WHILE_ASLEEP(...) \
  do                                       \
  {                                        \
  } while (0)
#endif

// Double-buffered framebuffer for the typography scroll path. Two PSRAM
// framebuffers; flush() swaps them so the next frame's recordNode + canvas
// writes can run while the just-drawn buffer is still being sent over SPI.
//
// Cost: +411 KB PSRAM (one extra full-screen buffer).
//
// Trade-off: apps that only update a small region per frame without calling
// Display::scrollRect or fully repainting will see stale pixels in untouched
// regions — the swapped-in draw buffer is two frames behind, so only regions
// written by canvas (or fed by cross-buffer scrollRect) get refreshed. Roll
// back via `git revert` if that becomes a problem.
#ifndef GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
#define GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER 1
#endif

// Software-scroll register: full-panel vertical scrollRect becomes a single
// integer update (scrollOffsetY_ += dy) instead of an H × W pixel copy. The
// canvas's rowToPhysical() does the logical → physical FB row translation
// on every pixel write; the flush staging copy uses the same translation
// when reading FB rows, so panel rows still receive contiguous content.
//
// Requires single-buffer mode (the per-frame scroll-offset accumulates on
// one persistent buffer — two buffers can't share a coherent offset across
// swaps without copying). When this flag is on we skip the back framebuffer
// and the async_memcpy install.
//
// Rollback via `git revert` or flip this define to 0.
#ifndef GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
#define GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER 1
#endif

#if GEA_EMBEDDED_DISPLAY_BANDED_UI
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY || GEA_EMBEDDED_DISPLAY_ROTATE_LANDSCAPE
#error "Banded rendering requires native or panel-rotated display coordinates"
#endif
// These modes each own another full surface or depend on previous pixels.
#undef GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
#define GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER 0
#undef GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
#define GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT 0
#undef GEA_EMBEDDED_DISPLAY_LAYER_CACHE
#define GEA_EMBEDDED_DISPLAY_LAYER_CACHE 0
#undef GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
#define GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER 0
#endif

#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER && GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
#undef GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
#define GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER 0
#endif

  // The first row of the next strip of `rows` rows, `sent` rows into y0..y1.
  constexpr int uploadRow(int y0, int y1, int sent, int rows)
  {
    return GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP ? y1 + 1 - sent - rows : y0 + sent;
  }

  constexpr std::uint16_t kConsoleForeground = pixel::fromRgb565(0xFFFF);
  constexpr std::uint16_t kConsoleBackground = pixel::fromRgb565(0x0000);
  constexpr int kFlushChunkDefault = GEA_EMBEDDED_DISPLAY_FLUSH_CHUNK_MAX;
  constexpr int kFlushChunkLimit = GEA_EMBEDDED_DISPLAY_FLUSH_CHUNK_LIMIT;
  // Preserve the even-row windows used by the QSPI AMOLED path, including
  // under Wi-Fi memory pressure. CO5300 and RM69080/RM690B0 reject one-row
  // windows. Aligning only the outer dirty rectangle is insufficient: every
  // independently addressed DMA chunk must also contain an even row count.
  // Two rows, one-deep is the smallest safe fallback (1640 bytes at 410 px).
  constexpr int kFlushChunkMin = 2;
  static_assert(kFlushChunkLimit >= kFlushChunkMin, "flush limit is below the panel minimum");
  // Leave enough DMA-capable internal RAM for the WiFi driver to receive a
  // packet after the display pipeline is allocated. On the 2.06-inch S3 board,
  // accepting a 1-row, 2-deep pipeline consumed all but 80 bytes and made the
  // already-running OTA HTTP server unreachable. At this size a second row
  // buffer saves negligible wire time, while reserving even this small floor
  // lets the candidate search fall through to the 1-deep pipeline.
#ifdef GEA_EMBEDDED_FLUSH_DMA_RESERVE_BYTES
  constexpr std::size_t kFlushDmaReserveBytes = GEA_EMBEDDED_FLUSH_DMA_RESERVE_BYTES;
#else
  constexpr std::size_t kFlushDmaReserveBytes = 768;
#endif
  constexpr int kFlushQueueDepthDefault = GEA_EMBEDDED_DISPLAY_FLUSH_QUEUE_DEPTH;
  constexpr int kFlushQueueDepthLimit = GEA_EMBEDDED_DISPLAY_FLUSH_QUEUE_DEPTH_LIMIT;
  // SPI transaction-queue depth is DECOUPLED from the flush-buffer count. A
  // full-screen present is ~7 chunks, and each 65.6KB chunk splits into 3 SPI
  // sub-transactions (the driver caps a transaction at 32KB), so ~21 are queued
  // per frame. With the old depth-4 pool the color-stream kick blocked in
  // get_trans_result after ~1.3 chunks, paying wire time SYNCHRONOUSLY (txkick
  // dominated the full-screen flush). A pool deep enough to hold a whole frame's
  // sub-transactions lets the kick return immediately, so the DMA streams in the
  // background and overlaps the next chunk's raster. Costs only descriptor RAM
  // (~sizeof(spi_transaction_t) each), NOT another 65.6KB flush buffer.
  constexpr int kSpiTransactionQueueDepth = GEA_EMBEDDED_DISPLAY_SPI_TRANSACTION_QUEUE_DEPTH;
  constexpr int kQspiPclkHz = GEA_EMBEDDED_DISPLAY_QSPI_PCLK_HZ;
  constexpr int kPresentRectLimit = GEA_EMBEDDED_DISPLAY_PRESENT_RECT_LIMIT;
  constexpr std::size_t kFlushBufferMaxBytes = GEA_EMBEDDED_DISPLAY_FLUSH_BUFFER_MAX_BYTES;
  constexpr std::size_t kDirectPsramAlignmentBytes = GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGNMENT_BYTES;
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
  constexpr int kFlushScanlineWidth = platform_display::kNativeWidth;
  static_assert(platform_display::kWidth == platform_display::kNativeHeight,
                "software landscape width must match the native panel height");
  static_assert(platform_display::kHeight == platform_display::kNativeWidth,
                "software landscape height must match the native panel width");
#else
  constexpr int kFlushScanlineWidth = platform_display::kWidth;
#endif
  constexpr int kPanelDefaultMaxTransferBytes = kFlushScanlineWidth * kFlushChunkLimit * sizeof(std::uint16_t);
  constexpr int kDirectPsramMaxTransferBytes = GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_MAX_TRANSFER_BYTES;
  constexpr int kDirectPsramStagedPrefixRows = GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STAGED_PREFIX_ROWS;
  constexpr std::size_t kDirectPsramEdgeGuardBytes = GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_EDGE_GUARD_BYTES;

  // Elastic-RAM arbiter: the staging pipeline is the big elastic consumer of
  // internal RAM. When connectivity (WiFi/BLE) needs internal RAM, it calls
  // Display::reserveInternal(bytes), which lowers g_flushBudgetBytes; the flush
  // pipeline then re-sizes its staging buffers down to fit (and back up when the
  // reservation is released). g_flushBudgetDirty is applied on the frame task at
  // the flush entry, AFTER in-flight DMA has drained, so it never races a live
  // flush. kFlushBufferMinBytes is the floor the bring-up shrink may reach. It is
  // ONE minimum-chunk staging buffer (1-deep, kFlushChunkMin rows) — the smallest
  // pipeline that can still flush. A 2-deep floor (the old 13 KB) preserves the
  // rasterize/DMA overlap during bring-up, but on a RAM-tight board (maps on the
  // amoled-2.06: a full-screen canvas leaves the display only an 8-row 2-deep
  // pipeline to begin with) that floor EQUALS the live staging, so reserveInternal
  // frees nothing and WiFi's task-stack + RX buffers never fit. Dropping to 1-deep
  // for the brief bring-up window releases one ~6.5 KB DMA-capable buffer — enough
  // for the WiFi RX buffers — and is restored (grows back) on reserveInternal(0).
  // See DisplayBackend::lendInternal.
  constexpr int kLentFlushRows = 4;
  constexpr std::size_t kLentReserveBytes = 9 * 1024;
  constexpr std::size_t kFlushBufferMinBytes =
      static_cast<std::size_t>(kFlushScanlineWidth) * kFlushChunkMin * sizeof(std::uint16_t);
  // Partial-flush window edge pad. The CO5300 drops a single edge pixel on
  // partial windows, covered by 2px. The SH8601 (amoled-1.8) drops a wider edge
  // and leaves visible residue/trails behind moving content, so it needs a
  // larger pad — made per-board tunable here. Keep the value EVEN so it preserves
  // the even-x0/odd-x1 alignment that clampAndAlign establishes.
// Partial-flush edge pad. Some QSPI AMOLED controllers drop a few-pixel strip at a
// partial window's edge (source-driver settling), so we over-flush the window by a pad
// onto already-correct neighbours. The pad is PER-AXIS: the SH8601 drops only its
// COLUMN (x) edges — its row (y) edges are clean (proven by the canvas full-width band,
// which has y edges mid-screen and never smears). So pad x by the column-drop width and
// leave y at 0. Padding y is pure waste on these panels. EDGE_PAD_PX sets both axes;
// EDGE_PAD_X_PX / EDGE_PAD_Y_PX override per-axis.
#ifndef GEA_EMBEDDED_DISPLAY_STATIC_BACKDROP
#define GEA_EMBEDDED_DISPLAY_STATIC_BACKDROP 1
#endif
#ifndef GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_PX
#define GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_PX 2
#endif
#ifndef GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_X_PX
#define GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_X_PX GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_PX
#endif
#ifndef GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_Y_PX
#define GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_Y_PX GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_PX
#endif
  constexpr int kEdgePadXPx = GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_X_PX;
  constexpr int kEdgePadYPx = GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_Y_PX;

// Full-width-strip mode: widen every dirty rect to the full panel width. Correct but
// expensive (re-flushes every background column in a dirty row) — kept for reference;
// the X-only pad above achieves the same smear-free result at a fraction of the pixels.
#ifndef GEA_EMBEDDED_DISPLAY_FLUSH_FULL_WIDTH_STRIPS
#define GEA_EMBEDDED_DISPLAY_FLUSH_FULL_WIDTH_STRIPS 0
#endif

// Software landscape: send only the native COLUMNS a damage box actually covers,
// instead of every column of the native rows it touches.
//
// The framebuffer is stored native-major -- frameBuffer_[(nativeHeight - 1 -
// logicalX) * nativeWidth + logicalY] -- so logical X selects the native ROW and
// logical Y the native COLUMN. The rotated flush derives its row band from logical
// X and then ignores logical Y, writing whole native rows because that makes each
// chunk one contiguous memcpy and one contiguous DMA. flushRects widens logical Y
// to the full height to match, which is why one chain dot costs 78,720 pixels:
// 192 native rows x all 410 columns, for ~600 pixels of real change. On a board
// where the UI shares its cores with hard real-time audio and gets ~5% of them,
// that inflation is the difference between a frame that lands in tens of
// milliseconds and one that takes half a second.
//
// Off by default: AXS15231B loses horizontal pixel alignment on partial-width
// writes (see flushFramebufferRect), and this axis is exactly that write. A board
// whose panel tolerates a narrow column window opts in; the full-width case still
// takes the single-memcpy path below, so nothing changes for a full-screen flush.
#ifndef GEA_EMBEDDED_DISPLAY_LANDSCAPE_COLUMN_WINDOWS
#define GEA_EMBEDDED_DISPLAY_LANDSCAPE_COLUMN_WINDOWS 0
#endif
  std::size_t g_flushBudgetBytes = kFlushBufferMaxBytes;
  bool g_flushBudgetDirty = false;
  // Only the frame task can read live staging state. Radio workers and
  // USB control publish the latest request, including a zero-byte release.
  constexpr std::size_t kNoFlushRequest = static_cast<std::size_t>(-1);
  std::atomic<std::size_t> g_pendingFlushRequest{kNoFlushRequest};
#if GEA_EMBEDDED_DISPLAY_FLUSH_POOL_BYTES > 0
  // Pre-reserved flush pool (see memory_config.h). A static .bss array:
  // internal DRAM is DMA-capable on this chip and a static reservation is
  // immune to heap fragmentation by construction, so the exact configured
  // pipeline (e.g. 80 rows x 2-deep) always fits — no descent to a slow
  // small-chunk pipeline. Costs the bytes permanently; enable per board/app
  // profile via the CMake define only where the RAM is truly free (e.g. the
  // lean direct-canvas profile with radios off).
  alignas(64) std::uint16_t g_flushPool[GEA_EMBEDDED_DISPLAY_FLUSH_POOL_BYTES / sizeof(std::uint16_t)];
#endif
  static_assert(kDirectPsramAlignmentBytes > 0 &&
                    (kDirectPsramAlignmentBytes & (kDirectPsramAlignmentBytes - 1)) == 0,
                "direct PSRAM DMA alignment must be a power of two");
  static_assert(kDirectPsramMaxTransferBytes > 0,
                "direct PSRAM SPI transfer cap must be positive");
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_REQUIRE_LENGTH_ALIGNMENT
  static_assert((kDirectPsramMaxTransferBytes % static_cast<int>(kDirectPsramAlignmentBytes)) == 0,
                "direct PSRAM SPI transfer cap must preserve GDMA burst alignment");
#endif
  static_assert((kDirectPsramEdgeGuardBytes % kDirectPsramAlignmentBytes) == 0,
                "direct PSRAM edge guard must preserve GDMA burst alignment");
  static_assert(kDirectPsramStagedPrefixRows >= 0,
                "direct PSRAM staged prefix rows must be non-negative");
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH
  // Direct PSRAM transfer size is board-tuned. The default is conservative,
  // but boards can raise it to a row-aligned span while the SPI driver keeps
  // the internal GDMA descriptor splits aligned.
  constexpr int kPanelMaxTransferBytes =
      kPanelDefaultMaxTransferBytes > kDirectPsramMaxTransferBytes
          ? kDirectPsramMaxTransferBytes
          : kPanelDefaultMaxTransferBytes;
#else
  constexpr int kPanelMaxTransferBytes = kPanelDefaultMaxTransferBytes;
#endif

#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER && !GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_PADDED_STRIDE
  // Software-scroll mode does not move full-width vertical scrolls through
  // GDMA, so keep the framebuffer packed. That lets full-width display flushes
  // copy contiguous spans instead of row-by-row slices from a padded source.
  constexpr int kFramebufferStridePx = platform_display::kWidth;
  constexpr const char *kFramebufferStrideMode = "packed";
#else
  // kWidth is 410 px, so a packed RGB565 row is 820 bytes. Padding the
  // framebuffer stride to 416 px makes each row start 832 bytes after the
  // previous row, i.e. exactly 13 x 64 bytes. The extra 6 pixels per row stay
  // in RAM; panel transfers still send only the visible 410 pixels.
  constexpr int kFramebufferStridePx = 416;
  static_assert((kFramebufferStridePx * sizeof(std::uint16_t)) % 64 == 0,
                "framebuffer row stride must be 64-byte aligned for GDMA burst=64");
  constexpr const char *kFramebufferStrideMode = "64-byte row-start aligned";
#endif
  static_assert(kFramebufferStridePx >= platform_display::kWidth,
                "framebuffer row stride must accommodate the full panel width");

  // Inclusive-coordinate overlap test (also true for exactly-touching windows).
  inline bool flushWindowsOverlap(const present::Rect &a, const present::Rect &b)
  {
    return a.x0 <= b.x1 && b.x0 <= a.x1 && a.y0 <= b.y1 && b.y0 <= a.y1;
  }

  inline bool softwareLandscapeActive()
  {
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
    using Orientation = gea::framework::display::DisplayOrientation;
    return gea::framework::display::detail::DisplayOrientationState::orientation() ==
           Orientation::LandscapePrimary;
#elif GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
    return true;
#else
    return false;
#endif
  }

  inline int logicalDisplayWidth()
  {
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
    return gea::framework::display::detail::DisplayOrientationState::width();
#else
    return platform_display::kWidth;
#endif
  }

  inline int logicalDisplayHeight()
  {
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
    return gea::framework::display::detail::DisplayOrientationState::height();
#else
    return platform_display::kHeight;
#endif
  }

  inline int physicalFramebufferStridePixels()
  {
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
    return platform_display::kNativeWidth;
#else
    return kFramebufferStridePx;
#endif
  }

  present::Rect padPartialFlushWindowForCO5300(present::Rect rect)
  {
    const int width = logicalDisplayWidth();
    const int height = logicalDisplayHeight();
    rect.x0 = rect.x0 >= kEdgePadXPx ? rect.x0 - kEdgePadXPx : 0;
    rect.y0 = rect.y0 >= kEdgePadYPx ? rect.y0 - kEdgePadYPx : 0;
    rect.x1 = rect.x1 + kEdgePadXPx < width ? rect.x1 + kEdgePadXPx : width - 1;
    rect.y1 = rect.y1 + kEdgePadYPx < height ? rect.y1 + kEdgePadYPx : height - 1;
    return rect;
  }

  // Burst=64 panics in gdma_ll_tx_set_burst_size when async_memcpy is installed
  // after panel init (unexplained ESP-IDF v5.5.1 quirk on ESP32-S3). Keep the
  // value board-tunable: packed 410px rows need burst=4 to make every scroll
  // offset copy DMA-eligible, while padded double-buffer copies can use 32.
  constexpr std::size_t kAsyncMemcpyBurstBytes = GEA_EMBEDDED_DISPLAY_ASYNC_MEMCPY_BURST_BYTES;
  static_assert(kAsyncMemcpyBurstBytes > 0 &&
                    (kAsyncMemcpyBurstBytes & (kAsyncMemcpyBurstBytes - 1)) == 0,
                "async memcpy burst must be a power of two");

#if GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG && CONFIG_HEAP_TRACING_STANDALONE
  constexpr std::size_t kDisplayInitHeapTraceRecords = 1024;
  constexpr std::size_t kDisplayInitHeapTracePrintMinBytes = 512;
  constexpr std::uintptr_t kDisplayInitHeapTraceFocusBegin = 0x3fcc0000;
  constexpr std::uintptr_t kDisplayInitHeapTraceFocusEnd = 0x3fce0000;

  EXT_RAM_BSS_ATTR heap_trace_record_t displayInitHeapTraceRecords[kDisplayInitHeapTraceRecords];
  bool displayInitHeapTraceReady = false;

  void printDisplayInitHeapTracePcList(const char *prefix, const void *const *pcs)
  {
    for (int i = 0; i < CONFIG_HEAP_TRACING_STACK_DEPTH; ++i)
    {
      if (!pcs[i])
        break;
      esp_rom_printf(" %s%d=0x%08x",
                     prefix,
                     i,
                     static_cast<unsigned>(reinterpret_cast<std::uintptr_t>(pcs[i])));
    }
  }

  class DisplayInitHeapTraceScope
  {
  public:
    DisplayInitHeapTraceScope()
    {
      if (!displayInitHeapTraceReady)
      {
        const esp_err_t init = heap_trace_init_standalone(displayInitHeapTraceRecords, kDisplayInitHeapTraceRecords);
        displayInitHeapTraceReady = (init == ESP_OK);
        esp_rom_printf("[heap-trace] display_init init=%d records=%u\n",
                       static_cast<int>(init),
                       static_cast<unsigned>(kDisplayInitHeapTraceRecords));
      }
      if (!displayInitHeapTraceReady)
        return;
      const esp_err_t start = heap_trace_start(HEAP_TRACE_ALL);
      active_ = (start == ESP_OK);
      esp_rom_printf("[heap-trace] display_init start=%d\n", static_cast<int>(start));
    }

    ~DisplayInitHeapTraceScope()
    {
      if (!active_)
        return;
      const esp_err_t stop = heap_trace_stop();
      heap_trace_summary_t summary{};
      const esp_err_t summaryErr = heap_trace_summary(&summary);
      esp_rom_printf(
          "[heap-trace] display_init stop=%d summary=%d mode=%d allocs=%u frees=%u count=%u capacity=%u high=%u overflow=%u\n",
          static_cast<int>(stop),
          static_cast<int>(summaryErr),
          static_cast<int>(summary.mode),
          static_cast<unsigned>(summary.total_allocations),
          static_cast<unsigned>(summary.total_frees),
          static_cast<unsigned>(summary.count),
          static_cast<unsigned>(summary.capacity),
          static_cast<unsigned>(summary.high_water_mark),
          static_cast<unsigned>(summary.has_overflowed));

      std::uint32_t internalEvents = 0;
      std::uint32_t printedEvents = 0;
      const size_t count = heap_trace_get_count();
      for (size_t i = 0; i < count; ++i)
      {
        heap_trace_record_t record{};
        if (heap_trace_get(i, &record) != ESP_OK || !record.address)
          continue;
        if (!esp_ptr_internal(record.address))
          continue;
        internalEvents += 1;

        const auto address = reinterpret_cast<std::uintptr_t>(record.address);
        const bool inFocusRange = address >= kDisplayInitHeapTraceFocusBegin && address < kDisplayInitHeapTraceFocusEnd;
        if (record.size < kDisplayInitHeapTracePrintMinBytes && !inFocusRange)
          continue;

        printedEvents += 1;
        esp_rom_printf("[heap-event] scope=display_init ptr=0x%08x size=%u freed=%u",
                       static_cast<unsigned>(address),
                       static_cast<unsigned>(record.size),
                       record.freed ? 1U : 0U);
        printDisplayInitHeapTracePcList("pc", record.alloced_by);
        if (record.freed)
          printDisplayInitHeapTracePcList("free", record.freed_by);
        esp_rom_printf("\n");
      }
      esp_rom_printf("[heap-trace] display_init internal_events=%u printed=%u min_print=%u focus=0x%08x-0x%08x\n",
                     static_cast<unsigned>(internalEvents),
                     static_cast<unsigned>(printedEvents),
                     static_cast<unsigned>(kDisplayInitHeapTracePrintMinBytes),
                     static_cast<unsigned>(kDisplayInitHeapTraceFocusBegin),
                     static_cast<unsigned>(kDisplayInitHeapTraceFocusEnd));
    }

  private:
    bool active_ = false;
  };
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH
  constexpr const char *kFlushMode = "framebuffer-ramwrc";
#elif GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
#if GEA_EMBEDDED_DISPLAY_CO5300_RAMWRC_CONTINUE
  constexpr const char *kFlushMode = "stream-ramwrc";
#else
  constexpr const char *kFlushMode = "stream-data";
#endif
#else
  constexpr const char *kFlushMode = "draw-bitmap";
#endif

  class DisplayBackend
  {
  public:
    static DisplayBackend &instance()
    {
      // Reached on every draw call. Without hardware atomics a guarded static
      // takes an RTOS mutex per access, so later calls take this plain load.
      static std::atomic<DisplayBackend *> ready{nullptr};
      if (auto *backend = ready.load(std::memory_order_acquire)) return *backend;
      static DisplayBackend backend;
      ready.store(&backend, std::memory_order_release);
      return backend;
    }

    void flushStatsRead(int64_t *totalUs, int *callCount, int *pixelCount) const
    {
      const auto stats = flushPerfStatsRead();
      if (totalUs)
        *totalUs = stats.totalUs;
      if (callCount)
        *callCount = stats.callCount;
      if (pixelCount)
        *pixelCount = stats.pixelCount;
    }

    platform_display::DisplayFlushPerfStats flushPerfStatsRead() const
    {
#if GEA_UPLOAD_UNDERLAY
      if (uploadingUnderlay_.load(std::memory_order_acquire)) return {};
#endif
      return flushStats_;
    }

    void flushStatsReset()
    {
#if GEA_UPLOAD_UNDERLAY
      if (uploadingUnderlay_.load(std::memory_order_acquire)) return;
#endif
      flushStats_ = {};
    }

    // Cumulative, never reset by the per-frame flushStatsReset above. The
    // per-frame counters cannot answer "has the panel stopped being painted
    // yet", because a poller sampling between frames sees them zeroed. These
    // only ever increase, so a reader can watch them go quiet.
    void flushOdometerRead(std::uint32_t &calls, std::uint64_t &pixels) const
    {
      calls = flushOdometerCalls_.load(std::memory_order_relaxed);
      pixels = flushOdometerPixels_.load(std::memory_order_relaxed);
    }

#if GEA_EMBEDDED_COMPARISON_BENCHMARK
    bool diagnosticWaitForUploads()
    {
      return !flushSlots_ || waitForFlushCompleteSpin(4000);
    }
#endif

    // The last strip of a present may still be on its way to the panel when the
    // present returns, with the bus still held for it. Whatever needs the panel,
    // the strip buffers or the bus next waits for it here. `reservedSlots` counts
    // the strips the caller holds itself.
    bool endPresentTail(int reservedSlots = 0)
    {
#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
      if (!presentTail_.exchange(false, std::memory_order_acq_rel))
        return true;
      const bool drained = waitForFlushCompleteSpin(4000, reservedSlots);
      qspi_panel::qspiPanel().endColorStream();
      return drained;
#else
      (void)reservedSlots;
      return true;
#endif
    }

    const char *flushStageName() const
    {
      return stageName(flushStage_.load(std::memory_order_acquire));
    }

    int flushStageChunk() const
    {
      return flushStageChunk_.load(std::memory_order_acquire);
    }

    platform_display::DisplayFlushStageDetail flushStageDetail() const
    {
      return {
          flushStageX0_.load(std::memory_order_acquire),
          flushStageY0_.load(std::memory_order_acquire),
          flushStageX1_.load(std::memory_order_acquire),
          flushStageY1_.load(std::memory_order_acquire),
          flushStageChunk_.load(std::memory_order_acquire),
          flushStageRows_.load(std::memory_order_acquire),
          flushStagePixels_.load(std::memory_order_acquire),
      };
    }

    void resetClip() { (onWorkerCore() ? workerCanvas_ : canvas_).resetClip(); }
    void pushClip(int x, int y, int w, int h) { replayCanvas().pushClip(x, y, w, h); }
    void popClip() { replayCanvas().popClip(); }
    void clip(int *x0, int *y0, int *x1, int *y1) { replayCanvas().currentClip(x0, y0, x1, y1); }
    void setAlpha(std::uint8_t alpha) { (onWorkerCore() ? workerCanvas_ : canvas_).setGlobalAlpha(alpha); }
    std::uint8_t alpha() const { return onWorkerCore() ? workerCanvas_.globalAlpha() : canvas_.globalAlpha(); }

    // Coarse parallel replay: the renderer offloads the bottom row-band to a worker
    // pinned to the other CPU. The worker renders into its OWN canvas — the same
    // framebuffer pixels, but a private clip stack + dirty tracker — so the two cores
    // never race on clip/dirty state. Everything else (single-core, the panel flush,
    // console/fillRect helpers) keeps using the primary canvas_.
    bool onWorkerCore() const
    {
      // Snapshot replay binds the primary canvas to an offscreen allocation.
      // The control task is unpinned, so every draw and alpha access must keep
      // using that canvas even if the task migrates CPUs during the capture.
      // The snapshot scope then restores the same canvas to the framebuffer;
      // the worker canvas never retains a pointer to the freed snapshot.
      return !gea::embedded::ui::gSnapshotRasterActive &&
             renderCoreId_ >= 0 && xPortGetCoreID() != renderCoreId_;
    }
#if GEA_UPLOAD_UNDERLAY
    gea::framework::graphics::Canvas *stateCanvas() { return &canvas_; }

    // A synchronous update between swaps can leave any row stale. Restore
    // everything except rows the engine promises to repaint in full. The
    // panel and this repair both read the immutable front buffer.
    void prepareUnderlay(const platform_display::DisplayFlushRect *rects, int count)
    {
      if (!underlayStale_) return;
      const auto restore = [&](int first, int end) {
        if (first >= end) return;
        const auto offset = first * kFramebufferStridePx;
        std::memcpy(frameBuffer_ + offset, presentBuffer_ + offset,
                    (end - first) * kFramebufferStridePx * sizeof(std::uint16_t));
      };
      constexpr int height = platform_display::kHeight;
      if (count == 1 && rects[0].x0 == 0 && rects[0].x1 == platform_display::kWidth - 1 &&
          rects[0].y0 >= 0 && rects[0].y0 <= rects[0].y1 && rects[0].y1 < height) {
        restore(0, rects[0].y0);
        restore(rects[0].y1 + 1, height);
      } else {
        restore(0, height);
      }
      underlayStale_ = false;
    }
#endif
    gea::framework::graphics::Canvas &replayCanvas()
    {
#if GEA_UPLOAD_UNDERLAY
      if (underlayStale_ && onFrameTask()) prepareUnderlay(nullptr, 0);
#endif
      return onWorkerCore() ? workerCanvas_ : canvas_;
    }
    void setRenderCore(int core) { renderCoreId_ = core; }
    // After a parallel band-replay joins, fold the worker canvas's dirty rects into
    // the primary so the flush (which reads canvas_) transmits both bands. These are
    // the same rects the single-core path would have produced, so the flush's per-row
    // dirty pattern is unchanged.
    void absorbWorkerDirty()
    {
      // The flush is bounding-box based (canvas_.dirty()), so fold the worker band's
      // dirty bbox into the primary via the public markDirty — same union the
      // single-core path's bbox would have accumulated.
      int x0, y0, x1, y1;
      if (workerCanvas_.dirty(&x0, &y0, &x1, &y1))
        canvas_.markDirty(x0, y0, x1, y1);
      workerCanvas_.resetDirty();
    }

    int brightness() const
    {
      return brightness_;
    }

    // Opt-in tearing sync. Off by default so a board that wires TE doesn't pay the
    // VBlank wait (or change its frame cadence) unless an app asks for it. bubble-grid
    // and other smooth-pan canvas apps call Display.setVSync(true); apps that want the
    // free-running (fastest, may tear) cadence call Display.setVSync(false) — e.g.
    // bouncing-balls-jsx, which runs the frame loop back-to-back and is NOT capped at
    // the panel's ~60Hz TE rate. When enabled, present() aligns each flush's GRAM write
    // to the panel's VBlank edge. TE IS routed on the AMOLED boards (e.g. amoled-2.06:
    // board.te = GPIO_NUM_13; setupTeVsync creates teSync_), so on those the only gate
    // is this opt-in; `on` is ANDed with (teSync_ != nullptr) purely to no-op on boards
    // that leave board.te = GPIO_NUM_NC (e.g. amoled-1.8). The flush stays on the app
    // frame task: the CO5300 serializes all panel SPI, so offloading the DMA to a
    // background task wedges the bus (verified on-device) — vsync here trades tearing
    // for cadence, not a parallel pipeline.
    void setVSync(bool on)
    {
      vsyncEnabled_ = on && (teSync_ != nullptr);
      // An app that asks for the free-running cadence gets it outright: its
      // sync uploads are not phase-gated either (syncTeGate).
      syncTeGate_ = on;
      // Single-clock: when TE-sync is active, the frame loop runs back-to-back so the
      // present's VBlank wait (the panel TE) is the one frame clock; otherwise the
      // scheduler's own timer would race the TE (two ~60Hz clocks → unstable pan fps).
      gea::framework::services::FrameScheduler::setVsyncDriven(vsyncEnabled_);
      // The TE edge is only a clock while vsync is on. Left armed it is a
      // ~60 Hz interrupt whose handler preempts whatever else runs on this
      // core, for nothing.
      armTeInterrupt();
    }
    bool vsyncEnabled() const { return vsyncEnabled_; }

    // A program host starts every app from the default: no TE frame clock,
    // sync uploads tear-gated. Without this an app's setVSync(false) (Neon)
    // would turn the gate off for every app after it.
    void resetVSync()
    {
      vsyncEnabled_ = false;
      syncTeGate_ = true;
      gea::framework::services::FrameScheduler::setVsyncDriven(false);
      armTeInterrupt();
    }

    void armTeInterrupt()
    {
      if (!teSync_)
        return;
      const gpio_num_t te = gea::platform::board::display.te;
      if (vsyncEnabled_ || streamVsync_ || presentTe_ || syncTeGate_)
        gpio_intr_enable(te);
      else
        gpio_intr_disable(te);
    }

    // Stream vsync: tear-free streamed presents WITHOUT making TE the frame clock.
    // The streamed (raster-callback) flush writes GRAM slower than the panel scans
    // it out (~16.7 ms). With TE fired at scan row 0, a write of duration T started
    // at scan phase p (time since that edge) is never crossed by the scan iff
    // p <= 2*period - T: the first scan pass stays ahead of the writer (old frame),
    // the second finds every row already written (new frame). So the flush starts
    // at once when the phase allows it and otherwise waits for the next edge —
    // no 33/50 ms frame quantization unless the write itself needs it.
    void setStreamVSync(bool on)
    {
      streamVsync_ = on && (teSync_ != nullptr);
      if (teSync_)
      {
        const int tearLine = (streamVsync_ || presentTe_) ? 0 : platform_display::kHeight - 120;
        if (panel().setTearScanline(tearLine) != ESP_OK)
          ESP_LOGW(kTag, "stream vsync: set tear scanline %d failed", tearLine);
        else
          teLine_ = tearLine;
        ESP_LOGI(kTag, "stream vsync %s (tear scanline %d)", streamVsync_ ? "on" : "off", tearLine);
      }
      armTeInterrupt();
    }

    void streamVsyncGate()
    {
      const int64_t period = tePeriodUs_;
      const int64_t write = lastStreamWriteUs_ + kStreamVsyncMarginUs;
      const int64_t edge = lastTeUs_;
      const int64_t now = esp_timer_get_time();
      if (edge == 0)
        return;
      const int64_t phase = (now - edge) % period;
      if (write < 2 * period && phase <= 2 * period - write)
        return;
      const int64_t t0 = now;
      waitForVsync();
      streamVsyncWaitUs_ += esp_timer_get_time() - t0;
      streamVsyncWaits_++;
    }

#if GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
    // A crossing test per window misses a scan passing through the gap
    // between windows. Write every band behind the SAME pass of the scan,
    // before the next pass reads it. TE can trigger compute at any row.
    int64_t bandReadyUs(const present::Rect &r, int64_t period) const
    {
      const int64_t rows = r.y1 - r.y0;
      // Four QSPI lanes, RGB565. Even at peak wire speed the writer
      // cannot reach the last row sooner than this.
      const int64_t wire = rows * (r.x1 - r.x0 + 1) * 4000000LL / kQspiPclkHz;
      const int64_t first = (r.y0 + 1) * period / platform_display::kHeight;
      const int64_t last = (r.y1 + 1) * period / platform_display::kHeight - wire;
      return (first > last ? first : last) + 600;
    }

    int64_t bandScanStart(const present::Rect *win, int n, int64_t now, int64_t edge, int64_t period) const
    {
      if (!edge || period <= 0 || now - edge > 4 * period || n <= 0) return 0;
      const int64_t origin = edge - teLine_ * period / platform_display::kHeight;
      // Work backwards from next-pass deadlines, reserving bus setup
      // and the measured transfer time. Windows are ordered by row.
      int64_t latest = 2 * period;
      for (int i = n - 1; i >= 0; --i) {
        const auto &r = win[i];
        const int64_t rows = r.y1 - r.y0 + 1;
        const int64_t cost = rows * (r.x1 - r.x0 + 1) * syncPxNsQ8_ / 256000 + 450;
        const int64_t first = period + r.y0 * period / platform_display::kHeight - 900;
        const int64_t last = period + r.y1 * period / platform_display::kHeight - 900;
        latest = (latest < last ? latest : last) - cost;
        if (first < latest) latest = first;
      }
      // Choose the earliest pass still reachable, including a pass
      // already in progress when the first changed band is far down.
      // Bound the delay even if a stalled transaction inflated the rate.
      if (latest < 0) latest = 0;
      const int64_t delta = now - origin - latest;
      int64_t pass = origin + (delta / period + (delta % period > 0)) * period;
      if (lastBandScan_ > 0 && pass < lastBandScan_ + period / 2)
        pass += ((lastBandScan_ + period / 2 - pass + period - 1) / period) * period;
      return pass;
    }

    void waitBand(int64_t until)
    {
      const int64_t tick = static_cast<int64_t>(portTICK_PERIOD_MS) * 1000;
      const int64_t remaining = until - esp_timer_get_time();
      if (remaining > tick + 500)
        vTaskDelay(static_cast<TickType_t>((remaining - 500) / tick));
      const int64_t left = until - esp_timer_get_time();
      if (left > 0) esp_rom_delay_us(static_cast<uint32_t>(left));
    }

    void bandStats(char *out, int size) const
    {
      std::snprintf(out, size, "period_us=%lld batches=%u windows=%u late_start=%u late_end=%u gaps=%u",
                    static_cast<long long>(tePeriodUs_), bandBatches_.load(), bandWindows_.load(), bandLate_.load(), bandLateEnd_.load(), bandGaps_.load());
    }
    int64_t lastBandScan_ = 0;
    std::atomic<unsigned> bandBatches_{0}, bandWindows_{0}, bandLate_{0}, bandLateEnd_{0}, bandGaps_{0};
#endif

    // Sync-upload tear gate. A synchronous flush writes its windows into GRAM
    // while the panel scans GRAM out; a window shows a tear when the scan line
    // and the write cross inside it (half the window from each frame). From
    // the last TE edge (at scan row teLine_) and the measured write rate this
    // predicts the scan line over each window's write; when they would cross
    // the flush waits for the first start that is clear, else it starts at
    // once. Unlike setVSync(true) it never quantizes the frame to the TE.
    bool syncWriteCrosses(const present::Rect *win, int n, int64_t startUs, int64_t edge, int64_t period) const
    {
      const int64_t H = platform_display::kHeight;
      const int64_t pxNsQ8 = syncPxNsQ8_;
      int64_t t = startUs; // when window i starts, relative to the edge
      for (int i = 0; i < n; i++)
      {
        // Rows as the glass scans them: from the picture's last on a panel
        // uploaded bottom first.
        const int top = GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP ? platform_display::kHeight - 1 - win[i].y1 : win[i].y0;
        const int bottom = top + win[i].y1 - win[i].y0;
        const int64_t y0 = top - kSyncTeBandRows;
        const int64_t y1 = bottom + kSyncTeBandRows;
        const int64_t rows = win[i].y1 - win[i].y0 + 1;
        const int64_t px = rows * (win[i].x1 - win[i].x0 + 1);
        const int64_t write = ((px * pxNsQ8) >> 8) / 1000 + kSyncTeMarginUs;
        // Sample the write; a sign change of (scan - writer) while the scan is
        // inside the band, with no wrap between the samples, is a crossing.
        // Fold the timestamp once per window. On a 32-bit CPU, doing
        // four 64-bit divisions at every sample can consume the safe
        // interval being searched for. Preserve integer truncation exactly.
        int prevSign = 0;
        int64_t prevScan = -1;
        int64_t phase = (t - edge) % period;
        if (phase < 0) phase += period;
        const bool narrow = period <= UINT32_MAX / H && write > 0 && rows > 0 &&
                            write <= UINT32_MAX / rows;
        for (int64_t dt = 0; dt <= write; dt += kSyncTeStepUs)
        {
          const int64_t offset = narrow
              ? (uint32_t(phase) * uint32_t(H)) / uint32_t(period)
              : (phase * H) / period;
          const int64_t scan = teLine_ + offset >= H ? teLine_ + offset - H : teLine_ + offset;
          const int64_t writer = top + (narrow
              ? (uint32_t(rows) * uint32_t(dt)) / uint32_t(write)
              : (rows * dt) / (write > 0 ? write : 1));
          phase += kSyncTeStepUs;
          if (phase >= period) phase = period >= kSyncTeStepUs ? phase - period : phase % period;
          const bool inBand = scan >= y0 && scan <= y1;
          const int sign = scan >= writer ? 1 : -1;
          if (prevScan >= 0 && scan < prevScan)
            prevSign = 0; // the scan wrapped to row 0: a new pass, no crossing
          if (inBand && prevSign != 0 && sign != prevSign)
            return true;
          prevSign = inBand ? sign : 0;
          prevScan = scan;
        }
        t += write;
      }
      return false;
    }

    // After a gated upload: learn the write rate the gate predicts from (ns per
    // pixel, Q8, smoothed) and log the gate's cost now and then.
    void syncTeAccount(const present::Rect *win, int n, int64_t writeStartUs)
    {
      int64_t px = 0;
      for (int i = 0; i < n; i++)
        px += static_cast<int64_t>(win[i].y1 - win[i].y0 + 1) * (win[i].x1 - win[i].x0 + 1);
      if (px >= 4096)
      {
        const int64_t sample = ((esp_timer_get_time() - writeStartUs) * 1000 * 256) / px;
        syncPxNsQ8_ += (sample - syncPxNsQ8_) / 4;
      }
      if (++syncTeFrames_ >= 600)
      {
        ESP_LOGI(kTag, "sync tear gate: waits=%d/%d waitUs=%lld pxNs=%lld period=%lldus", syncTeWaits_, syncTeFrames_,
                 static_cast<long long>(syncTeWaitUs_), static_cast<long long>(syncPxNsQ8_ >> 8),
                 static_cast<long long>(tePeriodUs_));
        syncTeFrames_ = 0;
        syncTeWaits_ = 0;
        syncTeWaitUs_ = 0;
      }
    }

    void syncTeGate(const present::Rect *win, int n)
    {
      const int64_t edge = lastTeUs_;
      const int64_t period = tePeriodUs_;
      if (edge == 0 || period <= 0 || n <= 0)
        return;
      const int64_t now = esp_timer_get_time();
      if (now - edge > 4 * period)
        return; // TE stale (interrupt off or panel asleep): never stall on it
      if (!syncWriteCrosses(win, n, now, edge, period))
        return;
      // The first clear start within one period.
      int64_t wait = 0;
      for (int64_t d = kSyncTeStepUs; d < period; d += kSyncTeStepUs)
      {
        if (!syncWriteCrosses(win, n, now + d, edge, period))
        {
          wait = d;
          break;
        }
      }
      if (wait <= 0)
        return; // no clear start (a write longer than the scan): don't stall
      syncTeWaits_++;
      syncTeWaitUs_ += wait;
      const int64_t until = now + wait;
      const int64_t tickUs = static_cast<int64_t>(portTICK_PERIOD_MS) * 1000;
      const int64_t remaining = until - esp_timer_get_time();
      if (remaining > tickUs + 500)
        vTaskDelay(static_cast<TickType_t>((remaining - 500) / tickUs));
      const int64_t left = until - esp_timer_get_time();
      if (left > 0)
        esp_rom_delay_us(static_cast<uint32_t>(left));
    }

    // Damage-all: the next present treats the whole panel as changed and skips both
    // the dirtyRects compare and the persistent previous-frame copy (see present()).
    // Apps call Display.invalidate() once per frame while panning the whole screen.
    void invalidate() { invalidateRequested_ = true; }

#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
    void bindCanvasesForActiveOrientation()
    {
      if (!frameBuffer_)
        return;
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
      if (!softwareLandscapeActive())
      {
        const int width = logicalDisplayWidth();
        const int height = logicalDisplayHeight();
        const int stride = physicalFramebufferStridePixels();
        canvas_.bindPixels(frameBuffer_, width, height, stride);
        workerCanvas_.bindPixels(frameBuffer_, width, height, stride);
        return;
      }
#endif
      canvas_.bindPixelsRotatedLandscape(
          frameBuffer_, logicalDisplayWidth(), logicalDisplayHeight());
      workerCanvas_.bindPixelsRotatedLandscape(
          frameBuffer_, logicalDisplayWidth(), logicalDisplayHeight());
    }

    void applyOrientation(gea::framework::display::DisplayOrientation orientation)
    {
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
      if (orientation != gea::framework::display::DisplayOrientation::LandscapePrimary &&
          orientation != gea::framework::display::DisplayOrientation::PortraitPrimary)
        return;
#else
      if (orientation != gea::framework::display::DisplayOrientation::LandscapePrimary)
        return;
#endif
      if (panel().initialized() && !waitForFlushCompleteSpin())
      {
        ESP_LOGE(kTag, "orientation switch timed out waiting for LCD DMA");
        return;
      }
      previousPresentValid_ = false;
      lastPanelUpdateWasPresent_ = false;
      externalPresentDamageCount_ = 0;
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
      regionY_ = 0;
      regionH_ = 0;
      scrollOffsetY_ = 0;
#endif
      if (frameBuffer_)
      {
        bindCanvasesForActiveOrientation();
        std::memset(frameBuffer_, 0,
                    static_cast<std::size_t>(platform_display::kNativeWidth) *
                        platform_display::kNativeHeight * sizeof(std::uint16_t));
        canvas_.markDirty(0, 0, logicalDisplayWidth() - 1, logicalDisplayHeight() - 1);
      }
      ESP_LOGI(kTag,
               "Software orientation: %s logical=%dx%d native=%dx%d",
               gea::framework::display::detail::DisplayOrientationState::orientationString().c_str(),
               logicalDisplayWidth(),
               logicalDisplayHeight(),
               platform_display::kNativeWidth,
               platform_display::kNativeHeight);
    }
#endif

    // Kept as a no-harm API surface (declared in the platform Display facade); the
    // active vsync path waits inside present()'s flush. No-op unless enabled.
    void vsyncWaitForFrame()
    {
      if (vsyncEnabled_)
        waitForVsync();
    }

    void setBrightness(int brightnessPercent)
    {
      if (brightnessPercent < 0)
        brightnessPercent = 0;
      if (brightnessPercent > 100)
        brightnessPercent = 100;
      brightness_ = brightnessPercent;
      if (!panel().initialized())
        return;
#if GEA_EMBEDDED_DISPLAY_PANEL_POWER
      // Asleep the panel stays at 0; wake() restores the level kept here.
      if (!panelPowered_.load(std::memory_order_acquire))
        return;
#endif

      const esp_err_t err = panel().setBrightness(brightness_);
      if (err != ESP_OK)
      {
        ESP_LOGW(kTag, "Failed to set LCD brightness to %d%%: %s", brightness_, esp_err_to_name(err));
      }
    }

    // High-brightness mode. Separate from setBrightness(): brightness is a level
    // within the normal range, HBM switches the panel to a different, higher
    // ceiling. Kept as an explicit toggle rather than folded into a >100 percent
    // value so it can never be reached by accident from a settings slider.
    bool setHighBrightnessMode(bool enabled)
    {
      if (!panel().initialized())
        return false;
      const esp_err_t err = panel().setHighBrightnessMode(enabled);
      if (err != ESP_OK)
      {
        ESP_LOGW(kTag, "Failed to %s high-brightness mode: %s", enabled ? "enter" : "leave",
                 esp_err_to_name(err));
        return false;
      }
      highBrightnessMode_ = enabled;
      ESP_LOGI(kTag, "High-brightness mode %s", enabled ? "ON" : "OFF");
      return true;
    }
    bool highBrightnessMode() const { return highBrightnessMode_; }

#if GEA_EMBEDDED_DISPLAY_PANEL_POWER
    bool panelPowered() const { return panelPowered_.load(std::memory_order_acquire); }

    // Display.sleep()/wake(). Runs on the app frame task (the JS API is only
    // reachable from there), the same task that issues every flush, so a sleep
    // can never land between two chunks of a frame; the DMA tail of the last
    // flush is drained before the first command. Idempotent both ways.
    void setPanelPowered(bool on)
    {
      if (on == panelPowered_.load(std::memory_order_acquire))
        return;
      if (!panel().initialized())
      {
        // Before init there is no panel to command; init() brings it up lit.
        return;
      }
      if (!waitForFlushCompleteSpin())
        ESP_LOGW(kTag, "panel power: LCD DMA still busy, commanding anyway");
      if (on)
        wakePanel();
      else
        sleepPanel();
    }

    // The CPU_FREQ_MAX lock that keeps every awake frame at the default clock
    // once DFS is configured. Taken before esp_pm_configure, so no frame ever
    // runs at the floor.
    void setupPanelPowerManagement()
    {
#if CONFIG_PM_ENABLE
      if (pmCpuMaxLock_)
        return;
      if (esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "gea_panel", &pmCpuMaxLock_) != ESP_OK)
      {
        pmCpuMaxLock_ = nullptr;
        ESP_LOGW(kTag, "panel power: no PM lock, DFS left unconfigured");
        return;
      }
      esp_pm_lock_acquire(pmCpuMaxLock_);
      esp_pm_config_t config = {};
      config.max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
      config.min_freq_mhz = GEA_EMBEDDED_DISPLAY_SLEEP_CPU_MHZ;
      config.light_sleep_enable = false;
      const esp_err_t err = esp_pm_configure(&config);
      ESP_LOGI(kTag, "panel power: DFS %d..%d MHz (held at max while the panel is awake): %s",
               config.min_freq_mhz, config.max_freq_mhz, esp_err_to_name(err));
#endif
    }

  private:
    static void waitUntilUs(int64_t deadlineUs)
    {
      const int64_t nowUs = esp_timer_get_time();
      if (nowUs < deadlineUs)
        vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>((deadlineUs - nowUs + 999) / 1000)));
    }

    static constexpr int64_t kSleepSettleUs = static_cast<int64_t>(GEA_EMBEDDED_DISPLAY_SLEEP_SETTLE_MS) * 1000;

    void sleepPanel()
    {
      const int64_t startUs = esp_timer_get_time();
      // A wake still waiting for Display On: the panel is out of sleep but dark.
      // Sleep In must still wait out the Sleep Out settle.
      const bool wasPending = displayOnPending_;
      displayOnPending_ = false;
      if (wasPending)
        waitUntilUs(sleepOutAtUs_ + kSleepSettleUs);
      // Dark first, so nothing the panel does on the way down is visible.
      esp_err_t err = ESP_OK;
      if (!wasPending)
      {
        err = panel().setBrightness(0);
        if (err == ESP_OK)
          err = panel().setDisplayOn(false);
        vTaskDelay(pdMS_TO_TICKS(GEA_EMBEDDED_DISPLAY_OFF_SETTLE_MS));
      }
      if (err == ESP_OK)
        err = panel().setSleep(true);
      if (err != ESP_OK)
        ESP_LOGW(kTag, "panel sleep command failed: %s", esp_err_to_name(err));
      sleepInAtUs_ = esp_timer_get_time();
      panelWriteSkipped_ = false;
      panelPowered_.store(false, std::memory_order_release);
      displayOn_ = false;

      // The TE line stops with the scan. Hand the frame clock back to the
      // scheduler's timer and slow it: nothing reaches the glass, so the frame
      // loop only has to keep the app's timers and input moving.
      if (vsyncEnabled_)
        gea::framework::services::FrameScheduler::setVsyncDriven(false);
      if (teSync_)
        gpio_intr_disable(gea::platform::board::display.te);
      if (!wasPending)
        awakeFrameIntervalMs_ = gea::framework::services::FrameScheduler::frameIntervalMs();
      if (awakeFrameIntervalMs_ < GEA_EMBEDDED_DISPLAY_SLEEP_FRAME_INTERVAL_MS)
        gea::framework::services::FrameScheduler::setFrameIntervalMs(GEA_EMBEDDED_DISPLAY_SLEEP_FRAME_INTERVAL_MS);
#if CONFIG_PM_ENABLE
      if (pmCpuMaxLock_)
        esp_pm_lock_release(pmCpuMaxLock_);
#endif
      ESP_LOGI(kTag, "panel asleep in %lld us (frame interval %d -> %d ms)",
               static_cast<long long>(sleepInAtUs_ - startUs), awakeFrameIntervalMs_,
               gea::framework::services::FrameScheduler::frameIntervalMs());
    }

    // Wake in two halves. Here: Sleep Out, and the frame skipped while asleep
    // back into GRAM. The panel stays dark through the Sleep Out settle; the
    // frame that called wake() renders its new state meanwhile, and the
    // trailing flush that ends it (flush() -> finishPendingWake) turns the
    // panel on once the settle is over -- so what lights up is the fresh
    // frame, never the stale one, and the frame task is not parked for the
    // whole settle inside the app's handler.
    void wakePanel()
    {
      wakeStartUs_ = esp_timer_get_time();
#if CONFIG_PM_ENABLE
      if (pmCpuMaxLock_)
        esp_pm_lock_acquire(pmCpuMaxLock_);
#endif
      // Restore the awake cadence unless the app chose another one meanwhile.
      if (gea::framework::services::FrameScheduler::frameIntervalMs() == GEA_EMBEDDED_DISPLAY_SLEEP_FRAME_INTERVAL_MS &&
          awakeFrameIntervalMs_ > 0 && awakeFrameIntervalMs_ < GEA_EMBEDDED_DISPLAY_SLEEP_FRAME_INTERVAL_MS)
        gea::framework::services::FrameScheduler::setFrameIntervalMs(awakeFrameIntervalMs_);

      waitUntilUs(sleepInAtUs_ + kSleepSettleUs);
      const esp_err_t err = panel().setSleep(false);
      if (err != ESP_OK)
        ESP_LOGW(kTag, "panel sleep-out failed: %s", esp_err_to_name(err));
      sleepOutAtUs_ = esp_timer_get_time();
      panelPowered_.store(true, std::memory_order_release);

      // GRAM survived Sleep In, so with nothing skipped it already holds the
      // current frame. Otherwise put the whole frame back while the panel
      // powers up (GRAM takes writes during the settle).
      wakeRepainted_ = panelWriteSkipped_;
      panelWriteSkipped_ = false;
      if (wakeRepainted_)
        repaintAfterSleep();
      wakeRepaintUs_ = esp_timer_get_time() - sleepOutAtUs_;
      displayOnPending_ = true;
    }

    void finishPendingWake()
    {
      displayOnPending_ = false;
      waitUntilUs(sleepOutAtUs_ + kSleepSettleUs);
      esp_err_t err = panel().setDisplayOn(true);
      if (err == ESP_OK)
        err = panel().setBrightness(brightness_);
      if (err != ESP_OK)
        ESP_LOGW(kTag, "panel display-on failed: %s", esp_err_to_name(err));
      displayOn_ = true;
      if (vsyncEnabled_)
        gea::framework::services::FrameScheduler::setVsyncDriven(true);
      armTeInterrupt();
      const int64_t nowUs = esp_timer_get_time();
      ESP_LOGI(kTag, "panel awake: wake()->display-on %lld us (sleep-out->on %lld us, repaint %s %lld us, frame interval %d ms)",
               static_cast<long long>(nowUs - wakeStartUs_), static_cast<long long>(nowUs - sleepOutAtUs_),
               wakeRepainted_ ? "full" : "none", static_cast<long long>(wakeRepaintUs_),
               gea::framework::services::FrameScheduler::frameIntervalMs());
    }

    // Puts back on the glass every frame skipped while asleep. A framebuffer
    // app's whole frame is in the framebuffer; a present-path (canvas command)
    // app's is not, so its next present goes out whole instead.
    void repaintAfterSleep()
    {
      previousPresentValid_ = false;
      invalidateRequested_ = true;
      if (lastPanelUpdateWasPresent_ || !frameBuffer_)
        return;
      canvas_.markDirty(0, 0, logicalDisplayWidth() - 1, logicalDisplayHeight() - 1);
      flushFramebuffer();
    }

  public:
#endif

    void setFlushConfig(int chunkRows, int queueDepth)
    {
      requestedFlushChunkRows_ = normalizeFlushChunkRows(chunkRows);
      requestedFlushQueueDepth_ = normalizeFlushQueueDepth(queueDepth);
      const esp_err_t err = configureFlushPipeline(requestedFlushChunkRows_, requestedFlushQueueDepth_);
      if (err != ESP_OK)
      {
        ESP_LOGE(kTag, "Failed to configure LCD flush pipeline: %s", esp_err_to_name(err));
      }
    }

    int flushChunkRows() const { return flushChunkRows_; }
    int flushQueueDepth() const { return flushQueueDepth_; }

    // Render-scale flag (1 = native, 2 = half-res + 2x upscale in presentRegion).
    // Per-present, not a compile switch: the present path is shared with full-res
    // apps, so a global flag would upscale their correct output. An app opts in by
    // rendering into a half-panel viewport and calling setPresentScale(2).
    // Half-scale presenting rasters into a half-size scratch, allocated the
    // first time a program asks for it: as a function static it sat in internal
    // RAM in every firmware that links this path, Home included, which never
    // presents at half scale. Without the scratch it stays at full scale.
    void setPresentScale(int scale)
    {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      if (scale != presentScale_) waitPresentIdleUnlessPresenter();
#endif
      if (scale >= 2 && !halfScratch_)
      {
        halfScratch_ = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(16, kHalfScratchBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (!halfScratch_) halfScratch_ = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(16, kHalfScratchBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
      }
      presentScale_ = scale >= 2 && halfScratch_ ? 2 : 1;
    }
    int presentScale() const { return presentScale_; }

    // Elastic-RAM arbiter entry point (callable from any task — e.g. the WiFi/BLE
    // bring-up worker). Reserve `bytes` of internal RAM by shrinking the staging
    // budget; the shrink is applied on the frame task at the next flush entry.
    // reserveInternal(0) releases the reservation (staging grows back).
    void reserveInternal(std::size_t bytes)
    {
      g_pendingFlushRequest.store(bytes);
      if (onFrameTask()) consumeFlushRequest();
    }

    void consumeFlushRequest()
    {
      const auto bytes = g_pendingFlushRequest.exchange(kNoFlushRequest);
      if (bytes == kNoFlushRequest) return;
      // Reserve against the RAM the staging actually holds, not the compile-time
      // cap: an app-configured pipeline (weather's 36-row/2-deep = 59 KB) sits far
      // below kFlushBufferMaxBytes, so a budget of (max - bytes) can be ABOVE the
      // live allocation and the "shrink" frees zero bytes — esp_wifi_init then
      // NO_MEMs with the reserve nominally applied.
      //
      // live == 0 means the staging pipeline is NOT YET allocated. The WiFi
      // bring-up worker can call this BEFORE the app's first flush allocates the
      // pipeline (maps: reserveInternal fires ~2 ms before the first staging
      // config). With live unknown the old code fell back to the 136 KB cap, so
      // (cap - bytes) = 80 KB landed far ABOVE the real ≤13 KB staging and froze
      // NOTHING — the staging then allocated full-size and esp_wifi_init NO_MEM'd
      // (the maps "still no tiles" path). When the size is unknown, drive the
      // budget straight to the floor: the not-yet-allocated pipeline then carves
      // at the floor (1-deep), and an already-allocated one shrinks to it. A
      // connectivity reservation only ever wants the staging at its floor for the
      // brief bring-up window; reserveInternal(0) releases it and the pipeline
      // grows back.
      const std::size_t live = static_cast<std::size_t>(flushBufferBytes());
      const std::size_t base = (live > 0 && live < kFlushBufferMaxBytes) ? live : kFlushBufferMaxBytes;
      const std::size_t budget = (bytes == 0)
                                     ? unreservedFlushBudget()
                                     : (live == 0 || bytes + kFlushBufferMinBytes >= base)
                                           ? kFlushBufferMinBytes
                                           : (base - bytes);
      if (budget != g_flushBudgetBytes)
      {
        g_flushBudgetBytes = budget;
        g_flushBudgetDirty = true;
      }
    }

    // What the staging may use while connectivity reserves nothing.
    std::size_t unreservedFlushBudget() const { return lentFlushBudget_ ? lentFlushBudget_ : kFlushBufferMaxBytes; }

    // Lends a program on-chip RAM for as long as it keeps it, a few blocks at
    // most. A frame that is slow to paint has no use for staging that holds
    // several milliseconds of transfer, so what the heap cannot spare comes out
    // of that; the panel is left with two short slots. Null when even they
    // would not fit.
    void *lendInternal(std::size_t bytes)
    {
      return onFrameTask() ? lendHere(bytes) : loans_.ask(bytes, std::chrono::seconds(1));
    }

    void takeBackInternal(void *block)
    {
      if (onFrameTask())
        takeBackHere(block);
      else
        loans_.giveBack(block);
    }

    // Before the first frame there is nobody to ask.
    bool onFrameTask() const { return !frameTask_ || frameTask_ == xTaskGetCurrentTaskHandle(); }

    void serveLoans()
    {
      loans_.serve([this](std::size_t bytes) { return lendHere(bytes); }, [this](void *block) { takeBackHere(block); });
    }

    void *lendHere(std::size_t bytes)
    {
      constexpr std::uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT;
      void **const slot = std::find(lent_, lent_ + kMaxLent, nullptr);
      if (bytes == 0 || slot == lent_ + kMaxLent)
        return nullptr;
      void *block = nullptr;
      // The render worker's stack is idle while an app paints by itself. If it
      // is needed after all, it comes back in external RAM.
      gea_render_parallel_release();
      const std::size_t spare = heap_caps_get_free_size(caps);
      const std::size_t staging = static_cast<std::size_t>(flushBufferBytes());
      // What the drivers can still allocate afterwards; no less than before if
      // they had less.
      const std::size_t kept = spare < kLentReserveBytes ? spare : kLentReserveBytes;
      const std::size_t least = static_cast<std::size_t>(kFlushScanlineWidth) * kLentFlushRows * sizeof(std::uint16_t) * 2;
      const bool fits = spare + staging >= bytes + kept + least;
      if (fits && spare >= bytes + kept)
        block = heap_caps_aligned_alloc(16, bytes, caps);
      // Before the first frame this may be any task.
      if (fits && !block && frameTask_ && !flushBuffersFromPool_ && waitForFlushIdle())
      {
        const std::size_t before = g_flushBudgetBytes;
        const std::size_t beforeLent = lentFlushBudget_;
        teardownFlushPipeline();
        block = heap_caps_aligned_alloc(16, bytes, caps);
        if (block)
          g_flushBudgetBytes = lentFlushBudget_ = spare + staging - bytes - kept;
        if (configureFlushPipeline(requestedFlushChunkRows_, requestedFlushQueueDepth_) != ESP_OK && block)
        {
          heap_caps_free(block);
          block = nullptr;
          lentFlushBudget_ = beforeLent;
          g_flushBudgetBytes = before;
          configureFlushPipeline(requestedFlushChunkRows_, requestedFlushQueueDepth_);
        }
      }
      *slot = block;
      // Who asks for this has more work than the chip's own memory can feed.
      if (block)
        gea::platform::esp32::services::keepHotCode();
      ESP_LOGI(kTag, "%s %u bytes of on-chip RAM: %u free, %u staged before; %u free, %u staged now", block ? "Lent" : "Kept",
               static_cast<unsigned>(bytes), static_cast<unsigned>(spare), static_cast<unsigned>(staging),
               static_cast<unsigned>(heap_caps_get_free_size(caps)), static_cast<unsigned>(flushBufferBytes()));
      return block;
    }

    void takeBackHere(void *block)
    {
      void **const slot = std::find(lent_, lent_ + kMaxLent, block);
      if (!block || slot == lent_ + kMaxLent)
        return;
      heap_caps_free(block);
      *slot = nullptr;
      if (std::any_of(lent_, lent_ + kMaxLent, [](const void *other) { return other != nullptr; }))
        return;
      gea::platform::esp32::services::dropHotCode();
      if (!lentFlushBudget_)
        return;
      if (frameTask_)
        gea_render_parallel_release();
      // The staging grows back with the next frame, unless connectivity has
      // reserved more of it in the meantime.
      if (g_flushBudgetBytes == lentFlushBudget_)
      {
        g_flushBudgetBytes = kFlushBufferMaxBytes;
        g_flushBudgetDirty = true;
      }
      lentFlushBudget_ = 0;
    }

    void noteFrameTask() { frameTask_ = xTaskGetCurrentTaskHandle(); }

    // Apply a pending reserveInternal() staging resize. MUST run on the frame task
    // (configureFlushPipeline tears down/reallocates staging and waits for DMA
    // idle internally). Called once per frame so the shrink lands even when the
    // app isn't flushing: a static screen never reaches flushFramebufferRectFrom's
    // budget check (it early-returns on an empty region), so without this a WiFi/BLE
    // bring-up reserve would never free its internal RAM -> esp_wifi_init NO_MEM.
    void applyReservation()
    {
      if (!onFrameTask()) return;
      consumeFlushRequest();
      if (!g_flushBudgetDirty)
        return;
      g_flushBudgetDirty = false;
      configuredRequestFlushChunkRows_ = 0;
      configuredRequestFlushQueueDepth_ = 0;
      configureFlushPipeline(requestedFlushChunkRows_, requestedFlushQueueDepth_);
    }
    int flushBufferBytes() const
    {
      if (!flushBuffers_[0] || flushQueueDepth_ <= 0 || flushBufferCapacity_ <= 0)
        return 0;
      return flushBufferCapacity_ * flushQueueDepth_ * static_cast<int>(sizeof(std::uint16_t));
    }

    enum class DirectFlushResult : std::uint8_t
    {
      Done,
      Fallback,
      Failed,
    };

    bool flushFramebufferRect(int x0, int y0, int x1, int y1, bool allowPerChunkDrain = true,
                              platform_display::DisplayStreamRasterFn raster = nullptr, void *rasterUser = nullptr)
    {
      // waitAtEnd=false leaves tail DMA chunks in flight when flush() returns.
      // The next call's pre-wait inside flushFramebufferRectFrom drains them
      // before issuing setWindow, so the rAF callback of the next frame runs
      // in parallel with the prior frame's SPI drain. Net: ~6ms saved on
      // full-screen scrolling frames in single-buffer software-scroll mode.
      // Display::present() has its own entry-time drain (below) so a flush
      // tail can't collide with a subsequent canvas-direct present batch.
      return flushFramebufferRectFrom(frameBuffer_, x0, y0, x1, y1, /*waitAtEnd=*/false, /*allowDirect=*/true, allowPerChunkDrain, raster, rasterUser);
    }

#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
    // The AXS15231B glass is physically 180x640 and has no reliable hardware
    // XY-swap mode. Canvas writes logical landscape pixels directly into native
    // physical row order, so flush only copies contiguous panel scanlines. Every
    // transfer spans all 180 native columns: partial-width GRAM writes are the
    // exact pattern that produced horizontal corruption on the connected board.
    bool flushFramebufferRectRotatedLandscapePrimary(const std::uint16_t *source,
                                                      int x0,
                                                      int y0,
                                                      int x1,
                                                      int y1,
                                                      bool waitAtEnd,
                                                      platform_display::DisplayStreamRasterFn raster)
    {
      if (raster)
      {
        ESP_LOGE(kTag, "Fused replay cannot feed rotated landscape scanout");
        return false;
      }

      const present::Rect logical = present::clampAndAlign(
          {x0, y0, x1, y1}, logicalDisplayWidth(), logicalDisplayHeight());
      if (!present::valid(logical))
        return true;

      forgetPresentedPainter();
      lastPanelUpdateWasPresent_ = false;
      setFlushStage(FlushStage::WaitComplete, 0);
      const int64_t entryWaitStartUs = esp_timer_get_time();
      if (!waitForFlushCompleteSpin())
      {
        setFlushStage(FlushStage::Idle, 0);
        return false;
      }
      {
        const int64_t waitUs = esp_timer_get_time() - entryWaitStartUs;
        flushStats_.completeWaitUs += waitUs;
        flushStats_.entryWaitUs += waitUs;
      }
      applyReservation();

      constexpr int nativeWidth = platform_display::kNativeWidth;
      constexpr int nativeHeight = platform_display::kNativeHeight;
      const int physicalY0 = nativeHeight - 1 - logical.x1;
      const int physicalY1 = nativeHeight - 1 - logical.x0;
#if GEA_EMBEDDED_DISPLAY_LANDSCAPE_COLUMN_WINDOWS
      const int colStart = logical.y0;
      const int colEnd = logical.y1;
#else
      const int colStart = 0;
      const int colEnd = nativeWidth - 1;
#endif
      const int colCount = colEnd - colStart + 1;

#if !GEA_EMBEDDED_RM690B0_PANEL
      // Program one full-scanline window for the entire native row band. Color
      // chunks continue with RAMWRC, avoiding repeated CASET/RASET while keeping
      // every command strictly serialized with the preceding DMA.
      setFlushStage(FlushStage::SetWindow, physicalY0);
      const int64_t setWindowStartUs = esp_timer_get_time();
      const esp_err_t windowErr =
          panel().setWindow(colStart, physicalY0, colEnd, physicalY1);
      flushStats_.setWindowUs += esp_timer_get_time() - setWindowStartUs;
      if (windowErr != ESP_OK)
      {
        ESP_LOGE(kTag, "LCD rotated window setup failed: %s", esp_err_to_name(windowErr));
        setFlushStage(FlushStage::Idle, 0);
        return false;
      }

#endif

      // Rows per chunk come from what the staging slot HOLDS, not from a row count
      // fixed for full-width transfers. A narrowed window makes each row colCount
      // pixels instead of nativeWidth, so the same buffer takes proportionally more
      // rows -- and rows per chunk is what sets the chunk COUNT, which is what the
      // per-chunk cost multiplies. Measured on a dot toggle under load: narrowing
      // the columns alone cut the pixels 14x (78,720 -> 5,568) but left 25 chunks
      // and moved inflush only 272ms -> 220ms, because setwin+tx are per chunk, not
      // per pixel. For a full-width window this expression is exactly
      // flushChunkRows_ (capacity == kFlushScanlineWidth * flushChunkRows_), so the
      // full-screen path is bit-for-bit unchanged.
      const int rotatedChunkRows = [&] {
        if (colCount <= 0)
          return flushChunkRows_;
        const int fits = flushBufferCapacity_ / colCount;
        // Narrow windows can fit an odd number of native rows. Keep every
        // independently addressed RM69080 chunk aligned, including the tail.
        return fits < kFlushChunkMin ? kFlushChunkMin : fits - fits % kFlushChunkMin;
      }();

      auto rowsAt = [&](int row)
      {
        int rows = rotatedChunkRows;
        if (row + rows > physicalY1 + 1)
          rows = physicalY1 - row + 1;
        return rows;
      };

      auto nextBufferAndCopy = [&](int row, int rows) -> std::uint16_t *
      {
        const int pixelCount = colCount * rows;
        if (pixelCount > flushBufferCapacity_)
        {
          ESP_LOGE(kTag, "LCD rotated chunk too large: %d > %d", pixelCount, flushBufferCapacity_);
          return nullptr;
        }
        std::uint16_t *buffer = flushBuffers_[flushBufferIndex_];
        flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
        setFlushStage(FlushStage::Copy, row);
        const int64_t copyStartUs = esp_timer_get_time();
        // A full-column chunk is one contiguous run of native rows, so it stays a
        // single memcpy. A narrowed one is `rows` runs of colCount, packed tight
        // for the panel's auto-increment inside the programmed window.
        if (colCount == nativeWidth)
        {
#if GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
          std::memcpy(buffer,
                      &source[static_cast<std::size_t>(row) * nativeWidth],
                      static_cast<std::size_t>(pixelCount) * sizeof(std::uint16_t));
#else
          const std::uint16_t *sourcePixels =
              &source[static_cast<std::size_t>(row) * nativeWidth];
          for (int i = 0; i < pixelCount; ++i)
            buffer[i] = pixel::byteSwap16(sourcePixels[i]);
#endif
        }
        else
        {
          for (int r = 0; r < rows; ++r)
          {
            const std::uint16_t *sourceRow =
                &source[static_cast<std::size_t>(row + r) * nativeWidth + colStart];
            std::uint16_t *destRow = buffer + static_cast<std::size_t>(r) * colCount;
#if GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
            std::memcpy(destRow, sourceRow, static_cast<std::size_t>(colCount) * sizeof(std::uint16_t));
#else
            for (int i = 0; i < colCount; ++i)
              destRow[i] = pixel::byteSwap16(sourceRow[i]);
#endif
          }
        }
        flushStats_.copyUs += esp_timer_get_time() - copyStartUs;
        return buffer;
      };

      std::uint16_t *prefetchedBuffer = nullptr;
      int prefetchedRow = -1;
      int prefetchedRows = 0;
#if !GEA_EMBEDDED_RM690B0_PANEL
      bool firstChunk = true;
#endif
      for (int physicalRow = physicalY0; physicalRow <= physicalY1;)
      {
        const int rows = rowsAt(physicalRow);
        const int pixelCount = colCount * rows;
        setFlushDetail(colStart, physicalRow, colEnd, physicalRow + rows - 1, rows, pixelCount);

        std::uint16_t *buffer = nullptr;
        if (prefetchedBuffer && prefetchedRow == physicalRow && prefetchedRows == rows)
        {
          buffer = prefetchedBuffer;
          prefetchedBuffer = nullptr;
          prefetchedRow = -1;
          prefetchedRows = 0;
        }
        else
        {
          const int64_t slotWaitStartUs = esp_timer_get_time();
          setFlushStage(FlushStage::WaitSlot, physicalRow);
          bool gotSlot = xSemaphoreTake(flushSlots_, 0) == pdTRUE;
          while (!gotSlot && esp_timer_get_time() - slotWaitStartUs < 4000)
          {
            if (uxSemaphoreGetCount(flushSlots_) > 0)
              gotSlot = xSemaphoreTake(flushSlots_, 0) == pdTRUE;
          }
          if (!gotSlot && xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
          {
            ESP_LOGE(kTag, "LCD rotated draw timed out waiting for slot");
            setFlushStage(FlushStage::Idle, 0);
            return false;
          }
          flushStats_.slotWaitUs += esp_timer_get_time() - slotWaitStartUs;
          buffer = nextBufferAndCopy(physicalRow, rows);
          if (!buffer)
          {
            xSemaphoreGive(flushSlots_);
            setFlushStage(FlushStage::Idle, 0);
            return false;
          }
        }

        setFlushStage(FlushStage::Tx, physicalRow);
        const int64_t txStartUs = esp_timer_get_time();
#if GEA_EMBEDDED_RM690B0_PANEL
        // This panel needs a fresh window per chunk. drawBitmap also applies
        // the panel's column gap, which raw setWindow/txColor bypasses.
        const esp_err_t err = panel().drawBitmap(
            colStart, physicalRow, colEnd + 1, physicalRow + rows, buffer);
#else
        const esp_err_t err = panel().txColor(
            firstChunk ? LCD_CMD_RAMWR : LCD_CMD_RAMWRC,
            buffer,
            static_cast<std::size_t>(pixelCount) * sizeof(std::uint16_t));
#endif
        flushStats_.txUs += esp_timer_get_time() - txStartUs;
        flushStats_.chunkCount++;
        if (err != ESP_OK)
        {
          ESP_LOGE(kTag, "LCD rotated draw failed: %s", esp_err_to_name(err));
          xSemaphoreGive(flushSlots_);
          setFlushStage(FlushStage::Idle, 0);
          return false;
        }
#if !GEA_EMBEDDED_RM690B0_PANEL
        firstChunk = false;
#endif

        // While this chunk streams from internal DMA RAM, pull the next native
        // rows out of PSRAM into the other staging slot. We still wait before
        // issuing the next RAMWRC, so panel commands remain fully serialized.
        const int nextRow = physicalRow + rows;
        if (nextRow <= physicalY1 && flushQueueDepth_ > 1 &&
            xSemaphoreTake(flushSlots_, 0) == pdTRUE)
        {
          const int nextRows = rowsAt(nextRow);
          prefetchedBuffer = nextBufferAndCopy(nextRow, nextRows);
          if (prefetchedBuffer)
          {
            prefetchedRow = nextRow;
            prefetchedRows = nextRows;
          }
          else
          {
            xSemaphoreGive(flushSlots_);
          }
        }

        // The staging buffer is internal DMA RAM, independent of the native
        // PSRAM framebuffer. Let the final color DMA drain underneath the next
        // frame's JS/layout/raster work; the next flush entry waits before it
        // sends any panel command or reuses this slot.
        if (nextRow > physicalY1 && !waitAtEnd)
        {
          // This free-running animation otherwise keeps the high-priority frame
          // task continuously ready and starves IDLE0's watchdog feed. One 1 ms
          // tick runs while the tail DMA is on the wire, so it costs almost no
          // wall time and keeps the scheduler healthy.
          vTaskDelay(1);
          physicalRow = nextRow;
          continue;
        }

        setFlushStage(FlushStage::WaitComplete, physicalRow);
        const int64_t chunkWaitStartUs = esp_timer_get_time();
        bool chunkComplete = false;
        if (prefetchedBuffer)
        {
          // One slot is intentionally held by the prefetched chunk, so the
          // normal all-slots-free drain can never succeed here. Wait for the
          // current DMA's slot, then put it straight back for the next prefetch.
          while (!chunkComplete && esp_timer_get_time() - chunkWaitStartUs < 4000)
            chunkComplete = uxSemaphoreGetCount(flushSlots_) > 0;
          if (!chunkComplete && xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) == pdTRUE)
          {
            xSemaphoreGive(flushSlots_);
            chunkComplete = true;
          }
        }
        else
        {
          chunkComplete = waitForFlushCompleteSpin();
        }
        if (!chunkComplete)
        {
          if (prefetchedBuffer)
          {
            xSemaphoreGive(flushSlots_);
            prefetchedBuffer = nullptr;
          }
          setFlushStage(FlushStage::Idle, 0);
          return false;
        }
        const int64_t waitUs = esp_timer_get_time() - chunkWaitStartUs;
        flushStats_.completeWaitUs += waitUs;
        flushStats_.chunkWaitUs += waitUs;
        physicalRow = nextRow;
      }

      flushStats_.pixelCount += colCount * (physicalY1 - physicalY0 + 1);
      flushOdometerPixels_.fetch_add(static_cast<std::uint64_t>(colCount * (physicalY1 - physicalY0 + 1)), std::memory_order_relaxed);
      flushOdometerCalls_.fetch_add(1, std::memory_order_relaxed);
      setFlushStage(FlushStage::Idle, 0);
      return true;
    }
#endif

    bool flushFramebufferRectFrom(const std::uint16_t *source, int x0, int y0, int x1, int y1, bool waitAtEnd, bool allowDirect = true, bool allowPerChunkDrain = true,
                                  platform_display::DisplayStreamRasterFn raster = nullptr, void *rasterUser = nullptr)
    {
#if GEA_EMBEDDED_DISPLAY_FULL_FRAME_TRANSFERS
      x0 = 0;
      y0 = 0;
      x1 = logicalDisplayWidth() - 1;
      y1 = logicalDisplayHeight() - 1;
#endif
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
      if (softwareLandscapeActive())
#endif
      {
        (void)allowDirect;
        (void)allowPerChunkDrain;
        (void)rasterUser;
        return flushFramebufferRectRotatedLandscapePrimary(
            source, x0, y0, x1, y1, waitAtEnd, raster);
      }
#endif
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
      // AXS15231B partial-width writes intermittently lose horizontal pixel
      // alignment. Landscape already projects every logical-X damage band to
      // a complete 180-pixel native scanline in the rotated path above.
      // Portrait must preserve the same hardware invariant: keep the dirty Y
      // band, but always transmit all native columns. Enforce it here as a
      // last line of defence for callers other than flushRects().
      x0 = 0;
      x1 = logicalDisplayWidth() - 1;
#endif
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE
      if (allowDirect && directPsramStaticTxProbe_)
      {
        x0 = 0;
        y0 = 0;
        x1 = logicalDisplayWidth() - 1;
        y1 = logicalDisplayHeight() - 1;
      }
#endif
      const present::Rect region = present::clampAndAlign(
          {x0, y0, x1, y1}, logicalDisplayWidth(), logicalDisplayHeight());
      if (!present::valid(region))
        return true;
      // A framebuffer rect is about to reach the panel — its content is no
      // longer canvas-present-sourced. present() re-asserts the flag after
      // its regions transmit (they pass through here).
      forgetPresentedPainter();
      lastPanelUpdateWasPresent_ = false;
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      lastUploadSwapped_ = source == presentBuffer_;
#endif
      x0 = region.x0;
      y0 = region.y0;
      x1 = region.x1;
      y1 = region.y1;
      const int width = x1 - x0 + 1;
      const int totalRows = y1 - y0 + 1;

#if GEA_EMBEDDED_RM690B0_PANEL && !GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM && \
    !GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH && !GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
      // Keep separate panel windows, but rasterize the alternate slot while
      // the previous band transmits. A pending resize must drain first.
      const bool deferEntryDrain = raster && flushQueueDepth_ > 1 && !g_flushBudgetDirty;
#else
      constexpr bool deferEntryDrain = false;
#endif

      // Drain any tail DMA left in flight by a prior flushFramebufferRectFrom
      // that returned with waitAtEnd=false. Cheap (semaphore takes return
      // immediately) when nothing is pending. Must run before setWindow so
      // command frames don't interleave with in-flight color DMAs. Spin (not block)
      // so the deferred-drain pipeline doesn't pay the cross-core wakeup latency per
      // rect — that's what capped the fused path at 35fps.
      setFlushStage(FlushStage::WaitComplete, 0);
      const int64_t entryWaitStartUs = esp_timer_get_time();
      if (!deferEntryDrain && !waitForFlushCompleteSpin())
      {
        setFlushStage(FlushStage::Idle, 0);
        return false;
      }
      {
        const int64_t waitUs = esp_timer_get_time() - entryWaitStartUs;
        flushStats_.completeWaitUs += waitUs;
        flushStats_.entryWaitUs += waitUs;
      }

      // Elastic-RAM arbiter: a connectivity reserve/release changed the staging
      // budget. We are now past the in-flight-DMA drain and on the frame task, so
      // it is safe to tear down and re-allocate the staging pipeline to the new
      // budget here (configureFlushPipeline also waits for idle internally).
      applyReservation();
#if GEA_EMBEDDED_DISPLAY_CO5300_RECT_PER_CHUNK_DRAIN
      const bool drainPerChunk = allowPerChunkDrain && !canDeferFramebufferRectChunkDrain(x0, width, totalRows, waitAtEnd);
#else
      const bool drainPerChunk = false;
#endif

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH && GEA_EMBEDDED_PIXEL_PANEL_ENDIAN && GEA_EMBEDDED_DISPLAY_HAS_ESP_CACHE
      // The direct-from-PSRAM path DMAs the framebuffer itself; it can't be used when a
      // raster callback is generating each chunk in place (there is no source buffer).
      if (!raster && allowDirect && canDirectFramebufferFlush(source, x0, width, totalRows, waitAtEnd))
      {
        const std::uint16_t *directSource = directPsramSourceFor(source);
#if GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP
        const DirectFlushResult directResult = flushFramebufferRowsDirectBottomUp(directSource, y0, y1);
#else
        const DirectFlushResult directResult = flushFramebufferRectDirect(directSource, x0, y0, x1, y1);
#endif
        if (directResult == DirectFlushResult::Done)
          return true;
        if (directResult == DirectFlushResult::Failed)
          return false;
      }
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM
      bool csHeldStream = false;
      auto closeCsHeldStream = [&]()
      {
        if (csHeldStream)
        {
          panel().endColorStream();
          csHeldStream = false;
        }
      };
      if (canUseFramebufferColorStream(x0, width, totalRows, waitAtEnd))
      {
        setFlushStage(FlushStage::SetWindow, 0);
        const int64_t setWindowStartUs = esp_timer_get_time();
        csHeldStream = panel().setWindow(x0, y0, x1, y1) == ESP_OK &&
                       panel().beginColorStream(LCD_CMD_RAMWR) == ESP_OK;
        flushStats_.setWindowUs += esp_timer_get_time() - setWindowStartUs;
        if (!csHeldStream)
          ESP_LOGW(kTag, "CO5300 framebuffer CS-held stream setup failed, falling back");
      }
#else
      auto closeCsHeldStream = []() {};
      constexpr bool csHeldStream = false;
#endif

#if (GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH || GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH) && \
    !GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM
      bool streamFlush = false;
      if (!csHeldStream && canUseFramebufferColorStream(x0, width, totalRows, waitAtEnd))
      {
#if GEA_EMBEDDED_DISPLAY_CO5300_RAMWRC_CONTINUE
        setFlushStage(FlushStage::SetWindow, 0);
        const int64_t setWindowStartUs = esp_timer_get_time();
        streamFlush = panel().setWindow(x0, y0, x1, y1) == ESP_OK;
        flushStats_.setWindowUs += esp_timer_get_time() - setWindowStartUs;
        if (!streamFlush)
          ESP_LOGW(kTag, "CO5300 framebuffer window setup failed, falling back to draw_bitmap");
#else
        streamFlush = openColorStream(x0, y0, x1, y1, "framebuffer");
#endif
      }
#endif

#if (GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH || GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH) && \
    !GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM && \
    GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS > 0
      int streamChunksSincePace = 0;
#endif
      // Partial-width windows fit more rows in the same DMA slot. Preserve
      // the app's requested row limit and the panel's two-row alignment.
      const int packedChunkRows = [&] {
        const int fits = flushBufferCapacity_ / width;
        const int requested = normalizeFlushChunkRows(requestedFlushChunkRows_);
        const int rows = fits < requested ? fits : requested;
        return rows - rows % kFlushChunkMin;
      }();
      for (int sent = 0; sent < totalRows; sent += packedChunkRows)
      {
        const int chunkRows = std::min(packedChunkRows, totalRows - sent);
        if (chunkRows <= 0)
          break;
        const int row = uploadRow(y0, y1, sent, chunkRows);

        const int pixelCount = width * chunkRows;
        setFlushDetail(x0, row, x1, row + chunkRows - 1, chunkRows, pixelCount);
        if (pixelCount > flushBufferCapacity_)
        {
          ESP_LOGE(kTag, "LCD chunk too large: %d > %d", pixelCount, flushBufferCapacity_);
          return false;
        }

        const int64_t slotWaitStartUs = esp_timer_get_time();
        setFlushStage(FlushStage::WaitSlot, row);
        // Streaming paths (CS-held / RAMWRC continue) queue their chunk DMAs async and
        // recycle buffers as the completion ISR frees slots. That ISR runs on the SPI
        // host core while this frame task is pinned to APP_FRAME_TASK_CORE, so a BLOCKING
        // xSemaphoreTake here pays a ~700us cross-core reschedule per chunk (the frame
        // task sleeps and only wakes on the next scheduler tick, long after the DMA is
        // actually done) — measured ~6ms of "slot wait" across 14 chunks that is latency,
        // not wire time. Busy-poll the slot count instead: the real DMA frees a slot within
        // its wire time (~0.5ms/chunk) and we grab it immediately, no reschedule. Keep the
        // blocking take as a safety net if a chunk runs unexpectedly long. The draining
        // path (txColor blocks) always has a free slot, so this spin exits on the first read.
        bool gotSlot = (xSemaphoreTake(flushSlots_, 0) == pdTRUE);
        while (!gotSlot && (esp_timer_get_time() - slotWaitStartUs) < 4000)
        {
          if (uxSemaphoreGetCount(flushSlots_) > 0)
            gotSlot = (xSemaphoreTake(flushSlots_, 0) == pdTRUE);
        }
        if (!gotSlot && xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
        {
          ESP_LOGE(kTag, "LCD draw timed out waiting for slot");
          setFlushStage(FlushStage::Idle, 0);
          return false;
        }
        flushStats_.slotWaitUs += esp_timer_get_time() - slotWaitStartUs;

        std::uint16_t *buffer = flushBuffers_[flushBufferIndex_];
        flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
        setFlushStage(FlushStage::Copy, row);
        const int64_t copyStartUs = esp_timer_get_time();
        if (raster)
          // Fused path: rasterize this chunk's content directly into the DMA buffer
          // (no PSRAM framebuffer round-trip). The callback replays the dirty
          // display-list clipped to [x0,row]..[x1,row+chunkRows-1] into `buffer`.
          raster(buffer, width, chunkRows, x0, row, rasterUser);
        else
          copyFlushRows(buffer, source, x0, width, row, chunkRows);
        flushStats_.copyUs += esp_timer_get_time() - copyStartUs;

#if !GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
        const int64_t byteSwapStartUs = esp_timer_get_time();
        for (int i = 0; i < pixelCount; i++)
        {
          buffer[i] = pixel::byteSwap16(buffer[i]);
        }
        flushStats_.byteSwapUs += esp_timer_get_time() - byteSwapStartUs;
#endif

        if (deferEntryDrain)
        {
          // This slot is reserved but not submitted. Only earlier submissions
          // must finish before this band's CASET/RASET/RAMWR can be issued.
          const int64_t pendingStartUs = esp_timer_get_time();
          if (!waitForFlushCompleteSpin(4000, 1))
          {
            xSemaphoreGive(flushSlots_);
            setFlushStage(FlushStage::Idle, 0);
            return false;
          }
          const int64_t waitUs = esp_timer_get_time() - pendingStartUs;
          flushStats_.completeWaitUs += waitUs;
          flushStats_.chunkWaitUs += waitUs;
        }
        const int64_t txStartUs = esp_timer_get_time();
        setFlushStage(FlushStage::Tx, row);
#if GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM
        esp_err_t err;
        if (csHeldStream)
        {
          // Data-only continuation: no panel command here, so nothing drains the
          // SPI queue — this chunk's raster ran while the previous chunk's DMA
          // streamed. Mirrors the present CS-held path (queueColorStreamData).
          const bool lastChunk = row + chunkRows > y1;
          err = panel().queueColorStreamData(buffer,
                                             pixelCount * sizeof(std::uint16_t),
                                             /*keepCsActiveAfter=*/!lastChunk,
                                             /*signalCompletion=*/true);
        }
        else
        {
          err = panel().drawBitmap(x0, row, x1 + 1, row + chunkRows, buffer);
        }
#elif GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH || GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
        esp_err_t err;
        if (streamFlush)
        {
          const int command = row == y0 ? LCD_CMD_RAMWR : LCD_CMD_RAMWRC;
          err = panel().txColor(command, buffer, pixelCount * sizeof(std::uint16_t));
        }
        else
        {
          err = panel().drawBitmap(x0, row, x1 + 1, row + chunkRows, buffer);
        }
#else
        esp_err_t err = panel().drawBitmap(x0, row, x1 + 1, row + chunkRows, buffer);
#endif
        flushStats_.txUs += esp_timer_get_time() - txStartUs;
        flushStats_.chunkCount++;
        if (err != ESP_OK)
        {
          ESP_LOGE(kTag, "LCD draw failed: %s", esp_err_to_name(err));
          xSemaphoreGive(flushSlots_);
          closeCsHeldStream();
          setFlushStage(FlushStage::Idle, 0);
          return false;
        }

#if (GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH || GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH) && \
    !GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM && \
    GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS > 0
        if (streamFlush)
        {
          streamChunksSincePace++;
          const int nextRow = row + chunkRows;
          if (streamChunksSincePace >= GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS && nextRow <= y1)
          {
            setFlushStage(FlushStage::WaitComplete, row);
            const int64_t paceWaitStartUs = esp_timer_get_time();
            // Preserve the periodic DMA drain without paying a scheduler tick
            // for a completion that normally arrives within one wire chunk.
            // The shared helper bounds the whole spin and then blocks safely.
            if (!waitForFlushCompleteSpin(4000))
            {
              setFlushStage(FlushStage::Idle, 0);
              return false;
            }
            flushStats_.completeWaitUs += esp_timer_get_time() - paceWaitStartUs;
            streamChunksSincePace = 0;
          }
        }
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_RECT_PER_CHUNK_DRAIN
        if (drainPerChunk)
        {
          setFlushStage(FlushStage::WaitComplete, row);
          const int64_t chunkWaitStartUs = esp_timer_get_time();
          // Spin-wait for the chunk's DMA to complete rather than blocking on the
          // semaphore. A per-chunk drawBitmap DMA is tiny (a narrow dirty rect, ~35us
          // on the wire), but the completion ISR runs on the SPI host's core while the
          // frame task is pinned to APP_FRAME_TASK_CORE — so a BLOCKING xSemaphoreTake
          // here pays a cross-core reschedule that waits for the next scheduler tick
          // (~700us/chunk, measured). Across ~27 dirty-rect chunks/frame that turned a
          // ~1.6ms flush into ~20ms and dropped bouncing-balls from 60 to 28fps. Busy-
          // polling the slot count returns within the real DMA time (~35us). Fall back
          // to the blocking wait if the DMA runs long (keeps the cross-core safety net
          // for unexpectedly large chunks without burning a core indefinitely).
          bool drained = false;
          while (esp_timer_get_time() - chunkWaitStartUs < 2000)
          {
            if (uxSemaphoreGetCount(flushSlots_) >= static_cast<UBaseType_t>(flushQueueDepth_))
            {
              drained = true;
              break;
            }
          }
          if (!drained && !waitForFlushComplete())
          {
            setFlushStage(FlushStage::Idle, 0);
            return false;
          }
          {
            const int64_t waitUs = esp_timer_get_time() - chunkWaitStartUs;
            flushStats_.completeWaitUs += waitUs;
            flushStats_.chunkWaitUs += waitUs;
          }
        }
#endif
      }

      flushStats_.pixelCount += width * (y1 - y0 + 1);
      flushOdometerPixels_.fetch_add(static_cast<std::uint64_t>(width * (y1 - y0 + 1)), std::memory_order_relaxed);
      flushOdometerCalls_.fetch_add(1, std::memory_order_relaxed);

#if GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM
      if (csHeldStream)
      {
        // Region tail: spin for the last queued chunks' DMA (cross-core rationale
        // as the present path), then drop the held bus. Must always drain+close
        // here — the CS-held stream can't survive across frames (deferring the close
        // to the next frame's entry, with the bus held across the gap, WEDGES the
        // panel — verified on-device 2026-07-08).
        setFlushStage(FlushStage::WaitComplete, y1);
        const int64_t waitStartUs = esp_timer_get_time();
        // Two 64-row DMA chunks can exceed 2 ms at 80 MHz QSPI.
        // Match the slot-wait budget so a normal tail does not fall back to
        // a scheduler wakeup just before DMA completes.
        const bool ok = waitForFlushCompleteSpin(4000);
        closeCsHeldStream();
        flushStats_.completeWaitUs += esp_timer_get_time() - waitStartUs;
        setFlushStage(FlushStage::Idle, 0);
        return ok;
      }
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_RECT_PER_CHUNK_DRAIN
      if (drainPerChunk)
      {
        setFlushStage(FlushStage::Idle, 0);
        return true;
      }
#endif
      if (!waitAtEnd)
      {
        // Double-buffered path: tail DMAs are still draining. They'll be
        // awaited at the start of the next flush via waitForFlushComplete.
        setFlushStage(FlushStage::Idle, 0);
        return true;
      }

      setFlushStage(FlushStage::WaitComplete, y1);
      const int64_t waitStartUs = esp_timer_get_time();
      if (!waitForFlushComplete())
      {
        setFlushStage(FlushStage::Idle, 0);
        return false;
      }
      {
        const int64_t waitUs = esp_timer_get_time() - waitStartUs;
        flushStats_.completeWaitUs += waitUs;
        flushStats_.tailWaitUs += waitUs;
      }
      setFlushStage(FlushStage::Idle, 0);
      return true;
    }

    void flush()
    {
      GEA_DISPLAY_SKIP_WHILE_ASLEEP();
      flushFramebuffer();
#if GEA_EMBEDDED_DISPLAY_PANEL_POWER
      // The frame scheduler ends every frame with this flush: a wake waiting
      // for its first fresh frame turns the panel on here, after it is in GRAM.
      if (displayOnPending_)
        finishPendingWake();
#endif
    }

    void flushFramebuffer()
    {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      // Nothing drawn since the last present (the frame scheduler's trailing
      // flush after the app's own): return before panel(), which would wait
      // for the in-flight present and put the upload back on the frame.
      if (presentTask_)
      {
        int dx0, dy0, dx1, dy1;
        if (!canvas_.dirty(&dx0, &dy0, &dx1, &dy1))
          return;
      }
#endif
      // The same for a present whose last strips are still being sent.
      if (presentTail_.load(std::memory_order_acquire))
      {
        int dx0, dy0, dx1, dy1;
        if (!canvas_.dirty(&dx0, &dy0, &dx1, &dy1))
          return;
      }
      if (!panel().initialized() || !frameBuffer_ || !flushBuffers_[0] || !flushSlots_ || flushQueueDepth_ <= 0)
        return;

      int x0;
      int y0;
      int x1;
      int y1;
      bool forcedStaticTxProbeFlush = false;
      if (!canvas_.dirty(&x0, &y0, &x1, &y1))
      {
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE && \
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE_IDLE_FLUSH
        if (!directPsramStaticTxProbe_)
          return;
        x0 = 0;
        y0 = 0;
        x1 = platform_display::kWidth - 1;
        y1 = platform_display::kHeight - 1;
        forcedStaticTxProbeFlush = true;
#else
        return;
#endif
      }

      // CSS animation dirty-region replay can call the single-rect flush()
      // path directly (instead of flushRects). Apply the same CO5300 edge
      // padding here so vertical position animations do not leave stale panel
      // rows at the dirty-window boundary.
      present::Rect padded = padPartialFlushWindowForCO5300({x0, y0, x1, y1});
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
      if (!softwareLandscapeActive())
      {
        padded.x0 = 0;
        padded.x1 = logicalDisplayWidth() - 1;
      }
#elif GEA_EMBEDDED_DISPLAY_FLUSH_FULL_WIDTH_STRIPS
      // Same contract as flushRects: the panel drops partial-width column edges,
      // so a window that does not span every native column is not just wasteful,
      // it stalls. Widen here too, or the single-rect flush() path silently
      // bypasses the strip policy that flushRects applies.
      padded.x0 = 0;
      padded.x1 = logicalDisplayWidth() - 1;
#endif
      x0 = padded.x0;
      y0 = padded.y0;
      x1 = padded.x1;
      y1 = padded.y1;

      flushStats_.callCount++;
      const int64_t profileStartUs = esp_timer_get_time();

#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      // Retained tree replay can flush several windows of one frame.
      // Swapping after each window loses the pixels needed for the next
      // repair. Only a standalone canvas can hand over the whole buffer.
#if defined(GEA_EMBEDDED_DIRECT_CANVAS_CONTEXT) && GEA_EMBEDDED_DIRECT_CANVAS_CONTEXT
      constexpr bool standalone = true;
#else
      const auto *tree = gea::embedded::ui::g_treeState;
      const bool standalone = !tree || tree->mountedRoot < 0;
#endif
      if (standalone && !forcedStaticTxProbeFlush && presentAsync(x0, y0, x1, y1))
      {
        canvas_.resetDirty();
        addPresentDamageRect(x0, y0, x1, y1);
        flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
        return;
      }
#endif

#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
      bool ok;
      if (backFrameBuffer_)
      {
        // 1. Drain prev frame's still-in-flight tail SPI so the buffer that's
        //    about to become the new draw target is no longer being read.
        const int64_t prevWaitStartUs = esp_timer_get_time();
        setFlushStage(FlushStage::WaitComplete, 0);
        if (!waitForFlushComplete())
        {
          setFlushStage(FlushStage::Idle, 0);
          flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
          return;
        }
        flushStats_.completeWaitUs += esp_timer_get_time() - prevWaitStartUs;

        // 2. Swap: just-drawn buffer becomes the SPI source; the previously-sent
        //    buffer becomes the canvas-bound draw target. Canvas rebind is
        //    cheap and only updates the pixel pointer.
        std::uint16_t *const justDrawn = frameBuffer_;
        frameBuffer_ = backFrameBuffer_;
        backFrameBuffer_ = justDrawn;
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
        bindCanvasesForActiveOrientation();
#else
        canvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
        // Keep the worker band-canvas pointed at the live draw buffer across swaps.
        workerCanvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
#endif

        // 3. Kick async send from the just-drawn buffer (backFrameBuffer_).
        //    Don't wait at the end — the next flush() will drain at step 1.
        ok = flushFramebufferRectFrom(backFrameBuffer_, x0, y0, x1, y1, /*waitAtEnd=*/false, /*allowDirect=*/true, /*allowPerChunkDrain=*/false);
      }
      else
      {
        ok = flushFramebufferRect(x0, y0, x1, y1, /*allowPerChunkDrain=*/false);
      }
#else
      // The same scan-crossing gate the multi-rect flush applies: most UI frames
      // (a carousel swipe) upload through this single-box path.
      const present::Rect gateWin{x0, y0, x1, y1};
      const bool teGate = syncTeGate_ && teSync_ && !vsyncEnabled_ && !presentTe_ && !softwareLandscapeActive() &&
                          !forcedStaticTxProbeFlush;
      if (teGate)
        syncTeGate(&gateWin, 1);
      const int64_t gateWriteStartUs = esp_timer_get_time();
      const bool ok = flushFramebufferRect(x0, y0, x1, y1, /*allowPerChunkDrain=*/false);
      if (teGate && ok)
        syncTeAccount(&gateWin, 1, gateWriteStartUs);
#endif

      if (ok && !forcedStaticTxProbeFlush)
      {
        canvas_.resetDirty();
        addPresentDamageRect(x0, y0, x1, y1);
      }
      flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
    }

    void flushRects(const platform_display::DisplayFlushRect *rects, int count, bool allowPerChunkDrain,
                    platform_display::DisplayStreamRasterFn raster = nullptr, void *rasterUser = nullptr, bool retained = false)
    {
      if (!rects || count <= 0)
        return;
      GEA_DISPLAY_SKIP_WHILE_ASLEEP();
      if (!panel().initialized() || !frameBuffer_ || !flushBuffers_[0] || !flushSlots_ || flushQueueDepth_ <= 0)
        return;

      flushStats_.callCount++;
      const int64_t profileStartUs = esp_timer_get_time();

      // Build flush windows, THEN coalesce the ones that overlap. Two modes:
      //  - full-width strips (panels that drop partial-width column edges, e.g. SH8601):
      //    widen each dirty rect to the full panel width so there is no mid-screen
      //    column edge to drop, and no pad is needed. Strips that share rows merge.
      //  - padded windows (default): pad each window for the panel's edge drop, then
      //    merge. Padding old+new positions of a moving element makes their windows
      //    overlap; flushing each separately re-sends that overlap every frame
      //    (~2.5x pixel inflation). Merging flushes each pixel once. Pad-then-coalesce,
      //    not coalesce-then-pad, so the pad participates in the merge.
      constexpr int kFlushMergeCap = gea::embedded::ui::DirtyRegions::kMaxRects;
      present::Rect win[kFlushMergeCap];
      int n = 0;
      for (int i = 0; i < count; i++)
      {
        const platform_display::DisplayFlushRect &r = rects[i];
        if (r.x0 > r.x1 || r.y0 > r.y1)
          continue;
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
        // The logical X axis is the native panel's row axis. Project damage
        // onto that axis and merge it as 1-D row bands below. Each resulting
        // transfer still spans every native column (required by AXS15231B for
        // stable scanout), but unrelated X bands no longer inflate into a
        // nearly full-height native window just because their logical Y
        // positions differ.
        const present::Rect w =
            softwareLandscapeActive()
#if GEA_EMBEDDED_DISPLAY_LANDSCAPE_COLUMN_WINDOWS
                // Keep the real box on BOTH axes; the rotated flush now programs a
                // column window from logical Y instead of every native column. Pad
                // it the same way the non-rotated path does, so the panel's edge
                // drop cannot eat the boundary pixels.
                ? padPartialFlushWindowForCO5300({r.x0, r.y0, r.x1, r.y1})
#else
                ? present::Rect{r.x0, 0, r.x1, logicalDisplayHeight() - 1}
#endif
                : padPartialFlushWindowForCO5300(
                      {0, r.y0, logicalDisplayWidth() - 1, r.y1});
#elif GEA_EMBEDDED_DISPLAY_FLUSH_FULL_WIDTH_STRIPS
        const present::Rect w{0, r.y0, platform_display::kWidth - 1, r.y1};
#else
        const present::Rect w = padPartialFlushWindowForCO5300({r.x0, r.y0, r.x1, r.y1});
#endif
        if (n < kFlushMergeCap)
          win[n++] = w;
        else if (n > 0)
          win[n - 1] = present::unite(win[n - 1], w);  // overflow: fold into last
      }
      // Greedy merge of overlapping windows until stable.
      bool changed = true;
      while (changed)
      {
        changed = false;
        for (int i = 0; i < n && !changed; i++)
          for (int j = i + 1; j < n; j++)
            if (flushWindowsOverlap(win[i], win[j]))
            {
              win[i] = present::unite(win[i], win[j]);
              win[j] = win[n - 1];
              n--;
              changed = true;
              break;
            }
      }

#if GEA_EMBEDDED_FLUSH_ADAPTIVE_COALESCE
      // Adaptive: if there are many windows AND they densely fill their bounding
      // box, replace them with that single box. dense ⇒ merging adds few extra
      // (unchanged) pixels but slashes chunk count, so the per-chunk node-walk +
      // DMA-slot overhead drops while pixel volume barely grows. sparse ⇒ leave
      // the windows, since the box would be mostly unchanged gap pixels.
      if (n >= GEA_EMBEDDED_FLUSH_ADAPTIVE_MIN_WINDOWS)
      {
        present::Rect bbox = win[0];
        long sumArea = 0;
        for (int i = 0; i < n; i++)
        {
          bbox = present::unite(bbox, win[i]);
          sumArea += static_cast<long>(win[i].x1 - win[i].x0 + 1) * (win[i].y1 - win[i].y0 + 1);
        }
        const long bboxArea = static_cast<long>(bbox.x1 - bbox.x0 + 1) * (bbox.y1 - bbox.y0 + 1);
        if (bboxArea > 0 && sumArea * 100 >= static_cast<long>(GEA_EMBEDDED_FLUSH_ADAPTIVE_COVERAGE_PCT) * bboxArea)
        {
          win[0] = bbox;
          n = 1;
        }
      }
#endif

#if GEA_EMBEDDED_FLUSH_UNITE_ALL
      // DIAGNOSTIC: fold every window into one bounding box → one window, so the
      // flush issues only that window's row-chunks (min chunk count) regardless
      // of how scattered the dirty rects are.
      for (int i = 1; i < n; i++)
        win[0] = present::unite(win[0], win[i]);
      if (n > 1)
        n = 1;
#endif

#if GEA_EMBEDDED_DISPLAY_FULL_FRAME_TRANSFERS
      // Collapse damage to one upload, not one full-frame upload per dirty box.
      if (n > 0) {
        win[0] = {0, 0, logicalDisplayWidth() - 1, logicalDisplayHeight() - 1};
        n = 1;
      }
#endif
      bool ok = true;
#if GEA_UPLOAD_UNDERLAY
      // Only a composited, opaque 3D surface can defer this transfer.
      // The next repaint repairs retained rows outside its damage.
      if (n == 1 && !raster && !underlayStale_ && onFrameTask() && !softwareLandscapeActive() &&
          win[0].x0 == 0 && win[0].x1 == platform_display::kWidth - 1 &&
          win[0].y1 - win[0].y0 >= platform_display::kHeight / 2 &&
          gea::framework::display::Underlay::covers(0, 0, platform_display::kWidth - 1, platform_display::kHeight - 1) &&
          presentAsyncReady(false, true))
      {
        const auto r = win[0];
        canvas_.resetDirty();
        addPresentDamageRect(r.x0, r.y0, r.x1, r.y1);
        std::swap(frameBuffer_, presentBuffer_);
        rebindCanvasToFramebuffer();
        underlayStale_ = true;
        presentJob_ = r;
        presentBusy_.store(true, std::memory_order_release);
        uploadingUnderlay_.store(true, std::memory_order_release);
        xTaskNotifyGive(presentTask_);
        return;
      }
#endif
      const bool streamGate = !retained && raster && streamVsync_ && !vsyncEnabled_ && n > 0;
      if (streamGate)
        streamVsyncGate();
      const bool syncUpload = (retained || !raster) && !streamGate && syncTeGate_ && teSync_ &&
                              !presentTe_ && n > 0 && !softwareLandscapeActive();
      bool teGate = syncUpload && !vsyncEnabled_;
#if GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
      const int64_t period = tePeriodUs_;
      int64_t pass = 0;
      int64_t waitUs = 0;
      if (syncUpload && !raster) {
        std::sort(win, win + n, [](const auto &a, const auto &b) { return a.y0 < b.y0; });
        pass = bandScanStart(win, n, esp_timer_get_time(), lastTeUs_, period);
        if (pass) {
          if (lastBandScan_ && pass - lastBandScan_ > period * 3 / 2 && pass - lastBandScan_ < period * 4)
            ++bandGaps_;
          lastBandScan_ = pass;
          ++bandBatches_;
          teGate = false;
        }
      }
#endif
#if GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP
      std::sort(win, win + n, [](const present::Rect &a, const present::Rect &b) { return a.y1 > b.y1; });
#endif
      if (teGate)
        syncTeGate(win, n);
      const int64_t writeStartUs = esp_timer_get_time();
      for (int i = 0; i < n; i++)
      {
#if GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
        if (pass) {
          const int64_t before = esp_timer_get_time();
          waitBand(pass + bandReadyUs(win[i], period));
          const int64_t start = esp_timer_get_time();
          waitUs += start - before;
          ++bandWindows_;
          if (start >= pass + period + win[i].y0 * period / platform_display::kHeight) ++bandLate_;
        }
#endif
        if (!flushFramebufferRect(win[i].x0, win[i].y0, win[i].x1, win[i].y1, allowPerChunkDrain, raster, rasterUser))
        {
          ok = false;
          break;
        }
#if GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
        // A queued tail is still writing GRAM. Include it in the rate
        // estimate and never let the next frame mutate its source.
        if (pass) {
          if (!waitForFlushCompleteSpin(4000)) { ok = false; break; }
          if (esp_timer_get_time() >= pass + period + win[i].y1 * period / platform_display::kHeight)
            ++bandLateEnd_;
        }
#endif
      }
#if GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
      if (pass && ok) syncTeAccount(win, n, writeStartUs + waitUs);
#endif
      if (ok)
      {
        canvas_.resetDirty();
        for (int i = 0; i < n; i++)
          addPresentDamageRect(win[i].x0, win[i].y0, win[i].x1, win[i].y1);
      }
      if (teGate && ok)
        syncTeAccount(win, n, writeStartUs);
      if (streamGate)
      {
        lastStreamWriteUs_ = esp_timer_get_time() - writeStartUs;
        if (++streamVsyncFrames_ >= 300)
        {
          ESP_LOGI(kTag, "stream vsync: waits=%d/%d waitUs=%lld period=%lldus write=%lldus",
                   streamVsyncWaits_, streamVsyncFrames_, static_cast<long long>(streamVsyncWaitUs_),
                   static_cast<long long>(tePeriodUs_), static_cast<long long>(lastStreamWriteUs_));
          streamVsyncFrames_ = 0;
          streamVsyncWaits_ = 0;
          streamVsyncWaitUs_ = 0;
        }
      }
      flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
    }

    // Restore the draw canvas to the PSRAM framebuffer. The fused flush (flushRects
    // with a raster callback) rebinds the canvas onto each DMA chunk buffer; the
    // render layer calls this after the flush to put it back.
    void rebindCanvasToFramebuffer()
    {
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
      bindCanvasesForActiveOrientation();
#else
      canvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
      // A fused flush can run on either core. Neither may retain a DMA strip.
      workerCanvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
#endif
    }

    // Start the first strip while the producer records the overlay.
    // The slot stays reserved until present joins the worker.
    std::uint16_t *columnLead_ = nullptr;
    bool columnRunning_ = false;
    void finishColumnRange()
    {
      if (!columnRunning_) return;
      gea_render_parallel_wait();
      xSemaphoreGive(flushSlots_);
      columnRunning_ = false;
    }
    int columnWidth()
    {
      constexpr int width = platform_display::kWidth;
      constexpr int height = platform_display::kHeight;
      const int transfer = panel().columnTransferLimit() / (height * sizeof(std::uint16_t));
      int capacity = std::min(64, (flushBufferCapacity_ / height) & ~1);
      if (transfer >= 2) capacity = std::min(capacity, transfer & ~1);
      if (!capacity) return 0;
      // Keep the strip count, distributing work evenly instead of leaving
      // a short final transfer and crossing a DMA boundary on every strip.
      const int strips = (width + capacity - 1) / capacity;
      return ((width + strips - 1) / strips + 1) & ~1;
    }

    void startColumnRange(ColumnRange paint)
    {
      gColumnRange = paint;
      endPresentTail();
      if (!paint || !gColumnSource.paint || flushQueueDepth_ < 2 ||
          xSemaphoreTake(flushSlots_, 0) != pdTRUE) return;
      const int width = columnWidth();
      auto job = [](void *dst, int, int w) {
        gColumnRange(static_cast<std::uint16_t *>(dst), 0, w, w);
      };
      auto *dst = flushBuffers_[flushBufferIndex_];
      if (gea_render_parallel_submit(job, dst, 0, width))
      {
        columnLead_ = dst;
        columnRunning_ = true;
      }
      else xSemaphoreGive(flushSlots_);
    }

    bool setColumnSource(const std::uint16_t *image, present::ColumnSource::Paint paint, int width, int height)
    {
      finishColumnRange();
      if (GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY || presentScale_ != 1 ||
          width != platform_display::kWidth || height != platform_display::kHeight ||
          (width & 1) || !flushSlots_ || !flushBuffers_[0] || flushBufferCapacity_ < 2 * height)
        return false;
      columnLead_ = nullptr;
      gColumnRange = nullptr;
      gColumnSource = {image, paint};
      return true;
    }

    bool present(const platform_display::DisplayPresentCommand *commands, int commandCount)
    {
      // Extraction only reads the command list. Let the worker complete
      // the first strip concurrently, including on rejected batches.
      struct JoinFirst {
        DisplayBackend *backend;
        ~JoinFirst() { backend->finishColumnRange(); }
      } join{this};
      GEA_DISPLAY_SKIP_WHILE_ASLEEP(true);
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
#if GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
      // Runtime software orientation always keeps the retained framebuffer as
      // the source of truth. Portrait and landscape share one native-order
      // allocation, so replay through the actively bound Canvas in both modes.
#endif
      // Let CanvasRenderingContext2D replay this batch through the rotated
      // Canvas binding into the native-order framebuffer.
      // The direct present path rasterizes native row bands and therefore
      // cannot preserve landscape coordinates by itself.
      (void)commands;
      (void)commandCount;
      return false;
#endif
      if (!commands || commandCount <= 0)
        return false;
      present::Frame current;
      current.commands.swap(spareCommands_);
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      if (commandCount > 64 && commandCount <= 144) current.commands.reserve(144);
#endif
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      const int64_t splitExStart = esp_timer_get_time();
#endif
      const bool extracted = present::extractFrame(commands, commandCount, current, false, true);
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      splitExtractUs_ += esp_timer_get_time() - splitExStart;
#endif
      if (!panel().initialized() || !flushBuffers_[0] || !flushSlots_ || flushQueueDepth_ <= 0)
        return false;

      if (!extracted)
        return false;
      // Half-res present: the frame's opaque base covers only the half-panel
      // viewport it was rendered into; check against that, not the full panel.
      const int __obW = presentScale_ == 2 ? platform_display::kWidth / 2 : platform_display::kWidth;
      const int __obH = presentScale_ == 2 ? platform_display::kHeight / 2 : platform_display::kHeight;
      if (!present::frameHasOpaqueBase(current, __obW, __obH))
        return false;

      // Except for owned snapshots on the serialized async presenter,
      // flush on the calling (app) frame task. When the app opted into tearing sync
      // (Display.setVSync(true)) the flush aligns its GRAM write to the panel's VBlank
      // (TE) edge; otherwise it flushes immediately (the pre-vsync behavior). The flush
      // MUST stay on this task: the CO5300 serializes all panel SPI (CS held across the
      // chunked DMA), so a background present task's DMA would wedge the bus against the
      // app frame's own residual panel access (a deadlock observed on-device).
      // Single-clock: NO mid-frame VBlank wait. When TE-sync is on, the frame was already
      // triggered by the TE edge (teEdgeIsr → frame post), so the GRAM write starts ~one
      // compute (~1.4ms) after the TE — inside the tear-scanline lead window — and races
      // ahead of scanout tear-free WITHOUT blocking here. Blocking for the NEXT TE would
      // double the period (→30fps); the TE trigger IS the alignment.
      finishColumnRange();
      const bool ok = flushFrame(current, /*doVsyncWait=*/false);
      // Reuse only empty storage from small command lists. Drop all pins
      // before returning, including when a display operation failed.
      current.clear();
      constexpr std::size_t spareLimit = GEA_EMBEDDED_DISPLAY_LAYER_CACHE ? 160 : 64;
      if (current.commands.capacity() <= spareLimit) current.commands.swap(spareCommands_);
      return ok;
    }

    // Flush one fully-extracted frame to the panel: drain the prior DMA tail, optionally
    // align the GRAM write to VBlank (TE), diff against the previous frame, collapse the
    // dirty regions, and transmit them. Runs on the app frame task (sync path) or on the
    // dedicated present task (vsync path). All present state it touches — previousPresentFrame_,
    // the flush slot pool, flushStats_ — is, in vsync mode, owned solely by the present task.
#if defined(GEA_EXPERIMENTAL_BITMAP_ROW_DIFF) && GEA_EXPERIMENTAL_BITMAP_ROW_DIFF
    // Compare the opaque final bitmap against its last transmitted contents.
    // Other commands and external damage still use the normal frame diff.
    bool changedBitmapRows(const present::Frame &current, present::Rect *regions, int &count)
    {
      using Type = gea::platform::display::DisplayPresentCommandType;
      if (!previousPresentValid_ || !present::frameHasOpaqueBase(current, platform_display::kWidth, platform_display::kHeight) ||
          current.commands.empty() || current.commands.size() != previousPresentFrame_.commands.size())
        return false;
      const auto &image = current.commands.back();
      const auto &old = previousPresentFrame_.commands.back();
      if (image.type != Type::DrawImage || old.type != image.type || !image.pixels || image.alphaPixels ||
          image.alpha != 255 || image.pixels != old.pixels || image.x != old.x || image.y != old.y ||
          image.srcWidth != old.srcWidth || image.srcHeight != old.srcHeight ||
          image.srcWidth <= 0 || image.srcWidth > platform_display::kWidth ||
          image.srcHeight <= 0 || image.srcHeight > platform_display::kHeight ||
          present::imagePixelsStable(image)) return false;
      for (std::size_t i = 0; i + 1 < current.commands.size(); ++i)
        if (!present::commandsEqual(current.commands[i], previousPresentFrame_.commands[i])) return false;
      const auto rowBytes = image.srcWidth * sizeof(*image.pixels);
      const auto bytes = rowBytes * image.srcHeight;
      if (bytes > bitmapShadowBytes_) {
        auto *storage = static_cast<unsigned char *>(heap_caps_realloc(bitmapShadow_, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!storage) return false;
        bitmapShadow_ = storage;
        bitmapShadowBytes_ = bytes;
        bitmapShadowValid_ = false;
      }
      count = 0;
      for (int y = 0; y < image.srcHeight; y += 4) {
        const int rows = std::min(4, image.srcHeight - y);
        const auto *source = image.pixels + y * image.srcWidth;
        auto *shadow = bitmapShadow_ + y * rowBytes;
        if (bitmapShadowValid_ && std::memcmp(source, shadow, rows * rowBytes) == 0) continue;
        std::memcpy(shadow, source, rows * rowBytes);
        present::addRect(regions, &count, kMaxPresentRects,
                         {image.x, image.y + y, image.x + image.srcWidth - 1, image.y + y + rows - 1},
                         platform_display::kWidth, platform_display::kHeight);
      }
      return true;
    }

#endif
    bool flushFrame(present::Frame &current, bool doVsyncWait)
    {
      // Drain any tail DMA left in flight by a prior flushFramebufferRect()
      // that returned with waitAtEnd=false. Mirrors the entry-time drain
      // inside flushFramebufferRectFrom — without it, a canvas-direct app
      // (Display::present) that runs after JSX (Display::flush) sends its
      // first drawBitmap while the previous flush's color DMA is still on
      // the bus, and the panel ends up showing nothing.
      setFlushStage(FlushStage::WaitComplete, 0);
      const int64_t entryWaitStartUs = esp_timer_get_time();
      // Spin (not block) for the prior frame's tail DMA to drain. A blocking
      // xSemaphoreTake here is woken by the SPI-completion ISR on the SPI host's
      // core while this frame task is pinned to APP_FRAME_TASK_CORE, so it pays a
      // cross-core reschedule (~700us). Mirrors the JSX flush entry drain
      // (flushFramebufferRectFrom). The spin still waits for DMA-idle before the
      // first panel command, preserving the CO5300 TX-wedge serialization.
      if (!waitForFlushCompleteSpin())
      {
        setFlushStage(FlushStage::Idle, 0);
        return false;
      }
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      const int64_t splitDrainDelta = esp_timer_get_time() - entryWaitStartUs;
      flushStats_.completeWaitUs += splitDrainDelta;
      splitDrainUs_ += splitDrainDelta;
#else
      flushStats_.completeWaitUs += esp_timer_get_time() - entryWaitStartUs;
#endif

      // vsync: align the START of this frame's GRAM write to the panel's VBlank (TE)
      // edge so the write races ahead of scanout instead of tearing through it. On the
      // present task this sits immediately before the flush (no app compute in between),
      // so the TE→first-write lead window is preserved. No-op if TE isn't wired.
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      const int64_t splitVsyncStart = esp_timer_get_time();
#endif
      if (doVsyncWait)
        waitForVsync();
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      splitVsyncUs_ += esp_timer_get_time() - splitVsyncStart;
#endif

      if (gColumnSource.matches(current, platform_display::kWidth, platform_display::kHeight))
      {
        constexpr int height = platform_display::kHeight;
        constexpr int width = platform_display::kWidth;
        const int columns = columnWidth();
        if (!columns || panel().beginColumns() != ESP_OK) return false;
        struct EndColumns {
          qspi_panel::QspiPanel &panel;
          ~EndColumns() { panel.endColumns(); }
        } transfer{panel()};
        // Once the preceding DMA finishes its buffer can be filled again.
        // Give the worker a head start on the next strip while this core
        // composites the current one and programs its panel window.
        struct Range {
          std::uint16_t *dst;
          int left, count, pitch;
        } next{};
        auto lead = [](void *ctx, int, int) {
          auto &r = *static_cast<Range *>(ctx);
          gColumnRange(r.dst, r.left, r.count, r.pitch);
        };
        // Terrain and text costs vary across the screen. Learn the split
        // separately at each x. A two-column ray takes about 110 us;
        // moving one between cores changes the finish skew by twice that.
        static std::int8_t bias[64]{};
        bool pending = false;
        int strip = 0;
        for (int x = 0; x < width; x += columns, ++strip)
        {
          const int w = std::min(columns, width - x);
          if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE) {
            if (pending) gea_render_parallel_wait();
            return false;
          }
          auto *buffer = flushBuffers_[flushBufferIndex_];
          flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
          if (!x && buffer == columnLead_) {
            columnLead_ = nullptr;
          } else if (pending) {
            if (w > next.count) gColumnRange(buffer + next.count, x + next.count, w - next.count, w);
            gea_render_parallel_wait();
            if (strip < 64) {
              if (gLastWorkerSkewUs > 135 && bias[strip] > -6) bias[strip] -= 2;
              if (gLastWorkerSkewUs < -135 && bias[strip] < 8) bias[strip] += 2;
            }
            pending = false;
          } else {
            gColumnSource.paint(buffer, x, w);
          }
          if (gColumnRange && flushQueueDepth_ > 1 && x + w < width &&
              uxSemaphoreGetCount(flushSlots_) >= static_cast<UBaseType_t>(flushQueueDepth_ - 1)) {
            const int nw = std::min(columns, width - x - w);
            const int adjust = strip + 1 < 64 ? bias[strip + 1] : 0;
            const int leadWidth = std::clamp(((nw / 2 + 3) & ~1) + adjust, 2, nw);
            next = {flushBuffers_[flushBufferIndex_], x + w, leadWidth, nw};
            pending = gea_render_parallel_submit(lead, &next, 0, nw - 1);
          }
          // The image was painted above. Replay only the overlay commands.
          auto overlay = gColumnSource;
          overlay.paint = [](std::uint16_t *, int, int) {};
          overlay.raster(current, buffer, x, w, height);
#if !GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
          for (int i = 0; i < w * height; ++i) buffer[i] = pixel::byteSwap16(buffer[i]);
#endif
          // drawColumns sends window commands. Only issue them after the
          // preceding transfer completes, overlapping that DMA with raster.
          if (x + w == width) gColumnFrameDone.store(true, std::memory_order_release);
          const bool ready = waitForFlushCompleteSpin(2000, 1);
          // When DMA still owned the second slot at the early handoff,
          // start the next strip now, overlapping the panel commands.
          if (ready && !pending && gColumnRange && flushQueueDepth_ > 1 && x + w < width) {
            const int nw = std::min(columns, width - x - w);
            next = {flushBuffers_[flushBufferIndex_], x + w, std::min(nw, (nw / 2 + 1) & ~1), nw};
            pending = gea_render_parallel_submit(lead, &next, 0, nw - 1);
          }
          if (!ready || panel().drawColumns(x, w, height, buffer) != ESP_OK)
          {
            if (pending) gea_render_parallel_wait();
            xSemaphoreGive(flushSlots_);
            return false;
          }
          flushStats_.chunkCount++;
        }
        gColumnSource = {};
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        if (layerPixels_) releaseLayers();
#endif
        canvas_.resetDirty();
        previousPresentValid_ = false;
        invalidateRequested_ = false;
        externalPresentDamageCount_ = 0;
        lastPanelUpdateWasPresent_ = true;
        setFlushStage(FlushStage::Idle, 0);
        return true;
      }
      present::Rect regions[kMaxPresentRects];
      // Damage-all (Display.invalidate(), set while panning): the change is full-screen,
      // so the dirtyRects compare would just conclude "all of it" and full-flush anyway —
      // and that diff is the SOLE reason the persistent previous-frame copy exists. Skip
      // both: flush the whole panel, store no copy. extractFrame already ran above (the
      // raster replays from it), so only the compare + copy are saved (~0.3ms). One
      // full-flush on settle (previousPresentValid_ stays false) then the cheap diff resumes.
      // Half-res present: the frame commands cover only the half-panel viewport,
      // so the dirty diff would flush just the top-left quarter. Force a full-panel
      // present (every chunk upscales its half-res rows) by skipping the diff.
      const bool skipDiff = invalidateRequested_ || presentScale_ == 2;
      invalidateRequested_ = false;
      int regionCount;
      bool fullUpload = skipDiff;
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      fullUpload |= layerEnd_ && layersValid_;
#endif
      if (fullUpload)
      {
        regions[0] = present::clampAndAlign(
            present::Rect{0, 0, platform_display::kWidth - 1, platform_display::kHeight - 1},
            platform_display::kWidth,
            platform_display::kHeight);
        regionCount = 1;
      }
      else
      {
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
        const int64_t splitDiffStart = esp_timer_get_time();
#endif
#if defined(GEA_EXPERIMENTAL_BITMAP_ROW_DIFF) && GEA_EXPERIMENTAL_BITMAP_ROW_DIFF
        bitmapShadowValid_ = changedBitmapRows(current, regions, regionCount);
        if (!bitmapShadowValid_)
#endif
        regionCount = present::dirtyRects(previousPresentValid_ ? &previousPresentFrame_ : nullptr,
                                          current,
                                          regions,
                                          kMaxPresentRects,
                                          platform_display::kWidth,
                                          platform_display::kHeight);
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
        splitDiffUs_ += esp_timer_get_time() - splitDiffStart;
#endif
        for (int i = 0; i < externalPresentDamageCount_; i++)
        {
          present::addRect(regions,
                           &regionCount,
                           kMaxPresentRects,
                           externalPresentDamage_[i],
                           platform_display::kWidth,
                           platform_display::kHeight);
        }
      }
#if defined(GEA_EXPERIMENTAL_BITMAP_ROW_DIFF) && GEA_EXPERIMENTAL_BITMAP_ROW_DIFF
      if (skipDiff) bitmapShadowValid_ = false;
#endif
      // Collapse several scattered dirty regions into one full-width band when that's
      // cheaper than flushing them individually. The band is re-rasterized from the
      // frame's commands (rasterFrameRows handles every command type), so this is NOT
      // restricted to circles — any content rides along. present()'s entry guard already
      // requires a full-screen opaque base (frameHasOpaqueBase), which is the real
      // correctness precondition: it guarantees the band can be rebuilt from scratch.
      // The remaining decision is pure geometry, mirroring the JSX dirty-region path:
      // take the band only when there are several regions AND the band it merges into
      // wouldn't flush far more than the regions' real combined area (else we'd be
      // re-sending mostly-unchanged pixels — a loss for a few small scattered updates).
      // An app that names its changed rows paints them itself, which costs far more
      // than one more window.
      if (regionCount >= 2 && !present::namesChangedRows(current.commands.front()))
      {
        long long sumArea = 0;
        int y0 = platform_display::kHeight;
        int y1 = -1;
        for (int i = 0; i < regionCount; i++)
        {
          if (!present::valid(regions[i]))
            continue;
          sumArea += present::area(regions[i]);
          if (regions[i].y0 < y0)
            y0 = regions[i].y0;
          if (regions[i].y1 > y1)
            y1 = regions[i].y1;
        }
        const long long bandArea =
            static_cast<long long>(platform_display::kWidth) * (y1 - y0 + 1);
        if (y0 <= y1 && sumArea > 0 && bandArea <= sumArea * 3)
        {
          regions[0] = present::clampAndAlign(
              present::Rect{0, y0, platform_display::kWidth - 1, y1},
              platform_display::kWidth,
              platform_display::kHeight);
          regionCount = 1;
        }
      }
      if (regionCount <= 0)
      {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        layerEnd_ = 0;
        layersValid_ = false;
#endif
        std::swap(previousPresentFrame_, current);
        previousPresentValid_ = true;
        lastPanelUpdateWasPresent_ = true;
        externalPresentDamageCount_ = 0;
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
        accountPresentSplit(0, 0); // no-op frame (nothing changed) — still counts toward the window
#endif
        return true;
      }

#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      prepareLayer(current);
      prepareBlend(current);
      if ((!layersValid_ || warmTop_) && presentScale_ == 1) retainPaint(current);
      if (fusedCount_ && !blendDone_) blendDone_ = xSemaphoreCreateBinary();
      if (!layerEnd_ && layerPixels_) releaseLayers();
      // Only a self-contained snapshot may outlive the calling frame. Keep
      // ownership on the app task. The next panel access drains the reader
      // before replacing previousPresentFrame_ or its cached backdrop.
      // A changing full-screen image is also a self-contained snapshot.
      // Let the panel task own the stream. Help blend the leading strips
      // here, then let it finish while the app produces its next frame.
      const bool transition = fusedCount_ && !layersValid_ && layerEnd_ && canStreamBatch(current);
      if (transition) lastDirtyRow_ = layerH - 1;
      if (layerEnd_ && (layersValid_ || transition) && !skipDiff && presentTask_ && presentAsyncOn_.load(std::memory_order_acquire)
          && !presentKeep_.load(std::memory_order_acquire))
      {
        std::swap(previousPresentFrame_, current);
        previousPresentValid_ = true;
        lastPanelUpdateWasPresent_ = true;
        externalPresentDamageCount_ = 0;
        canvas_.resetDirty();
        const bool updating = firstChangedRow_ < layerH;
        if (updating) xSemaphoreTake(layerReady_, 0);
        if (transition && !blendRequest_) blendRequest_ = xSemaphoreCreateBinary();
        const bool assist = transition && blendRequest_ && blendDone_;
        assisting_ = assist;
        streamBatch_ = true;
        presentBusy_.store(true, std::memory_order_release);
        xTaskNotifyGive(presentTask_);
        // The panel can start sending the unchanged top rows while we
        // rebuild lower layers. The first intersecting strip joins us.
        if (updating) {
          paintChanges(previousPresentFrame_);
          xSemaphoreGive(layerReady_);
        }
        if (assist) {
          for (;;) {
            xSemaphoreTake(blendRequest_, portMAX_DELAY);
            if (!assisting_) break;
            blendAhead(previousPresentFrame_);
          }
        }
        return true;
      }
      if (firstChangedRow_ < layerH) {
        paintChanges(current);
        firstChangedRow_ = layerH;
      }
#endif
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && !GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      // Only hand over owned primitives. extractFrame copied every circle,
      // including its color. The next present extracts into independent
      // storage before panel() joins the reader and permits another swap.
      using CommandType = platform_display::DisplayPresentCommandType;
      if (skipDiff && presentScale_ == 1 && presentAsyncOn_.load(std::memory_order_acquire) &&
          current.commands.size() > 1 && current.commands.front().type == CommandType::Clear &&
          std::all_of(current.commands.begin() + 1, current.commands.end(),
                      [](const auto &cmd) { return cmd.type == CommandType::FillCirclesRgb565; }) &&
          presentAsyncReady(true))
      {
        std::swap(previousPresentFrame_, current);
        previousPresentValid_ = true;
        lastPanelUpdateWasPresent_ = true;
        externalPresentDamageCount_ = 0;
        canvas_.resetDirty();
        circleBatch_ = true;
        presentBusy_.store(true, std::memory_order_release);
        xTaskNotifyGive(presentTask_);
        return true;
      }
#endif
      long long flushedPx = 0;
      for (int i = 0; i < regionCount; i++)
        flushedPx += present::area(regions[i]);

      flushStats_.callCount++;
      const int64_t profileStartUs = esp_timer_get_time();
      bool ok = true;
      for (int i = 0; i < regionCount; i++)
      {
        if (!presentRegion(regions[i], current))
        {
          ok = false;
          break;
        }
      }
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      // An aborted panel transfer can leave a prefetched slot unconsumed.
      if (takeBlend()) xSemaphoreGive(flushSlots_);
      blendReady_ = false;
#endif
      if (ok)
      {
        canvas_.resetDirty();
        if (skipDiff)
        {
          // Damage-all: store no previous-frame copy (the saving). Next present has no
          // baseline → it full-flushes once on settle, then the diff resumes from there.
          previousPresentValid_ = false;
        }
        else
        {
          std::swap(previousPresentFrame_, current);
          previousPresentValid_ = true;
        }
        // Set AFTER presentRegion's transmits: they route through
        // flushFramebufferRectFrom, which clears the flag.
        lastPanelUpdateWasPresent_ = true;
        externalPresentDamageCount_ = 0;
      }
#if defined(GEA_EXPERIMENTAL_BITMAP_ROW_DIFF) && GEA_EXPERIMENTAL_BITMAP_ROW_DIFF
      if (!ok) bitmapShadowValid_ = false;
#endif
      const int64_t flushUs = esp_timer_get_time() - profileStartUs;
      flushStats_.totalUs += flushUs;
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      accountPresentSplit(flushUs, flushedPx);
#endif
      return ok;
    }

    // [present.split] diagnostic: accumulate the present-path timing breakdown and dump
    // a per-frame average every 30 frames. extract/diff/flush are real work; drain/vsync
    // are waits. JS app compute is NOT here (it runs in the app callback before present) —
    // derive it as appnoflush (main perf line) minus extract+diff+drain+vsync.
    void accountPresentSplit(int64_t flushUs, long long flushedPx)
    {
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      splitFlushUs_ += flushUs;
      splitPx_ += flushedPx;
      if (++splitCount_ < 30)
        return;
      std::printf("[present.split] n=%d extract=%lldus diff=%lldus drain=%lldus vsync=%lldus flush=%lldus px=%lld | work(ex+diff+flush)=%lldus idle(drain+vsync)=%lldus\n"
                  "[flush.split]   raster: bg(fillRect)=%lldus(%d) circles(fillCircle)=%lldus(%d) | txkick=%lldus(%d) slotwait=%lldus tail=%lldus window=%lldus | region x0=%d w=%d(of %d) rows=%d drainPerChunk=%d [avg/frame over n=%d]\n",
                  splitCount_,
                  splitExtractUs_ / splitCount_, splitDiffUs_ / splitCount_,
                  splitDrainUs_ / splitCount_, splitVsyncUs_ / splitCount_,
                  splitFlushUs_ / splitCount_, splitPx_ / splitCount_,
                  (splitExtractUs_ + splitDiffUs_ + splitFlushUs_) / splitCount_,
                  (splitDrainUs_ + splitVsyncUs_) / splitCount_,
                  splitRasterClearUs_ / splitCount_, splitRasterClearN_ / splitCount_,
                  splitRasterFillUs_ / splitCount_, splitRasterFillN_ / splitCount_,
                  splitTxKickUs_ / splitCount_, splitTxKickN_ / splitCount_,
                  splitSlotWaitUs_ / splitCount_, splitCompleteWaitUs_ / splitCount_,
                  splitWindowUs_ / splitCount_,
                  splitRegionX0_, splitRegionW_, platform_display::kWidth, splitRegionRows_, splitDrainChunk_,
                  splitCount_);
      splitExtractUs_ = splitDiffUs_ = splitDrainUs_ = splitVsyncUs_ = splitFlushUs_ = 0;
      splitRasterClearUs_ = splitRasterFillUs_ = splitTxKickUs_ = 0;
      splitRasterClearN_ = splitRasterFillN_ = splitTxKickN_ = 0;
      splitSlotWaitUs_ = splitCompleteWaitUs_ = splitWindowUs_ = 0;
      splitPx_ = 0;
      splitCount_ = 0;
#else
      (void)flushUs;
      (void)flushedPx;
#endif
    }

    bool streamRect(int x, int y, int w, int h, platform_display::DisplayStreamRasterFn raster, void *user)
    {
      if (!raster || w <= 0 || h <= 0)
        return false;
      GEA_DISPLAY_SKIP_WHILE_ASLEEP(true);
      if (!panel().initialized() || !flushBuffers_[0] || !flushSlots_ || flushQueueDepth_ <= 0)
        return false;

      int x0 = x;
      int y0 = y;
      int x1 = x + w - 1;
      int y1 = y + h - 1;
#if GEA_EMBEDDED_RM690B0_PANEL
      const auto aligned = present::clampAndAlign(
          {x0, y0, x1, y1}, platform_display::kWidth, platform_display::kHeight);
      x0 = aligned.x0;
      y0 = aligned.y0;
      x1 = aligned.x1;
      y1 = aligned.y1;
#endif
      if (x0 < 0)
        x0 = 0;
      if (y0 < 0)
        y0 = 0;
      if (x1 >= platform_display::kWidth)
        x1 = platform_display::kWidth - 1;
      if (y1 >= platform_display::kHeight)
        y1 = platform_display::kHeight - 1;
      if (x0 > x1 || y0 > y1)
        return true;

      flushStats_.callCount++;
      const int64_t profileStartUs = esp_timer_get_time();
      const int width = x1 - x0 + 1;

#if GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
      const int totalRows = y1 - y0 + 1;
      bool streamFlush = false;
      if (totalRows > flushChunkRows_)
      {
#if GEA_EMBEDDED_DISPLAY_CO5300_RAMWRC_CONTINUE
        setFlushStage(FlushStage::StreamSetWindow, 0);
        const int64_t setWindowStartUs = esp_timer_get_time();
        streamFlush = panel().setWindow(x0, y0, x1, y1) == ESP_OK;
        flushStats_.setWindowUs += esp_timer_get_time() - setWindowStartUs;
        if (!streamFlush)
          ESP_LOGW(kTag, "CO5300 stream window setup failed, falling back to draw_bitmap");
#else
        setFlushStage(FlushStage::StreamSetWindow, 0);
        streamFlush = openColorStream(x0, y0, x1, y1, "stream");
#endif
      }
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH && GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS > 0
      int streamChunksSincePace = 0;
#endif
      for (int sent = 0; sent <= y1 - y0; sent += flushChunkRows_)
      {
        const int chunkRows = std::min(flushChunkRows_, y1 - y0 + 1 - sent);
        if (chunkRows <= 0)
          break;
        const int row = uploadRow(y0, y1, sent, chunkRows);

        const int pixelCount = width * chunkRows;
        setFlushDetail(x0, row, x1, row + chunkRows - 1, chunkRows, pixelCount);
        if (pixelCount > flushBufferCapacity_)
        {
          ESP_LOGE(kTag, "LCD stream chunk too large: %d > %d", pixelCount, flushBufferCapacity_);
          setFlushStage(FlushStage::Idle, 0);
          flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
          return false;
        }

        const int64_t slotWaitStartUs = esp_timer_get_time();
        setFlushStage(FlushStage::StreamWaitSlot, row);
        if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
        {
          ESP_LOGE(kTag, "LCD stream timed out waiting for slot");
          setFlushStage(FlushStage::Idle, 0);
          flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
          return false;
        }
        flushStats_.slotWaitUs += esp_timer_get_time() - slotWaitStartUs;

        std::uint16_t *buffer = flushBuffers_[flushBufferIndex_];
        flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
        setFlushStage(FlushStage::StreamRaster, row);
        const int64_t rasterStartUs = esp_timer_get_time();
        raster(buffer, width, chunkRows, x0, row, user);
        flushStats_.rasterUs += esp_timer_get_time() - rasterStartUs;

#if !GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
        const int64_t byteSwapStartUs = esp_timer_get_time();
        for (int i = 0; i < pixelCount; i++)
        {
          buffer[i] = pixel::byteSwap16(buffer[i]);
        }
        flushStats_.byteSwapUs += esp_timer_get_time() - byteSwapStartUs;
#endif

        const int64_t txStartUs = esp_timer_get_time();
        setFlushStage(FlushStage::StreamTx, row);
#if GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
        esp_err_t err;
        if (streamFlush)
        {
          const int command = row == y0 ? LCD_CMD_RAMWR : LCD_CMD_RAMWRC;
          err = panel().txColor(command, buffer, pixelCount * sizeof(std::uint16_t));
        }
        else
        {
          err = panel().drawBitmap(x0, row, x1 + 1, row + chunkRows, buffer);
        }
#else
        esp_err_t err = panel().drawBitmap(x0, row, x1 + 1, row + chunkRows, buffer);
#endif
        flushStats_.txUs += esp_timer_get_time() - txStartUs;
        flushStats_.chunkCount++;
        if (err != ESP_OK)
        {
          ESP_LOGE(kTag, "LCD stream failed: %s", esp_err_to_name(err));
          xSemaphoreGive(flushSlots_);
          setFlushStage(FlushStage::Idle, 0);
          flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
          return false;
        }

#if GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH && GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS > 0
        if (streamFlush)
        {
          streamChunksSincePace++;
          const int nextRow = row + chunkRows;
          if (streamChunksSincePace >= GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS && nextRow <= y1)
          {
            setFlushStage(FlushStage::StreamWaitComplete, row);
            const int64_t paceWaitStartUs = esp_timer_get_time();
            if (!waitForFlushComplete())
            {
              setFlushStage(FlushStage::Idle, 0);
              flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
              return false;
            }
            flushStats_.completeWaitUs += esp_timer_get_time() - paceWaitStartUs;
            streamChunksSincePace = 0;
          }
        }
#endif
      }

      setFlushStage(FlushStage::StreamWaitComplete, y0);
      const int64_t waitStartUs = esp_timer_get_time();
      if (!waitForFlushComplete())
      {
        setFlushStage(FlushStage::Idle, 0);
        flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
        return false;
      }
      flushStats_.completeWaitUs += esp_timer_get_time() - waitStartUs;
      flushStats_.pixelCount += width * (y1 - y0 + 1);
      flushOdometerPixels_.fetch_add(static_cast<std::uint64_t>(width * (y1 - y0 + 1)), std::memory_order_relaxed);
      flushOdometerCalls_.fetch_add(1, std::memory_order_relaxed);
      flushStats_.totalUs += esp_timer_get_time() - profileStartUs;
      addPresentDamageRect(x0, y0, x1, y1);
      setFlushStage(FlushStage::Idle, 0);
      return true;
    }

    void clear()
    {
      if (!frameBuffer_)
        return;
      clearNoFlush();
      flush();
      cursorRow_ = 0;
      cursorColumn_ = 0;
    }

    void clearNoFlush()
    {
      if (!frameBuffer_)
        return;
      previousPresentValid_ = false;
      canvas_.clear(kConsoleBackground);
      cursorRow_ = 0;
      cursorColumn_ = 0;
    }

    void print(const char *text)
    {
      if (!panel().initialized() || !frameBuffer_ || !text)
        return;
      for (const char *p = text; *p; p++)
      {
        if (*p == '\n')
        {
          flushRegion(0, cursorRow_ * platform_display::kConsoleGlyphHeight, platform_display::kWidth, platform_display::kConsoleGlyphHeight);
          newline();
          continue;
        }
        renderCharToFramebuffer(cursorColumn_, cursorRow_, *p);
        cursorColumn_++;
        if (cursorColumn_ >= platform_display::kConsoleColumns)
        {
          flushRegion(0, cursorRow_ * platform_display::kConsoleGlyphHeight, platform_display::kWidth, platform_display::kConsoleGlyphHeight);
          newline();
        }
      }
      if (cursorColumn_ > 0)
      {
        flushRegion(0, cursorRow_ * platform_display::kConsoleGlyphHeight, platform_display::kWidth, platform_display::kConsoleGlyphHeight);
      }
    }

    esp_err_t init()
    {
#if GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG && CONFIG_HEAP_TRACING_STANDALONE
      DisplayInitHeapTraceScope displayInitHeapTraceScope;
#endif
      ESP_LOGI(kTag,
               "Initializing %s QSPI display (logical=%dx%d native=%dx%d, %dx scale)",
               qspi_panel::qspiPanelDriverName(),
               logicalDisplayWidth(),
               logicalDisplayHeight(),
               platform_display::kNativeWidth,
               platform_display::kNativeHeight,
               platform_display::kConsoleFontScale);
      ESP_LOGI(kTag, "Panel flush mode: %s, QSPI clock: %d Hz", kFlushMode, kQspiPclkHz);

#if GEA_EMBEDDED_DISPLAY_BANDED_UI
      canvas_.bindPixels(nullptr, platform_display::kWidth, platform_display::kHeight);
      workerCanvas_.bindPixels(nullptr, platform_display::kWidth, platform_display::kHeight);
#else
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
      const std::size_t framebufferBytes =
          static_cast<std::size_t>(platform_display::kNativeWidth) * platform_display::kNativeHeight * sizeof(std::uint16_t);
#else
      const std::size_t framebufferBytes =
          static_cast<std::size_t>(kFramebufferStridePx) * platform_display::kHeight * sizeof(std::uint16_t);
#endif
      const std::size_t framebufferAllocBytes = (framebufferBytes + 63U) & ~static_cast<std::size_t>(63U);

      // Allocate framebuffer with 1 MB alignment so it lands on a known-good
      // PSRAM region for direct-PSRAM GDMA. The default 64-byte alignment
      // places frameBuffer_ in the very-low PSRAM range (~0x91b40), which
      // GDMA cannot read correctly when SPI bursts it as direct DMA — the
      // panel just receives all zeros (black screen) even though the data
      // is in PSRAM. Shifting frameBuffer_ past the first MB by aligning to
      // 1 MB makes direct PSRAM full-width work. Root cause is PSRAM-side
      // (likely bank/MMU-page boundary interaction with the GDMA burst
      // engine on the AHB path), not fixable in software except by avoiding
      // the bad addresses.
      frameBuffer_ = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(1024 * 1024, framebufferAllocBytes, MALLOC_CAP_SPIRAM));
      if (!frameBuffer_)
      {
        ESP_LOGE(kTag, "Failed to allocate framebuffer in PSRAM");
        return ESP_ERR_NO_MEM;
      }
      primaryFrameBuffer_ = frameBuffer_;
      std::memset(frameBuffer_, 0, framebufferAllocBytes);
      // Canvas sees the logical panel width (kWidth) but uses
      // kFramebufferStridePx for row arithmetic. Clip bounds, dirty rect, and
      // width() all return the panel width; only pixel indexing uses the
      // stride. This keeps the framework's coordinate system untouched.
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
      bindCanvasesForActiveOrientation();
#else
      canvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
      workerCanvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
#endif
      ESP_LOGI(kTag,
               "Framebuffer allocated: %d bytes in PSRAM (stride=%d px, %s)",
               static_cast<int>(framebufferBytes),
               kFramebufferStridePx,
               kFramebufferStrideMode);
      ESP_LOGI(kTag,
               "Framebuffer source: ptr=%p external=%d dma_capable=%d align64=%d",
               frameBuffer_,
               esp_ptr_external_ram(frameBuffer_) ? 1 : 0,
               esp_ptr_dma_capable(frameBuffer_) ? 1 : 0,
               (reinterpret_cast<std::uintptr_t>(frameBuffer_) & 63U) == 0 ? 1 : 0);

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE
      directPsramStaticTxProbe_ = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(64, framebufferAllocBytes, MALLOC_CAP_SPIRAM));
      if (!directPsramStaticTxProbe_)
      {
        ESP_LOGE(kTag, "Failed to allocate direct PSRAM TX probe buffer");
        return ESP_ERR_NO_MEM;
      }
      fillDirectPsramStaticTxProbe();
      ESP_LOGW(kTag,
               "Direct PSRAM static TX probe enabled: direct LCD flushes use immutable PSRAM source ptr=%p",
               directPsramStaticTxProbe_);
#endif

#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
      backFrameBuffer_ = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(64, framebufferAllocBytes, MALLOC_CAP_SPIRAM));
      if (!backFrameBuffer_)
      {
        ESP_LOGW(kTag,
                 "Failed to allocate second framebuffer for double-buffer mode; "
                 "falling back to single-buffer pipeline");
      }
      else
      {
        std::memset(backFrameBuffer_, 0, framebufferAllocBytes);
        ESP_LOGI(kTag,
                 "Double-buffer enabled: 2 x %d bytes PSRAM (padded stride for GDMA)",
                 static_cast<int>(framebufferBytes));
      }
      // async_memcpy install is deferred to AFTER panel().init() below.
      //
      // Why: the M2M trigger allocator picks the lowest free instance bit from
      // a mask shared with real peripheral types. Installing first would claim
      // bit 0, which collides with SPI2's instance_id (also 0) when the LCD
      // SPI driver tries to bind its GDMA channel. The SPI driver ignores
      // gdma_connect's return value, so the conflict silently breaks panel
      // output — no SPI trigger means DMA never fires, screen stays blank.
      //
      // Installing after panel init means SPI2 grabs bit 0 first; M2M picks
      // the next free bit (1+). No conflict, panel works, GDMA works.
#endif

#endif  // GEA_EMBEDDED_DISPLAY_BANDED_UI
      qspi_panel::QspiPanelConfig config{};
      config.spiHost = gea::platform::board::display.spiHost;
      config.pinCs = gea::platform::board::display.cs;
      config.pinPclk = gea::platform::board::display.pclk;
      config.pinData0 = gea::platform::board::display.data0;
      config.pinData1 = gea::platform::board::display.data1;
      config.pinData2 = gea::platform::board::display.data2;
      config.pinData3 = gea::platform::board::display.data3;
      config.pinReset = gea::platform::board::display.reset;
      config.qspiPclkHz = kQspiPclkHz;
      // max_transfer_sz sizes the SPI bus DMA-descriptor pool, NOT the per-
      // transaction cap (that's hardware: 32KB / 2^18 bits). At 1x it holds
      // exactly one 65.6KB chunk's descriptors, so a second chunk can't be queued
      // until the first's DMA frees them — the SPI stalls between chunks (~22MB/s
      // effective vs 40MB/s peak). 4x gives descriptors for several chunks so the
      // CPU queues ahead and the DMA streams continuously. Costs only ~KB of
      // descriptors (no bounce buffer — our flush buffers are DMA-capable SRAM).
      config.maxTransferBytes = kPanelMaxTransferBytes * 8;
      config.transactionQueueDepth = kSpiTransactionQueueDepth;
      config.onColorTransferDone = &DisplayBackend::flushDoneCallback;
      config.callbackContext = this;

#if GEA_BOARD_PREPARE_DISPLAY_PANEL
      // A board whose panel reset is not a GPIO -- behind an I2C expander, say
      // -- supplies prepareDisplayPanel() to pulse it here. Such a panel only
      // accepts its init sequence after that reset, and a QSPI write reports
      // success either way, so without this the screen stays dark while every
      // log line says the display came up.
      gea::platform::board::prepareDisplayPanel();
#endif

      const esp_err_t panelErr = panel().init(config);
      if (panelErr != ESP_OK)
      {
        return panelErr;
      }
      setBrightness(brightness_);
      setupTeVsync();
#if GEA_EMBEDDED_DISPLAY_PANEL_POWER
      setupPanelPowerManagement();
#endif

#if GEA_BOARD_PANEL_BRINGUP_FILL
      // Bring-up only: paint a solid band straight through the panel binding,
      // bypassing the canvas and the damage tracker. It answers one question a
      // new board's logs cannot -- whether the QSPI path really reaches the
      // glass -- because every call above reports success whether or not the
      // panel is listening.
      {
        constexpr int kRows = 32;
        const int width = platform_display::kNativeWidth;
        auto *row = static_cast<std::uint16_t *>(
            heap_caps_malloc(static_cast<std::size_t>(width) * kRows * sizeof(std::uint16_t), MALLOC_CAP_DMA));
        if (row)
        {
          for (int i = 0; i < width * kRows; ++i) row[i] = 0xF800;  // red, RGB565
          const esp_err_t fill = panel().drawBitmap(0, 0, width, kRows, row);
          ESP_LOGW(kTag, "bring-up fill %dx%d -> %s", width, kRows, esp_err_to_name(fill));
          // Parameter writes drain queued color DMA before freeing its source buffer.
          const esp_err_t drain = panel().setBrightness(brightness_);
          ESP_LOGW(kTag, "bring-up fill drain -> %s", esp_err_to_name(drain));

          heap_caps_free(row);
        }
        else
        {
          ESP_LOGW(kTag, "bring-up fill: no DMA memory");
        }
      }
#endif

#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
      // Now that SPI2 has claimed peripheral instance 0 in the GDMA in-use
      // mask, the async_memcpy install will pick a non-conflicting M2M
      // trigger ID. Burst=32 is empirically stable in this install order
      // (burst=64 panics in gdma_ll_tx_set_burst_size — unexplained).
      async_memcpy_config_t mcpConfig = ASYNC_MEMCPY_DEFAULT_CONFIG();
      mcpConfig.backlog = 4;
      mcpConfig.dma_burst_size = kAsyncMemcpyBurstBytes;
      const esp_err_t mcpErr = esp_async_memcpy_install_gdma_ahb(&mcpConfig, &asyncMemcpy_);
      if (mcpErr != ESP_OK)
      {
        ESP_LOGW(kTag,
                 "async_memcpy install failed (%s); scrollRect will use CPU memcpy",
                 esp_err_to_name(mcpErr));
        asyncMemcpy_ = nullptr;
      }
      else
      {
        asyncMemcpyDoneSem_ = xSemaphoreCreateBinary();
        if (!asyncMemcpyDoneSem_)
        {
          ESP_LOGW(kTag, "async_memcpy semaphore alloc failed; uninstalling driver");
          esp_async_memcpy_uninstall(asyncMemcpy_);
          asyncMemcpy_ = nullptr;
        }
        else
        {
          ESP_LOGI(kTag,
                   "async_memcpy installed for scrollRect (AHB GDMA, burst=%d)",
                   static_cast<int>(mcpConfig.dma_burst_size));
        }
      }
#endif

      // Claim the minimum viable flush staging NOW, while the panel is the only
      // thing that has asked for internal DMA RAM. Everything that competes for it
      // — the WiFi driver's static RX frames, the BT controller, the HTTP server —
      // comes up after this point and never gives any of it back, so a pipeline
      // first requested at Display::start() can find nothing left and the device
      // boots to a dark panel with a perfectly correct framebuffer behind it.
      // start() still asks for the board's full profile; this only guarantees a
      // floor it can fall back to.
      const esp_err_t floorErr = configureFlushPipeline(kFlushChunkMin, 1);
      if (floorErr != ESP_OK)
      {
        ESP_LOGW(kTag, "LCD flush floor unavailable at init: %s", esp_err_to_name(floorErr));
      }

      // Then grow to the board's profile immediately, instead of leaving that to
      // start(). The floor above is a 2-row, 1-DEEP pipeline, and 1-deep is not
      // merely slower: it disables the color-stream path (which requires depth >= 2)
      // and the rotated flush then times out waiting for a slot, so the panel paints
      // NOTHING while the pipeline sits there. An app whose own native bring-up
      // paints before the runtime reaches start() -- the NAM pedalboard mounts its
      // panel UI during gea_init, on a boot where the amp graph has already taken
      // most of the internal RAM -- therefore spends that whole window flushing into
      // 1000ms timeouts and never gets far enough for start() to lift it.
      // configureFlushPipeline descends through every smaller candidate and, if all
      // of them fail, re-takes the configuration that was live on entry, so asking
      // for the profile here can only improve on the floor we just claimed.
      const esp_err_t profileErr = configureFlushPipeline(requestedFlushChunkRows_, requestedFlushQueueDepth_);
      if (profileErr != ESP_OK)
      {
        ESP_LOGW(kTag, "LCD flush profile unavailable at init: %s", esp_err_to_name(profileErr));
      }

      ESP_LOGI(kTag, "Display panel ready (%d cols x %d rows)", platform_display::kConsoleColumns, platform_display::kConsoleRows);
      return ESP_OK;
    }

    esp_err_t start()
    {
      if (!panel().initialized() || (!GEA_EMBEDDED_DISPLAY_BANDED_UI && !frameBuffer_))
      {
        return ESP_ERR_INVALID_STATE;
      }

      const esp_err_t flushErr = configureFlushPipeline(requestedFlushChunkRows_, requestedFlushQueueDepth_);
      if (flushErr != ESP_OK)
      {
        return flushErr;
      }

      if (!displayOn_)
      {
        const esp_err_t onErr = panel().setDisplayOn(true);
        if (onErr != ESP_OK)
        {
          ESP_LOGE(kTag, "display on failed: %s", esp_err_to_name(onErr));
          return onErr;
        }
        displayOn_ = true;
      }

      int x0;
      int y0;
      int x1;
      int y1;
      if (!canvas_.dirty(&x0, &y0, &x1, &y1))
      {
        canvas_.markDirty(0, 0, logicalDisplayWidth() - 1, logicalDisplayHeight() - 1);
      }
      flush();
      if (!waitForFlushComplete())
      {
        return ESP_ERR_TIMEOUT;
      }

      ESP_LOGI(kTag, "Display ready (%d cols x %d rows)", platform_display::kConsoleColumns, platform_display::kConsoleRows);
      return ESP_OK;
    }

    gea::framework::graphics::Canvas *canvas()
    {
      return &replayCanvas();
    }

    // A frame kept for captures keeps its painter too, and with it everything
    // the painter can reach. Once other pixels cover it that is only a leak.
    void forgetPresentedPainter()
    {
      auto &commands = previousPresentFrame_.commands;
      if (!lastPanelUpdateWasPresent_ || commands.empty() || !commands.front().painter)
        return;
      previousPresentFrame_.clear();
      previousPresentValid_ = false;
    }

    bool copySnapshotRgb565(std::uint16_t *dst, int pixelCapacity, int *width, int *height, bool presented)
    {
      const int logicalWidth = logicalDisplayWidth();
      const int logicalHeight = logicalDisplayHeight();
      if (!dst || !frameBuffer_ || pixelCapacity < logicalWidth * logicalHeight)
        return false;
      if (presented && !waitForFlushComplete())
        return false;

      // Display-backed canvas fast path: present() DMAs canvas commands
      // straight to the panel and the CPU framebuffer never sees them, so a
      // framebuffer copy would return the stale boot frame forever. Rebuild
      // the snapshot from the retained last-presented frame instead (callers
      // hold AppState::lock(), so the frame task isn't mutating it; bitmap
      // pointers reference live image-store slots).
      if (lastPanelUpdateWasPresent_ && previousPresentValid_)
      {
        present::rasterFrameRowsStrided(dst,
                                        logicalWidth,
                                        0,
                                        logicalWidth,
                                        0,
                                        logicalHeight,
                                        logicalHeight,
                                        previousPresentFrame_);
        const int pixelCount = logicalWidth * logicalHeight;
        for (int i = 0; i < pixelCount; i++)
          dst[i] = pixel::toRgb565(dst[i]);
        if (width)
          *width = logicalWidth;
        if (height)
          *height = logicalHeight;
        return true;
      }

      const std::uint16_t *source = frameBuffer_;
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      // Only while presenting asynchronously: a synchronous flush sends
      // frameBuffer_, and presentBuffer_ keeps the last async frame.
#if GEA_UPLOAD_UNDERLAY
      if (presented && underlayStale_)
        source = presentBuffer_;
      else
#endif
      if (presented && presentTask_ && lastUploadSwapped_ && presentAsyncOn_.load(std::memory_order_acquire))
      {
        waitPresentIdleUnlessPresenter();
        source = presentBuffer_;
      }
#endif
#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
      if (presented && backFrameBuffer_)
        source = backFrameBuffer_;
#else
      (void)presented;
#endif

      if (width)
        *width = logicalWidth;
      if (height)
        *height = logicalHeight;

      for (int y = 0; y < logicalHeight; y++)
      {
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
        if (softwareLandscapeActive())
        {
          for (int x = 0; x < logicalWidth; x++)
          {
            const int physicalRow = platform_display::kNativeHeight - 1 - x;
            dst[y * logicalWidth + x] =
                pixel::toRgb565(source[physicalRow * platform_display::kNativeWidth + y]);
          }
          continue;
        }
#endif
        const int physRow = sourceFramebufferRow(source, y);
        const std::uint16_t *row =
            &source[physRow * physicalFramebufferStridePixels()];
        for (int x = 0; x < logicalWidth; x++)
        {
          dst[y * logicalWidth + x] = pixel::toRgb565(row[x]);
        }
      }
      return true;
    }

    int countNonBlackPixels(bool presented)
    {
      if (!frameBuffer_)
        return 0;
      if (presented && !waitForFlushComplete())
        return 0;

      const std::uint16_t *source = frameBuffer_;
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      // Only while presenting asynchronously: a synchronous flush sends
      // frameBuffer_, and presentBuffer_ keeps the last async frame.
#if GEA_UPLOAD_UNDERLAY
      if (presented && underlayStale_)
        source = presentBuffer_;
      else
#endif
      if (presented && presentTask_ && lastUploadSwapped_ && presentAsyncOn_.load(std::memory_order_acquire))
      {
        waitPresentIdleUnlessPresenter();
        source = presentBuffer_;
      }
#endif
#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
      if (presented && backFrameBuffer_)
        source = backFrameBuffer_;
#else
      (void)presented;
#endif

      int count = 0;
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
      const int pixelCount = platform_display::kNativeWidth * platform_display::kNativeHeight;
      for (int i = 0; i < pixelCount; ++i)
      {
        if (pixel::toRgb565(source[i]) != 0)
          count++;
      }
#else
      for (int y = 0; y < platform_display::kHeight; y++)
      {
        const int physRow = sourceFramebufferRow(source, y);
        const std::uint16_t *row = &source[physRow * kFramebufferStridePx];
        for (int x = 0; x < platform_display::kWidth; x++)
        {
          if (pixel::toRgb565(row[x]) != 0)
            count++;
        }
      }
#endif
      return count;
    }

    void setWorldOverlay(const std::uint16_t *pixels, int width, int height, int panelTop, int panelHeight)
    {
      worldPixels_ = pixels;
      worldWidth_ = width;
      worldHeight_ = height;
      worldPanelTop_ = panelTop;
      worldPanelHeight_ = panelHeight;
      worldScrollX_ = 0;
    }

    void setWorldScroll(int scrollX)
    {
      worldScrollX_ = scrollX;
    }

    void setPixel(int x, int y, std::uint16_t color) { replayCanvas().fillRect(x, y, 1, 1, color); }
    void fillRect(int x, int y, int w, int h, std::uint16_t color)
    {
      auto &targetCanvas = replayCanvas();
      if (targetCanvas.globalAlpha() == 255)
      {
        targetCanvas.fillRectOpaque(x, y, w, h, color);
        return;
      }
      targetCanvas.fillRect(x, y, w, h, color);
    }
    void resetScrollRegion()
    {
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
      regionY_ = 0;
      regionH_ = 0;
      scrollOffsetY_ = 0;
      canvas_.setScrollRegion(0, 0, 0);
#endif
    }

    void scrollRect(int x, int y, int w, int h, int dx, int dy)
    {
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
      // Full-width vertical scroll (any rect height): no pixels move. We
      // rotate the logical → physical FB row mapping within the rect by dy.
      // The framework draws the newly-exposed strip via replayDisplayRegion;
      // those writes land at translated rows. Untouched FB rows inside the
      // region keep their old content, which represents the prior frame's
      // logical rows — under the new offset, they slide into their new
      // on-screen positions. Mark the rect dirty so flush sends the rotated
      // view.
      //
      // Sub-rect scrolls (e.g. a list pinned below a header) work as long
      // as the scroll container spans the full panel width — the row
      // translation only kicks in for rows inside [y, y+h).
      if (dx == 0 && dy != 0 && x == 0 && w >= logicalDisplayWidth() && h > 0 &&
          y >= 0 && y + h <= logicalDisplayHeight())
      {
        // If the active region changed (different rect), reset the offset:
        // the prior rotation belonged to a different rect and would be junk
        // applied to a new region.
        if (regionY_ != y || regionH_ != h)
        {
          regionY_ = y;
          regionH_ = h;
          scrollOffsetY_ = 0;
        }
        scrollOffsetY_ -= dy;
        scrollOffsetY_ %= regionH_;
        if (scrollOffsetY_ < 0)
          scrollOffsetY_ += regionH_;
        canvas_.setScrollRegion(regionY_, regionH_, scrollOffsetY_);
        canvas_.markDirty(0, y, logicalDisplayWidth() - 1, y + h - 1);
        return;
      }
#endif
#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
      if (backFrameBuffer_ && frameBuffer_)
      {
        // Read source pixels from backFrameBuffer_ (= last-drawn frame, the
        // content that's currently on the panel) and write into frameBuffer_
        // (= the canvas-bound buffer being prepared for the next frame).
        // The active draw buffer was the SPI source two frames ago, so its
        // current content is stale and unusable as a scroll source.
        scrollRectCrossBuffer(backFrameBuffer_, frameBuffer_, x, y, w, h, dx, dy);
        return;
      }
#endif
      canvas_.scrollRect(x, y, w, h, dx, dy);
    }
    // All per-pixel drawing routes through replayCanvas() so the 2nd-core worker
    // draws into ITS band-canvas (own clip = bottom band, own dirty) — not the main
    // canvas (whose clip is the top band). On the main core replayCanvas()==canvas_,
    // so single-core behavior is unchanged. (Without this, the worker's backdrop-clear
    // blit + labels were clipped to the top band → stale pixels below the split line.)
    void strokeRect(int x, int y, int w, int h, std::uint16_t color) { replayCanvas().strokeRect(x, y, w, h, color); }
    void fillCircle(int cx, int cy, int r, std::uint16_t color) { replayCanvas().fillCircle(cx, cy, r, color); }
    void strokeCircle(int cx, int cy, int r, std::uint16_t color) { replayCanvas().strokeCircle(cx, cy, r, color); }
    void drawLine(int x0, int y0, int x1, int y1, std::uint16_t color) { replayCanvas().drawLine(x0, y0, x1, y1, color); }
    void drawArc(int cx, int cy, int r, int startDeg, int endDeg, std::uint16_t color) { replayCanvas().drawArc(cx, cy, r, startDeg, endDeg, color); }
    void fillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, std::uint16_t color) { replayCanvas().fillTriangle(x0, y0, x1, y1, x2, y2, color); }
    void drawText(const char *text, int x, int y, std::uint16_t color, float scale) { replayCanvas().drawText(text, x, y, color, scale); }
    void drawTextFont(const char *text, int x, int y, std::uint16_t color, int fontId)
    {
#ifdef GEA_EMBEDDED_HAS_GENERATED_FONTS
      replayCanvas().drawTextFont(text, x, y, color, fontId);
#else
      (void)text;
      (void)x;
      (void)y;
      (void)color;
      (void)fontId;
#endif
    }
    void drawTextFontFamily(const char *text, int x, int y, std::uint16_t color, int familyId, int sizePx)
    {
#ifdef GEA_EMBEDDED_HAS_GENERATED_FONTS
      replayCanvas().drawTextFontFamily(text, x, y, color, familyId, sizePx);
#else
      (void)text;
      (void)x;
      (void)y;
      (void)color;
      (void)familyId;
      (void)sizePx;
#endif
    }
    void fillRoundedRect(int x, int y, int w, int h, int tl, int tr, int br, int bl, std::uint16_t color) { replayCanvas().fillRoundedRect(x, y, w, h, tl, tr, br, bl, color); }
    void fillRoundedRectBoxesRgb565(const std::int16_t *xs, const std::int16_t *ys, int count,
                                    int w, int h, int tl, int tr, int br, int bl,
                                    const std::uint16_t *colors)
    {
      replayCanvas().fillRoundedRectBoxesRgb565(xs, ys, count, w, h, tl, tr, br, bl, colors);
    }
    void strokeRoundedRect(int x, int y, int w, int h, int tl, int tr, int br, int bl, int lineWidth, std::uint16_t color) { replayCanvas().strokeRoundedRect(x, y, w, h, tl, tr, br, bl, lineWidth, color); }
    void blitImage(const gea::framework::graphics::pixel::native_t *src, const std::uint8_t *alpha, int srcWidth, int srcHeight, int dx, int dy) { replayCanvas().drawImage(src, alpha, srcWidth, srcHeight, dx, dy); }
    void blitImageScaled(const gea::framework::graphics::pixel::native_t *src, const std::uint8_t *alpha, int srcWidth, int srcHeight, int dx, int dy, int dstWidth, int dstHeight)
    {
      auto &canvas = replayCanvas();
#if SOC_PPA_SUPPORTED && !GEA_PIXEL_STORAGE_PACKED
      // The PPA scales an opaque image into the full-frame canvas (not the
      // worker's band); anything else is the CPU resampler.
      if (!alpha && !onWorkerCore()) {
        if (gea::platform::display::ppa::scaledBlit(canvas, platform_display::kWidth, platform_display::kHeight, src, srcWidth, srcHeight, dx, dy, dstWidth, dstHeight))
          return;
      }
#endif
      canvas.drawImage(src, alpha, srcWidth, srcHeight, dx, dy, dstWidth, dstHeight);
    }

  private:
#if GEA_EMBEDDED_UI_STATE_DYNAMIC_INIT
    // Not defaulted and never inlined: with the constant member initializers
    // folded in, the backend is a .data object, and .data is internal RAM. A
    // dynamic initializer keeps it in .bss for the external-RAM sweep (see
    // ui/state_init.h). Nothing in it is DMA'd: the flush buffers it points
    // at are allocated separately with MALLOC_CAP_DMA.
    __attribute__((noinline)) DisplayBackend() {}
#else
    DisplayBackend() = default;
#endif

    static bool IRAM_ATTR flushDoneCallback(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *eventData, void *userContext)
    {
      (void)io;
      (void)eventData;
      auto *self = static_cast<DisplayBackend *>(userContext);
      if (!self || !self->flushSlots_)
        return false;
      gCompletedDisplayChunks.fetch_add(1, std::memory_order_relaxed);
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      // TEMP wire probe (gea3d present-path work): per-chunk DMA completion
      // timestamps; paired with kick timestamps to derive real chunk service
      // time under load with zero flow change.
      if (self->splitProbeArm_ && self->splitDoneN_ < kSplitProbeSlots)
      {
        // Non-compound increment: '++' on a volatile-qualified type is deprecated
        // under C++20 (-Werror=volatile).
        const int n = self->splitDoneN_;
        self->splitDoneTs_[n] = esp_timer_get_time();
        self->splitDoneN_ = n + 1;
      }
#endif
      BaseType_t needYield = pdFALSE;
      xSemaphoreGiveFromISR(self->flushSlots_, &needYield);
      return needYield == pdTRUE;
    }

    // --- TE / vsync -----------------------------------------------------------
    // The CO5300 pulses its TE line at the start of vertical blanking (TEON is
    // enabled in the panel init). On each edge the ISR posts one frame to the scheduler
    // (the single frame clock when TE-sync is on) and releases teSync_.
    // NOT IRAM_ATTR: the GPIO ISR service is installed with flag 0 (non-IRAM), so this
    // handler never runs while flash cache is disabled — it may live in flash and call
    // flash-resident helpers (FrameScheduler::notifyVsyncFromISR). Keeping IRAM_ATTR here
    // forced an l32r literal load to that flash function → "dangerous relocation" link error.
    static void teEdgeIsr(void *arg)
    {
      auto *self = static_cast<DisplayBackend *>(arg);
      if (!self || !self->teSync_)
        return;
      const int64_t nowUs = esp_timer_get_time();
      const int64_t dt = nowUs - self->lastTeUs_;
      if (self->lastTeUs_ != 0 && dt > 10000 && dt < 25000)
        self->tePeriodUs_ += (dt - self->tePeriodUs_) / 8;
      // Interrupt latency only ever makes an edge look late, and one late
      // timestamp would misplace the scan for a whole frame's tear-free
      // start (presentTeGate). Near the predicted edge, move toward it
      // slowly instead of jumping.
      const int64_t predicted = self->lastTeUs_ + self->tePeriodUs_;
      if (self->lastTeUs_ != 0 && nowUs > predicted - 3000 && nowUs < predicted + 3000)
        self->lastTeUs_ = predicted + (nowUs - predicted) / 8;
      else
        self->lastTeUs_ = nowUs;
      // Single-clock: when TE-sync is on, the TE edge IS the frame producer — post one
      // (coalesced) frame to the scheduler. The scheduler's own timer steps out (see
      // queueFrameEvent), so the panel TE is the only frame clock. The semaphore give
      // below is kept as a harmless legacy signal (waitForVsync is no longer in the
      // present path when TE drives), so nothing else that may take it is starved.
      if (self->vsyncEnabled_)
        gea::framework::services::FrameScheduler::notifyVsyncFromISR();
      BaseType_t needYield = pdFALSE;
      xSemaphoreGiveFromISR(self->teSync_, &needYield);
      if (needYield == pdTRUE)
        portYIELD_FROM_ISR();
    }

    void setupTeVsync()
    {
      const gpio_num_t te = gea::platform::board::display.te;
      if (te == GPIO_NUM_NC)
        return; // board does not route TE
      teSync_ = xSemaphoreCreateBinary();
      if (!teSync_)
      {
        ESP_LOGW(kTag, "TE vsync: semaphore alloc failed; tearing-sync disabled");
        return;
      }
      gpio_config_t cfg = {};
      // `te` is a real GPIO here (GPIO_NUM_NC handled by the early return above),
      // but on boards where board::display.te is a constexpr GPIO_NUM_NC the
      // compiler still constant-folds this otherwise-unreachable shift and
      // -Werror=shift-count-overflow rejects `1ULL << (unsigned)-1`. Mask the
      // count to 0-63: a no-op for real pins (all < 64), and a defined (unused)
      // value on the dead NC path. Without this, any app fails to compile on a
      // TE-less board (e.g. amoled-1.8).
      cfg.pin_bit_mask = 1ULL << (static_cast<unsigned>(te) & 63u);
      cfg.mode = GPIO_MODE_INPUT;
      cfg.pull_up_en = GEA_BOARD_DISPLAY_TE_PULLUP ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
      cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
      cfg.intr_type = GPIO_INTR_POSEDGE; // TE asserts high at VBlank start
      if (gpio_config(&cfg) != ESP_OK)
      {
        ESP_LOGW(kTag, "TE vsync: gpio_config(GPIO%d) failed; disabled", static_cast<int>(te));
        vSemaphoreDelete(teSync_);
        teSync_ = nullptr;
        return;
      }
      // The touch driver may already own the ISR service; INVALID_STATE = already installed.
      const esp_err_t isrErr = gpio_install_isr_service(0);
      if (isrErr != ESP_OK && isrErr != ESP_ERR_INVALID_STATE)
        ESP_LOGW(kTag, "TE vsync: gpio_install_isr_service failed (%s)", esp_err_to_name(isrErr));
      if (gpio_isr_handler_add(te, &DisplayBackend::teEdgeIsr, this) != ESP_OK)
      {
        ESP_LOGW(kTag, "TE vsync: isr_handler_add(GPIO%d) failed; disabled", static_cast<int>(te));
        vSemaphoreDelete(teSync_);
        teSync_ = nullptr;
        return;
      }
      // Vsync starts off; setVSync(true) arms the interrupt. The sync-upload
      // gate (syncTeGate) is on by default, so the edge stays armed for it.
      armTeInterrupt();
      // Lead time: fire TE ~kVsyncLeadLines before the frame's last line so the
      // host has time to write the NEXT frame's top rows into GRAM before scanout
      // wraps to row 0 — closes the residual top-row tear that a pure VBlank TE
      // leaves (the TE→first-write latency races scanout at the very top). Tune
      // up if the top still tears, down if a tear appears lower.
      // Lead widened from 80→120 lines (~2.6ms→~4ms) because the single-clock path no
      // longer flushes AT the TE edge — the TE triggers the frame, then ~1.4ms of compute
      // runs before the GRAM write begins. The wider lead keeps that write comfortably
      // ahead of scanout (tear-free) despite the compute delay + frame-to-frame jitter.
      // Allow for a late DMA completion (up to 3.2 ms at 60 Hz).
      constexpr int kVsyncLeadLines = 120 + (GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM ? platform_display::kHeight / 5 : 0);
      // Coherent bands follow scanout, so start compute at row zero.
      // A lead intended for writing ahead of scanout would put fast and
      // recycling frames on opposite sides of the row-zero deadline.
      const int tearLine = GEA_EMBEDDED_DISPLAY_COHERENT_BANDS ? 0 : platform_display::kHeight - kVsyncLeadLines;
      if (panel().setTearScanline(tearLine) != ESP_OK)
        ESP_LOGW(kTag, "TE vsync: set tear scanline %d failed", tearLine);
      else
        teLine_ = tearLine;
      ESP_LOGI(kTag, "TE vsync enabled on GPIO%d (tear scanline %d)", static_cast<int>(te), tearLine);
    }

    // Block until the next TE (VBlank) edge, with a >1-frame timeout fallback so a
    // missing/garbled TE can never freeze presentation. No-op if TE isn't wired.
    void waitForVsync()
    {
      if (!teSync_)
        return;
      xSemaphoreTake(teSync_, 0); // drop any edge that arrived since last frame
      xSemaphoreTake(teSync_, pdMS_TO_TICKS(25));
    }

    qspi_panel::QspiPanel &panel()
    {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      waitPresentIdleUnlessPresenter();
#endif
      endPresentTail();
      return qspi_panel::qspiPanel();
    }

    bool onPresentTask() const
    {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      return presentTask_ && xTaskGetCurrentTaskHandle() == presentTask_;
#else
      return false;
#endif
    }

#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
    // Any task but the present task waits for an in-flight present to finish
    // before it touches the panel, the flush slots or the presented buffer.
    struct BackdropOverlay
    {
      int x = 0, y = 0, w = 0, h = 0;
      std::uint16_t color = 0;
      int alpha = 0;
      bool operator==(const BackdropOverlay &o) const
      {
        return x == o.x && y == o.y && w == o.w && h == o.h && color == o.color && alpha == o.alpha;
      }
    };
    static constexpr int kBackdropOverlays = 4;
    struct Backdrop
    {
      int id = -1;
      const std::uint16_t *pixels = nullptr;
      int width = 0;
      int height = 0;
      int dx = 0;
      int dy = 0;
      int overlays = 0;
      BackdropOverlay overlay[kBackdropOverlays];
      bool same(const Backdrop &other) const
      {
        return id >= 0 && id == other.id && pixels == other.pixels && width == other.width &&
               height == other.height && dx == other.dx && dy == other.dy;
      }
      bool sameWithOverlays(const Backdrop &other) const
      {
        if (!same(other) || overlays != other.overlays)
          return false;
        for (int i = 0; i < overlays; i++)
          if (!(overlay[i] == other.overlay[i]))
            return false;
        return true;
      }
    };
    void waitPresentIdleUnlessPresenter()
    {
      if (!presentTask_ || xPortInIsrContext() || xTaskGetCurrentTaskHandle() == presentTask_)
        return;
      while (presentBusy_.load(std::memory_order_acquire))
        xSemaphoreTake(presentIdle_, pdMS_TO_TICKS(5));
    }

    static bool IRAM_ATTR presentMcpDoneCb(async_memcpy_handle_t, async_memcpy_event_t *, void *arg)
    {
      BaseType_t woken = pdFALSE;
      xSemaphoreGiveFromISR(static_cast<DisplayBackend *>(arg)->presentMcpDone_, &woken);
      return woken == pdTRUE;
    }

    // Present task only: a GDMA copy out of the PSRAM framebuffer. It moves
    // the frame into the SPI staging buffers without streaming 460 KB a frame
    // through the data cache the drawing core shares. False when the CPU
    // must copy (no channel, another task, or the transfer failed).
    bool presentDmaCopy(void *dst, const void *src, std::size_t n)
    {
      if (!presentMcp_ || n < 256 || xTaskGetCurrentTaskHandle() != presentTask_)
        return false;
      if (esp_async_memcpy(presentMcp_, dst, const_cast<void *>(src), n, &DisplayBackend::presentMcpDoneCb, this) == ESP_OK &&
          xSemaphoreTake(presentMcpDone_, pdMS_TO_TICKS(100)) == pdTRUE)
        return true;
      ESP_LOGW(kTag, "framebuffer GDMA copy failed; copying with the CPU from now on");
      presentMcp_ = nullptr;
      return false;
    }

    bool externalPresenter_ = false;
#if !GEA_EMBEDDED_DISPLAY_LAYER_CACHE
    bool circleBatch_ = false;
    int circleFrames_ = 0;
    int64_t circleStart_ = 0, circleUploadUs_ = 0;
#endif
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
    bool streamBatch_ = false;
    bool canStreamBatch(const present::Frame &f) const
    {
      using T = platform_display::DisplayPresentCommandType;
      for (const auto &c : f.commands)
      {
        if (c.type == T::DrawImage) {
          if (c.imageReference.id() < 0 || !present::imagePixelsStable(c)) return false;
        } else if (c.type != T::FillRectRgb565 && c.type != T::FillCircleRgb565 && c.type != T::FillText)
          return false;
      }
      return true;
    }

#endif
    static void presentTaskEntry(void *arg)
    {
      auto *self = static_cast<DisplayBackend *>(arg);
      for (;;)
      {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#if GEA_UPLOAD_UNDERLAY
        if (self->uploadingUnderlay_.load(std::memory_order_acquire)) {
          const auto r = self->presentJob_;
          if (!self->flushFramebufferRectFrom(self->presentBuffer_, r.x0, r.y0, r.x1, r.y1, true, true, false))
            ESP_LOGW(kTag, "underlay upload failed");
          self->presentDone_.fetch_add(1, std::memory_order_release);
          self->uploadingUnderlay_.store(false, std::memory_order_release);
          self->presentBusy_.store(false, std::memory_order_release);
          xSemaphoreGive(self->presentIdle_);
          continue;
        }
#endif
#if !GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        if (self->circleBatch_) {
          self->circleBatch_ = false;
          const int64_t uploadStart = esp_timer_get_time();
          self->streamStats_ = {};
          constexpr int w = platform_display::kWidth, h = platform_display::kHeight;
          if (self->presentRegion({0, 0, w - 1, h - 1}, self->previousPresentFrame_)) {
            self->flushOdometerPixels_.fetch_add(w * h, std::memory_order_relaxed);
            self->flushOdometerCalls_.fetch_add(1, std::memory_order_relaxed);
            const int64_t done = esp_timer_get_time();
            if (!self->circleStart_) self->circleStart_ = uploadStart;
            self->circleUploadUs_ += done - uploadStart;
            if (++self->circleFrames_ == 120) {
              ESP_LOGI(kTag, "circle DMA completed=120 us=%lld uploadUs=%lld",
                       static_cast<long long>(done - self->circleStart_),
                       static_cast<long long>(self->circleUploadUs_));
              self->circleStart_ = done;
              self->circleUploadUs_ = 0;
              self->circleFrames_ = 0;
            }
          } else {
            ESP_LOGW(kTag, "circle batch upload failed");
            self->previousPresentValid_ = false;
          }
          self->presentDone_.fetch_add(1, std::memory_order_release);
          self->presentBusy_.store(false, std::memory_order_release);
          xSemaphoreGive(self->presentIdle_);
          continue;
        }
#endif
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        if (const auto *f = self->blending_.load(std::memory_order_acquire)) {
          self->blendAhead(*f);
          continue;
        }
        if (self->streamBatch_) {
          self->streamBatch_ = false;
          self->streamStats_ = {};
          if (!self->presentRegion({0, 0, layerW - 1, self->lastDirtyRow_},
                                   self->previousPresentFrame_)) {
            ESP_LOGW(kTag, "streaming canvas upload failed");
            self->previousPresentValid_ = false;
          }
          if (self->takeBlend()) xSemaphoreGive(self->flushSlots_);
          self->blendReady_ = false;
          self->finishAssist();
          self->presentDone_.fetch_add(1, std::memory_order_release);
          self->presentBusy_.store(false, std::memory_order_release);
          xSemaphoreGive(self->presentIdle_);
          continue;
        }
#endif
        const present::Rect job = self->presentJob_;
        self->planPrefill();
        const int rows = job.y1 - job.y0 + 1;
        self->presentTeGate(rows);
        const int64_t uploadStart = esp_timer_get_time();
        if (!self->flushFramebufferRectFrom(self->presentBuffer_, job.x0, job.y0, job.x1, job.y1,
                                            /*waitAtEnd=*/true, /*allowDirect=*/true,
                                            /*allowPerChunkDrain=*/false))
          ESP_LOGW(kTag, "async present failed");
        else if (rows > 0)
        {
          // Follows a faster upload at once but a slower one only slowly: one
          // upload stalled by other work (33 ms seen while a panel opened)
          // would otherwise inflate the estimate and misplace the next
          // frames' start (presentTeGate).
          const int64_t perRowQ8 = ((esp_timer_get_time() - uploadStart) << 8) / rows;
          int64_t &est = self->presentRowUsQ8_;
          if (est == 0 || perRowQ8 < est)
            est = perRowQ8;
          else
            est += (perRowQ8 - est) / 32 < est / 64 ? (perRowQ8 - est) / 32 : est / 64;
        }
        self->finishPrefill();
        self->presentDone_.fetch_add(1, std::memory_order_release);
        self->presentBusy_.store(false, std::memory_order_release);
        xSemaphoreGive(self->presentIdle_);
      }
    }

    // Present task: copies the backdrop image's rows into `dst` (a panel-sized buffer).
    bool copyBackdropImage(std::uint16_t *dst, const Backdrop &b)
    {
      const int x0 = b.dx > 0 ? b.dx : 0;
      const int x1 = b.dx + b.width < platform_display::kWidth ? b.dx + b.width : platform_display::kWidth;
      const int y0 = b.dy > 0 ? b.dy : 0;
      const int y1 = b.dy + b.height < platform_display::kHeight ? b.dy + b.height : platform_display::kHeight;
      if (x0 >= x1 || y0 >= y1)
        return false;
      // Whole rows of a panel-wide image are one contiguous run in both
      // buffers: the GDMA copies it without passing through the data cache,
      // which both cores share. A CPU memcpy of 460 KB here evicted everything
      // the app was drawing with and made its small blits miss on every row.
      if (x0 == 0 && x1 == platform_display::kWidth && b.width == platform_display::kWidth &&
          kFramebufferStridePx == platform_display::kWidth &&
          presentDmaCopy(&dst[static_cast<std::size_t>(y0) * kFramebufferStridePx],
                         &b.pixels[static_cast<std::size_t>(y0 - b.dy) * b.width],
                         static_cast<std::size_t>(y1 - y0) * platform_display::kWidth * sizeof(std::uint16_t)))
        return true;
      for (int y = y0; y < y1; y++)
        std::memcpy(&dst[static_cast<std::size_t>(y) * kFramebufferStridePx + x0],
                    &b.pixels[static_cast<std::size_t>(y - b.dy) * b.width + (x0 - b.dx)],
                    static_cast<std::size_t>(x1 - x0) * sizeof(std::uint16_t));
      return true;
    }

    // Blends the job's rectangles over its image into the composite buffer,
    // with the canvas fill the app would have used (identical pixels).
    bool buildBackdropComposite(const Backdrop &b)
    {
      const std::size_t bytes =
          static_cast<std::size_t>(kFramebufferStridePx) * platform_display::kHeight * sizeof(std::uint16_t);
      if (!compositeBuffer_)
      {
        compositeBuffer_ = static_cast<std::uint16_t *>(
            heap_caps_aligned_alloc(64, (bytes + 63U) & ~static_cast<std::size_t>(63U), MALLOC_CAP_SPIRAM));
        if (!compositeBuffer_)
          return false;
        compositeCanvas_.bindPixels(compositeBuffer_, platform_display::kWidth, platform_display::kHeight,
                                    kFramebufferStridePx);
      }
      backdropComposite_ = Backdrop{};
      if (!copyBackdropImage(compositeBuffer_, b))
        return false;
      for (int i = 0; i < b.overlays; i++)
      {
        const BackdropOverlay &o = b.overlay[i];
        compositeCanvas_.setGlobalAlpha(static_cast<std::uint8_t>(o.alpha));
        compositeCanvas_.fillRect(o.x, o.y, o.w, o.h, o.color);
      }
      compositeCanvas_.setGlobalAlpha(255);
      compositeCanvas_.resetDirty();
      backdropComposite_ = b;
      return true;
    }

    // Present task: hold the upload until it can start without tearing. TE
    // fires as the panel starts scanning row 0 (tear scanline 0), every
    // period P. A write of T < P started at scan phase p trails the scanner
    // until the scanner wraps to row 0 (after P - p), then leads it. The two
    // are closest at the wrap: the scanner is H * (1 - (P - p) / T) rows
    // ahead just before it and H * (P - p) / T rows behind just after. Both
    // gaps are widest, half the panel, when the wrap falls mid-write,
    // p = P - T / 2. Starting anywhere else that is merely tear-free leaves a
    // thin gap that a stall or burst in the write crosses twice, showing a
    // bar of the previous frame; so the start is held to the middle half,
    // where the gap never drops below a quarter of the panel. A write slower
    // than the scan uses the two-pass rule of streamVsyncGate instead.
    void presentTeGate(int rows)
    {
      if (!presentTe_ || lastTeUs_ == 0 || rows <= 0 || presentRowUsQ8_ <= 0)
        return;
      const int64_t period = tePeriodUs_;
      const int64_t write = (presentRowUsQ8_ * rows) >> 8;
      // Sleeps in ticks rather than spinning, leaving the core to others; the
      // window is wider than a tick, and the phase is re-checked every time.
      for (int attempt = 0; attempt < 40; attempt++)
      {
        const int64_t phase = (esp_timer_get_time() - lastTeUs_) % period;
        bool ready;
        if (write < period)
          ready = phase >= period - write * 3 / 4 && phase <= period - write / 4;
        else
          ready = phase <= 2 * period - write - kStreamVsyncMarginUs;
        if (ready)
          return;
        vTaskDelay(1);
      }
    }

    // Present task, before the upload: decide what the buffer about to be sent
    // gets refilled with (the composite when the job holds steady, else the
    // plain image). Panel-wide sources refill chunk by chunk as the upload
    // copies rows out (copyFlushRows), so the 460 KB copy runs while the panel
    // is still receiving instead of after it: run back to back they made the
    // present task 12.7 ms + 6.1 ms, capping the frame rate at 53 fps.
    void planPrefill()
    {
      prefillArmed_ = false;
      prefillWhole_ = false;
      prefillLo_ = INT_MAX;
      prefillHi_ = -1;
      backdropPresent_ = Backdrop{};
      prefillPlanned_ = Backdrop{};
      const Backdrop b = backdropJob_;
      if (b.id < 0 || !b.pixels || presentKeep_.load(std::memory_order_acquire))
      {
        backdropLastJob_ = Backdrop{};
        return;
      }
      const bool steady = b.overlays > 0 && b.sameWithOverlays(backdropLastJob_);
      backdropLastJob_ = b;
      const bool panelStride = kFramebufferStridePx == platform_display::kWidth;
      if (b.overlays > 0 && (backdropComposite_.sameWithOverlays(b) || (steady && buildBackdropComposite(b))))
      {
        prefillPlanned_ = b;
        prefillSrc_ = compositeBuffer_;
        prefillTop_ = 0;
        prefillEnd_ = platform_display::kHeight;
        prefillArmed_ = panelStride;
        prefillWhole_ = !panelStride;
        return;
      }
      prefillPlanned_ = b;
      prefillPlanned_.overlays = 0;
      if (panelStride && b.dx == 0 && b.width == platform_display::kWidth)
      {
        prefillTop_ = b.dy > 0 ? b.dy : 0;
        prefillEnd_ = b.dy + b.height < platform_display::kHeight ? b.dy + b.height : platform_display::kHeight;
        prefillSrc_ = &b.pixels[static_cast<std::ptrdiff_t>(prefillTop_ - b.dy) * b.width] -
                      static_cast<std::ptrdiff_t>(prefillTop_) * platform_display::kWidth;
        prefillArmed_ = prefillTop_ < prefillEnd_;
        return;
      }
      prefillWhole_ = true;
    }

    // Present task: refill panel rows [r0, r1) of presentBuffer_ (rows the
    // upload has already copied out) from the planned source.
    void prefillRows(int r0, int r1)
    {
      if (r0 < prefillTop_)
        r0 = prefillTop_;
      if (r1 > prefillEnd_)
        r1 = prefillEnd_;
      if (r0 >= r1)
        return;
      std::uint16_t *dst = &presentBuffer_[static_cast<std::size_t>(r0) * platform_display::kWidth];
      const std::uint16_t *src = &prefillSrc_[static_cast<std::ptrdiff_t>(r0) * platform_display::kWidth];
      const std::size_t bytes = static_cast<std::size_t>(r1 - r0) * platform_display::kWidth * sizeof(std::uint16_t);
      if (!presentDmaCopy(dst, src, bytes))
        std::memcpy(dst, src, bytes);
    }

    // copyFlushRows hook: the upload just copied panel rows [row, row + rows)
    // out of `source`.
    void prefillAfterCopy(const std::uint16_t *source, int row, int rows)
    {
      if (!prefillArmed_ || source != presentBuffer_ || xTaskGetCurrentTaskHandle() != presentTask_)
        return;
      prefillRows(row, row + rows);
      if (row < prefillLo_)
        prefillLo_ = row;
      if (row + rows - 1 > prefillHi_)
        prefillHi_ = row + rows - 1;
    }

    // Present task, after the upload: refill whatever the chunks did not.
    void finishPrefill()
    {
      if (prefillPlanned_.id < 0)
        return;
      if (prefillWhole_)
      {
        const Backdrop &b = prefillPlanned_;
        if (b.overlays > 0)
        {
          const std::size_t bytes =
              static_cast<std::size_t>(kFramebufferStridePx) * platform_display::kHeight * sizeof(std::uint16_t);
          if (!presentDmaCopy(presentBuffer_, compositeBuffer_, bytes))
            std::memcpy(presentBuffer_, compositeBuffer_, bytes);
        }
        else if (!copyBackdropImage(presentBuffer_, b))
          return;
      }
      else if (prefillArmed_)
      {
        if (prefillHi_ < prefillLo_)
          prefillRows(prefillTop_, prefillEnd_);
        else
        {
          prefillRows(prefillTop_, prefillLo_);
          prefillRows(prefillHi_ + 1, prefillEnd_);
        }
      }
      prefillArmed_ = false;
      backdropPresent_ = prefillPlanned_;
    }

  public:
    // Capture readback of the presented frame. The present task normally
    // overwrites the buffer it just sent with the next backdrop, so a capture
    // holds that off first: hold(true), called before the capture takes the app
    // lock (frames keep running), waits for two presents so the one in
    // presentBuffer_ finished after the hold. hold(false) releases it.
    // Async present hands the app the buffer presented two frames ago, so it
    // suits only a frame that repaints every pixel (a canvas app over a
    // backdrop). One program that also shows dirty-rect UI turns it off for
    // those screens (gea_display_set_async_present); the synchronous flush
    // then works on the one buffer, after the last async upload has drained.
    void setAsyncPresent(bool on)
    {
      presentAsyncOn_.store(on, std::memory_order_release);
      if (!on)
      {
        waitPresentIdleUnlessPresenter();
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        releaseLayers();
#endif
        // Synchronous drawing overwrites frameBuffer_ without swapping it.
        // Its old prefill must not suppress the first draw after resuming.
        backdropDraw_ = Backdrop{};
        backdropDrawHasImage_ = false;
        backdropWanted_ = Backdrop{};
      }
    }

    // Tears down what presentAsyncReady set up: the present task, its GDMA
    // channel and semaphores, the second frame buffer and the backdrop
    // composite. The launcher calls it when an app that presented
    // asynchronously is unloaded: the task's stack and the channel are
    // internal RAM the next app may need in one piece (Neon's band buffer
    // stopped fitting after Nimbus, and it rendered at 36 fps, not 55), and
    // the buffers are ~1 MB of PSRAM. The next asynchronous frame sets it all
    // up again.
    void releaseAsyncPresent()
    {
#if GEA_UPLOAD_UNDERLAY
      prepareUnderlay(nullptr, 0);
#endif
      waitPresentIdleUnlessPresenter();
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      releaseLayers();
      if (paint_) {
        for (auto &icon : paint_->icons) heap_caps_free(icon.samples);
        paint_->~PaintBank();
        heap_caps_free(paint_);
        paint_ = nullptr;
      }
#endif
      if (!presentTask_ || xTaskGetCurrentTaskHandle() == presentTask_)
      {
        presentFailed_ = false;
        return;
      }
      presentAsyncOn_.store(false, std::memory_order_release);
      waitPresentIdleUnlessPresenter();
      if (externalPresenter_) vTaskDeleteWithCaps(presentTask_);
      else vTaskDelete(presentTask_);
      presentTask_ = nullptr;
      if (presentTe_)
      {
        presentTe_ = false;
        if (teSync_ && !streamVsync_)
          if (panel().setTearScanline(platform_display::kHeight - 120) == ESP_OK)
            teLine_ = platform_display::kHeight - 120;
        armTeInterrupt();
      }
      if (presentMcp_)
        esp_async_memcpy_uninstall(presentMcp_);
      presentMcp_ = nullptr;
      if (presentMcpDone_)
        vSemaphoreDelete(presentMcpDone_);
      presentMcpDone_ = nullptr;
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      if (blendRequest_) vSemaphoreDelete(blendRequest_);
      blendRequest_ = nullptr;
      if (blendDone_) vSemaphoreDelete(blendDone_);
      blendDone_ = nullptr;
      heap_caps_free(blendTables_);
      blendTables_ = nullptr;
      if (layerReady_) vSemaphoreDelete(layerReady_);
      layerReady_ = nullptr;
#endif
      if (presentIdle_)
        vSemaphoreDelete(presentIdle_);
      presentIdle_ = nullptr;
      // The canvas draws into whichever buffer the last swap left it; the
      // 1 MB-aligned one is the only buffer the synchronous direct DMA path
      // can read correctly, so the frame moves back into it.
      const std::size_t bytes =
          static_cast<std::size_t>(kFramebufferStridePx) * platform_display::kHeight * sizeof(std::uint16_t);
      if (primaryFrameBuffer_ && frameBuffer_ != primaryFrameBuffer_)
      {
        std::memcpy(primaryFrameBuffer_, frameBuffer_, bytes);
        presentBuffer_ = frameBuffer_;
        frameBuffer_ = primaryFrameBuffer_;
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
        bindCanvasesForActiveOrientation();
#else
        canvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
        workerCanvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
#endif
      }
      heap_caps_free(presentBuffer_);
      presentBuffer_ = nullptr;
      heap_caps_free(compositeBuffer_);
      compositeBuffer_ = nullptr;
      auto &images = gea::framework::graphics::ImageStore::instance();
      if (backdropJob_.id >= 0)
        images.release(backdropJob_.id);
      backdropJob_ = backdropWanted_ = backdropPresent_ = backdropDraw_ = backdropLastJob_ = backdropComposite_ = prefillPlanned_ = Backdrop{};
      prefillArmed_ = false;
      prefillSrc_ = nullptr;
      backdropDrawHasImage_ = false;
      presentBusy_.store(false, std::memory_order_release);
      presentKeep_.store(false, std::memory_order_release);
      presentFailed_ = false;
      presentRowUsQ8_ = 0;
    }

    void holdPresented(bool hold)
    {
      if (!presentTask_ || xTaskGetCurrentTaskHandle() == presentTask_)
        return;
      presentKeep_.store(hold, std::memory_order_release);
      if (!hold)
        return;
      const std::uint32_t start = presentDone_.load(std::memory_order_acquire);
      for (int waited = 0; waited < 300 && presentDone_.load(std::memory_order_acquire) - start < 2; waited++)
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    // App thread: true when the draw buffer already holds this backdrop.
    bool backdrop(int id, const std::uint16_t *pixels, int width, int height, int dx, int dy)
    {
      if (!presentTask_ || !presentAsyncOn_.load(std::memory_order_acquire))
        return false;
      backdropWanted_ = Backdrop{};
      backdropWanted_.id = id;
      backdropWanted_.pixels = pixels;
      backdropWanted_.width = width;
      backdropWanted_.height = height;
      backdropWanted_.dx = dx;
      backdropWanted_.dy = dy;
      backdropDrawHasImage_ = backdropDraw_.same(backdropWanted_);
      return backdropDrawHasImage_;
    }

    // App thread: rectangle `index` of the backdrop prefix. True when the draw
    // buffer holds it, blended in.
    bool backdropOverlay(int index, int x, int y, int w, int h, std::uint16_t color, int alpha)
    {
      if (!presentTask_ || backdropWanted_.id < 0 || index != backdropWanted_.overlays || index >= kBackdropOverlays)
        return false;
      const BackdropOverlay o{x, y, w, h, color, alpha};
      backdropWanted_.overlay[backdropWanted_.overlays++] = o;
      return backdropDrawHasImage_ && index < backdropDraw_.overlays && backdropDraw_.overlay[index] == o;
    }

    // App thread: the prefix is over and `matched` rectangles were skipped.
    // False when the draw buffer holds more than those (the canvas redraws).
    bool backdropPrefixEnd(int matched)
    {
      const bool exact = !backdropDrawHasImage_ || backdropDraw_.overlays == matched;
      backdropDrawHasImage_ = false;
      return exact;
    }

  private:
    // Raises the panel SPI's TX channel to the top AXI GDMA priority (see
    // presentAsyncReady). False when it cannot be found: the copy then stays
    // on the CPU rather than risk the panel's stream.
    static bool prioritizePanelDma()
    {
#if GEA_EMBEDDED_DISPLAY_SPI2_ON_AXI_GDMA
      axi_dma_dev_t *dev = AXI_DMA_LL_GET_HW(0);
      bool found = false;
      for (uint32_t ch = 0; dev && ch < GDMA_LL_AXI_PAIRS_PER_GROUP; ch++)
      {
        if (dev->out[ch].conf.out_peri_sel.peri_out_sel_chn != SOC_GDMA_TRIG_PERIPH_SPI2)
          continue;
        axi_dma_ll_tx_set_priority(dev, ch, GDMA_LL_CHANNEL_MAX_PRIORITY);
        found = true;
      }
      return found;
#else
      return false;
#endif
    }

    // Lazily sets up the second buffer and the present task. False (and the
    // synchronous path for good) when either cannot be had.
    bool presentAsyncReady(bool streaming = false, [[maybe_unused]] bool underlay = false)
    {
      if (presentTask_)
        return true;
      if (presentFailed_)
        return false;
      presentFailed_ = true;
      const std::size_t bytes =
          static_cast<std::size_t>(kFramebufferStridePx) * platform_display::kHeight * sizeof(std::uint16_t);
      presentBuffer_ = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(64, (bytes + 63U) & ~static_cast<std::size_t>(63U), MALLOC_CAP_SPIRAM));
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      if (!layerReady_) layerReady_ = xSemaphoreCreateBinary();
#endif
      presentIdle_ = presentBuffer_ ? xSemaphoreCreateBinary() : nullptr;
      if (!presentBuffer_ || !presentIdle_)
      {
        ESP_LOGW(kTag, "async present unavailable (no memory); presenting synchronously");
        return false;
      }
      std::memcpy(presentBuffer_, frameBuffer_, bytes);
      TaskHandle_t task = nullptr;
      externalPresenter_ = false;
      constexpr int stackBytes = GEA_EMBEDDED_DISPLAY_LAYER_CACHE ? 7168 : 6144;
      // Feed the next DMA slot as soon as the ISR frees it. The producer
      // runs during the slot wait, leaving the other core to the simulation.
      const UBaseType_t priority = std::min<UBaseType_t>(uxTaskPriorityGet(nullptr) + (streaming ? 1 : 0), configMAX_PRIORITIES - 1);
      const BaseType_t core = streaming ? xPortGetCoreID() : tskNO_AFFINITY;
      // A retained renderer already owns internal raster bands and a build
      // task. Leave the remaining DMA memory available to the system.
      BaseType_t created = pdFAIL;
#if CONFIG_SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY
      if (!underlay)
#endif
        created = xTaskCreatePinnedToCore(presentTaskEntry, "gea_present", stackBytes, this, priority, &task, core);
#if CONFIG_SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY
      if (created != pdPASS) { externalPresenter_ = true; created = xTaskCreatePinnedToCoreWithCaps(presentTaskEntry, "gea_present", stackBytes, this, priority, &task, core, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      }
#endif
      if (created != pdPASS)
      {
        ESP_LOGW(kTag, "async present task not created; presenting synchronously");
        return false;
      }
      presentTask_ = task;
      presentFailed_ = false;
      // Uploads start where they cannot tear (presentTeGate), timed from TE at
      // scan row 0.
      if (teSync_ && qspi_panel::qspiPanel().setTearScanline(0) == ESP_OK)
      {
        teLine_ = 0;
        presentTe_ = true;
        armTeInterrupt();
      }
      // The backdrop copy's GDMA channel (PSRAM to PSRAM: the AXI bus). It
      // runs while the upload streams, and the panel's SPI DMA shares the AXI
      // GDMA with it: at equal priority the copy starved the SPI often enough
      // to slip a byte now and then, and the rest of that chunk reached the
      // panel byte-swapped (a one-frame bar of inverted or purple colours at
      // a random height). The SPI's channel gets the top priority, so the
      // copy only takes what the panel leaves. (The AHB GDMA copies PSRAM
      // about 10x slower: 14 fps.)
      presentMcpDone_ = xSemaphoreCreateBinary();
      async_memcpy_config_t mcpConfig = ASYNC_MEMCPY_DEFAULT_CONFIG();
      mcpConfig.backlog = 2;
#if defined(SOC_AXI_GDMA_SUPPORTED) && SOC_AXI_GDMA_SUPPORTED
      if (!presentMcpDone_ || !prioritizePanelDma() ||
          esp_async_memcpy_install_gdma_axi(&mcpConfig, &presentMcp_) != ESP_OK)
#else
      // No AXI GDMA on this chip (ESP32-S3): the CPU copies the backdrop.
      (void)mcpConfig;
      if (true)
#endif
      {
        presentMcp_ = nullptr;
        ESP_LOGW(kTag, "async present: no GDMA for the backdrop copy; the CPU copies it");
      }
      ESP_LOGI(kTag, "Async present: 2 x %d bytes PSRAM, uploads overlap the next frame", static_cast<int>(bytes));
      return true;
    }

    // Swaps the drawn frame out to the present task. False: present synchronously.
    bool presentAsync(int x0, int y0, int x1, int y1)
    {
      if (!presentAsyncOn_.load(std::memory_order_acquire))
      {
        waitPresentIdleUnlessPresenter();
        return false;
      }
      if (!presentAsyncReady())
        return false;
      // The synchronous flush blocked a tick while its last chunk drained, and
      // that was the frame task's only yield. A frame that never waits here
      // would keep its core from IDLE forever (task watchdog panic, seen as a
      // reset in the middle of a USB install), so give up a tick every few
      // frames when the present task is already done.
      if (!presentBusy_.load(std::memory_order_acquire))
      {
        if (++presentYieldCount_ >= 4)
        {
          presentYieldCount_ = 0;
          vTaskDelay(1);
        }
      }
      waitPresentIdleUnlessPresenter();
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
      // A software scroll rotates rows inside one buffer; it cannot span two.
      if (regionH_ > 0)
        return false;
#endif
      std::uint16_t *const drawn = frameBuffer_;
      frameBuffer_ = presentBuffer_;
      presentBuffer_ = drawn;
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
      bindCanvasesForActiveOrientation();
#else
      canvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
      workerCanvas_.bindPixels(frameBuffer_, platform_display::kWidth, platform_display::kHeight, kFramebufferStridePx);
#endif
      // The buffer coming back holds the backdrop the present task filled in;
      // the one going out holds this frame. The image the last job copied from
      // is let go here, once the present task is idle; the next is retained so
      // the store cannot drop its pixels while they are being copied.
      auto &images = gea::framework::graphics::ImageStore::instance();
      backdropDraw_ = backdropPresent_;
      backdropPresent_ = Backdrop{};
      if (backdropJob_.id >= 0)
        images.release(backdropJob_.id);
      backdropJob_ = backdropWanted_;
      backdropWanted_ = Backdrop{};
      if (backdropJob_.id >= 0 &&
          !images.retain(backdropJob_.id))
        backdropJob_ = Backdrop{};
      presentJob_ = {x0, y0, x1, y1};
      presentBusy_.store(true, std::memory_order_release);
      xTaskNotifyGive(presentTask_);
      return true;
    }
#endif

    void flushRegion(int x, int y, int w, int h)
    {
      canvas_.markDirty(x, y, x + w - 1, y + h - 1);
      flush();
    }

    int normalizeFlushChunkRows(int rows) const
    {
      if (rows <= 0)
        rows = kFlushChunkDefault;
      if (rows < kFlushChunkMin)
        rows = kFlushChunkMin;
      if (rows > kFlushChunkLimit)
        rows = kFlushChunkLimit;
      rows &= ~1;
      return rows;
    }

    int normalizeFlushQueueDepth(int depth) const
    {
      if (depth <= 0)
        depth = kFlushQueueDepthDefault;
      if (depth < 1)
        depth = 1;
      if (depth > kFlushQueueDepthLimit)
        depth = kFlushQueueDepthLimit;
      return depth;
    }

    int nextSmallerChunk(int chunk) const
    {
      if (chunk <= kFlushChunkMin)
        return 0;
      // Every strip costs a pass through the painting code: give up no more rows
      // than it takes.
      chunk -= kFlushChunkMin;
      return chunk < kFlushChunkMin ? kFlushChunkMin : chunk;
    }

    void freeFlushBuffers()
    {
      for (int slot = 0; slot < kFlushQueueDepthLimit; slot++)
      {
        if (flushBuffers_[slot])
        {
          // Pool-carved slots are views into the static reservation, not
          // heap allocations.
          if (!flushBuffersFromPool_)
            heap_caps_free(flushBuffers_[slot]);
          flushBuffers_[slot] = nullptr;
        }
      }
      flushBuffersFromPool_ = false;
      flushBufferCapacity_ = 0;
      flushBufferIndex_ = 0;
      configuredRequestFlushChunkRows_ = 0;
      configuredRequestFlushQueueDepth_ = 0;
    }

    bool waitForFlushIdle()
    {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      waitPresentIdleUnlessPresenter();
#endif
      endPresentTail();
      if (!flushSlots_ || flushQueueDepth_ <= 0)
        return true;

      int taken = 0;
      for (int i = 0; i < flushQueueDepth_; i++)
      {
        if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
        {
          for (int j = 0; j < taken; j++)
            xSemaphoreGive(flushSlots_);
          ESP_LOGE(kTag, "Timed out waiting for LCD flush pipeline to idle");
          return false;
        }
        taken++;
      }
      return true;
    }

    bool waitForFlushComplete(int reservedSlots = 0)
    {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      waitPresentIdleUnlessPresenter();
#endif
      endPresentTail(reservedSlots);
      if (!flushSlots_ || flushQueueDepth_ <= reservedSlots)
        return true;

      int taken = 0;
      for (int i = 0; i < flushQueueDepth_ - reservedSlots; i++)
      {
        if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
        {
          for (int j = 0; j < taken; j++)
            xSemaphoreGive(flushSlots_);
          ESP_LOGE(kTag, "Timed out waiting for LCD flush pipeline to complete");
          return false;
        }
        taken++;
      }
      for (int i = 0; i < taken; i++)
        xSemaphoreGive(flushSlots_);
      return true;
    }

    // Like waitForFlushComplete(), but busy-polls the slot count for a short budget
    // before falling back to the blocking take. A blocking xSemaphoreTake here is woken
    // by the SPI-completion ISR on the SPI host's core, while the frame task is pinned to
    // APP_FRAME_TASK_CORE — so the wakeup pays a cross-core reschedule (~700us). For the
    // tiny tail DMAs this drain waits on (a few chunks), polling returns within the real
    // ~35-150us completion time. The blocking fallback keeps the cross-core safety net
    // for an unexpectedly long drain without spinning a core indefinitely.
    bool waitForFlushCompleteSpin(int64_t spinBudgetUs = 2000, int reservedSlots = 0)
    {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      waitPresentIdleUnlessPresenter();
#endif
      endPresentTail(reservedSlots);
      if (!flushSlots_ || flushQueueDepth_ <= reservedSlots)
        return true;
      const int64_t start = esp_timer_get_time();
      while (esp_timer_get_time() - start < spinBudgetUs)
      {
        if (uxSemaphoreGetCount(flushSlots_) >= static_cast<UBaseType_t>(flushQueueDepth_ - reservedSlots))
          return true;
      }
      return waitForFlushComplete(reservedSlots);
    }

    esp_err_t tryConfigureFlushPipelineCandidate(int chunkRows, int depth, int targetRows, int targetDepth)
    {
      const std::size_t slotBytes = static_cast<std::size_t>(kFlushScanlineWidth) * chunkRows * sizeof(std::uint16_t);
#if GEA_EMBEDDED_DISPLAY_BANDED_UI
      if (slotBytes >= static_cast<std::size_t>(platform_display::kWidth) * platform_display::kHeight * sizeof(std::uint16_t))
        return ESP_ERR_NO_MEM;
#endif
      const std::size_t totalBytes = slotBytes * depth;
      if (totalBytes > g_flushBudgetBytes)
        return ESP_ERR_INVALID_SIZE;

      bool ok = true;
      flushBuffersFromPool_ = false;
#if GEA_EMBEDDED_DISPLAY_FLUSH_POOL_BYTES > 0
      // Carve from the reserved pool when the whole pipeline fits (64-byte
      // slot stride). Falls through to per-slot mallocs otherwise.
      const std::size_t slotStride = (slotBytes + 63) & ~static_cast<std::size_t>(63);
      if (slotStride * depth <= sizeof(g_flushPool))
      {
        for (int slot = 0; slot < depth; slot++)
        {
          flushBuffers_[slot] = reinterpret_cast<std::uint16_t *>(
              reinterpret_cast<std::uint8_t *>(g_flushPool) + slotStride * static_cast<std::size_t>(slot));
        }
        flushBuffersFromPool_ = true;
      }
#endif
      if (!flushBuffersFromPool_)
      {
        const std::size_t freeDma = heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (freeDma < totalBytes + kFlushDmaReserveBytes)
          return ESP_ERR_NO_MEM;
        for (int slot = 0; slot < depth; slot++)
        {
#if defined(CONFIG_IDF_TARGET_ESP32S31)
          // A word-aligned slot can misalign every row relative to the
          // vector depth buffer. Prefer a full PIE vector boundary.
          flushBuffers_[slot] = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(16, slotBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
          if (!flushBuffers_[slot])
#endif
            flushBuffers_[slot] = static_cast<std::uint16_t *>(heap_caps_malloc(slotBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
          if (!flushBuffers_[slot])
          {
            ok = false;
            break;
          }
        }
      }
      if (!ok)
      {
        freeFlushBuffers();
        return ESP_ERR_NO_MEM;
      }

      flushSlots_ = xSemaphoreCreateCounting(depth, depth);
      if (!flushSlots_)
      {
        ESP_LOGW(kTag, "Failed to create LCD flush semaphore for %d rows, %d-deep pipeline", chunkRows, depth);
        freeFlushBuffers();
        return ESP_ERR_NO_MEM;
      }

      flushChunkRows_ = chunkRows;
      flushQueueDepth_ = depth;
      flushBufferCapacity_ = kFlushScanlineWidth * chunkRows;
      flushBufferIndex_ = 0;
#if GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG
      for (int slot = 0; slot < depth; slot++)
      {
        ESP_LOGI(kTag, "LCD flush slot: index=%d ptr=%p bytes=%u",
                 slot,
                 static_cast<void *>(flushBuffers_[slot]),
                 static_cast<unsigned>(slotBytes));
      }
#endif
      if (chunkRows != targetRows || depth != targetDepth)
      {
        ESP_LOGW(kTag, "LCD flush pipeline reduced to %d rows, %d-deep pipeline", chunkRows, depth);
      }
      ESP_LOGI(kTag, "LCD flush pipeline: %d rows, %d-deep pipeline", chunkRows, depth);
      configuredRequestFlushChunkRows_ = targetRows;
      configuredRequestFlushQueueDepth_ = targetDepth;
      return ESP_OK;
    }

    void teardownFlushPipeline()
    {
      if (flushSlots_)
      {
        vSemaphoreDelete(flushSlots_);
        flushSlots_ = nullptr;
      }
      freeFlushBuffers();
    }

    esp_err_t configureFlushPipeline(int requestedRows, int requestedDepth)
    {
      const int targetRows = normalizeFlushChunkRows(requestedRows);
      const int targetDepth = normalizeFlushQueueDepth(requestedDepth);

      if (flushSlots_ && configuredRequestFlushChunkRows_ == targetRows &&
          configuredRequestFlushQueueDepth_ == targetDepth && flushBuffers_[0])
        return ESP_OK;

      // Releasing the radio reservation requests growth while the Wi-Fi
      // worker may still own its stack. At the one-slot floor, even the
      // smallest upgrade needs another slot beyond the DMA reserve. Keep
      // the live slot and semaphore instead of freeing them and then
      // rejecting the same slot on the reserve check during rollback.
      if (flushSlots_ && flushBuffers_[0] && !flushBuffersFromPool_ &&
          flushChunkRows_ == kFlushChunkMin && flushQueueDepth_ == 1 &&
          (g_flushBudgetBytes < 2 * kFlushBufferMinBytes ||
           heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL) < kFlushDmaReserveBytes + kFlushBufferMinBytes))
      {
        configuredRequestFlushChunkRows_ = targetRows;
        configuredRequestFlushQueueDepth_ = targetDepth;
        return ESP_OK;
      }

      // waitForFlushIdle takes every permit for teardown. No unchanged
      // pipeline may return successfully after this point.
      if (!waitForFlushIdle())
        return ESP_ERR_TIMEOUT;

      // The descent below starts by FREEING the pipeline it is trying to replace,
      // because a bigger candidate can only fit in the memory the current one
      // holds. That is fine when a candidate succeeds and fatal when none does:
      // the panel is then left with no staging at all and the runtime parks with a
      // dark screen. Remember what was working so the failure path can put it back.
      const int previousRows = flushBuffers_[0] ? flushChunkRows_ : 0;
      const int previousDepth = flushBuffers_[0] ? flushQueueDepth_ : 0;

      teardownFlushPipeline();

      // TEMP MEASUREMENT (gea3d flush-pool sizing): remove after profiling.
      ESP_LOGI(kTag, "flush-configure heap: internal-dma free=%u largest=%u | internal free=%u largest=%u (target %d rows x %d)",
               static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)),
               static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)),
               static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
               static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)),
               targetRows, targetDepth);

      // Prefer keeping the requested DEPTH over a bigger single chunk: a 2-deep
      // pipeline overlaps rasterize with DMA (that overlap is most of the flush
      // win), whereas a bigger 1-deep chunk runs them serially. So exhaust every
      // chunk size at the current depth before dropping to a shallower pipeline.
      // (The old logic dropped depth at target/2 rows, so a 1-deep big chunk beat
      // a 2-deep smaller chunk and silently lost the overlap.) With a reserved
      // pool the first candidate — the exact target — carves directly and wins;
      // this descent only runs when the pool is unavailable and we are back to
      // fragmented per-slot mallocs.
      for (int depth = targetDepth; depth >= 1; depth--)
      {
        for (int chunk = targetRows; chunk >= kFlushChunkMin; chunk = nextSmallerChunk(chunk))
        {
          if (tryConfigureFlushPipelineCandidate(chunk, depth, targetRows, targetDepth) == ESP_OK)
            return ESP_OK;
          if (chunk == kFlushChunkMin)
            break;
        }
      }

      // Nothing in the requested family fits. Re-take the configuration that was
      // live on entry rather than leaving the panel without staging: it fitted
      // moments ago against the same heap, and a smaller-than-requested pipeline
      // renders correctly — it is only slower per flush.
      if (previousRows > 0 && previousDepth > 0 &&
          tryConfigureFlushPipelineCandidate(previousRows, previousDepth, targetRows, targetDepth) == ESP_OK)
      {
        ESP_LOGW(kTag, "LCD flush pipeline kept at %d rows, %d-deep pipeline (requested %d x %d)",
                 previousRows, previousDepth, targetRows, targetDepth);
        return ESP_OK;
      }

      ESP_LOGE(kTag, "Failed to allocate LCD flush buffers");
      return ESP_ERR_NO_MEM;
    }

    bool openColorStream(int x0, int y0, int x1, int y1, const char *operation)
    {
      const int64_t setWindowStartUs = esp_timer_get_time();
      const esp_err_t err = panel().setWindow(x0, y0, x1, y1);
      flushStats_.setWindowUs += esp_timer_get_time() - setWindowStartUs;
      if (err != ESP_OK)
      {
        ESP_LOGW(kTag,
                 "CO5300 %s stream setup failed: %s, falling back to draw_bitmap",
                 operation ? operation : "color",
                 esp_err_to_name(err));
        return false;
      }
      return true;
    }

    bool canDeferFramebufferRectChunkDrain(int x0, int width, int totalRows, bool waitAtEnd) const
    {
      // Defer completion only for the large full-width framebuffer stream. Tiny
      // retained-tree dirty rects should use the historical CO5300 behavior:
      // set a window, send that rect, drain it locally, then move to the next
      // window. Deferring those one-chunk rects just shifts the same wait into
      // the next rect's entry drain and makes the frame look like panel idle.
      return canUseFramebufferColorStream(x0, width, totalRows, waitAtEnd) &&
             x0 == 0 &&
             width == logicalDisplayWidth() &&
             totalRows > flushChunkRows_;
    }

    bool canUseFramebufferColorStream(int x0, int width, int totalRows, bool /*waitAtEnd*/) const
    {
      if (flushQueueDepth_ < 2 || x0 < 0 || x0 >= logicalDisplayWidth() ||
          width <= 0 || width > logicalDisplayWidth() - x0 ||
          totalRows <= 0 || totalRows > logicalDisplayHeight())
        return false;
      // A windowed RAMWRC transfer wraps at this region's right edge, so
      // partial-width windows preserve the same pixels as full-width ones.
      // Stream only when it saves repeated window commands: narrow windows
      // can pack more rows into a slot than the full-width pipeline setting.
      const int fits = flushBufferCapacity_ / width;
      const int requested = normalizeFlushChunkRows(requestedFlushChunkRows_);
      const int rows = (fits < requested ? fits : requested);
      const int packedRows = rows - rows % kFlushChunkMin;
      return packedRows > 0 && totalRows > packedRows;
    }

    // A full-width region flushes as one streamed window (window set once, RAMWRC
    // continue), so its chunks pipeline safely without a per-chunk drain — independent
    // of what is drawn in it. Narrow/partial-width regions re-address per chunk and must
    // drain. (Previously this also required the circle frame pattern; the gating is the
    // full-width stream shape, not the command types.)
    bool canPipelinePresentRegion(const present::Rect &region, int width, int totalRows) const
    {
      if (flushQueueDepth_ < 2)
        return false;
      if (totalRows <= flushChunkRows_)
        return false;
      // Pipeline (overlap raster with DMA, drain once at the region tail) for any WIDE,
      // TALL region — not just exactly-full-width ones. A full-screen canvas pan (the
      // blessed clear+circles fast path) dirties ~the whole screen, but the honeycomb is
      // CENTERED so the merged band starts mid-screen (x0~10–100), not at column 0. The old
      // strict `x0==0 && width==kWidth` check rejected that, forcing the per-chunk serial
      // drain that stacks ~5ms of raster on top of the DMA instead of hiding it underneath.
      // Pipelining safety is about the content (full-chunk clear + circles) and width, not
      // where the band starts, so gate on width only. The `totalRows > flushChunkRows_`
      // check above already keeps genuinely small partial flushes (e.g. the FPS-text
      // region, ~42 rows) on the safe serial path.
      return width >= (platform_display::kWidth * 3) / 4;
    }

#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
    // Cache the result with no stroke and with one stroke of each paint.
    // The paint stays BELOW all later text, icons and translucent controls.
    // Overlaps replay a single pixel in painter order.
    std::uint16_t *layerPixels_ = nullptr;
    std::size_t layerEnd_ = 0;
    // Fuse an opaque backdrop, an optional same-size crossfade and an
    // optional constant tint. Store the result in native byte order.
    struct BlendTables {
#if CONFIG_IDF_TARGET_ESP32S3 && GEA_EMBEDDED_PIXEL_PANEL_ENDIAN && GEA_PIXEL_FAST_BLEND
      alignas(16) int16_t constants[9][8];
      uint16_t red[32], green[2048];
#else
      std::uint16_t red[1024], green[4096], blue[1024];
#endif
    };
    BlendTables *blendTables_ = nullptr;
    int fusedCount_ = 0;
    std::atomic<const present::Frame *> blending_{nullptr};
    SemaphoreHandle_t blendDone_ = nullptr, blendRequest_ = nullptr;
    bool assisting_ = false;
    void finishAssist()
    {
      if (!assisting_) return;
      assisting_ = false;
      xSemaphoreGive(blendRequest_);
    }
    int blendStart_ = -1, blendSlot_ = 0;
    bool blendAcquired_ = false, blendReady_ = false;
    void blendAhead(const present::Frame &f)
    {
      // DMA owns the slot until the previous transfer signals completion.
      blendAcquired_ = xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) == pdTRUE;
      if (blendAcquired_)
        blendBackground(flushBuffers_[blendSlot_], blendStart_,
                        std::min(flushChunkRows_, layerH - blendStart_), layerW, f);
      blending_.store(nullptr, std::memory_order_release);
      xSemaphoreGive(blendDone_);
    }
    bool takeBlend()
    {
      if (blendStart_ < 0) return false;
      xSemaphoreTake(blendDone_, portMAX_DELAY);
      blendStart_ = -1;
      return blendAcquired_;
    }
#if CONFIG_IDF_TARGET_ESP32S3 && GEA_EMBEDDED_PIXEL_PANEL_ENDIAN && GEA_PIXEL_FAST_BLEND
    // Normalize two panel-order vectors, then apply blendFast565's distinct
    // red/blue and green weights. Leave the result in host order for tint.
    static void fade8(const uint16_t *p, const uint16_t *q, uint16_t *d, int n, const int16_t *cb)
    {
      static portMUX_TYPE locks[2] = {portMUX_INITIALIZER_UNLOCKED, portMUX_INITIALIZER_UNLOCKED};
      auto *lock = &locks[xPortGetCoreID() & 1];
      int t;
      const int16_t *ad = cb;
      taskENTER_CRITICAL(lock);
      asm volatile(
          "ee.vld.128.ip q1, %[ad], 0\n 1:\n ee.vld.128.ip q0, %[p], 16\n ee.vld.128.ip q2, %[q], 16\n"
          "movi %[t], 8\n wsr.sar %[t]\n"
          "addi %[ad], %[cb], 16\n ee.vld.128.ip q3, %[ad], 0\n"
          "ee.vmul.s16 q4, q0, q1\n ee.andq q4, q4, q3\n"
          "ee.vmul.s16 q6, q2, q1\n ee.andq q6, q6, q3\n"
          "movi %[t], 0\n wsr.sar %[t]\n"
          "addi %[ad], %[cb], 32\n ee.vld.128.ip q3, %[ad], 0\n"
          "ee.vmul.s16 q0, q0, q3\n ee.orq q0, q0, q4\n"
          "ee.vmul.s16 q2, q2, q3\n ee.orq q2, q2, q6\n"
          // Blue
          "addi %[ad], %[cb], 48\n ee.vld.128.ip q3, %[ad], 0\n"
          "ee.andq q4, q0, q3\n ee.andq q5, q2, q3\n"
          "ee.vsubs.s16 q5, q5, q4\n"
          "movi %[t], 8\n wsr.sar %[t]\n"
          "addi %[ad], %[cb], 80\n ee.vld.128.ip q3, %[ad], 0\n"
          "ee.vmul.s16 q5, q5, q3\n ee.vadds.s16 q6, q5, q4\n"
          // Green
          "addi %[ad], %[cb], 64\n ee.vld.128.ip q3, %[ad], 0\n"
          "movi %[t], 5\n wsr.sar %[t]\n"
          "ee.vmul.s16 q4, q0, q1\n ee.vmul.s16 q5, q2, q1\n"
          "ee.andq q4, q4, q3\n ee.andq q5, q5, q3\n"
          "ee.vsubs.s16 q5, q5, q4\n"
          "movi %[t], 8\n wsr.sar %[t]\n"
          "addi %[ad], %[cb], 96\n ee.vld.128.ip q3, %[ad], 0\n"
          "ee.vmul.s16 q5, q5, q3\n ee.vadds.s16 q5, q5, q4\n"
          "movi %[t], 0\n wsr.sar %[t]\n"
          "addi %[ad], %[cb], 112\n ee.vld.128.ip q3, %[ad], 0\n"
          "ee.vmul.s16 q5, q5, q3\n ee.orq q6, q6, q5\n"
          // Red
          "addi %[ad], %[cb], 48\n ee.vld.128.ip q3, %[ad], 0\n"
          "movi %[t], 11\n wsr.sar %[t]\n"
          "ee.vmul.s16 q4, q0, q1\n ee.vmul.s16 q5, q2, q1\n"
          "ee.andq q4, q4, q3\n ee.andq q5, q5, q3\n"
          "ee.vsubs.s16 q5, q5, q4\n"
          "movi %[t], 8\n wsr.sar %[t]\n"
          "addi %[ad], %[cb], 80\n ee.vld.128.ip q3, %[ad], 0\n"
          "ee.vmul.s16 q5, q5, q3\n ee.vadds.s16 q5, q5, q4\n"
          "movi %[t], 0\n wsr.sar %[t]\n"
          "addi %[ad], %[cb], 128\n ee.vld.128.ip q3, %[ad], 0\n"
          "ee.vmul.s16 q5, q5, q3\n ee.orq q6, q6, q5\n"
          "ee.vst.128.ip q6, %[d], 16\n addi %[n], %[n], -1\n beqz %[n], 2f\n j 1b\n 2:\n"
          : [p] "+&r"(p), [q] "+&r"(q), [d] "+&r"(d), [n] "+&r"(n), [t] "=&r"(t), [ad] "+&r"(ad)
          : [cb] "r"(cb) : "memory");
      taskEXIT_CRITICAL(lock);
    }
#endif
    // Keep source coverage independent of the backdrop. Replay each item at
    // its original position in painter order, including overlapping edges.
    struct Ink {
      gea::framework::graphics::ImageReference pin;
      const uint16_t *src = nullptr;
      const uint8_t *alpha = nullptr;
      int w = 0, h = 0;
      uint16_t offsets[97]{};
      struct Sample { uint16_t color; uint8_t x, coverage; };
      Sample *samples = nullptr;
    };
    struct Glass {
      pixel::ConstBlend565 table;
      uint16_t color = 0;
      uint8_t alpha = 0;
    };
    struct PaintBank {
      Ink icons[16];
      Glass fills[8];
      unsigned nextIcon = 0, nextFill = 0;
      size_t bytes = 0;
    };
    PaintBank *paint_ = nullptr;
    const Ink *findInk(const present::Command &c) const
    {
      for (auto &i : paint_->icons)
        if (i.src == c.pixels && i.alpha == c.alphaPixels && i.w == c.srcWidth && i.h == c.srcHeight)
          return &i;
      return nullptr;
    }
    void retainPaint(const present::Frame &f)
    {
      if (!paint_) {
        auto *mem = heap_caps_malloc(sizeof(PaintBank), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!mem) return;
        paint_ = new (mem) PaintBank{};
      }
      // Drop pins once a sprite leaves the scene so the image store can recycle its slot.
      for (auto &i : paint_->icons) {
        if (!i.samples) continue;
        bool used = false;
        for (auto &c : f.commands)
          if (c.pixels == i.src && c.alphaPixels == i.alpha) { used = true; break; }
        if (!used) {
          paint_->bytes -= i.offsets[i.h] * sizeof(Ink::Sample);
          heap_caps_free(i.samples);
          i.pin = {};
          i.src = nullptr;
          i.samples = nullptr;
        }
      }
      for (auto &c : f.commands) {
        if (c.type == LayerType::FillRectRgb565 && c.verticalRuns.empty() && c.alpha &&
            c.alpha < 255 && c.w >= 48) {
          bool hit = false;
          for (auto &g : paint_->fills) hit |= g.alpha == c.alpha && g.color == c.color;
          if (!hit) {
            auto &g = paint_->fills[paint_->nextFill++ % 8];
            g.table.prepare(c.color, c.alpha);
            g.color = c.color;
            g.alpha = c.alpha;
          }
        }
        if (c.type != LayerType::DrawImage || !c.alphaPixels || !c.pixels || c.srcWidth > 96 ||
            c.srcHeight > 96 || c.srcWidth <= 0 || c.srcHeight <= 0 || c.imageReference.id() < 0 ||
            findInk(c) || !present::imagePixelsStable(c)) continue;
        int count = 0;
        for (int k = 0; k < c.srcWidth*c.srcHeight; ++k) count += c.alphaPixels[k] != 0;
        if (!count || count*4 > c.srcWidth*c.srcHeight*3) continue;
        auto *slot = &paint_->icons[paint_->nextIcon++ % 16];
        for (auto &candidate : paint_->icons)
          if (!candidate.samples) { slot = &candidate; break; }
        auto &i = *slot;
        const size_t bytes = count * sizeof(Ink::Sample);
        if (paint_->bytes + bytes > 96*1024) continue;
        auto *samples = static_cast<Ink::Sample *>(heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!samples) continue;
        if (i.samples) {
          paint_->bytes -= i.offsets[i.h] * sizeof(Ink::Sample);
          heap_caps_free(i.samples);
        }
        paint_->bytes += bytes;
        i.samples = samples;
        i.pin = c.imageReference;
        i.src = c.pixels;
        i.alpha = c.alphaPixels;
        i.w = c.srcWidth;
        i.h = c.srcHeight;
        count = 0;
        i.offsets[0] = 0;
        for (int y = 0; y < i.h; ++y) {
          for (int x = 0; x < i.w; ++x) {
            int k = y*i.w+x;
            if (i.alpha[k]) samples[count++] = {i.src[k], uint8_t(x), i.alpha[k]};
          }
          i.offsets[y+1] = count;
        }
      }
    }
    bool replayPaint(const present::Command &c, uint16_t *dst, int row, int rows) const
    {
      if (!paint_ || !c.alpha) return false;
      if (c.type == LayerType::DrawImage && c.alphaPixels && c.pixels) {
        const auto *i = findInk(c);
        if (!i) return false;
        for (int y = std::max(row,c.y); y < std::min(row+rows,c.y+i->h); ++y) {
          for (int k = i->offsets[y-c.y]; k < i->offsets[y-c.y+1]; ++k) {
            auto sample = i->samples[k];
            int x = c.x + sample.x;
            if (unsigned(x) >= unsigned(layerW)) continue;
            auto &d = dst[(y-row)*layerW+x];
            int a = (sample.coverage*c.alpha)/255;
            if (a) d = a == 255 ? sample.color : pixel::blendNative(sample.color,d,a);
          }
        }
        return true;
      }
      if (c.type == LayerType::FillRectRgb565 && c.alpha < 255 && c.verticalRuns.empty()) {
        int l = std::max(0,c.x), r = std::min(layerW,c.x+c.w);
        if (r-l < 48) return false;
        for (auto &g : paint_->fills) {
          if (g.alpha != c.alpha || g.color != c.color) continue;
          for (int y = std::max(row,c.y); y < std::min(row+rows,c.y+c.h); ++y) {
            auto *p = dst+(y-row)*layerW;
            for (int x = l; x < r; ++x) p[x] = g.table.apply(p[x]);
          }
          return true;
        }
      }
      return false;
    }

    void prepareBlend(const present::Frame &f)
    {
      fusedCount_ = 0;
#if GEA_PIXEL_FAST_BLEND
      const auto &v = f.commands;
      auto covers = [](const present::Command &c) {
        return c.type == LayerType::DrawImage && c.pixels && !c.alphaPixels &&
               c.x <= 0 && c.y <= 0 && c.srcWidth + c.x >= layerW && c.srcHeight + c.y >= layerH;
      };
      if (layersValid_ && !warmTop_ && blendTables_) {
        heap_caps_free(blendTables_);
        blendTables_ = nullptr;
      }
      if ((layersValid_ && !warmTop_) || presentScale_ != 1 || v.size() < 2 || !covers(v[0]) || v[0].alpha != 255) return;
      const bool fade = covers(v[1]) && v[1].alpha && v[1].alpha < 255;
      const std::size_t n = fade ? 2 : 1;
      const bool tint = n < v.size() && v[n].type == LayerType::FillRectRgb565 && v[n].verticalRuns.empty() &&
           v[n].x <= 0 && v[n].y <= 0 && v[n].x + v[n].w >= layerW && v[n].y + v[n].h >= layerH &&
           v[n].alpha && v[n].alpha < 255;
      if (!tint && !fade) return;
      if (!blendTables_ && heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) >
              sizeof(BlendTables) + 4096)
        blendTables_ = static_cast<BlendTables *>(heap_caps_aligned_alloc(16,
          sizeof(BlendTables), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
      if (!blendTables_) return;
      auto &b = *blendTables_;
      pixel::ConstBlend565 t;
      if (tint) t.prepare(v[n].color, v[n].alpha);
#if CONFIG_IDF_TARGET_ESP32S3 && GEA_EMBEDDED_PIXEL_PANEL_ENDIAN && GEA_PIXEL_FAST_BLEND
      const int a = v[1].alpha + (v[1].alpha >> 7);
      const int values[] = {1, 255, 256, 31, 63, a & ~3, a, 32, 2048};
      for (int i = 0; i < 9; ++i)
        for (auto &lane : b.constants[i]) lane = values[i];
      for (int i = 0; i < 2048; ++i)
        b.green[i] = pixel::fromRgb565(tint ? t.g[i >> 5] | t.b[i & 31] : i);
      for (int i = 0; i < 32; ++i)
        b.red[i] = pixel::fromRgb565(tint ? t.r[i] : i << 11);
#else
      if (fade) {
        const int a = v[1].alpha + (v[1].alpha >> 7);
        for (int i = 0; i < 1024; ++i) {
          const int bg = i & 31, fg = i >> 5;
          const int value = bg + (((fg - bg) * (a >> 2)) >> 6);
          b.red[i] = pixel::fromRgb565(tint ? t.r[value] : value << 11);
          b.blue[i] = pixel::fromRgb565(tint ? t.b[value] : value);
        }
        for (int i = 0; i < 4096; ++i) {
          const int bg = i & 63, fg = i >> 6;
          const int value = bg + (((fg - bg) * a) >> 8);
          b.green[i] = pixel::fromRgb565(tint ? t.g[value] : value << 5);
        }
      } else {
        for (int i = 0; i < 2048; ++i)
          b.green[i] = pixel::fromRgb565(t.g[i >> 5] | t.b[i & 31]);
        for (int i = 0; i < 32; ++i) b.red[i] = pixel::fromRgb565(t.r[i]);
      }
#endif
      fusedCount_ = n + int(tint);
#endif
    }

    int blendBackground(std::uint16_t *dst, int row, int rows, int width, const present::Frame &f)
    {
      if (!fusedCount_ || width != layerW || width * rows < 48) return 0;
      const auto &base = f.commands[0], &top = f.commands[1];
      const auto &b = *blendTables_;
      for (int y = row; y < row + rows; ++y) {
        const auto *p = base.pixels + (y - base.y) * base.srcWidth - base.x;
        if (top.type == LayerType::DrawImage) {
          const auto *q = top.pixels + (y - top.y) * top.srcWidth - top.x;
#if CONFIG_IDF_TARGET_ESP32S3 && GEA_EMBEDDED_PIXEL_PANEL_ENDIAN && GEA_PIXEL_FAST_BLEND
          alignas(16) uint16_t mixed[96];
          int x = 0;
          while (x < width) {
            if (width - x >= 8 && !((uintptr_t(p+x) | uintptr_t(q+x)) & 15)) {
              const int count = std::min(96, width - x) & ~7;
              fade8(p+x, q+x, mixed, count/8, b.constants[0]);
              for (int k = 0; k < count; ++k) {
                unsigned v = mixed[k];
                dst[x+k] = b.red[v >> 11] | b.green[v & 2047];
              }
              x += count;
            } else {
              unsigned v = pixel::toRgb565(pixel::blendNative(q[x], p[x], top.alpha));
              dst[x++] = b.red[v >> 11] | b.green[v & 2047];
            }
          }
#else
          for (int x = 0; x < width; ++x) {
            const unsigned bg = pixel::toRgb565(p[x]), fg = pixel::toRgb565(q[x]);
            dst[x] = b.red[((fg >> 11) << 5) | (bg >> 11)] |
                     b.green[(((fg >> 5) & 63) << 6) | ((bg >> 5) & 63)] |
                     b.blue[((fg & 31) << 5) | (bg & 31)];
          }
#endif
        } else {
          for (int x = 0; x < width; ++x) {
#if GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
            const unsigned bg = p[x];
            dst[x] = b.red[(bg >> 3) & 31] | b.green[((bg & 7) << 8) | (bg >> 8)];
#else
            const unsigned bg = p[x];
            dst[x] = b.red[bg >> 11] | b.green[bg & 2047];
#endif
          }
        }
        dst += width;
      }
      return fusedCount_;
    }
    // A row at or below warmTop_ is valid. Other rows still replay the
    // complete command stream until the cache has caught up.
    int warmTop_ = layerH;
    bool singlePlane_ = false;
    int stablePaintFrames_ = 0;
    int liveRowsFrom_ = layerH;
    // Slow drags can repeat a pixel for several frame intervals.
    // Avoid re-baking the suffix on each such pause.
    static constexpr int kOverlayIdleFrames = 24;
    int quietFrames_ = 0;
    int bakedFrom_ = layerH;
    // Keep only the clean rows that settle overwrites. A fresh drag can
    // restore them without rasterizing the entire translucent band again.
    std::uint16_t *cleanSuffix_ = nullptr;
    int cleanTop_ = layerH, cleanSaved_ = layerH, restoreTop_ = layerH;
    std::size_t cleanPrefix_ = 0;
    void dropSuffix()
    {
      heap_caps_free(cleanSuffix_);
      cleanSuffix_ = nullptr;
      cleanTop_ = cleanSaved_ = layerH;
    }
    void copySuffix(int top, int bottom, bool restore)
    {
      const auto bytes = std::size_t(bottom-top) * layerW * sizeof(std::uint16_t);
      for (int plane = 0; plane < (singlePlane_ ? 1 : 3); ++plane) {
        auto *cache = layerPixels_ + plane*layerSize + top*layerW;
        auto *saved = cleanSuffix_ + (plane*(layerH-cleanTop_) + top-cleanTop_)*layerW;
        if (restore) std::memcpy(cache, saved, bytes);
        else std::memcpy(saved, cache, bytes);
      }
    }
    // At settle, only add the suffix to the existing clean planes.
    // Rebuilding the background and both stroke variants again wastes
    // the most time exactly when the controls have stopped moving.
    int settleTop_ = layerH, settleBottom_ = layerH;
    std::size_t settleCommand_ = 0;
    int lastDirtyRow_ = layerH - 1;
    std::size_t overlayStart_ = 0;
    // Keep hot point indices compact. The full command contains inline
    // geometry storage and usually lives in external RAM.
    std::uint8_t points_[200]{};
    int pointCount_ = 0;
    using LayerType = platform_display::DisplayPresentCommandType;
    // Tiny independently animated rectangles can appear and disappear
    // without disturbing the indices of every label after them.
    static bool pointPaint(const present::Command &c) {
      return c.type == LayerType::FillRectRgb565 && c.verticalRuns.empty() && c.w <= 4 && c.h <= 4;
    }
    std::vector<std::size_t> layerOrder_, nextOrder_;
    std::vector<present::Rect> nextBoxes_;
    bool layersValid_ = false;
    std::vector<present::Rect> layerBoxes_;
    static bool touches(const present::Rect &a, const present::Rect &b)
    {
      return a.x0 <= b.x1 && a.x1 >= b.x0 && a.y0 <= b.y1 && a.y1 >= b.y0;
    }
    static constexpr int layerW = platform_display::kWidth, layerH = platform_display::kHeight;
    static constexpr int layerSize = layerW * layerH;
    present::Rect layerChanges_[48];
    int layerChangeCount_ = 0;
    int firstChangedRow_ = layerH;
    SemaphoreHandle_t layerReady_ = nullptr;
    void releaseLayers()
    {
      dropSuffix();
      heap_caps_free(layerPixels_);
      layerPixels_ = nullptr;
      layerEnd_ = 0;
      layersValid_ = false;
    }
    // First strip can be shorter when a held-CS stream primes the display.
    static int previousBandStart(int end, int first, int step, int lower)
    {
      if (end <= first) return lower;
      return std::max(lower, first + ((end - first - 1) / step) * step);
    }

    void prepareLayer(const present::Frame &f)
    {
      restoreTop_ = layerH;
      if (!layersValid_) dropSuffix();
      settleTop_ = settleBottom_ = layerH;
      layerChangeCount_ = 0;
      firstChangedRow_ = layerH;
      const auto oldEnd = layerEnd_;
      layerEnd_ = 0;
      if (!presentTask_ || !presentAsyncOn_.load(std::memory_order_acquire))
        return;
      using T = platform_display::DisplayPresentCommandType;
      const auto &v = f.commands;
      const auto &last = previousPresentFrame_.commands;
      if (presentScale_ != 1 || v.empty() || v[0].type != T::DrawImage)
        return;
      std::size_t end = 0;
      while (end < v.size() && v[end].verticalRuns.empty())
        ++end;
      if (!end || !canStreamBatch(f)) return;
      const bool single = end == v.size();
      const bool previousSingle = singlePlane_;
      singlePlane_ = single;
      if (!single) {
        if (end + 1 >= v.size() || v[end+1].verticalRuns.empty()) return;
        for (std::size_t i=end+2; i<v.size(); ++i)
          if (!v[i].verticalRuns.empty()) return;
        for (auto i : {end, end+1}) {
          if (v[i].verticalRuns.size() < 16 || !v[i].alpha) return;
          for (const auto &run : v[i].verticalRuns) if (run.height >= 48) return;
        }
      }
      layerEnd_ = end;
      bool same = previousPresentValid_ && oldEnd && single == previousSingle &&
                  !last.empty() && present::commandsEqual(v[0],last[0]);
      // Large changing overlays cannot be amortized over a fade.
      if (same && !layersValid_) {
        for (std::size_t i = 1; i < end; ++i) {
          if (v[i].type != T::DrawImage && v[i].type != T::FillRectRgb565) continue;
          if (present::area(present::commandBounds(v[i], layerW, layerH)) > layerSize / 4 &&
              (i >= last.size() || !present::commandsEqual(v[i], last[i]))) {
            same = false;
            break;
          }
        }
      }
      if (same && !single) {
        same = last.size() > oldEnd + 1;
        if (same) for (auto i : {end,end+1})
          if (v[i].color != last[oldEnd + (i-end)].color || v[i].alpha != last[oldEnd + (i-end)].alpha) same = false;
      }
      if (!same) {
        stablePaintFrames_ = 0;
        layersValid_ = false;
        return;
      }
      // Never generate three full-screen images on a transient plateau
      // between two adjacent opacity values during a fade.
      if (!layersValid_ && ++stablePaintFrames_ < (single ? 3 : 5)) return;
      if (v.size() > sizeof(points_) / sizeof(points_[0])) { layersValid_ = false; return; }
      const int previousLive = liveRowsFrom_;
      const auto oldOverlay = overlayStart_;
      int bottom = -1;
      if (layersValid_ && single) {
        for (int k = 0; k < pointCount_; ++k)
          bottom = std::max(bottom, layerBoxes_[points_[k]].y1);
      }
      pointCount_ = 0;
      nextOrder_.clear();
      nextBoxes_.resize(v.size());
      for (std::size_t i = 0; i < v.size(); ++i) {
        if (!single && (i == end || i == end+1)) continue;
        if (single && pointPaint(v[i])) {
          points_[pointCount_++] = static_cast<std::uint8_t>(i);
          nextBoxes_[i] = present::commandBounds(v[i], layerW, layerH);
          bottom = std::max(bottom, nextBoxes_[i].y1);
          continue;
        }
        nextOrder_.push_back(i);
      }
      // Inserting/removing labels in a scroller shifts all following
      // indices. Replay the affected tail, retaining the unchanged prefix.
      int moving = layerH;
      int area = 0;
      auto damage = [&](present::Rect box) {
        // Cold rows are already replayed from this frame. Their first
        // cache fill below covers the whole band, including these edits.
        if (layersValid_) box.y0 = std::max(box.y0, warmTop_);
        box.x0 = std::max(0, box.x0);
        box.y0 = std::max(0, box.y0);
        box.x1 = std::min(layerW - 1, box.x1);
        box.y1 = std::min(layerH - 1, box.y1);
        if (!present::valid(box)) return true;
        for (int j=0;j<layerChangeCount_;++j) {
          auto &prev=layerChanges_[j];
          if (!touches(prev,box)) continue;
          auto joined=present::unite(prev,box);
          if (present::area(joined) <= present::area(prev) + present::area(box)) {
            area += present::area(joined)-present::area(prev);
            prev=joined;
            return true;
          }
        }
        if (layerChangeCount_ == 48) return false;
        area += present::area(box);
        layerChanges_[layerChangeCount_++] = box;
        return true;
      };
      constexpr int overlayThreshold = layerH * 3 / 4;
      std::size_t oldPos = 0;
      auto removed = [&](present::Rect box) {
        if (box.y0 >= overlayThreshold) moving = std::min(moving, box.y0);
        else if (!damage(box)) area = layerSize;
      };
      for (std::size_t pos=0; pos<nextOrder_.size(); ++pos)
      {
        const auto i = nextOrder_[pos];
        // Match additions/removals from the nearest unchanged command.
        // Match independently on each side of the animated run pair.
        const std::size_t limit = !single && i < end ? oldEnd : layerOrder_.size();
        if (layersValid_ && !single && i == end + 2) {
          while (oldPos < oldEnd) removed(layerBoxes_[layerOrder_[oldPos++]]);
        }
        bool paired = layersValid_ && oldPos < limit;
        // A control can add a whole group of commands. Find the next
        // unchanged anchor instead of pairing every following label with
        // a different one. Only look ahead across an insertion/deletion.
        if (paired && !present::commandsEqual(v[i], last[layerOrder_[oldPos]]) &&
            layerOrder_.size() != nextOrder_.size()) {
          const auto &priorCmd = last[layerOrder_[oldPos]];
          for (std::size_t step = 1; step <= 12; ++step) {
            if (oldPos + step < limit && present::commandsEqual(v[i], last[layerOrder_[oldPos + step]])) {
              for (std::size_t n = 0; n < step; ++n) removed(layerBoxes_[layerOrder_[oldPos++]]);
              break;
            }
            if (pos + step < nextOrder_.size() && (single || i > end || nextOrder_[pos + step] < end) &&
                present::commandsEqual(v[nextOrder_[pos + step]], priorCmd)) {
              paired = false;
              break;
            }
          }
        }
        const auto prior = paired ? layerOrder_[oldPos++] : 0;
        auto &box = nextBoxes_[i];
        if (paired && present::commandsEqual(v[i],last[prior])) {
          box = layerBoxes_[prior];
          continue;
        }
        const auto before = paired ? layerBoxes_[prior] : present::Rect{};
        box = present::commandBounds(v[i], layerW, layerH);
        if (v[i].type == T::FillText)
        {
          using gea::framework::graphics::Canvas;
          const auto &c = v[i];
          int l, r, t, bt;
          if (paired && last[prior].type == T::FillText && c.fontFamilyId >= 0 &&
              last[prior].fontFamilyId == c.fontFamilyId && last[prior].fontSizePx == c.fontSizePx &&
              last[prior].text == c.text && present::area(before) < layerSize) {
            const int dx = c.x - last[prior].x, dy = c.y - last[prior].y;
            box = {before.x0 + dx, before.y0 + dy, before.x1 + dx, before.y1 + dy};
          } else if (c.fontFamilyId >= 0 &&
              Canvas::measureTextInkX(c.text.c_str(), c.fontFamilyId, c.fontSizePx, l, r) &&
              Canvas::measureTextInkY(c.text.c_str(), c.fontFamilyId, c.fontSizePx, t, bt))
            box = {c.x + l, c.y + t, c.x + r, c.y + bt};
          else
            box = present::fullScreen(layerW, layerH);
        }
        if (!layersValid_) continue;
        if (!paired) {
          removed(box);
          continue;
        }
        if (box.y0 >= overlayThreshold && before.y0 >= overlayThreshold) {
          moving = std::min(moving, box.y0);
          moving = std::min(moving, before.y0);
          continue;
        }
        // A wrapping sprite can disappear at one edge and reappear at
        // the other. The gap between its footprints hasn't changed.
        if (!(touches(before, box) ? damage(present::unite(before, box)) : damage(before) && damage(box)))
        {
          layersValid_ = false;
          return;
        }
      }
      if (layersValid_) {
        while (oldPos < layerOrder_.size()) removed(layerBoxes_[layerOrder_[oldPos++]]);
      }
      for (int j = 0; j < layerChangeCount_; ++j)
        if (layerChanges_[j].y1 >= cleanTop_) dropSuffix();
      if (!layersValid_) {
        // The last group of low controls can move before the initial
        // cache build finishes. Keep its backdrop clean from the start.
        liveRowsFrom_ = layerH;
        const auto minPrefix = single ? std::size_t(1) : end + 2;
        for (auto k = v.size(); k > minPrefix && nextBoxes_[k-1].y0 >= overlayThreshold; --k)
          liveRowsFrom_ = std::min(liveRowsFrom_, nextBoxes_[k-1].y0);
        quietFrames_ = 0;
      } else if (moving < layerH) {
        liveRowsFrom_ = std::min(std::min(liveRowsFrom_, moving),cleanTop_);
        quietFrames_ = 0;
      } else if (liveRowsFrom_ < layerH && quietFrames_ < kOverlayIdleFrames) {
        ++quietFrames_;
      }
      // A scrolling suffix is replayed over a clean, stationary background.
      // Keep painter order even when labels enter or leave either edge.
      overlayStart_ = v.size();
      if (liveRowsFrom_ < layerH) {
        const std::size_t minPrefix = single ? 1 : end + 2;
        while (overlayStart_ > minPrefix && nextBoxes_[overlayStart_ - 1].y0 >= liveRowsFrom_)
          --overlayStart_;
        if (cleanSuffix_ && (moving < layerH || oldOverlay != overlayStart_)) {
          bool matches = liveRowsFrom_ == cleanTop_ && cleanPrefix_ == overlayStart_ &&
                         last.size() >= cleanPrefix_;
          for (std::size_t i = 0; matches && i < cleanPrefix_; ++i) {
            if (!single && (i == end || i == end+1)) continue;
            if (nextBoxes_[i].y1 >= cleanTop_ || layerBoxes_[i].y1 >= cleanTop_)
              matches = present::commandsEqual(v[i],last[i]);
          }
          if (matches) {
            restoreTop_ = cleanSaved_;
            cleanSaved_ = bakedFrom_ = layerH;
          } else dropSuffix();
        }
        if (layersValid_ && restoreTop_ == layerH && (previousLive != liveRowsFrom_ || oldOverlay != overlayStart_)) {
          dropSuffix();
          if (!damage({0, liveRowsFrom_, layerW - 1, layerH - 1})) area = layerSize;
        }
        // A changed lower command underneath a later, higher command
        // cannot be treated as part of the overlay.
        if (moving < layerH) {
          for (std::size_t i = 0; i < overlayStart_; ++i)
            if (nextBoxes_[i].y0 >= liveRowsFrom_ && (i >= last.size() || !present::commandsEqual(v[i], last[i]))) {
              restoreTop_ = layerH;
              dropSuffix();
              if (!damage({0, liveRowsFrom_, layerW - 1, layerH - 1})) area = layerSize;
              break;
            }
        }
      }

      // Settle the overlay one horizontal band per frame. A change to
      // its source invalidates only the bands already incorporated.
      if (!layersValid_ || liveRowsFrom_ == layerH) bakedFrom_ = layerH;
      else {
        // Tiny points are replayed in painter order. Keep the suffix live
        // while one crosses its bounds, including on the very last band.
        bool pointsOverlap = false;
        for (int k = 0; k < pointCount_; ++k)
          pointsOverlap |= nextBoxes_[points_[k]].y1 >= liveRowsFrom_;
        bool restart = moving < layerH || oldOverlay != overlayStart_ || pointsOverlap;
        for (int j = 0; j < layerChangeCount_; ++j)
          if (layerChanges_[j].y1 >= bakedFrom_) restart = true;
        if (restart && bakedFrom_ < layerH) {
          dropSuffix();
          if (!damage({0, bakedFrom_, layerW - 1, layerH - 1})) area = layerSize;
          bakedFrom_ = layerH;
        }
        if (!restart && quietFrames_ >= kOverlayIdleFrames && !warmTop_) {
          // Align with DMA boundaries to preserve per-strip blend rounding.
          int first = flushChunkRows_;
#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
          if (first > 16 && layerH > 2 * first && canPipelinePresentRegion(
              present::fullScreen(layerW, layerH), layerW, layerH)) first = 16;
#endif
          const int start = previousBandStart(bakedFrom_, first, flushChunkRows_, liveRowsFrom_);
          // A dirty band must be rebuilt normally before adding its
          // overlay. Wait until it is clean to avoid blending twice.
          bool clean = true;
          for (int j = 0; j < layerChangeCount_; ++j)
            clean &= layerChanges_[j].y1 < start;
          if (clean) {
            if (bakedFrom_ == layerH && !cleanSuffix_) {
              const auto bytes = std::size_t(layerH-liveRowsFrom_) * layerW * (single ? 2 : 6);
              if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) > bytes + 1536 * 1024) {
                cleanSuffix_ = static_cast<std::uint16_t *>(heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM));
                if (cleanSuffix_) {
                  cleanTop_ = liveRowsFrom_;
                  cleanPrefix_ = overlayStart_;
                }
              }
            }
            settleTop_ = start;
            settleBottom_ = bakedFrom_;
            settleCommand_ = overlayStart_;
            bakedFrom_ = start;
            if (start == liveRowsFrom_) {
              liveRowsFrom_ = bakedFrom_ = layerH;
              overlayStart_ = v.size();
            }
          }
        }
      }

      if (area > layerSize / 2 || liveRowsFrom_ < overlayThreshold)
      {
        stablePaintFrames_ = 0;
        layersValid_ = false;
        return;
      }
      if (!layerPixels_)
        layerPixels_ = static_cast<std::uint16_t *>(
            heap_caps_malloc(layerSize * 6, MALLOC_CAP_SPIRAM));
      if (!layerPixels_)
      {
        layersValid_ = false;
        return;
      }
      layerBoxes_.swap(nextBoxes_);
      layerOrder_.swap(nextOrder_);
      // Include both old and new point footprints. Stop at a complete
      // DMA strip so the blend kernel sees the same vertical clip.
      lastDirtyRow_ = layerH - 1;
      if (layersValid_ && warmTop_ == 0 && single && liveRowsFrom_ == layerH && previousLive == layerH && settleTop_ == layerH) {
        for (int j = 0; j < layerChangeCount_; ++j)
          bottom = std::max(bottom, layerChanges_[j].y1);
        if (bottom >= 0 && bottom + flushChunkRows_ < layerH) {
          int first = flushChunkRows_;
#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
          if (first > 16 && layerH > 2 * first && canPipelinePresentRegion(
              present::fullScreen(layerW, layerH), layerW, layerH)) first = 16;
#endif
          const int stop = first + ((std::max(0, bottom - first) / flushChunkRows_) + 1) * flushChunkRows_;
          if (stop > 2 * flushChunkRows_ && stop < layerH) lastDirtyRow_ = stop - 1;
        }
      }
      // Build from the bottom while the panel task renders the uncached
      // top normally. Never put a complete multi-plane rebuild on one frame.
      if (!layersValid_) {
        warmTop_ = layerH;
        layerChangeCount_ = 0;
      }
      if (warmTop_ && layerChangeCount_ < 48) {
        const int start = std::max(0, warmTop_ - (single ? 64 : 32));
        layerChanges_[layerChangeCount_++] = {0, start, layerW - 1, warmTop_ - 1};
        warmTop_ = start;
      }
      layersValid_ = true;
      if (!layerChangeCount_ && settleTop_ == layerH && restoreTop_ == layerH) return;
      if (layerReady_)
      {
        for (int j = 0; j < layerChangeCount_; ++j)
          firstChangedRow_ = std::min(firstChangedRow_, layerChanges_[j].y0);
        firstChangedRow_ = std::min(firstChangedRow_, std::min(settleTop_,restoreTop_));
        if (firstChangedRow_ >= 32)
          return;
        firstChangedRow_ = layerH;
      }
      paintChanges(f);
    }

    // A tall hairline may be large enough for a blend table on a full
    // surface but small enough for the native span kernel on every strip.
    // Keep strip rounding when caching it or repainting a partial clip.
    void paintLayerCommand(gea::framework::graphics::Canvas &canvas, std::uint16_t *dst,
                           const present::Rect &clip, const present::Command &c)
    {
      if (c.type == LayerType::FillRectRgb565 && c.alpha != 255 && c.verticalRuns.empty()) {
        const int left = std::max(0, c.x), right = std::min(layerW, c.x + c.w);
        const int x0 = std::max(left, clip.x0), x1 = std::min(right, clip.x1 + 1);
        const int y0 = std::max(c.y, clip.y0), y1 = std::min(c.y + c.h, clip.y1 + 1);
        if (!c.alpha || x0 >= x1 || y0 >= y1) return;
        if ((x1 - x0) * (y1 - y0) < 48 || right - left < 48) {
          pixel::ConstBlend565 table;
          int first = flushChunkRows_;
#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
          if (first > 16 && layerH > 2 * first && canPipelinePresentRegion(
              present::fullScreen(layerW, layerH), layerW, layerH)) first = 16;
#endif
          for (int y = y0; y < y1; ++y) {
            const int start = y < first ? 0 : first + (y - first) / flushChunkRows_ * flushChunkRows_;
            const int stop = std::min(layerH, start ? start + flushChunkRows_ : first);
            const int h = std::min(stop, c.y + c.h) - std::max(start, c.y);
            const bool useTable = h * (right - left) >= 48;
            if (useTable) table.prepare(c.color, c.alpha);
            for (int x = x0; x < x1; ++x) {
              auto &p = dst[y * layerW + x];
              p = useTable ? table.apply(p) : pixel::blendNative(c.color, p, c.alpha);
            }
          }
          return;
        }
      }
      present::rasterCommandRows(canvas, dst, 0, layerW, 0, layerH, layerH, c);
    }

    void paintChanges(const present::Frame &f)
    {
      const auto &v = f.commands;
      const auto end = layerEnd_;
      if (restoreTop_ < layerH) copySuffix(restoreTop_,layerH,true);
      if (settleTop_ < settleBottom_) {
        if (cleanSuffix_) {
          copySuffix(settleTop_,settleBottom_,false);
          cleanSaved_ = settleTop_;
        }
        const present::Rect box{0,settleTop_,layerW-1,settleBottom_-1};
        gea::framework::graphics::Canvas canvas;
        for (int plane = 0; plane < (singlePlane_ ? 1 : 3); ++plane) {
          auto *dst = layerPixels_ + plane * layerSize;
          canvas.bindPixels(dst,layerW,layerH);
          canvas.pushClip(0,settleTop_,layerW,settleBottom_-settleTop_);
          for (auto i = settleCommand_; i < v.size(); ++i)
            if (touches(box,layerBoxes_[i]))
              paintLayerCommand(canvas,dst,box,v[i]);
          canvas.popClip();
        }
      }
      for (int j = 0; j < layerChangeCount_; ++j)
      {
        const auto box = layerChanges_[j];
        const int x = box.x0, y = box.y0, w = box.x1 - x + 1, h = box.y1 - y + 1;
        gea::framework::graphics::Canvas canvas;
        canvas.bindPixels(layerPixels_, layerW, layerH);
        canvas.pushClip(x, y, w, h);
        for (std::size_t i = 0; i < std::min(end, overlayStart_); ++i)
          if ((!singlePlane_ || !pointPaint(v[i])) && touches(box, layerBoxes_[i]))
            paintLayerCommand(canvas, layerPixels_, box, v[i]);
        canvas.popClip();
        if (singlePlane_) continue;
        // A span of equal background pixels only needs one pair of blends.
        // Match the narrow stroke kernel, including its rounding.
        const auto &a = v[end];
        const auto &b = v[end + 1];
        int prev = -1;
        std::uint16_t ca = 0, cb = 0;
        for (int r = y; r < y + h; ++r)
        {
          const int begin = r * layerW + x;
          for (int k = begin; k < begin + w; ++k)
          {
            const auto bg = layerPixels_[k];
            if (prev != bg)
            {
              prev = bg;
              ca = a.alpha == 255 ? a.color : pixel::blendNative(a.color, bg, a.alpha);
              cb = b.alpha == 255 ? b.color : pixel::blendNative(b.color, bg, b.alpha);
            }
            layerPixels_[k + layerSize] = ca;
            layerPixels_[k + 2 * layerSize] = cb;
          }
        }
        for (int variant = 2; variant >= 0; --variant)
        {
          auto *dst = layerPixels_ + variant * layerSize;
          canvas.bindPixels(dst, layerW, layerH);
          canvas.pushClip(x, y, w, h);
          for (auto i = end + 2; i < overlayStart_; ++i)
            if (touches(box, layerBoxes_[i]))
              paintLayerCommand(canvas, dst, box, v[i]);
          canvas.popClip();
        }
      }
    }

    void paintOverlay(std::uint16_t *dst, int row, int rows, const present::Frame &f, gea::framework::graphics::Canvas &canvas)
    {
      if (row + rows <= liveRowsFrom_ || row >= bakedFrom_) return;
      canvas.bindPixels(dst, layerW, rows);
      const int visible = std::min(rows,bakedFrom_-row);
      if (visible < rows) canvas.pushClip(0,0,layerW,visible);
      for (auto i = overlayStart_; i < f.commands.size(); ++i)
        if (layerBoxes_[i].y0 < row + visible && layerBoxes_[i].y1 >= row &&
            !replayPaint(f.commands[i],dst,row,visible))
          present::rasterCommandRows(canvas, dst, 0, layerW, row, rows, layerH, f.commands[i]);
      if (row + rows > bakedFrom_) canvas.popClip();
    }

    bool copyLayer(std::uint16_t *dst, int row, int rows, int width, int left, const present::Frame &f,
                   gea::framework::graphics::Canvas &canvas)
    {
      if (!layerEnd_ || !layersValid_ || width != layerW || left || rows > kFlushChunkLimit)
        return false;
      if (row < warmTop_) return false;
      if (row + rows > firstChangedRow_)
      {
        xSemaphoreTake(layerReady_, portMAX_DELAY);
        firstChangedRow_ = layerH;
      }
      const int offset = row * width;
      std::memcpy(dst, layerPixels_ + offset, width * rows * sizeof(*dst));

      if (singlePlane_) {
        // Replay points on the final surface when unobstructed. At an
        // intersection, rebuild the small clip in the original order.

        const auto &v=f.commands;
        for (int k = 0; k < pointCount_; ++k) {
          const auto i = points_[k];
          if (i >= overlayStart_) break;
          const auto box=layerBoxes_[i];
          if (box.y1<row || box.y0>=row+rows) continue;
          bool covered=false;
          for (auto j:layerOrder_)
            if (j>i && j<overlayStart_ && touches(box,layerBoxes_[j])) {covered=true; break;}
          if (!covered) {
            present::rasterCommandRows(canvas,dst,0,width,row,rows,layerH,v[i]);
            continue;
          }
          canvas.pushClip(v[i].x,v[i].y-row,v[i].w,v[i].h);
          for (std::size_t j=0;j<overlayStart_;++j) {
            const auto &c = v[j];
            if (!touches(box, layerBoxes_[j]) || (j > i && pointPaint(c))) continue;
            const int x0 = std::max(0, c.x), x1 = std::min(width, c.x + c.w);
            const int y0 = std::max(row, c.y), y1 = std::min(row + rows, c.y + c.h);
            // Preserve the full strip's blend kernel even inside a tiny clip.
            if (c.type == LayerType::FillRectRgb565 && c.alpha && c.alpha != 255 &&
                (x1 - x0) * (y1 - y0) >= 48) {
              pixel::ConstBlend565 table;
              table.prepare(c.color, c.alpha);
              for (int y = std::max(y0, box.y0); y < std::min(y1, box.y1 + 1); ++y)
                for (int x = std::max(x0, box.x0); x < std::min(x1, box.x1 + 1); ++x) {
                  auto &p = dst[(y - row) * width + x];
                  p = table.apply(p);
                }
            } else present::rasterCommandRows(canvas, dst, 0, width, row, rows, layerH, c);
          }
          canvas.popClip();
        }
        paintOverlay(dst, row, rows, f, canvas);
        return true;
      }
      std::memset(touched_, 0, ((rows + 31) / 32) * sizeof(touched_[0]));
      for (int i = 0; i < 2; ++i)
      {
        const auto *pixels = layerPixels_ + (i + 1) * layerSize + offset;
        for (const auto &r : f.commands[layerEnd_ + i].verticalRuns)
        {
          if (r.x < 0 || r.x >= width || r.y >= row + rows || r.y + r.height <= row)
            continue;
          const int stop = std::min(rows, r.y + r.height - row);
          for (int dy = std::max(0, r.y - row); dy < stop; ++dy)
          {
            const int k = dy * width + r.x;
            auto &bits = touched_[dy >> 5][r.x];
            const auto mask = 1u << (dy & 31);
            if (bits & mask)
            {
              // Re-evaluate only this pixel, including every intersecting
              // stroke in painter order. Do not double-blend the top layers.
              const int y = row + dy;
              const present::Rect one{r.x, y, r.x, y};
              auto &single = canvas;
              std::uint16_t pixelValue = 0;
              single.bindPixels(&pixelValue, 1, 1);
              for (std::size_t j = 0; j < (y >= bakedFrom_ ? f.commands.size() : overlayStart_); ++j)
              {
                const auto &c = f.commands[j];
                if (!c.verticalRuns.empty())
                {
                  for (const auto &run : c.verticalRuns)
                    if (run.x == r.x && run.y <= y && y < run.y + run.height)
                      pixelValue = pixel::blendNative(c.color, pixelValue, c.alpha);
                }
                else if (c.type == platform_display::DisplayPresentCommandType::FillRectRgb565 &&
                         touches(one, layerBoxes_[j]) && c.alpha && c.alpha != 255 &&
                         (std::min(width, c.x + c.w) - std::max(0, c.x)) *
                                 (std::min(row + rows, c.y + c.h) - std::max(row, c.y)) >=
                             48)
                {
                  pixel::ConstBlend565 table;
                  table.prepare(c.color, c.alpha);
                  pixelValue = table.apply(pixelValue);
                }
                else if (touches(one, layerBoxes_[j]))
                  present::rasterCommandRows(single, &pixelValue, r.x, 1, y, 1, layerH, c);
              }
              dst[k] = pixelValue;
              continue;
            }
            bits |= mask;
            dst[k] = pixels[k];
          }
        }
      }
      paintOverlay(dst, row, rows, f, canvas);
      return true;
    }
    // A column mask keeps all pixels of a short vertical run in one word.
    std::uint32_t touched_[(kFlushChunkLimit + 31) / 32][layerW]{};

#endif
    // Raster one present chunk into `buffer` — the fill work presentRegion used to
    // do inline, extracted so the cross-core worker can run it on the idle core
    // while the present task streams the previous chunk. presentScale_==2 fills a
    // half-size scratch and 2x-upscales; else rasters full-res. Touches only
    // `buffer` (+ a function-static half-scratch used by one core at a time), no
    // SPI — safe to run on the worker core alongside the present task's streaming.
    void rasterPresentChunkInto(std::uint16_t *buffer, int row, int chunkRows, int width,
                                const present::Frame &frame, std::size_t presentCommandCount, int regionX0)
    {
      if (presentScale_ == 2)
      {
        std::uint16_t *const s_halfScratch = halfScratch_;
        const int hw = width / 2;
        const int hRows = chunkRows / 2;
        const int hRow = row / 2;
        gea::framework::graphics::Canvas __halfCanvas;
        __halfCanvas.bindPixels(s_halfScratch, hw, hRows);
        const int __hChunkY1 = hRow + hRows - 1;
        for (std::size_t __ci = 0; __ci < presentCommandCount; __ci++)
        {
          if (presentCmdRowY1_[__ci] < hRow || presentCmdRowY0_[__ci] > __hChunkY1)
            continue;
          present::rasterCommandRows(__halfCanvas, s_halfScratch, 0, hw, hRow, hRows,
                                     platform_display::kHeight / 2, frame.commands[__ci]);
        }
        for (int __hy = 0; __hy < hRows; __hy++)
        {
          const std::uint16_t *__src = s_halfScratch + __hy * hw;
          std::uint32_t *__d0 = reinterpret_cast<std::uint32_t *>(buffer + (2 * __hy) * width);
          std::uint32_t *__d1 = reinterpret_cast<std::uint32_t *>(buffer + (2 * __hy + 1) * width);
          for (int __hx = 0; __hx < hw; __hx++)
          {
            const std::uint32_t __c = __src[__hx];
            const std::uint32_t __cc = __c | (__c << 16);
            __d0[__hx] = __cc;
            __d1[__hx] = __cc;
          }
        }
      }
      else
      {
        gea::framework::graphics::Canvas __rasterCanvas;
        __rasterCanvas.bindPixels(buffer, width, chunkRows);
        const int __chunkY1 = row + chunkRows - 1;
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        if (copyLayer(buffer, row, chunkRows, width, regionX0, frame, __rasterCanvas)) return;
        const int firstCommand = blendReady_ ? fusedCount_ : blendBackground(buffer, row, chunkRows, width, frame);
#else
        constexpr int firstCommand = 0;
#endif
        for (std::size_t __ci = firstCommand; __ci < presentCommandCount; __ci++)
        {
          if (presentCmdRowY1_[__ci] < row || presentCmdRowY0_[__ci] > __chunkY1)
            continue;
          const present::Command &__cmd = frame.commands[__ci];
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
          const int64_t __cs = esp_timer_get_time();
#endif
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
          if (width == layerW && !regionX0 && (!layersValid_ || row < warmTop_) && presentScale_ == 1 &&
              replayPaint(__cmd, buffer, row, chunkRows)) continue;
#endif
          present::rasterCommandRows(__rasterCanvas, buffer, regionX0, width, row, chunkRows,
                                     platform_display::kHeight, __cmd);
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
          const int64_t __cd = esp_timer_get_time() - __cs;
          using __Ct = platform_display::DisplayPresentCommandType;
          if (__cmd.type == __Ct::Clear || __cmd.type == __Ct::FillRectRgb565 || __cmd.type == __Ct::StrokeRectRgb565)
          {
            splitRasterClearUs_ += __cd;
            splitRasterClearN_++;
          }
          else
          {
            splitRasterFillUs_ += __cd;
            splitRasterFillN_++;
          }
#endif
        }

      }
    }

    // Worker-core job for cross-core chunk raster. The trampoline matches the
    // gea_render_parallel_submit fn signature and forwards to rasterPresentChunkInto.
    struct ChunkRasterJob {
      DisplayBackend *self;
      std::uint16_t *buffer;
      const present::Frame *frame;
      std::size_t cmdCount;
      int row, chunkRows, width, regionX0;
    };
    static void chunkRasterTrampoline(void *p, int /*y0*/, int /*y1*/)
    {
      auto *j = static_cast<ChunkRasterJob *>(p);
      j->self->rasterPresentChunkInto(j->buffer, j->row, j->chunkRows, j->width, *j->frame,
                                      j->cmdCount, j->regionX0);
    }

    bool presentRegion(const present::Rect &dirtyRegion, const present::Frame &frame)
    {
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
      auto &stats = &frame == &previousPresentFrame_ ? streamStats_ : flushStats_;
#else
      auto &stats = flushStats_;
#endif
      present::Rect region = present::clampAndAlign(dirtyRegion, platform_display::kWidth, platform_display::kHeight);
      if (!present::valid(region))
        return true;
      // CO5300 partial flush windows can drop an edge pixel on the panel (not in
      // the framebuffer). Pad one alignment unit around the dirty content so both
      // horizontal and vertical motion land that dropped edge on already-correct
      // surrounding pixels. rasterFrameRows fills the padded area from the current
      // frame commands, so the widened window stays pixel-correct.
      region = padPartialFlushWindowForCO5300(region);
      const int width = region.x1 - region.x0 + 1;
      const int totalRows = region.y1 - region.y0 + 1;
      const bool drainPresentChunk = !canPipelinePresentRegion(region, width, totalRows);
      // [region.split] capture the dirty-region geometry + whether it pipelined, so we can
      // see WHY a near-full-screen pan serializes (per-chunk drain) instead of overlapping.
      splitRegionX0_ = region.x0;
      splitRegionW_ = width;
      splitRegionRows_ = totalRows;
      splitDrainChunk_ = drainPresentChunk ? 1 : 0;

#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
      bool csHeldStream = false;
      auto closePresentCsStream = [&]()
      {
        if (csHeldStream)
        {
          panel().endColorStream();
          csHeldStream = false;
        }
      };
      // CS-held data-only stream for any full-region present (both the gea3d
      // half-res path and full-res canvas apps). Per-chunk draw_bitmap/tx_color
      // drains ALL in-flight DMA before its command, which serializes the chunk
      // raster against the wire (~18MB/s effective, measured overlap=0). The
      // CS-held stream frames window+RAMWR ONCE then queues each chunk as a
      // data-only continuation — no mid-stream command drains the queue, so a
      // chunk's raster overlaps the previous chunk's DMA and the flush approaches
      // the 40MB/s wire floor. The historic CO5300 wedge (a command issued behind
      // in-flight color DMA) cannot occur: the only command is the opening RAMWR
      // on an idle queue.
      // NOTE: the autonomous stream (beginColorStreamAsync, co5300_async_stream.inc)
      // is WIP — esp_lcd rejects a no-acquire queue_trans (INVALID_ARG), so we
      // stay on the working acquired-bus CS-held stream here for now.
      // The window opens once the first strip is ready, so painting that strip
      // hides the end of the region before it.
      bool opensStream = !drainPresentChunk && totalRows > flushChunkRows_;
      auto openPresentCsStream = [&]()
      {
        opensStream = false;
        setFlushStage(FlushStage::PresentSetWindow, 0);
        const int64_t setWindowStartUs = esp_timer_get_time();
        csHeldStream = panel().setWindow(region.x0, region.y0, region.x1, region.y1) == ESP_OK &&
                       panel().beginColorStream(LCD_CMD_RAMWR) == ESP_OK;
        const int64_t windowDeltaUs = esp_timer_get_time() - setWindowStartUs;
        stats.setWindowUs += windowDeltaUs;
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
        splitWindowUs_ += windowDeltaUs;
#endif
        if (!csHeldStream)
          ESP_LOGW(kTag, "CO5300 present CS-held stream setup failed, falling back to draw_bitmap");
      };
      if (kGea3dTryFullFramePsram && opensStream)
        openPresentCsStream();
#else
      // The macro is off, so the CS-held present stream never runs. csHeldStream is
      // still referenced unconditionally by the gea3d full-frame PSRAM path below
      // (dead code while kGea3dTryFullFramePsram is false, but still compiled), so
      // it must be in scope here as a compile-time false.
      constexpr bool csHeldStream = false;
      auto closePresentCsStream = []() {};
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
      bool streamFlush = false;
      if (totalRows > flushChunkRows_)
      {
#if GEA_EMBEDDED_DISPLAY_CO5300_RAMWRC_CONTINUE
        setFlushStage(FlushStage::PresentSetWindow, 0);
        const int64_t setWindowStartUs = esp_timer_get_time();
        streamFlush = panel().setWindow(region.x0, region.y0, region.x1, region.y1) == ESP_OK;
        stats.setWindowUs += esp_timer_get_time() - setWindowStartUs;
        if (!streamFlush)
          ESP_LOGW(kTag, "CO5300 present window setup failed, falling back to draw_bitmap");
#else
        streamFlush = openColorStream(region.x0, region.y0, region.x1, region.y1, "present");
#endif
      }
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH && GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS > 0
      int streamChunksSincePace = 0;
#endif
      // Hoist each command's row extent out of the chunk loop: the replay
      // visits every command once per chunk, and at ~360 commands x ~19
      // chunks the extent switch inside rasterCommandRows (type dispatch +
      // field loads) dominates the rejected visits. One pass here, then a
      // two-compare skip per (chunk, command).
      const std::size_t presentCommandCount = frame.commands.size();
      presentCmdRowY0_.resize(presentCommandCount);
      presentCmdRowY1_.resize(presentCommandCount);
      for (std::size_t ci = 0; ci < presentCommandCount; ci++)
      {
        int cy0 = 0;
        int cy1 = platform_display::kHeight - 1;
        present::commandRowExtent(frame.commands[ci], platform_display::kHeight, cy0, cy1);
        const auto &cmd = frame.commands[ci];
        // Resolve baked text once; otherwise every DMA strip walks every glyph.
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        if (layerEnd_ && layersValid_ && cmd.type == platform_display::DisplayPresentCommandType::FillText) { cy0 = layerBoxes_[ci].y0; cy1 = layerBoxes_[ci].y1; }
        else
#endif
        if (cmd.type == platform_display::DisplayPresentCommandType::FillText && cmd.fontFamilyId >= 0)
        {
          int top, bottom;
          if (gea::framework::graphics::Canvas::measureTextInkY(cmd.text.c_str(), cmd.fontFamilyId, cmd.fontSizePx, top, bottom))
          {
            cy0 = cmd.y + top;
            cy1 = cmd.y + bottom;
          }
        }
        presentCmdRowY0_[ci] = cy0;
        presentCmdRowY1_[ci] = cy1;
      }
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      // TEMP [chunk.probe] (gea3d present-path work): arm per-chunk kick/done
      // capture for the first few pipelined full-width regions, but only after
      // the [wire.probe] runs are done (their mid-loop chunk-0 drains would
      // serialize the pipeline). Pairing each chunk's kick timestamp with its
      // DMA-completion timestamp (stamped in flushDoneCallback) reveals whether
      // chunk N+1's raster overlapped chunk N's DMA (kick[N+1] < done[N]) or the
      // pipeline serialized (kick[N+1] > done[N]) — i.e. exactly where the
      // missing raster/DMA overlap went.
      static int s_splitProbeRuns = 0;
      const bool splitProbeThisRegion = s_splitProbeRuns < 3 && wireProbeRuns_ >= 3 &&
                                        !drainPresentChunk && totalRows > flushChunkRows_;
      if (splitProbeThisRegion)
      {
        splitKickN_ = 0;
        splitDoneN_ = 0;
        splitProbeArm_ = true;
      }
#endif
      // gea3d full-frame continuous-DMA path (presentScale_==2, CS-held): raster
      // the ENTIRE upscaled frame into one 1MB-aligned PACKED PSRAM buffer (cross-
      // core), then queue it as ONE CS-held stream. queueColorStreamData splits it
      // into 32KB sub-transactions and the SPI-done ISR chains them back-to-back,
      // so the wire runs continuously (~40MB/s) instead of stalling one chunk per
      // raster. Every other present path takes the serial loop below.
      if (kGea3dTryFullFramePsram && presentScale_ == 2 && csHeldStream && !gea3dStreamFrame_)
      {
        // Round the buffer up to 64 bytes so the tail sub-transaction's length is
        // 64-aligned (a full frame's byte count usually isn't) — direct PSRAM DMA
        // needs addr AND len 64-aligned. The few pad pixels stream past the window.
        std::size_t allocBytes = static_cast<std::size_t>(platform_display::kWidth) *
                                 platform_display::kHeight * sizeof(std::uint16_t);
        allocBytes = (allocBytes + 63) & ~static_cast<std::size_t>(63);
        const std::size_t freeInt = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
        const std::size_t largeInt = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
        const std::size_t freeDma = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        const std::size_t largeDma = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        ESP_LOGW(kTag, "gea3d full-frame: need=%u  internal free=%u largest=%u  DMA free=%u largest=%u",
                 static_cast<unsigned>(allocBytes), static_cast<unsigned>(freeInt),
                 static_cast<unsigned>(largeInt), static_cast<unsigned>(freeDma),
                 static_cast<unsigned>(largeDma));
        // Internal SRAM is dma_capable; try there first (no PSRAM DMA problem).
        gea3dStreamFrame_ = static_cast<std::uint16_t *>(
            heap_caps_aligned_alloc(64, allocBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
        if (!gea3dStreamFrame_)
          ESP_LOGE(kTag, "gea3d full-frame: 411KB internal alloc FAILED (largest DMA block=%u)",
                   static_cast<unsigned>(largeDma));
        if (gea3dStreamFrame_)
          std::memset(gea3dStreamFrame_, 0, allocBytes);
        if (!gea3dStreamFrame_)
          ESP_LOGE(kTag, "gea3d full-frame PSRAM alloc failed; using chunked path");
      }
      const bool fullFrame = kGea3dTryFullFramePsram && presentScale_ == 2 && csHeldStream && gea3dStreamFrame_ != nullptr;
      if (fullFrame)
      {
        const int frameW = width;
        const int frameH = region.y1 - region.y0 + 1;
        const std::size_t framePixBytes = static_cast<std::size_t>(frameW) * frameH * sizeof(std::uint16_t);
        // Stream a 64-aligned length (pad pixels are zero, past the panel window).
        const std::size_t frameBytes = (framePixBytes + 63) & ~static_cast<std::size_t>(63);
        // 1. Raster every chunk into the packed frame (stride == frameW); cross-core.
        for (int row = region.y0; row <= region.y1; row += flushChunkRows_)
        {
          int chunkRows = flushChunkRows_;
          if (row + chunkRows > region.y1 + 1)
            chunkRows = region.y1 - row + 1;
          if (chunkRows <= 0)
            break;
          std::uint16_t *dst = gea3dStreamFrame_ + static_cast<std::size_t>(row - region.y0) * frameW;
          setFlushStage(FlushStage::PresentRaster, row);
          ChunkRasterJob job{this, dst, &frame, presentCommandCount, row, chunkRows, frameW, region.x0};
          const bool submitted = gea_render_parallel_submit(chunkRasterTrampoline, &job, 0, 0);
          if (!submitted)
            rasterPresentChunkInto(dst, row, chunkRows, frameW, frame, presentCommandCount, region.x0);
          if (submitted)
            gea_render_parallel_wait_blocking();
        }
        // 2. Flush the CPU's writes out of cache so the DMA reads real pixels.
        esp_cache_msync(gea3dStreamFrame_, frameBytes,
                        ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
        // 3. One continuous CS-held stream of the whole frame; take a slot for the
        //    completion callback (the shared region tail below spins until it returns).
        setFlushStage(FlushStage::PresentTx, region.y0);
        const int64_t txStart = esp_timer_get_time();
        xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000));
        const esp_err_t err = panel().queueColorStreamData(gea3dStreamFrame_, frameBytes,
                                                           /*keepCsActiveAfter=*/false,
                                                           /*signalCompletion=*/true);
        stats.chunkCount++;
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
        splitTxKickUs_ += esp_timer_get_time() - txStart;
        splitTxKickN_++;
#endif
        if (err != ESP_OK)
        {
          ESP_LOGE(kTag, "gea3d full-frame stream failed: %s", esp_err_to_name(err));
          xSemaphoreGive(flushSlots_);
          closePresentCsStream();
          setFlushStage(FlushStage::Idle, 0);
          return false;
        }
      }
      else
      for (int sent = 0, chunkRows = 0; sent < totalRows; sent += chunkRows)
      {
        chunkRows = flushChunkRows_;
#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
        // Prime DMA with a short band. Rasterising the first full band
        // delays every transfer, since there is no previous DMA to overlap.
        if ((opensStream || csHeldStream) && sent == 0 && totalRows > 2 * flushChunkRows_ && chunkRows > 16)
          chunkRows = 16;
#endif
        chunkRows = std::min(chunkRows, totalRows - sent);
        if (chunkRows <= 0)
          break;
        const int row = uploadRow(region.y0, region.y1, sent, chunkRows);

        const int pixelCount = width * chunkRows;
        setFlushDetail(region.x0, row, region.x1, row + chunkRows - 1, chunkRows, pixelCount);
        if (pixelCount > flushBufferCapacity_)
        {
          ESP_LOGE(kTag, "LCD present chunk too large: %d > %d", pixelCount, flushBufferCapacity_);
          closePresentCsStream();
          return false;
        }

        const int64_t slotWaitStartUs = esp_timer_get_time();
        setFlushStage(FlushStage::PresentWaitSlot, row);
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        blendReady_ = takeBlend();
        if (!blendReady_ && xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
#else
        if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
#endif
        {
          ESP_LOGE(kTag, "LCD present timed out waiting for slot");
          closePresentCsStream();
          setFlushStage(FlushStage::Idle, 0);
          return false;
        }
        const int64_t slotWaitDeltaUs = esp_timer_get_time() - slotWaitStartUs;
        stats.slotWaitUs += slotWaitDeltaUs;
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
        splitSlotWaitUs_ += slotWaitDeltaUs;
#endif

        std::uint16_t *buffer = flushBuffers_[flushBufferIndex_];
        flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && GEA_EMBEDDED_DISPLAY_LAYER_CACHE
        // Pipeline the next strip directly into the next DMA buffer. The
        // other core draws the foreground of the current strip.
        if (assisting_ && row + chunkRows >= layerH * 7 / 8) finishAssist();
        if (fusedCount_ && !layersValid_ && layerEnd_ && blendDone_ && presentTask_ &&
            !drainPresentChunk && width == layerW && totalRows == layerH &&
            row + chunkRows < layerH && (assisting_ || !presentBusy_.load(std::memory_order_acquire))) {
          blendSlot_ = flushBufferIndex_;
          blendStart_ = row + chunkRows;
          if (assisting_) xSemaphoreGive(blendRequest_);
          else {
            blending_.store(&frame, std::memory_order_release);
            xTaskNotifyGive(presentTask_);
          }
        }
#endif
        setFlushStage(FlushStage::PresentRaster, row);
        const int64_t rasterStartUs = esp_timer_get_time();
        rasterPresentChunkInto(buffer, row, chunkRows, width, frame, presentCommandCount, region.x0);
        stats.rasterUs += esp_timer_get_time() - rasterStartUs;

#if !GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
        const int64_t byteSwapStartUs = esp_timer_get_time();
        for (int i = 0; i < pixelCount; i++)
        {
          buffer[i] = pixel::byteSwap16(buffer[i]);
        }
        stats.byteSwapUs += esp_timer_get_time() - byteSwapStartUs;
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
        // The region before this one may still be sending. This strip has a slot.
        if (!endPresentTail(1))
        {
          xSemaphoreGive(flushSlots_);
          setFlushStage(FlushStage::Idle, 0);
          return false;
        }
        if (opensStream)
          openPresentCsStream();
#endif
        const int64_t txStartUs = esp_timer_get_time();
        setFlushStage(FlushStage::PresentTx, row);
#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM
        esp_err_t err;
        if (csHeldStream)
        {
          // Data-only continuation: nothing here sends a panel command, so
          // nothing drains the SPI queue — this chunk's raster already ran
          // while the previous chunk's DMA streamed.
          const bool lastChunk = row + chunkRows > region.y1;
          err = panel().queueColorStreamData(buffer,
                                             pixelCount * sizeof(std::uint16_t),
                                             /*keepCsActiveAfter=*/!lastChunk,
                                             /*signalCompletion=*/true);
        }
        else
        {
          err = panel().drawBitmap(region.x0, row, region.x1 + 1, row + chunkRows, buffer);
        }
#elif GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH
        esp_err_t err;
        if (streamFlush)
        {
          const int command = row == region.y0 ? LCD_CMD_RAMWR : LCD_CMD_RAMWRC;
          err = panel().txColor(command, buffer, pixelCount * sizeof(std::uint16_t));
        }
        else
        {
          err = panel().drawBitmap(region.x0, row, region.x1 + 1, row + chunkRows, buffer);
        }
#else
        esp_err_t err = panel().drawBitmap(region.x0, row, region.x1 + 1, row + chunkRows, buffer);
#endif
        const int64_t txKickDelta = esp_timer_get_time() - txStartUs;
        stats.txUs += txKickDelta;
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
        splitTxKickUs_ += txKickDelta;
        splitTxKickN_++;
        // [chunk.probe] kick side: the DMA is now in flight (queueColorStreamData
        // returns after enqueue, not completion). done side is stamped in the ISR.
        if (splitProbeArm_ && splitKickN_ < kSplitProbeSlots)
          splitKickTs_[splitKickN_++] = esp_timer_get_time();
#endif
        stats.chunkCount++;
        if (err != ESP_OK)
        {
          ESP_LOGE(kTag, "LCD present failed: %s", esp_err_to_name(err));
          xSemaphoreGive(flushSlots_);
          closePresentCsStream();
          setFlushStage(FlushStage::Idle, 0);
          return false;
        }
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
        // TEMP one-shot wire probe (gea3d present-path work): with the queue
        // empty (region's first chunk), kick→drain isolates one chunk's raw
        // link time. 65.6KB at a true 40MB/s ≈ 1.7ms; ≈3.3ms means the link
        // runs at half rate and per-chunk drains were never the bottleneck.
        {
          if (row == region.y0 && wireProbeRuns_ < 3)
          {
            const int64_t probeStart = esp_timer_get_time();
            if (waitForFlushCompleteSpin())
            {
              const int64_t drainUs = esp_timer_get_time() - probeStart;
              std::printf("[wire.probe] chunk0 %dpx %dB kick=%lldus drain=%lldus total=%lldus\n",
                          pixelCount, pixelCount * static_cast<int>(sizeof(std::uint16_t)),
                          static_cast<long long>(txKickDelta), static_cast<long long>(drainUs),
                          static_cast<long long>(txKickDelta + drainUs));
              wireProbeRuns_++;
            }
          }
        }
#endif

#if GEA_EMBEDDED_DISPLAY_CO5300_STREAM_FLUSH && GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS > 0
        if (streamFlush)
        {
          streamChunksSincePace++;
          const int nextRow = row + chunkRows;
          if (streamChunksSincePace >= GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS && nextRow <= region.y1)
          {
            setFlushStage(FlushStage::PresentWaitComplete, row);
            const int64_t paceWaitStartUs = esp_timer_get_time();
            if (!waitForFlushComplete())
            {
              setFlushStage(FlushStage::Idle, 0);
              return false;
            }
            stats.completeWaitUs += esp_timer_get_time() - paceWaitStartUs;
            streamChunksSincePace = 0;
          }
        }
#endif

        // General canvas presents stay serialized: complex command streams have
        // wedged the CO5300 when drawBitmap/RAMWRC commands were issued behind
        // in-flight color DMA. The full-screen clear + batched-circles path is
        // the older measured fast path, so let it keep queued chunks and drain
        // once at the region tail.
        if (drainPresentChunk)
        {
          setFlushStage(FlushStage::PresentWaitComplete, row);
          const int64_t chunkDrainStartUs = esp_timer_get_time();
          // Spin-wait for this chunk's DMA rather than blocking. A narrow
          // present chunk's DMA is tiny (~tens of us on the wire), but a
          // BLOCKING xSemaphoreTake is woken by the SPI-completion ISR on the
          // SPI host's core while this frame task is pinned to APP_FRAME_TASK_CORE
          // — paying a cross-core reschedule (~700us/chunk). Across the 5-6
          // narrow chunks a canvas-direct app (canvas-3d) flushes per frame, that
          // turned ~1ms of real DMA into ~5-6ms of pure wakeup latency. Busy-poll
          // the slot count instead; it returns within the real DMA time, then
          // falls back to blocking past the 2ms budget. The spin still waits for
          // DMA-idle before the next panel command, so 569873c1's CO5300 TX-wedge
          // serialization is preserved (it polls the same drain condition).
          if (!waitForFlushCompleteSpin())
          {
            setFlushStage(FlushStage::Idle, 0);
            return false;
          }
          stats.completeWaitUs += esp_timer_get_time() - chunkDrainStartUs;
        }
      }

#if GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM && !GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      // Everything is painted: the app, or the next region, can go on while the
      // last strips are sent. The presenting task has nothing else to do.
      if (csHeldStream && !onPresentTask())
      {
        presentTail_.store(true, std::memory_order_release);
        stats.pixelCount += width * totalRows;
        setFlushStage(FlushStage::Idle, 0);
        return true;
      }
#endif
      setFlushStage(FlushStage::PresentWaitComplete, region.y0);
      const int64_t waitStartUs = esp_timer_get_time();
      // Region tail: spin for the last queued chunks' DMA (same cross-core
      // rationale as the per-chunk drain above). For a full-width pipelined
      // present the spin busy-polls until the real tail DMA completes (within
      // the 4ms budget); for narrow regions it returns almost immediately.
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT && !GEA_EMBEDDED_DISPLAY_LAYER_CACHE
      // A presenter can sleep through the DMA tail while the producer draws.
      const bool drained = xTaskGetCurrentTaskHandle() == presentTask_
                               ? waitForFlushComplete() : waitForFlushCompleteSpin(4000);
#else
      const bool drained = waitForFlushCompleteSpin(4000);
#endif
      if (!drained)
      {
        closePresentCsStream();
        setFlushStage(FlushStage::Idle, 0);
        return false;
      }
      // Bus release only after the tail DMA drained: endColorStream drops the
      // acquired bus without waiting for in-flight transactions itself.
      closePresentCsStream();
      const int64_t completeWaitDeltaUs = esp_timer_get_time() - waitStartUs;
      stats.completeWaitUs += completeWaitDeltaUs;
#if GEA_EMBEDDED_DISPLAY_PRESENT_SPLIT_LOG
      splitCompleteWaitUs_ += completeWaitDeltaUs;
      // [chunk.probe] tail: the region tail drain above guarantees every chunk's
      // done callback has fired, so kick[i]/done[i] pair by index (single SPI
      // channel completes in submission order). wire = one chunk's real DMA time;
      // gap = prevDone->kick latency (raster not overlapped); overlap=1 means
      // chunk i's kick beat chunk i-1's completion (the pipeline is working).
      if (splitProbeThisRegion)
      {
        splitProbeArm_ = false;
        const int pairs = splitKickN_ < splitDoneN_ ? splitKickN_ : splitDoneN_;
        std::printf("[chunk.probe] region rows=%d kicks=%d dones=%d chunkRows=%d\n",
                    region.y1 - region.y0 + 1, splitKickN_, splitDoneN_, flushChunkRows_);
        for (int i = 0; i < pairs; i++)
        {
          const int64_t wireUs = splitDoneTs_[i] - splitKickTs_[i];
          const int64_t gapUs = i > 0 ? splitKickTs_[i] - splitDoneTs_[i - 1] : 0;
          const int overlap = (i > 0 && splitKickTs_[i] < splitDoneTs_[i - 1]) ? 1 : 0;
          std::printf("[chunk.probe]  #%d wire=%lldus gap(prevDone->kick)=%lldus overlap=%d\n",
                      i, static_cast<long long>(wireUs), static_cast<long long>(gapUs), overlap);
        }
        s_splitProbeRuns++;
      }
#endif
      stats.pixelCount += width * (region.y1 - region.y0 + 1);
      setFlushStage(FlushStage::Idle, 0);
      return true;
    }

    void renderCharToFramebuffer(int column, int row, char c)
    {
      if (!frameBuffer_)
        return;
      const std::uint8_t *glyph = gea::framework::graphics::FontRegistry::bitmap8x16().glyphRows(c);
      const int originX = column * platform_display::kConsoleGlyphWidth;
      const int originY = row * platform_display::kConsoleGlyphHeight;
      for (int fontRow = 0; fontRow < platform_display::kConsoleFontHeight; fontRow++)
      {
        const std::uint8_t bits = glyph[fontRow];
        for (int fontBit = 0; fontBit < platform_display::kConsoleFontWidth; fontBit++)
        {
          const std::uint16_t color = (bits & (0x80 >> fontBit)) ? kConsoleForeground : kConsoleBackground;
          for (int sy = 0; sy < platform_display::kConsoleFontScale; sy++)
          {
            const int py = originY + fontRow * platform_display::kConsoleFontScale + sy;
            if (py >= logicalDisplayHeight())
              break;
            for (int sx = 0; sx < platform_display::kConsoleFontScale; sx++)
            {
              const int px = originX + fontBit * platform_display::kConsoleFontScale + sx;
              if (px < logicalDisplayWidth())
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
              {
                if (softwareLandscapeActive())
                  frameBuffer_[(platform_display::kNativeHeight - 1 - px) *
                                   platform_display::kNativeWidth +
                               py] = color;
                else
                  frameBuffer_[py * physicalFramebufferStridePixels() + px] = color;
              }
#else
                frameBuffer_[py * kFramebufferStridePx + px] = color;
#endif
            }
          }
        }
      }
    }

    void scrollUp()
    {
      cursorRow_ = platform_display::kConsoleRows - 1;
      cursorColumn_ = 0;
      canvas_.clear(kConsoleBackground);
      flush();
    }

    void newline()
    {
      cursorColumn_ = 0;
      cursorRow_++;
      if (cursorRow_ >= platform_display::kConsoleRows)
        scrollUp();
    }

    int physicalFramebufferRow(int absoluteRow) const
    {
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
      if (regionH_ > 0 && absoluteRow >= regionY_ && absoluteRow < regionY_ + regionH_)
      {
        int rel = (absoluteRow - regionY_) + scrollOffsetY_;
        rel %= regionH_;
        if (rel < 0)
          rel += regionH_;
        return regionY_ + rel;
      }
#endif
      return absoluteRow;
    }

    bool sourceRowsScrolled() const
    {
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
      return regionH_ > 0 && scrollOffsetY_ != 0;
#else
      return false;
#endif
    }

    int sourceFramebufferRow(const std::uint16_t *source, int absoluteRow) const
    {
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE
      // The diagnostic PSRAM source is already in physical panel row order.
      // Do not apply the software-scroll framebuffer row rotation to it.
      if (source == directPsramStaticTxProbe_)
        return absoluteRow;
#endif
      return physicalFramebufferRow(absoluteRow);
    }

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH && GEA_EMBEDDED_PIXEL_PANEL_ENDIAN && GEA_EMBEDDED_DISPLAY_HAS_ESP_CACHE
    bool canDirectFramebufferFlush(const std::uint16_t *source, int x0, int width, int totalRows, bool waitAtEnd) const
    {
      if (directPsramFlushDisabled_)
        return false;
      if (worldPixels_)
        return false;
      if (!canUseFramebufferColorStream(x0, width, totalRows, waitAtEnd))
        return false;
      if (source != frameBuffer_
#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
          && source != backFrameBuffer_
#endif
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
          && source != presentBuffer_
#endif
      )
      {
        return false;
      }
      if (x0 != 0 || width != platform_display::kWidth)
        return false;
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_PADDED_ROW_STREAM
      return kFramebufferStridePx >= platform_display::kWidth;
#else
      return kFramebufferStridePx == platform_display::kWidth;
#endif
    }

    const std::uint16_t *directPsramSourceFor(const std::uint16_t *source) const
    {
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE
      if (directPsramStaticTxProbe_)
        return directPsramStaticTxProbe_;
#endif
      return source;
    }

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE
    void fillDirectPsramStaticTxProbe()
    {
      if (!directPsramStaticTxProbe_)
        return;

      for (int y = 0; y < platform_display::kHeight; y++)
      {
        for (int x = 0; x < kFramebufferStridePx; x++)
        {
          if (x >= platform_display::kWidth)
          {
            directPsramStaticTxProbe_[y * kFramebufferStridePx + x] = pixel::fromRgb565(0x0000);
            continue;
          }

          const int r = (x * 31) / (platform_display::kWidth - 1);
          const int g = (y * 63) / (platform_display::kHeight - 1);
          const int checker = ((x / 16) ^ (y / 16)) & 1;
          const int b = checker ? 31 : ((x + y) & 31);
          const std::uint16_t rgb565 = static_cast<std::uint16_t>((r << 11) | (g << 5) | b);
          directPsramStaticTxProbe_[y * kFramebufferStridePx + x] = pixel::fromRgb565(rgb565);
        }
      }
    }
#endif

#if GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP
    // Whole rows straight from the PSRAM framebuffer, in bands from the last to
    // the first. Every band starts on a cache line, so the region grows by the
    // few rows that takes; the framebuffer holds their current pixels.
    DirectFlushResult flushFramebufferRowsDirectBottomUp(const std::uint16_t *source, int y0, int y1)
    {
      constexpr int kRowBytes = platform_display::kWidth * static_cast<int>(sizeof(std::uint16_t));
      constexpr int kLineRows = static_cast<int>(kDirectPsramAlignmentBytes) / std::gcd(static_cast<int>(kDirectPsramAlignmentBytes), kRowBytes);
      constexpr int kBandRows = kDirectPsramMaxTransferBytes / kRowBytes / kLineRows * kLineRows;
      static_assert(kBandRows > 0 && platform_display::kHeight % kLineRows == 0, "bands cannot start on cache lines");
      if (sourceRowsScrolled())
        return DirectFlushResult::Fallback;

      const int first = y0 - y0 % kLineRows;
      const int end = (y1 / kLineRows + 1) * kLineRows;
      bool sentAny = false;
      for (int below = end; below > first;)
      {
        const int rows = std::min(kBandRows, below - first);
        const int row = below - rows;
        setFlushDetail(0, row, platform_display::kWidth - 1, below - 1, rows, platform_display::kWidth * rows);
        setFlushStage(FlushStage::WaitSlot, row);
        const int64_t slotWaitStartUs = esp_timer_get_time();
        if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
        {
          ESP_LOGE(kTag, "LCD direct PSRAM upload timed out waiting for slot");
          setFlushStage(FlushStage::Idle, 0);
          return DirectFlushResult::Failed;
        }
        const int64_t txStartUs = esp_timer_get_time();
        flushStats_.slotWaitUs += txStartUs - slotWaitStartUs;
        setFlushStage(FlushStage::Tx, row);
        const esp_err_t err = panel().drawBitmap(0, row, platform_display::kWidth, below, &source[row * kFramebufferStridePx]);
        flushStats_.txUs += esp_timer_get_time() - txStartUs;
        flushStats_.chunkCount++;
        if (err != ESP_OK)
        {
          ESP_LOGW(kTag, "LCD direct PSRAM upload rejected: %s; falling back to staging buffer", esp_err_to_name(err));
          xSemaphoreGive(flushSlots_);
          directPsramFlushDisabled_ = true;
          setFlushStage(FlushStage::Idle, 0);
          return sentAny ? DirectFlushResult::Failed : DirectFlushResult::Fallback;
        }
        sentAny = true;
        below = row;
      }

      setFlushStage(FlushStage::WaitComplete, y0);
      const int64_t waitStartUs = esp_timer_get_time();
      const bool drained = waitForFlushComplete();
      flushStats_.completeWaitUs += esp_timer_get_time() - waitStartUs;
      flushStats_.pixelCount += platform_display::kWidth * (end - first);
      setFlushStage(FlushStage::Idle, 0);
      return drained ? DirectFlushResult::Done : DirectFlushResult::Failed;
    }
#endif

    DirectFlushResult flushFramebufferRectDirect(const std::uint16_t *source, int x0, int y0, int x1, int y1)
    {
      bool sentAny = false;
      int directPixelsSent = 0;
      const int width = x1 - x0 + 1;
      int row = y0;

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM && \
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
      bool colorStreamOpen = false;
      auto closeColorStream = [&]()
      {
        if (colorStreamOpen)
        {
          panel().endColorStream();
          colorStreamOpen = false;
        }
      };
#else
      auto closeColorStream = []() {};
#endif
      auto finishDirect = [&](DirectFlushResult result)
      {
        closeColorStream();
        setFlushStage(FlushStage::Idle, 0);
        return result;
      };

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
      setFlushStage(FlushStage::SetWindow, 0);
      const int64_t setWindowStartUs = esp_timer_get_time();
      const esp_err_t windowErr = panel().setWindow(x0, y0, x1, y1);
      flushStats_.setWindowUs += esp_timer_get_time() - setWindowStartUs;
      if (windowErr != ESP_OK)
      {
        ESP_LOGW(kTag, "LCD direct PSRAM stream window setup failed: %s; falling back to staging buffer", esp_err_to_name(windowErr));
        return finishDirect(DirectFlushResult::Fallback);
      }
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM
      setFlushStage(FlushStage::Tx, y0);
      const int64_t streamStartUs = esp_timer_get_time();
      const esp_err_t streamErr = panel().beginColorStream(LCD_CMD_RAMWR);
      flushStats_.txUs += esp_timer_get_time() - streamStartUs;
      if (streamErr != ESP_OK)
      {
        ESP_LOGW(kTag, "LCD direct PSRAM CS-held stream start failed: %s; falling back to staging buffer", esp_err_to_name(streamErr));
        return finishDirect(DirectFlushResult::Fallback);
      }
      colorStreamOpen = true;
#endif
#endif

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS > 0 && \
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
      int streamChunksSincePace = 0;
#endif

      while (row <= y1)
      {
        int chunkRows = flushChunkRows_;
        if (row + chunkRows > y1 + 1)
          chunkRows = y1 - row + 1;
        if (chunkRows <= 0)
          break;

        int spanRows = 1;
        const int physRow = sourceFramebufferRow(source, row);
        while (spanRows < chunkRows)
        {
          const int nextLogicalRow = row + spanRows;
          const int nextPhysRow = sourceFramebufferRow(source, nextLogicalRow);
          if (nextPhysRow != physRow + spanRows)
            break;
          spanRows++;
        }

        const int pixelCount = width * spanRows;
        setFlushDetail(x0, row, x1, row + spanRows - 1, spanRows, pixelCount);

        const int rowBytes = width * static_cast<int>(sizeof(std::uint16_t));
        const bool sourceRowsAreContiguous = kFramebufferStridePx == width;
        const int maxRowsPerDirectSegment =
            sourceRowsAreContiguous ? (kDirectPsramMaxTransferBytes / rowBytes) : 0;
        if (sourceRowsAreContiguous && maxRowsPerDirectSegment <= 0)
        {
          ESP_LOGW(kTag, "LCD direct PSRAM transfer cap too small for one row; falling back to staging buffer");
          directPsramFlushDisabled_ = true;
          return finishDirect(sentAny ? DirectFlushResult::Failed : DirectFlushResult::Fallback);
        }

        auto drainPendingDirect = [&](int drainRow) -> bool
        {
          if (!sentAny)
            return true;
          setFlushStage(FlushStage::WaitComplete, drainRow);
          const int64_t waitStartUs = esp_timer_get_time();
          if (!waitForFlushComplete())
          {
            return false;
          }
          flushStats_.completeWaitUs += esp_timer_get_time() - waitStartUs;
          sentAny = false;
          return true;
        };
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
        (void)drainPendingDirect;
#else
        auto sendStagedExactRows = [&](int stagedRow, int stagedRows) -> bool
        {
          if (stagedRows <= 0)
            return true;
          if (!drainPendingDirect(stagedRow))
            return false;

          const int stagedPixels = width * stagedRows;
          if (stagedPixels > flushBufferCapacity_)
          {
            ESP_LOGE(kTag, "LCD direct staged exact chunk too large: %d > %d", stagedPixels, flushBufferCapacity_);
            return false;
          }

          const int64_t slotWaitStartUs = esp_timer_get_time();
          setFlushStage(FlushStage::WaitSlot, stagedRow);
          if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
          {
            ESP_LOGE(kTag, "LCD direct staged exact stream timed out waiting for slot");
            return false;
          }
          flushStats_.slotWaitUs += esp_timer_get_time() - slotWaitStartUs;

          std::uint16_t *buffer = flushBuffers_[flushBufferIndex_];
          flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
          setFlushStage(FlushStage::Copy, stagedRow);
          const int64_t copyStartUs = esp_timer_get_time();
          copyFlushRows(buffer, source, x0, width, stagedRow, stagedRows);
          flushStats_.copyUs += esp_timer_get_time() - copyStartUs;

#if !GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
          const int64_t byteSwapStartUs = esp_timer_get_time();
          for (int i = 0; i < stagedPixels; i++)
          {
            buffer[i] = pixel::byteSwap16(buffer[i]);
          }
          flushStats_.byteSwapUs += esp_timer_get_time() - byteSwapStartUs;
#endif

          setFlushStage(FlushStage::SetWindow, stagedRow);
          const int64_t windowStartUs = esp_timer_get_time();
          const esp_err_t windowErr =
              panel().setWindow(x0, stagedRow, x1, stagedRow + stagedRows - 1);
          flushStats_.setWindowUs += esp_timer_get_time() - windowStartUs;
          if (windowErr != ESP_OK)
          {
            ESP_LOGW(kTag, "LCD direct staged exact window setup failed: %s", esp_err_to_name(windowErr));
            xSemaphoreGive(flushSlots_);
            directPsramFlushDisabled_ = true;
            return false;
          }

          setFlushStage(FlushStage::Tx, stagedRow);
          const int64_t txStartUs = esp_timer_get_time();
          const esp_err_t err =
              panel().txColor(LCD_CMD_RAMWR, buffer, static_cast<std::size_t>(stagedPixels) * sizeof(std::uint16_t));
          flushStats_.txUs += esp_timer_get_time() - txStartUs;
          flushStats_.chunkCount++;
          if (err != ESP_OK)
          {
            ESP_LOGW(kTag, "LCD direct staged exact stream rejected: %s", esp_err_to_name(err));
            xSemaphoreGive(flushSlots_);
            directPsramFlushDisabled_ = true;
            return false;
          }

          sentAny = true;
          directPixelsSent += stagedPixels;
          return true;
        };
#endif

        int spanRowsSent = 0;
        while (spanRowsSent < spanRows)
        {
          const int segmentRow = row + spanRowsSent;
          const int segmentPhysRow = physRow + spanRowsSent;

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STAGED_PREFIX_ROWS > 0 && \
    !GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
          if (segmentRow == y0 && spanRowsSent == 0 && kDirectPsramStagedPrefixRows > 0)
          {
            int stagedRows = kDirectPsramStagedPrefixRows;
            if (stagedRows > spanRows)
              stagedRows = spanRows;
            if (stagedRows > flushChunkRows_)
              stagedRows = flushChunkRows_;
            // Stage the first panel transfer inside the direct flush sequence.
            // Do not call the normal fallback flusher here; mixing two flush
            // engines before the direct PSRAM body can leave the panel black.
            if (!sendStagedExactRows(segmentRow, stagedRows))
              return finishDirect(DirectFlushResult::Failed);
            spanRowsSent += stagedRows;
            continue;
          }
#endif

          if (!sourceRowsAreContiguous)
          {
            int segmentRows = spanRows - spanRowsSent;
            if (segmentRows > flushChunkRows_)
              segmentRows = flushChunkRows_;
            const int segmentPixels = width * segmentRows;
            if (segmentPixels > flushBufferCapacity_)
            {
              ESP_LOGE(kTag, "LCD direct packed chunk too large: %d > %d", segmentPixels, flushBufferCapacity_);
              return finishDirect(DirectFlushResult::Failed);
            }

            const int64_t slotWaitStartUs = esp_timer_get_time();
            setFlushStage(FlushStage::WaitSlot, segmentRow);
            if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
            {
              ESP_LOGE(kTag, "LCD direct packed stream timed out waiting for slot");
              return finishDirect(DirectFlushResult::Failed);
            }
            flushStats_.slotWaitUs += esp_timer_get_time() - slotWaitStartUs;

            std::uint16_t *buffer = flushBuffers_[flushBufferIndex_];
            flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
            setFlushStage(FlushStage::Copy, segmentRow);
            const int64_t copyStartUs = esp_timer_get_time();
            copyFlushRows(buffer, source, x0, width, segmentRow, segmentRows);
            flushStats_.copyUs += esp_timer_get_time() - copyStartUs;

#if !GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
            const int64_t byteSwapStartUs = esp_timer_get_time();
            for (int i = 0; i < segmentPixels; i++)
            {
              buffer[i] = pixel::byteSwap16(buffer[i]);
            }
            flushStats_.byteSwapUs += esp_timer_get_time() - byteSwapStartUs;
#endif

            setFlushStage(FlushStage::Tx, segmentRow);
            const int64_t txStartUs = esp_timer_get_time();
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM && \
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
            const bool hasMoreDirectWork = spanRowsSent + segmentRows < spanRows || row + spanRows <= y1;
            const esp_err_t err = panel().queueColorStreamData(buffer,
                                                               static_cast<std::size_t>(segmentPixels) * sizeof(std::uint16_t),
                                                               hasMoreDirectWork,
                                                               /*signalCompletion=*/true);
#else
            const int command = sentAny ? LCD_CMD_RAMWRC : LCD_CMD_RAMWR;
            const esp_err_t err =
                panel().txColor(command, buffer, static_cast<std::size_t>(segmentPixels) * sizeof(std::uint16_t));
#endif
            flushStats_.txUs += esp_timer_get_time() - txStartUs;
            flushStats_.chunkCount++;
            if (err != ESP_OK)
            {
              ESP_LOGW(kTag, "LCD direct packed stream rejected: %s; falling back to staging buffer", esp_err_to_name(err));
              xSemaphoreGive(flushSlots_);
              directPsramFlushDisabled_ = true;
              return finishDirect(sentAny ? DirectFlushResult::Failed : DirectFlushResult::Fallback);
            }

            sentAny = true;
            directPixelsSent += segmentPixels;
            spanRowsSent += segmentRows;

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS > 0 && \
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
            streamChunksSincePace++;
            const bool hasMoreWork = spanRowsSent < spanRows || row + spanRows <= y1;
            if (streamChunksSincePace >= GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS && hasMoreWork)
            {
              setFlushStage(FlushStage::WaitComplete, segmentRow);
              const int64_t paceWaitStartUs = esp_timer_get_time();
              if (!waitForFlushComplete())
              {
                return finishDirect(DirectFlushResult::Failed);
              }
              flushStats_.completeWaitUs += esp_timer_get_time() - paceWaitStartUs;
              streamChunksSincePace = 0;
            }
#endif
            continue;
          }

          const auto *directBytes = reinterpret_cast<const std::uint8_t *>(
              &source[segmentPhysRow * kFramebufferStridePx]);

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGN_TRANSFERS
          if ((reinterpret_cast<std::uintptr_t>(directBytes) & (kDirectPsramAlignmentBytes - 1)) != 0)
          {
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
            int stagedRows = 1;
            while (spanRowsSent + stagedRows < spanRows)
            {
              const auto *nextBytes = reinterpret_cast<const std::uint8_t *>(
                  &source[(segmentPhysRow + stagedRows) * kFramebufferStridePx]);
              if ((reinterpret_cast<std::uintptr_t>(nextBytes) & (kDirectPsramAlignmentBytes - 1)) == 0)
                break;
              stagedRows++;
            }
            if (stagedRows > flushChunkRows_)
              stagedRows = flushChunkRows_;

            const int segmentPixels = width * stagedRows;
            if (segmentPixels > flushBufferCapacity_)
            {
              ESP_LOGE(kTag, "LCD direct aligned-prefix chunk too large: %d > %d", segmentPixels, flushBufferCapacity_);
              return finishDirect(DirectFlushResult::Failed);
            }

            const int64_t slotWaitStartUs = esp_timer_get_time();
            setFlushStage(FlushStage::WaitSlot, segmentRow);
            if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
            {
              ESP_LOGE(kTag, "LCD direct aligned-prefix stream timed out waiting for slot");
              return finishDirect(DirectFlushResult::Failed);
            }
            flushStats_.slotWaitUs += esp_timer_get_time() - slotWaitStartUs;

            std::uint16_t *buffer = flushBuffers_[flushBufferIndex_];
            flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
            setFlushStage(FlushStage::Copy, segmentRow);
            const int64_t copyStartUs = esp_timer_get_time();
            // WARNING: packed 410px RGB565 rows are 820 bytes, so physical
            // framebuffer row starts are only 64-byte aligned every 16 rows.
            // Do not direct-DMA an unaligned PSRAM row here; it causes the
            // random horizontal colour bands seen during scroll. Stage only
            // the unaligned prefix/tail, then return to aligned PSRAM DMA.
            copyFlushRows(buffer, source, x0, width, segmentRow, stagedRows);
            flushStats_.copyUs += esp_timer_get_time() - copyStartUs;

#if !GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
            const int64_t byteSwapStartUs = esp_timer_get_time();
            for (int i = 0; i < segmentPixels; i++)
            {
              buffer[i] = pixel::byteSwap16(buffer[i]);
            }
            flushStats_.byteSwapUs += esp_timer_get_time() - byteSwapStartUs;
#endif

            setFlushStage(FlushStage::Tx, segmentRow);
            const int64_t txStartUs = esp_timer_get_time();
            const bool hasMoreDirectWork = spanRowsSent + stagedRows < spanRows || row + spanRows <= y1;
            const esp_err_t err = panel().queueColorStreamData(buffer,
                                                               static_cast<std::size_t>(segmentPixels) * sizeof(std::uint16_t),
                                                               hasMoreDirectWork,
                                                               /*signalCompletion=*/true);
            flushStats_.txUs += esp_timer_get_time() - txStartUs;
            flushStats_.chunkCount++;
            if (err != ESP_OK)
            {
              ESP_LOGW(kTag, "LCD direct aligned-prefix stream rejected: %s; falling back to staging buffer", esp_err_to_name(err));
              xSemaphoreGive(flushSlots_);
              directPsramFlushDisabled_ = true;
              return finishDirect(sentAny ? DirectFlushResult::Failed : DirectFlushResult::Fallback);
            }

            sentAny = true;
            directPixelsSent += segmentPixels;
            spanRowsSent += stagedRows;
            continue;
#else
            int stagedRows = 1;
            while (spanRowsSent + stagedRows < spanRows)
            {
              const auto *nextBytes = reinterpret_cast<const std::uint8_t *>(
                  &source[(segmentPhysRow + stagedRows) * kFramebufferStridePx]);
              if ((reinterpret_cast<std::uintptr_t>(nextBytes) & (kDirectPsramAlignmentBytes - 1)) == 0)
                break;
              stagedRows++;
            }

            if (!sendStagedExactRows(segmentRow, stagedRows))
              return finishDirect(DirectFlushResult::Failed);
            spanRowsSent += stagedRows;
            continue;
#endif
          }
#endif

          int segmentRows = spanRows - spanRowsSent;
          if (segmentRows > maxRowsPerDirectSegment)
            segmentRows = maxRowsPerDirectSegment;

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGN_TRANSFERS && \
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_REQUIRE_LENGTH_ALIGNMENT
          while (segmentRows > 0 &&
                 ((static_cast<std::size_t>(rowBytes) * segmentRows) & (kDirectPsramAlignmentBytes - 1)) != 0)
          {
            segmentRows--;
          }
          if (segmentRows <= 0)
          {
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
            int stagedRows = spanRows - spanRowsSent;
            if (stagedRows > flushChunkRows_)
              stagedRows = flushChunkRows_;

            const int segmentPixels = width * stagedRows;
            if (segmentPixels > flushBufferCapacity_)
            {
              ESP_LOGE(kTag, "LCD direct aligned-tail chunk too large: %d > %d", segmentPixels, flushBufferCapacity_);
              return finishDirect(DirectFlushResult::Failed);
            }

            const int64_t slotWaitStartUs = esp_timer_get_time();
            setFlushStage(FlushStage::WaitSlot, segmentRow);
            if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
            {
              ESP_LOGE(kTag, "LCD direct aligned-tail stream timed out waiting for slot");
              return finishDirect(DirectFlushResult::Failed);
            }
            flushStats_.slotWaitUs += esp_timer_get_time() - slotWaitStartUs;

            std::uint16_t *buffer = flushBuffers_[flushBufferIndex_];
            flushBufferIndex_ = (flushBufferIndex_ + 1) % flushQueueDepth_;
            setFlushStage(FlushStage::Copy, segmentRow);
            const int64_t copyStartUs = esp_timer_get_time();
            // WARNING: keep short aligned tails inside the active RAMWR stream.
            // Calling the normal fallback flush here injects commands while the
            // panel is expecting color bytes, which shows up as random bands.
            copyFlushRows(buffer, source, x0, width, segmentRow, stagedRows);
            flushStats_.copyUs += esp_timer_get_time() - copyStartUs;

#if !GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
            const int64_t byteSwapStartUs = esp_timer_get_time();
            for (int i = 0; i < segmentPixels; i++)
            {
              buffer[i] = pixel::byteSwap16(buffer[i]);
            }
            flushStats_.byteSwapUs += esp_timer_get_time() - byteSwapStartUs;
#endif

            setFlushStage(FlushStage::Tx, segmentRow);
            const int64_t txStartUs = esp_timer_get_time();
            const bool hasMoreDirectWork = spanRowsSent + stagedRows < spanRows || row + spanRows <= y1;
            const esp_err_t err = panel().queueColorStreamData(buffer,
                                                               static_cast<std::size_t>(segmentPixels) * sizeof(std::uint16_t),
                                                               hasMoreDirectWork,
                                                               /*signalCompletion=*/true);
            flushStats_.txUs += esp_timer_get_time() - txStartUs;
            flushStats_.chunkCount++;
            if (err != ESP_OK)
            {
              ESP_LOGW(kTag, "LCD direct aligned-tail stream rejected: %s; falling back to staging buffer", esp_err_to_name(err));
              xSemaphoreGive(flushSlots_);
              directPsramFlushDisabled_ = true;
              return finishDirect(sentAny ? DirectFlushResult::Failed : DirectFlushResult::Fallback);
            }

            sentAny = true;
            directPixelsSent += segmentPixels;
            spanRowsSent += stagedRows;
            continue;
#else
            const int stagedRows = spanRows - spanRowsSent;
            if (!sendStagedExactRows(segmentRow, stagedRows))
              return finishDirect(DirectFlushResult::Failed);
            spanRowsSent += stagedRows;
            continue;
#endif
          }
#endif

          const std::size_t segmentBytes = static_cast<std::size_t>(rowBytes) * segmentRows;

#if !GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
          if (sentAny)
          {
            setFlushStage(FlushStage::WaitComplete, segmentRow);
            const int64_t windowWaitStartUs = esp_timer_get_time();
            if (!waitForFlushComplete())
            {
              return finishDirect(DirectFlushResult::Failed);
            }
            flushStats_.completeWaitUs += esp_timer_get_time() - windowWaitStartUs;
            sentAny = false;
          }
          setFlushStage(FlushStage::SetWindow, segmentRow);
          const int64_t segmentWindowStartUs = esp_timer_get_time();
          const esp_err_t segmentWindowErr =
              panel().setWindow(x0, segmentRow, x1, segmentRow + segmentRows - 1);
          flushStats_.setWindowUs += esp_timer_get_time() - segmentWindowStartUs;
          if (segmentWindowErr != ESP_OK)
          {
            ESP_LOGW(kTag, "LCD direct PSRAM segment window setup failed: %s; falling back to staging buffer", esp_err_to_name(segmentWindowErr));
            directPsramFlushDisabled_ = true;
            return finishDirect(sentAny ? DirectFlushResult::Failed : DirectFlushResult::Fallback);
          }
#endif

          setFlushStage(FlushStage::Copy, segmentRow);
          const int64_t syncStartUs = esp_timer_get_time();
          // Direct PSRAM-to-SPI DMA must see memory, not a dirty CPU cache
          // line. These spans are already forced to cache-line-aligned address
          // and length above. Do not invalidate here: the framebuffer remains
          // live, and the SPI driver also performs its own C2M sync for DMA.
          const esp_err_t syncErr = esp_cache_msync(const_cast<std::uint8_t *>(directBytes),
                                                    segmentBytes,
                                                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
          flushStats_.copyUs += esp_timer_get_time() - syncStartUs;
          if (syncErr != ESP_OK)
          {
            ESP_LOGW(kTag, "LCD direct PSRAM cache sync failed: %s; falling back to staging buffer", esp_err_to_name(syncErr));
            directPsramFlushDisabled_ = true;
            return finishDirect(sentAny ? DirectFlushResult::Failed : DirectFlushResult::Fallback);
          }

          const int64_t slotWaitStartUs = esp_timer_get_time();
          setFlushStage(FlushStage::WaitSlot, segmentRow);
          if (xSemaphoreTake(flushSlots_, pdMS_TO_TICKS(1000)) != pdTRUE)
          {
            ESP_LOGE(kTag, "LCD direct PSRAM stream timed out waiting for slot");
            return finishDirect(DirectFlushResult::Failed);
          }
          flushStats_.slotWaitUs += esp_timer_get_time() - slotWaitStartUs;

          setFlushStage(FlushStage::Tx, segmentRow);
          const int64_t txStartUs = esp_timer_get_time();
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM && \
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
          const bool hasMoreDirectWork = spanRowsSent + segmentRows < spanRows || row + spanRows <= y1;
          const esp_err_t err = panel().queueColorStreamData(directBytes,
                                                             segmentBytes,
                                                             hasMoreDirectWork,
                                                             /*signalCompletion=*/true);
#else
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
          const int command = sentAny ? LCD_CMD_RAMWRC : LCD_CMD_RAMWR;
#else
          const int command = LCD_CMD_RAMWR;
#endif
          const esp_err_t err = panel().txColor(command, directBytes, segmentBytes);
#endif
          flushStats_.txUs += esp_timer_get_time() - txStartUs;
          flushStats_.chunkCount++;
          if (err != ESP_OK)
          {
            ESP_LOGW(kTag, "LCD direct PSRAM stream rejected: %s; falling back to staging buffer", esp_err_to_name(err));
            xSemaphoreGive(flushSlots_);
            directPsramFlushDisabled_ = true;
            return finishDirect(sentAny ? DirectFlushResult::Failed : DirectFlushResult::Fallback);
          }

          sentAny = true;
          directPixelsSent += width * segmentRows;
          spanRowsSent += segmentRows;

#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS > 0 && \
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE
          streamChunksSincePace++;
          const bool hasMoreWork = spanRowsSent < spanRows || row + spanRows <= y1;
          if (streamChunksSincePace >= GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS && hasMoreWork)
          {
            setFlushStage(FlushStage::WaitComplete, segmentRow);
            const int64_t paceWaitStartUs = esp_timer_get_time();
            if (!waitForFlushComplete())
            {
              return finishDirect(DirectFlushResult::Failed);
            }
            flushStats_.completeWaitUs += esp_timer_get_time() - paceWaitStartUs;
            streamChunksSincePace = 0;
          }
#endif
        }

        row += spanRows;
      }

      if (sentAny)
      {
        setFlushStage(FlushStage::WaitComplete, y1);
        const int64_t waitStartUs = esp_timer_get_time();
        if (!waitForFlushComplete())
        {
          return finishDirect(DirectFlushResult::Failed);
        }
        flushStats_.completeWaitUs += esp_timer_get_time() - waitStartUs;
      }

      flushStats_.pixelCount += directPixelsSent;
      closeColorStream();

      return finishDirect(DirectFlushResult::Done);
    }
#endif

    void copyFlushRows(std::uint16_t *buffer, const std::uint16_t *source, int x0, int width, int row, int chunkRows)
    {
      // The framebuffer is laid out with row stride = kFramebufferStridePx
      // while the SPI staging buffer is packed at row stride = width (the
      // dirty-rect width). Full-width packed framebuffers can be copied as
      // contiguous spans; padded or partial-width regions still copy per row.
      //
      // When the software-scroll register is active, the panel row we're
      // assembling for the SPI tx (logical row `absoluteRow`) lives at a
      // rotated physical FB row. Translate per row; wrap is handled naturally
      // because each row's source pointer is computed independently.
      const int logicalWidth = logicalDisplayWidth();
      const int framebufferStride = physicalFramebufferStridePixels();
      if (!worldPixels_ && x0 == 0 && width == logicalWidth && framebufferStride == logicalWidth)
      {
        int ry = 0;
        while (ry < chunkRows)
        {
          const int absoluteRow = row + ry;
          const int physRow = sourceFramebufferRow(source, absoluteRow);
          int spanRows = 1;
          while (ry + spanRows < chunkRows)
          {
            const int nextAbsoluteRow = absoluteRow + spanRows;
            const int nextPhysRow = sourceFramebufferRow(source, nextAbsoluteRow);
            if (nextPhysRow != physRow + spanRows)
              break;
            spanRows++;
          }
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
          if (!presentDmaCopy(&buffer[ry * width], &source[physRow * framebufferStride],
                              static_cast<std::size_t>(width) * spanRows * sizeof(std::uint16_t)))
#endif
          std::memcpy(&buffer[ry * width],
                      &source[physRow * framebufferStride],
                      static_cast<std::size_t>(width) * spanRows * sizeof(std::uint16_t));
          ry += spanRows;
        }
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
        if (sourceFramebufferRow(source, row) == row &&
            sourceFramebufferRow(source, row + chunkRows - 1) == row + chunkRows - 1)
          prefillAfterCopy(source, row, chunkRows);
#endif
        return;
      }

      for (int ry = 0; ry < chunkRows; ry++)
      {
        const int absoluteRow = row + ry;
        if (worldPixels_ && absoluteRow >= worldPanelTop_ && absoluteRow < worldPanelTop_ + worldPanelHeight_)
        {
          const int worldRow = absoluteRow - worldPanelTop_;
          int sourceX = x0 + worldScrollX_;
          if (sourceX < 0)
            sourceX = 0;
          if (sourceX + width > worldWidth_)
            sourceX = worldWidth_ - width;
          if (sourceX < 0)
            sourceX = 0;
          std::memcpy(&buffer[ry * width], &worldPixels_[worldRow * worldWidth_ + sourceX], width * sizeof(std::uint16_t));
        }
        else
        {
          const int physRow = sourceFramebufferRow(source, absoluteRow);
          std::memcpy(&buffer[ry * width],
                      &source[physRow * framebufferStride + x0],
                      width * sizeof(std::uint16_t));
        }
      }
    }

#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
    static bool IRAM_ATTR asyncMemcpyDoneCb(async_memcpy_handle_t mcp,
                                            async_memcpy_event_t *event,
                                            void *cb_args)
    {
      (void)mcp;
      (void)event;
      auto *self = static_cast<DisplayBackend *>(cb_args);
      if (!self || !self->asyncMemcpyDoneSem_)
        return false;
      BaseType_t needYield = pdFALSE;
      xSemaphoreGiveFromISR(self->asyncMemcpyDoneSem_, &needYield);
      return needYield == pdTRUE;
    }

    bool asyncMemcpySync(void *dst, const void *src, std::size_t bytes)
    {
      if (!asyncMemcpy_ || !asyncMemcpyDoneSem_)
        return false;
      if (!asyncMemcpyTransferAligned(dst, src, bytes))
        return false;
      const esp_err_t err = esp_async_memcpy(asyncMemcpy_,
                                             dst,
                                             const_cast<void *>(src),
                                             bytes,
                                             &DisplayBackend::asyncMemcpyDoneCb,
                                             this);
      if (err != ESP_OK)
      {
        ESP_LOGW(kTag, "async_memcpy kick failed: %s (size=%zu)", esp_err_to_name(err), bytes);
        return false;
      }
      if (xSemaphoreTake(asyncMemcpyDoneSem_, pdMS_TO_TICKS(200)) != pdTRUE)
      {
        ESP_LOGE(kTag, "async_memcpy timeout (size=%zu)", bytes);
        return false;
      }
      return true;
    }

    static bool asyncMemcpyTransferAligned(const void *dst, const void *src, std::size_t bytes)
    {
      if (kAsyncMemcpyBurstBytes == 0)
        return true;
      const std::uintptr_t mask = kAsyncMemcpyBurstBytes - 1;
      return ((reinterpret_cast<std::uintptr_t>(dst) | reinterpret_cast<std::uintptr_t>(src) | bytes) & mask) == 0;
    }

    void scrollRectCrossBuffer(const std::uint16_t *src, std::uint16_t *dst,
                               int x, int y, int w, int h, int dx, int dy)
    {
      if (!src || !dst || w <= 0 || h <= 0)
        return;
      if (dx == 0 && dy == 0)
        return;

      int cx0;
      int cy0;
      int cx1;
      int cy1;
      canvas_.currentClip(&cx0, &cy0, &cx1, &cy1);

      int x0 = x;
      int y0 = y;
      int x1 = x + w - 1;
      int y1 = y + h - 1;
      if (x0 < cx0)
        x0 = cx0;
      if (y0 < cy0)
        y0 = cy0;
      if (x1 > cx1)
        x1 = cx1;
      if (y1 > cy1)
        y1 = cy1;
      if (x0 < 0)
        x0 = 0;
      if (y0 < 0)
        y0 = 0;
      if (x1 >= platform_display::kWidth)
        x1 = platform_display::kWidth - 1;
      if (y1 >= platform_display::kHeight)
        y1 = platform_display::kHeight - 1;
      if (x0 > x1 || y0 > y1)
        return;

      const int rect_w = x1 - x0 + 1;
      const int rect_h = y1 - y0 + 1;
      if (dx <= -rect_w || dx >= rect_w)
        return;
      if (dy <= -rect_h || dy >= rect_h)
        return;

      const int rowStride = kFramebufferStridePx;

      // Fast path: full-panel-width vertical scroll. When dx == 0 and the
      // rect covers all kWidth columns starting at x0 == 0, the valid
      // destination rows form a contiguous memory range (using the padded
      // stride) shifted from the source. One big memcpy/GDMA does the work.
      //
      // We deliberately copy the FULL row stride (including the unused
      // padding columns past kWidth) — that keeps the source/dest pointers
      // and length 64-byte aligned, which is what GDMA burst=64 needs to
      // accept the transfer. The padding columns never reach the panel
      // because copyFlushRows only emits kWidth pixels per row.
      //
      // The exposed strip (rows where src_row falls outside the rect) is
      // left for the framework's replayDisplayRegion to overdraw.
      if (dx == 0 && x0 == 0 && rect_w >= platform_display::kWidth)
      {
        int valid_dst_y0;
        int valid_src_y0;
        int valid_rows;
        if (dy >= 0)
        {
          valid_dst_y0 = y0 + dy;
          valid_src_y0 = y0;
          valid_rows = rect_h - dy;
        }
        else
        {
          valid_dst_y0 = y0;
          valid_src_y0 = y0 - dy;
          valid_rows = rect_h + dy;
        }
        if (valid_rows > 0)
        {
          const std::size_t bytes =
              static_cast<std::size_t>(valid_rows) * rowStride * sizeof(std::uint16_t);
          std::uint16_t *dstPtr = &dst[valid_dst_y0 * rowStride];
          const std::uint16_t *srcPtr = &src[valid_src_y0 * rowStride];

          bool copied = false;
          if (asyncMemcpy_ && asyncMemcpyDoneSem_)
          {
            copied = asyncMemcpySync(dstPtr, srcPtr, bytes);
          }
          if (!copied)
          {
            std::memcpy(dstPtr, srcPtr, bytes);
          }
        }
        canvas_.markDirty(x0, y0, x1, y1);
        return;
      }

      for (int row = y0; row <= y1; row++)
      {
        const int src_row = row - dy;
        if (src_row < y0 || src_row > y1)
        {
          // Exposed row: caller must redraw — matches Canvas::scrollRect semantics
          // (in single-buffer that strip kept its prior pixels, here it keeps dst's
          // stale content, but the framework's replayDisplayRegion overwrites it
          // immediately after the scrollRect call).
          continue;
        }
        if (dx == 0)
        {
          std::memcpy(&dst[row * rowStride + x0],
                      &src[src_row * rowStride + x0],
                      static_cast<std::size_t>(rect_w) * sizeof(std::uint16_t));
        }
        else if (dx > 0)
        {
          std::memcpy(&dst[row * rowStride + x0 + dx],
                      &src[src_row * rowStride + x0],
                      static_cast<std::size_t>(rect_w - dx) * sizeof(std::uint16_t));
        }
        else
        {
          std::memcpy(&dst[row * rowStride + x0],
                      &src[src_row * rowStride + x0 - dx],
                      static_cast<std::size_t>(rect_w + dx) * sizeof(std::uint16_t));
        }
      }

      canvas_.markDirty(x0, y0, x1, y1);
    }
#endif

    static constexpr const char *kTag = "display";
    static constexpr int kMaxPresentRects = kPresentRectLimit > 0 ? kPresentRectLimit : 1;

    enum class FlushStage : int
    {
      Idle,
      SetWindow,
      WaitSlot,
      Copy,
      Tx,
      WaitComplete,
      PresentSetWindow,
      PresentWaitSlot,
      PresentRaster,
      PresentTx,
      PresentWaitComplete,
      StreamSetWindow,
      StreamWaitSlot,
      StreamRaster,
      StreamTx,
      StreamWaitComplete,
    };

    static const char *stageName(FlushStage stage)
    {
      switch (stage)
      {
      case FlushStage::SetWindow:
        return "set_window";
      case FlushStage::WaitSlot:
        return "wait_slot";
      case FlushStage::Copy:
        return "copy";
      case FlushStage::Tx:
        return "tx";
      case FlushStage::WaitComplete:
        return "wait_complete";
      case FlushStage::PresentSetWindow:
        return "present_set_window";
      case FlushStage::PresentWaitSlot:
        return "present_wait_slot";
      case FlushStage::PresentRaster:
        return "present_raster";
      case FlushStage::PresentTx:
        return "present_tx";
      case FlushStage::PresentWaitComplete:
        return "present_wait_complete";
      case FlushStage::StreamSetWindow:
        return "stream_set_window";
      case FlushStage::StreamWaitSlot:
        return "stream_wait_slot";
      case FlushStage::StreamRaster:
        return "stream_raster";
      case FlushStage::StreamTx:
        return "stream_tx";
      case FlushStage::StreamWaitComplete:
        return "stream_wait_complete";
      case FlushStage::Idle:
        return "idle";
      }
      return "idle";
    }

    void setFlushStage(FlushStage stage, int chunk)
    {
      flushStageChunk_.store(chunk, std::memory_order_release);
      flushStage_.store(stage, std::memory_order_release);
    }

    void setFlushDetail(int x0, int y0, int x1, int y1, int rows, int pixels)
    {
      flushStageX0_.store(x0, std::memory_order_release);
      flushStageY0_.store(y0, std::memory_order_release);
      flushStageX1_.store(x1, std::memory_order_release);
      flushStageY1_.store(y1, std::memory_order_release);
      flushStageRows_.store(rows, std::memory_order_release);
      flushStagePixels_.store(pixels, std::memory_order_release);
    }

    void addPresentDamageRect(int x0, int y0, int x1, int y1)
    {
      present::addRect(externalPresentDamage_,
                       &externalPresentDamageCount_,
                       kMaxPresentRects,
                       present::Rect{x0, y0, x1, y1},
                       logicalDisplayWidth(),
                       logicalDisplayHeight());
    }

    platform_display::DisplayFlushPerfStats flushStats_{};
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
    platform_display::DisplayFlushPerfStats streamStats_{};
#endif
    std::atomic<std::uint32_t> flushOdometerCalls_{0};
    std::atomic<std::uint64_t> flushOdometerPixels_{0};
    gea::framework::graphics::Canvas canvas_{};
    // 2nd-core band canvas: same framebuffer pixels as canvas_, private clip+dirty.
    gea::framework::graphics::Canvas workerCanvas_{};
    // CPU the main render task runs on; -1 until the worker is created (single-core).
    volatile int renderCoreId_ = -1;
    std::uint16_t *frameBuffer_ = nullptr;
#if GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_REGISTER
    // Mirror of canvas's scroll region. Display owns the source of truth so
    // copyFlushRows can translate panel rows to physical FB rows without
    // reaching into Canvas. Updated by Display::scrollRect when a
    // software-register-eligible scroll happens and propagated to canvas.
    // regionH_ == 0 means the register is inactive (no translation).
    int regionY_ = 0;
    int regionH_ = 0;
    int scrollOffsetY_ = 0;
#endif
#if GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER
    // Second PSRAM framebuffer for the swap-on-flush pipeline. When the
    // compile flag is off, this stays nullptr and flush() takes the
    // synchronous single-buffer path.
    std::uint16_t *backFrameBuffer_ = nullptr;
    // AHB GDMA backed async_memcpy driver, used by scrollRectCrossBuffer to
    // copy PSRAM→PSRAM at bus rate (~5 ms for a full screen) instead of CPU
    // memcpy through cache (~25 ms). The semaphore is given by the GDMA
    // completion ISR; the caller takes it after kicking the transfer.
    async_memcpy_handle_t asyncMemcpy_ = nullptr;
    SemaphoreHandle_t asyncMemcpyDoneSem_ = nullptr;
#endif
#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
    // The buffer the present task streams (or last streamed); frameBuffer_ is
    // the one being drawn. Swapped by flush().
    std::uint16_t *presentBuffer_ = nullptr;
    bool lastUploadSwapped_ = false;
    TaskHandle_t presentTask_ = nullptr;
    SemaphoreHandle_t presentIdle_ = nullptr;
    std::atomic<bool> presentBusy_{false};
    bool presentFailed_ = false;
    present::Rect presentJob_{};
    int presentYieldCount_ = 0;
    // Backdrop pre-fill: a frame whose first draw is one opaque image over the
    // whole panel (a scene illustration) asks backdrop() whether its draw buffer
    // already holds it. The present task copies the backdrop asked for into the
    // buffer it has just uploaded, which is the draw buffer two frames on, so
    // the app skips the full-screen blit whenever the backdrop holds still.
    //
    // The translucent rectangles a frame draws right after its backdrop (before
    // anything else) are part of it: once the same set holds for two frames the
    // present task blends them into a cached composite once, and the draw
    // buffers are filled from that. The canvas skips the rectangles the buffer
    // already holds (engine/ui/canvas_element.cpp, BackdropPrefix).
    Backdrop backdropLastJob_{};
    // Interleaved prefill plan (present task only): panel row r of the planned
    // backdrop is prefillSrc_[r * kWidth], for rows [prefillTop_, prefillEnd_).
    Backdrop prefillPlanned_{};
    const std::uint16_t *prefillSrc_ = nullptr;
    int prefillTop_ = 0;
    int prefillEnd_ = 0;
    int prefillLo_ = INT_MAX;
    int prefillHi_ = -1;
    bool prefillArmed_ = false;
    bool prefillWhole_ = false;   // the present task's previous job (stability check)
    Backdrop backdropComposite_{}; // what compositeBuffer_ holds
    std::uint16_t *compositeBuffer_ = nullptr;
    gea::framework::graphics::Canvas compositeCanvas_{};
    bool backdropDrawHasImage_ = false;  // this frame's draw buffer holds its backdrop image
    async_memcpy_handle_t presentMcp_ = nullptr;  // GDMA for the backdrop copy
    SemaphoreHandle_t presentMcpDone_ = nullptr;
#if GEA_UPLOAD_UNDERLAY
    std::atomic<bool> underlayStale_{false};
    std::atomic<bool> uploadingUnderlay_{false};
#endif
    std::atomic<bool> presentKeep_{false};       // a capture is reading presentBuffer_
    std::atomic<bool> presentAsyncOn_{true};     // setAsyncPresent; off = synchronous flush
    std::atomic<std::uint32_t> presentDone_{0};  // presents finished
    Backdrop backdropWanted_{};  // asked for during the frame being drawn
    Backdrop backdropJob_{};     // the present task fills it in (retained image)
    Backdrop backdropPresent_{}; // what presentBuffer_ holds after its upload
    Backdrop backdropDraw_{};    // what frameBuffer_ held when it became the draw buffer
#endif
    // The 1 MB-aligned buffer init allocated (async present swaps frameBuffer_).
    std::uint16_t *primaryFrameBuffer_ = nullptr;
    std::uint16_t *flushBuffers_[kFlushQueueDepthLimit] = {};
    // A present has returned with its last strips still being sent.
    std::atomic<bool> presentTail_{false};
    bool flushBuffersFromPool_ = false;
    int flushBufferCapacity_ = 0;
    // gea3d full-frame continuous-DMA path: a 1MB-aligned PACKED (stride==width)
    // PSRAM buffer holding the whole upscaled frame, streamed in one CS-held call
    // so the SPI ISR chains all its 32KB sub-transactions back-to-back. 1MB align
    // dodges the PSRAM/GDMA burst bug (see the frameBuffer_ alloc comment).
    std::uint16_t *gea3dStreamFrame_ = nullptr;
    int flushBufferIndex_ = 0;
    // Per-command row extents, filled once per presentRegion and reused by
    // every flush chunk (see the hoist comment at the chunk loop). Members so
    // the vectors' capacity persists across frames instead of reallocating.
    std::vector<int> presentCmdRowY0_;
    std::vector<int> presentCmdRowY1_;
    // See lendInternal: the blocks out on loan, and what they leave for staging.
    static constexpr int kMaxLent = 4;
    void *lent_[kMaxLent] = {};
    std::size_t lentFlushBudget_ = 0;
    gea::platform::esp32::services::FrameTaskLoans<kMaxLent> loans_;
    std::atomic<TaskHandle_t> frameTask_{nullptr};
    int requestedFlushChunkRows_ = kFlushChunkDefault;
    int requestedFlushQueueDepth_ = kFlushQueueDepthDefault;
    int configuredRequestFlushChunkRows_ = 0;
    int configuredRequestFlushQueueDepth_ = 0;
    SemaphoreHandle_t flushSlots_ = nullptr;
    SemaphoreHandle_t teSync_ = nullptr; // released by teEdgeIsr on each TE (VBlank) edge
    bool vsyncEnabled_ = false;          // opt-in (Display.setVSync); gates the in-present VBlank wait
    bool streamVsync_ = false;           // opt-in (gea_display_set_stream_vsync); phase-gates streamed flushes
    bool syncTeGate_ = true;             // sync uploads start where the scan cannot cross them (syncTeGate)
    int teLine_ = 0;                     // the scan row the TE edge marks (setTearScanline)
    int64_t syncPxNsQ8_ = 57 * 256;      // measured sync upload time per pixel, Q8 ns
    int syncTeWaits_ = 0, syncTeFrames_ = 0;
    int64_t syncTeWaitUs_ = 0;
    static constexpr int64_t kSyncTeMarginUs = 1000;
    static constexpr int64_t kSyncTeStepUs = 250;
    static constexpr int kSyncTeBandRows = 4;
    static constexpr int64_t kStreamVsyncMarginUs = 2000;
    volatile int64_t lastTeUs_ = 0;      // esp_timer time of the last TE edge (scan row 0 under stream vsync)
    volatile int64_t tePeriodUs_ = 16667;
    bool presentTe_ = false;           // async presents are TE-gated (presentTeGate)
    int64_t presentRowUsQ8_ = 0;       // measured upload time per row, Q8 µs
    int64_t lastStreamWriteUs_ = 0;      // duration of the previous streamed flush (predicts this one)
    int64_t streamVsyncWaitUs_ = 0;
    int streamVsyncWaits_ = 0, streamVsyncFrames_ = 0;
    // [present.split] per-present-path timing accumulators (dumped every 30 frames).
    int64_t splitExtractUs_ = 0, splitDiffUs_ = 0, splitDrainUs_ = 0, splitVsyncUs_ = 0, splitFlushUs_ = 0;
    long long splitPx_ = 0;
    int splitCount_ = 0;
    // Raster sub-split (filled by presentRegion's per-command timed loop): Clear (memset
    // the chunk to black) vs everything else (the circle fills). + a per-chunk txColor
    // (DMA-kick) breakdown so the 2.1ms "tx" is attributable. Reset alongside the others.
    int64_t splitRasterClearUs_ = 0, splitRasterFillUs_ = 0, splitTxKickUs_ = 0;
    int splitRasterClearN_ = 0, splitRasterFillN_ = 0, splitTxKickN_ = 0;
    int64_t splitSlotWaitUs_ = 0, splitCompleteWaitUs_ = 0, splitWindowUs_ = 0;
    // TEMP wire probe (gea3d present-path work): kick/done timestamp pairs per
    // chunk; done side is stamped in flushDoneCallback (ISR).
    static constexpr int kSplitProbeSlots = 12;
    volatile bool splitProbeArm_ = false;
    int64_t splitKickTs_[kSplitProbeSlots] = {};
    int splitKickN_ = 0;
    int64_t splitDoneTs_[kSplitProbeSlots] = {};
    volatile int splitDoneN_ = 0;
    // One-shot [wire.probe] region counter (was a static local): promoted to a
    // member so the [chunk.probe] overlap capture can start only AFTER the
    // wire probe's mid-loop chunk-0 drains are done — otherwise those forced
    // drains serialize the pipeline and poison the overlap reading.
    int wireProbeRuns_ = 0;
    // [region.split] last dirty-region geometry + pipeline decision (snapshot, not summed).
    int splitRegionX0_ = 0, splitRegionW_ = 0, splitRegionRows_ = 0, splitDrainChunk_ = 0;
    int flushChunkRows_ = kFlushChunkDefault;
    int flushQueueDepth_ = kFlushQueueDepthDefault;
    int presentScale_ = 1;
    static constexpr std::size_t kHalfScratchBytes =
        sizeof(std::uint16_t) * (platform_display::kWidth / 2) * (GEA_EMBEDDED_DISPLAY_FLUSH_CHUNK_MAX / 2 + 2);
    std::uint16_t *halfScratch_ = nullptr;
    int cursorRow_ = 0;
    int cursorColumn_ = 0;
    int brightness_ = 100;
#if GEA_EMBEDDED_DISPLAY_PANEL_POWER
    std::atomic<bool> panelPowered_{true};
    // A panel write was skipped while asleep: wake() must repaint.
    bool panelWriteSkipped_ = false;
    int64_t sleepInAtUs_ = 0;
    int64_t sleepOutAtUs_ = 0;
    int64_t wakeStartUs_ = 0;
    int64_t wakeRepaintUs_ = 0;
    bool wakeRepainted_ = false;
    // wake() has run Sleep Out; Display On waits for the frame's trailing flush.
    bool displayOnPending_ = false;
    int awakeFrameIntervalMs_ = 0;
#if CONFIG_PM_ENABLE
    esp_pm_lock_handle_t pmCpuMaxLock_ = nullptr;
#endif
#endif
    bool highBrightnessMode_ = false;
    bool displayOn_ = false;
    bool previousPresentValid_ = false;
    // Set by Display.invalidate(): the next present is a full-screen damage-all that
    // skips the dirtyRects compare AND the persistent previous-frame copy. Cleared
    // each present. Apps assert it per-frame while panning the whole screen.
    bool invalidateRequested_ = false;
    // True while the panel's content came from Display::present() canvas
    // commands (display-backed canvas fast path) rather than a framebuffer
    // flush. The CPU framebuffer is stale in that state, so snapshots must
    // re-rasterize previousPresentFrame_ instead of copying the framebuffer.
    bool lastPanelUpdateWasPresent_ = false;
    bool directPsramFlushDisabled_ = false;
#if GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE
    std::uint16_t *directPsramStaticTxProbe_ = nullptr;
#endif
#if defined(GEA_EXPERIMENTAL_BITMAP_ROW_DIFF) && GEA_EXPERIMENTAL_BITMAP_ROW_DIFF
    unsigned char *bitmapShadow_ = nullptr;
    std::size_t bitmapShadowBytes_ = 0;
    bool bitmapShadowValid_ = false;
#endif
    present::Frame previousPresentFrame_{};
    std::vector<present::Command> spareCommands_;
    present::Rect externalPresentDamage_[kMaxPresentRects] = {};
    int externalPresentDamageCount_ = 0;
    std::atomic<FlushStage> flushStage_{FlushStage::Idle};
    std::atomic<int> flushStageChunk_{0};
    std::atomic<int> flushStageX0_{0};
    std::atomic<int> flushStageY0_{0};
    std::atomic<int> flushStageX1_{-1};
    std::atomic<int> flushStageY1_{-1};
    std::atomic<int> flushStageRows_{0};
    std::atomic<int> flushStagePixels_{0};
    const std::uint16_t *worldPixels_ = nullptr;
    int worldWidth_ = 0;
    int worldHeight_ = 0;
    int worldPanelTop_ = 0;
    int worldPanelHeight_ = 0;
    int worldScrollX_ = 0;
  };

} // namespace gea::platform::esp32::display

namespace
{
  using DisplayBackend = gea::platform::esp32::display::DisplayBackend;
}

#if GEA_EMBEDDED_DISPLAY_COHERENT_BANDS
extern "C" void gea_display_panel_stats(char *out, int size)
{
  DisplayBackend::instance().bandStats(out, size);
}
#endif

void platform_display::Display::flushStatsRead(int64_t *totalUs, int *callCount, int *pixelCount)
{
  DisplayBackend::instance().flushStatsRead(totalUs, callCount, pixelCount);
}

platform_display::DisplayFlushPerfStats platform_display::Display::flushPerfStatsRead()
{
  return DisplayBackend::instance().flushPerfStatsRead();
}

void platform_display::Display::flushOdometerRead(uint32_t &calls, uint64_t &pixels)
{
  DisplayBackend::instance().flushOdometerRead(calls, pixels);
}

// The frame scheduler calls this before it rests: nothing may hold the panel's
// bus while no frame is on its way.
extern "C" void gea_display_frame_idle()
{
  gea::platform::esp32::display::DisplayBackend::instance().endPresentTail();
}

#if GEA_EMBEDDED_DISPLAY_ASYNC_PRESENT
// The canvas asks this when a frame starts with an opaque full-panel image.
extern "C" bool gea_display_backdrop(int imageId, const std::uint16_t *pixels, int width, int height, int dx, int dy)
{
  return gea::platform::esp32::display::DisplayBackend::instance().backdrop(imageId, pixels, width, height, dx, dy);
}

extern "C" bool gea_display_backdrop_overlay(int index, int x, int y, int w, int h, std::uint16_t color, int alpha)
{
  return gea::platform::esp32::display::DisplayBackend::instance().backdropOverlay(index, x, y, w, h, color, alpha);
}

extern "C" bool gea_display_backdrop_prefix_end(int matched)
{
  return gea::platform::esp32::display::DisplayBackend::instance().backdropPrefixEnd(matched);
}

// Device control brackets a capture with this, outside the app lock.
extern "C" void gea_display_capture_hold(bool hold)
{
  gea::platform::esp32::display::DisplayBackend::instance().holdPresented(hold);
}

extern "C" void gea_display_reset_vsync()
{
  gea::platform::esp32::display::DisplayBackend::instance().resetVSync();
}

extern "C" void gea_display_set_async_present(bool on)
{
  gea::platform::esp32::display::DisplayBackend::instance().setAsyncPresent(on);
}

extern "C" void gea_display_release_async_present()
{
  gea::platform::esp32::display::DisplayBackend::instance().releaseAsyncPresent();
}
#endif

#if GEA_EMBEDDED_COMPARISON_BENCHMARK
extern "C" bool gea_display_wait_for_uploads()
{
  return DisplayBackend::instance().diagnosticWaitForUploads();
}
#endif

void platform_display::Display::flushStatsReset()
{
  DisplayBackend::instance().flushStatsReset();
}

const char *platform_display::Display::flushStageName()
{
  return DisplayBackend::instance().flushStageName();
}

int platform_display::Display::flushStageChunk()
{
  return DisplayBackend::instance().flushStageChunk();
}

platform_display::DisplayFlushStageDetail platform_display::Display::flushStageDetail()
{
  return DisplayBackend::instance().flushStageDetail();
}

void platform_display::Display::resetClip() { DisplayBackend::instance().resetClip(); }
void platform_display::Display::pushClip(int x, int y, int w, int h) { DisplayBackend::instance().pushClip(x, y, w, h); }
void platform_display::Display::popClip() { DisplayBackend::instance().popClip(); }
void platform_display::Display::clip(int *x0, int *y0, int *x1, int *y1) { DisplayBackend::instance().clip(x0, y0, x1, y1); }
void platform_display::Display::setAlpha(std::uint8_t alpha) { DisplayBackend::instance().setAlpha(alpha); }
std::uint8_t platform_display::Display::alpha() { return DisplayBackend::instance().alpha(); }
int platform_display::Display::brightness() { return DisplayBackend::instance().brightness(); }
void platform_display::Display::setBrightness(int brightnessPercent) { DisplayBackend::instance().setBrightness(brightnessPercent); }
bool platform_display::Display::setHighBrightnessMode(bool enabled) { return DisplayBackend::instance().setHighBrightnessMode(enabled); }
bool platform_display::Display::highBrightnessMode() { return DisplayBackend::instance().highBrightnessMode(); }
void platform_display::Display::setVSync(bool on) { DisplayBackend::instance().setVSync(on); }
extern "C" void gea_display_set_stream_vsync(bool on) { DisplayBackend::instance().setStreamVSync(on); }
void platform_display::Display::invalidate() { DisplayBackend::instance().invalidate(); }
bool platform_display::Display::vsyncEnabled() { return DisplayBackend::instance().vsyncEnabled(); }
void platform_display::Display::vsyncWaitForFrame() { DisplayBackend::instance().vsyncWaitForFrame(); }
void platform_display::Display::setFlushConfig(int chunkRows, int queueDepth) { DisplayBackend::instance().setFlushConfig(chunkRows, queueDepth); }
void platform_display::Display::setPresentScale(int scale) { DisplayBackend::instance().setPresentScale(scale); }
void platform_display::Display::reserveInternal(std::size_t bytes) { DisplayBackend::instance().reserveInternal(bytes); }
#if GEA_UPLOAD_UNDERLAY
extern "C" void gea_display_prepare_repaint(const platform_display::DisplayFlushRect *rects, int count)
{
  DisplayBackend::instance().prepareUnderlay(rects, count);
}
extern "C" gea::framework::graphics::Canvas *gea_display_state_canvas()
{
  return DisplayBackend::instance().stateCanvas();
}
#endif
extern "C" void gea_display_begin_frame()
{
  DisplayBackend::instance().noteFrameTask();
}
void platform_display::Display::applyPendingInternalReserve()
{
  // Wi-Fi can also be enabled from the USB command task. It must not
  // claim frame ownership or retire a semaphore another task is polling.
  if (!DisplayBackend::instance().onFrameTask()) return;
  DisplayBackend::instance().serveLoans();
  DisplayBackend::instance().applyReservation();
}
int platform_display::Display::flushChunkRows() { return DisplayBackend::instance().flushChunkRows(); }
int platform_display::Display::flushQueueDepth() { return DisplayBackend::instance().flushQueueDepth(); }
int platform_display::Display::flushBufferBytes() { return DisplayBackend::instance().flushBufferBytes(); }
void platform_display::Display::flush() { DisplayBackend::instance().flush(); }
void platform_display::Display::flushRects(const platform_display::DisplayFlushRect *rects, int count, bool allowPerChunkDrain) { DisplayBackend::instance().flushRects(rects, count, allowPerChunkDrain); }
#if defined(CONFIG_IDF_TARGET_ESP32S3) && !GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY && !GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION
// A retained raster updates the framebuffer as well as each staging slot.
// Keep the normal partial-window TE policy and account the entire transfer.
extern "C" void gea_display_flush_retained(const platform_display::DisplayFlushRect *rects, int count,
                                            platform_display::DisplayStreamRasterFn raster, void *user)
{
  // Retained raster writes each slot before submitting it. Queue ownership
  // protects it until completion, just as on the ordinary framebuffer path.
  DisplayBackend::instance().flushRects(rects, count, false, raster, user, true);
}
#endif
#if GEA_EMBEDDED_DISPLAY_BANDED_UI
extern "C" gea::framework::graphics::Canvas *gea_display_band_canvas() { return platform_display::Display::canvas(); }
void platform_display::Display::flushRectsRasterized(const DisplayFlushRect *rects, int count, DisplayStreamRasterFn raster, void *user, bool)
{
  if (!rects || !raster) return;
  for (int i = 0; i < count; ++i) {
    const auto &r = rects[i];
    if (!streamRect(r.x0, r.y0, r.x1 - r.x0 + 1, r.y1 - r.y0 + 1, raster, user)) break;
  }
}
#else
void platform_display::Display::flushRectsRasterized(const platform_display::DisplayFlushRect *rects, int count, platform_display::DisplayStreamRasterFn raster, void *user, bool allowPerChunkDrain) { DisplayBackend::instance().flushRects(rects, count, allowPerChunkDrain, raster, user); }
#endif
void platform_display::Display::rebindCanvasToFramebuffer() { DisplayBackend::instance().rebindCanvasToFramebuffer(); }
bool platform_display::Display::streamRect(int x, int y, int w, int h, platform_display::DisplayStreamRasterFn raster, void *user) { return DisplayBackend::instance().streamRect(x, y, w, h, raster, user); }
extern "C" void gea_display_column_ranges(ColumnRange paint)
{
  DisplayBackend::instance().startColumnRange(paint);
}
extern "C" bool gea_display_set_column_source(const std::uint16_t *image, present::ColumnSource::Paint paint, int width, int height)
{
  return DisplayBackend::instance().setColumnSource(image, paint, width, height);
}
bool platform_display::Display::present(const platform_display::DisplayPresentCommand *commands, int commandCount)
{
  DisplayBackend::instance().noteFrameTask();
  return DisplayBackend::instance().present(commands, commandCount);
}
extern "C" void *gea_fast_memory_take(std::size_t bytes) { return DisplayBackend::instance().lendInternal(bytes); }
extern "C" void gea_fast_memory_give(void *block) { DisplayBackend::instance().takeBackInternal(block); }
void platform_display::Display::clear() { DisplayBackend::instance().clear(); }
void platform_display::Display::clearNoFlush() { DisplayBackend::instance().clearNoFlush(); }
void platform_display::Display::print(const char *text) { DisplayBackend::instance().print(text); }
bool platform_display::Display::init() { return DisplayBackend::instance().init() == ESP_OK; }
bool platform_display::Display::start()
{
  // Own synchronous initialization until the scheduler takes over.
  DisplayBackend::instance().noteFrameTask();
  return DisplayBackend::instance().start() == ESP_OK;
}
gea::framework::graphics::Canvas *platform_display::Display::canvas() { return DisplayBackend::instance().canvas(); }
bool platform_display::Display::copySnapshotRgb565(std::uint16_t *dst, int pixelCapacity, int *width, int *height, bool presented) { return DisplayBackend::instance().copySnapshotRgb565(dst, pixelCapacity, width, height, presented); }
int platform_display::Display::countNonBlackPixels(bool presented) { return DisplayBackend::instance().countNonBlackPixels(presented); }
void platform_display::Display::setWorldOverlay(const std::uint16_t *pixels, int width, int height, int panelTop, int panelHeight) { DisplayBackend::instance().setWorldOverlay(pixels, width, height, panelTop, panelHeight); }
void platform_display::Display::setWorldScroll(int scrollX) { DisplayBackend::instance().setWorldScroll(scrollX); }
void platform_display::Display::setPixel(int x, int y, std::uint16_t color) { DisplayBackend::instance().setPixel(x, y, color); }
void platform_display::Display::fillRect(int x, int y, int w, int h, std::uint16_t color) { DisplayBackend::instance().fillRect(x, y, w, h, color); }
void platform_display::Display::scrollRect(int x, int y, int w, int h, int dx, int dy) { DisplayBackend::instance().scrollRect(x, y, w, h, dx, dy); }
void platform_display::Display::resetScrollRegion() { DisplayBackend::instance().resetScrollRegion(); }
void platform_display::Display::strokeRect(int x, int y, int w, int h, std::uint16_t color) { DisplayBackend::instance().strokeRect(x, y, w, h, color); }
void platform_display::Display::fillCircle(int cx, int cy, int r, std::uint16_t color) { DisplayBackend::instance().fillCircle(cx, cy, r, color); }
void platform_display::Display::strokeCircle(int cx, int cy, int r, std::uint16_t color) { DisplayBackend::instance().strokeCircle(cx, cy, r, color); }
void platform_display::Display::drawLine(int x0, int y0, int x1, int y1, std::uint16_t color) { DisplayBackend::instance().drawLine(x0, y0, x1, y1, color); }
void platform_display::Display::drawArc(int cx, int cy, int r, int startDeg, int endDeg, std::uint16_t color) { DisplayBackend::instance().drawArc(cx, cy, r, startDeg, endDeg, color); }
void platform_display::Display::fillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, std::uint16_t color) { DisplayBackend::instance().fillTriangle(x0, y0, x1, y1, x2, y2, color); }
void platform_display::Display::drawText(const char *text, int x, int y, std::uint16_t color, float scale) { DisplayBackend::instance().drawText(text, x, y, color, scale); }
void platform_display::Display::drawTextFont(const char *text, int x, int y, std::uint16_t color, int fontId) { DisplayBackend::instance().drawTextFont(text, x, y, color, fontId); }
void platform_display::Display::drawTextFontFamily(const char *text, int x, int y, std::uint16_t color, int familyId, int sizePx) { DisplayBackend::instance().drawTextFontFamily(text, x, y, color, familyId, sizePx); }
void platform_display::Display::fillRoundedRect(int x, int y, int w, int h, int tl, int tr, int br, int bl, std::uint16_t color) { DisplayBackend::instance().fillRoundedRect(x, y, w, h, tl, tr, br, bl, color); }
void platform_display::Display::fillRoundedRectBoxesRgb565(const std::int16_t *xs, const std::int16_t *ys, int count,
                                                           int w, int h, int tl, int tr, int br, int bl,
                                                           const std::uint16_t *colors)
{
  DisplayBackend::instance().fillRoundedRectBoxesRgb565(xs, ys, count, w, h, tl, tr, br, bl, colors);
}
void platform_display::Display::strokeRoundedRect(int x, int y, int w, int h, int tl, int tr, int br, int bl, int lineWidth, std::uint16_t color) { DisplayBackend::instance().strokeRoundedRect(x, y, w, h, tl, tr, br, bl, lineWidth, color); }
void platform_display::Display::blitImage(const gea::framework::graphics::pixel::native_t *src, const std::uint8_t *alpha, int srcWidth, int srcHeight, int dx, int dy) { DisplayBackend::instance().blitImage(src, alpha, srcWidth, srcHeight, dx, dy); }
void platform_display::Display::blitImageScaled(const gea::framework::graphics::pixel::native_t *src, const std::uint8_t *alpha, int srcWidth, int srcHeight, int dx, int dy, int dstWidth, int dstHeight)
{
  DisplayBackend::instance().blitImageScaled(src, alpha, srcWidth, srcHeight, dx, dy, dstWidth, dstHeight);
}

#if GEA_EMBEDDED_DISPLAY_PANEL_POWER
// Strong definitions of the host's weak panel power hooks (host/display.cpp),
// behind Display.sleep()/wake()/awake().
extern "C" void gea_display_set_powered(int on) { DisplayBackend::instance().setPanelPowered(on != 0); }
extern "C" int gea_display_powered(void) { return DisplayBackend::instance().panelPowered() ? 1 : 0; }
#endif

#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY
namespace gea::platform::display
{
void applyOrientation(gea::framework::display::DisplayOrientation orientation)
{
  gea::platform::esp32::display::DisplayBackend::instance().applyOrientation(orientation);
}
} // namespace gea::platform::display
#endif

// Full-screen PSRAM scratch for the UI's static-background gradient cache. The
// gradient is rendered once into this buffer and the dirty sub-region is blitted
// each frame instead of re-rasterizing the whole backdrop. Lazily allocated; if
// it fails the renderer falls back to rendering the gradient every frame.
extern "C" std::uint16_t *gea_bg_cache(int *cap_px)
{
#if GEA_EMBEDDED_DISPLAY_BANDED_UI
  if (cap_px) *cap_px = 0;
  return nullptr;
#else
  static std::uint16_t *buffer = nullptr;
  static bool attempted = false;
  constexpr int kCapPx = platform_display::kWidth * platform_display::kHeight;
  if (!attempted)
  {
    attempted = true;
    buffer = static_cast<std::uint16_t *>(heap_caps_malloc(
        static_cast<std::size_t>(kCapPx) * sizeof(std::uint16_t), MALLOC_CAP_SPIRAM));
  }
  if (cap_px)
    *cap_px = buffer ? kCapPx : 0;
  return buffer;
#endif
}

// The S3's PIE vector unit is Xtensa-only. On every other chip these kernels
// are absent and render.cpp's weak fallbacks report them unavailable, so the
// renderer takes its scalar paths.
#if CONFIG_IDF_TARGET_ESP32S3
#define GEA_DISPLAY_HAS_PIE 1
#else
#define GEA_DISPLAY_HAS_PIE 0
#endif

#if GEA_DISPLAY_HAS_PIE
// ── PIE/SIMD throughput probe ──────────────────────────────────────────────
// Decisive question before investing in a full RGB565 blend kernel: does the S3
// PIE actually deliver multiply-add throughput over a PSRAM buffer (the per-pixel
// blend is compute-bound, so it should)? Compute-heavy (4 mul-adds/elem) so it's
// not memory-bound, using only the confirmed mnemonics. Timing-only — SAR isn't
// set, so the numeric result is meaningless; we're measuring op throughput.
static void pieMulAddBuf(std::int16_t *dst, std::int16_t *src, std::int16_t *c, std::int16_t *d, int count8)
{
  asm volatile(
      "ee.vld.128.ip q1, %[c], 16\n"
      "ee.vld.128.ip q2, %[d], 16\n"
      "1:\n"
      "ee.vld.128.ip q0, %[s], 16\n"
      "ee.vmul.s16 q0, q0, q1\n"
      "ee.vadds.s16 q0, q0, q2\n"
      "ee.vmul.s16 q0, q0, q1\n"
      "ee.vadds.s16 q0, q0, q2\n"
      "ee.vmul.s16 q0, q0, q1\n"
      "ee.vadds.s16 q0, q0, q2\n"
      "ee.vmul.s16 q0, q0, q1\n"
      "ee.vadds.s16 q0, q0, q2\n"
      "ee.vst.128.ip q0, %[dd], 16\n"
      "addi %[n], %[n], -1\n"
      "bnez %[n], 1b\n"
      : [s] "+r"(src), [dd] "+r"(dst), [c] "+r"(c), [d] "+r"(d), [n] "+r"(count8)
      :
      : "memory");
}

// Constant-color RGB565 over-blend, 8 px/op, in PIE vector ops. NORMAL RGB565
// (panel-endian handled later). out_c = (fg_c*a5 + bg_c*(32-a5)) >> 5 per channel.
// Channel extract/repack uses the VMUL-shifts-by-SAR trick: ×1 with SAR=k is >>k,
// ×2^k with SAR=0 is <<k. cb is a 16-byte-aligned block of 9 broadcast vectors
// (8×int16 each): [0]=1, [1]=32-a5, [2]=fgR*a5, [3]=fgG*a5, [4]=fgB*a5, [5]=0x3F,
// [6]=0x1F, [7]=2048, [8]=32. q1=ones and q2=inv are held; q7 is the per-load
// scratch; q3/q4/q5 are the R/G/B channels.
static void pieBlendConst(std::uint16_t *dst, const std::uint16_t *src, int count8, const std::int16_t *cb)
{
  int t, ad;
  asm volatile(
      "ee.vld.128.ip q1, %[cb], 0\n"                         // q1 = ones  (cb[0])
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q2, %[ad], 0\n" // q2 = inv   (cb[1])
      "1:\n"
      "ee.vld.128.ip q0, %[s], 16\n" // q0 = 8 src px
      // R5 = (px >> 11) & 0x1F  (arith >>11 sign-extends a bit15-set px; mask cleans it)
      "movi %[t], 11\n wsr.sar %[t]\n ee.vmul.s16 q3, q0, q1\n"
      "addi %[ad], %[cb], 96\n ee.vld.128.ip q7, %[ad], 0\n ee.andq q3, q3, q7\n"
      // G6 = (px >> 5) & 0x3F
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q6, q0, q1\n"
      "addi %[ad], %[cb], 80\n ee.vld.128.ip q7, %[ad], 0\n ee.andq q4, q6, q7\n"
      // B5 = px & 0x1F
      "addi %[ad], %[cb], 96\n ee.vld.128.ip q7, %[ad], 0\n ee.andq q5, q0, q7\n"
      // blend each channel: c*inv + fg_c*a5   (SAR=0 → raw product)
      "movi %[t], 0\n wsr.sar %[t]\n"
      "ee.vmul.s16 q3, q3, q2\n addi %[ad], %[cb], 32\n ee.vld.128.ip q7, %[ad], 0\n ee.vadds.s16 q3, q3, q7\n"
      "ee.vmul.s16 q4, q4, q2\n addi %[ad], %[cb], 48\n ee.vld.128.ip q7, %[ad], 0\n ee.vadds.s16 q4, q4, q7\n"
      "ee.vmul.s16 q5, q5, q2\n addi %[ad], %[cb], 64\n ee.vld.128.ip q7, %[ad], 0\n ee.vadds.s16 q5, q5, q7\n"
      // >>5  (×1 with SAR=5)
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q3, q3, q1\n ee.vmul.s16 q4, q4, q1\n ee.vmul.s16 q5, q5, q1\n"
      // repack: R<<11, G<<5, then OR in B  (SAR=0)
      "movi %[t], 0\n wsr.sar %[t]\n"
      "addi %[ad], %[cb], 112\n ee.vld.128.ip q7, %[ad], 0\n ee.vmul.s16 q3, q3, q7\n"
      "addi %[ad], %[cb], 128\n ee.vld.128.ip q7, %[ad], 0\n ee.vmul.s16 q4, q4, q7\n"
      "ee.orq q0, q3, q4\n ee.orq q0, q0, q5\n"
      "ee.vst.128.ip q0, %[d], 16\n"
      "addi %[n], %[n], -1\n bnez %[n], 1b\n"
      : [s] "+r"(src), [d] "+r"(dst), [n] "+r"(count8), [t] "=&r"(t), [ad] "=&r"(ad)
      : [cb] "r"(cb)
      : "memory");
}

// General over-blend for the face drawer: per-pixel fg color (gradient) + per-pixel
// alpha, panel-endian framebuffer. dst holds panel-endian bg in place and receives
// the panel-endian result. fgN = normal-RGB565 fg colors (pre-swapped in the gather),
// a5 = per-pixel alpha (0..32). Lerp form oC = bgC + ((fgC-bgC)*a5)>>5 — bit-identical
// to (fgC*a5 + bgC*(32-a5))>>5 but needs only a5, which keeps us inside 8 q-registers.
// cb2 = aligned block: [0]=1, [1]=0x1F, [2]=0x3F, [3]=0x00FF, [4]=256, [5]=2048, [6]=32.
// Held: q0=bgN, q1=ones, q2=fgN, q3=a5, q6=accum. Scratch: q4, q5(const/mask), q7.
static void pieBlendSpan8(std::uint16_t *dst, const std::uint16_t *fgN, const std::int16_t *a5, int count8,
                          const std::int16_t *cb2)
{
  int t, ad;
  asm volatile(
      "ee.vld.128.ip q1, %[cb], 0\n" // q1 = ones (cb2[0])
      "1:\n"
      "ee.vld.128.ip q0, %[d], 0\n" // q0 = bg (panel), no increment (stored back)
      // bgN = ((bg>>8)&0xFF) | (bg<<8)
      "movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q4, q0, q1\n"
      "addi %[ad], %[cb], 48\n ee.vld.128.ip q5, %[ad], 0\n ee.andq q4, q4, q5\n"
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 64\n ee.vld.128.ip q7, %[ad], 0\n ee.vmul.s16 q7, q0, q7\n"
      "ee.orq q0, q4, q7\n"          // q0 = bgN (normal)
      "ee.vld.128.ip q2, %[f], 16\n" // q2 = fgN
      "ee.vld.128.ip q3, %[a], 16\n" // q3 = a5
      // B channel (bits 0-4): oB = bgB + ((fgB-bgB)*a5)>>5
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q5, %[ad], 0\n"                            // q5 = mask1F
      "ee.andq q4, q0, q5\n"                                                            // bgB
      "ee.andq q7, q2, q5\n"                                                            // fgB
      "ee.vsubs.s16 q7, q7, q4\n"                                                       // fgB-bgB
      "movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q3\n"                          // diff*a5 (raw)
      "addi %[ad], %[cb], 112\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q7, q7, q5\n" // +16 (round)
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q1\n"                          // >>5
      "ee.vadds.s16 q6, q7, q4\n"                                                       // oB (accum)
      // G channel (bits 5-10): mask 0x3F, repack <<5
      "addi %[ad], %[cb], 32\n ee.vld.128.ip q5, %[ad], 0\n"                                                        // q5 = mask3F
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q4, q0, q1\n ee.andq q4, q4, q5\n"                                 // bgG
      "ee.vmul.s16 q7, q2, q1\n ee.andq q7, q7, q5\n"                                                               // fgG (SAR still 5)
      "ee.vsubs.s16 q7, q7, q4\n"                                                                                   // diff
      "movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q3\n"                                                      // diff*a5 (raw)
      "addi %[ad], %[cb], 112\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q7, q7, q5\n"                             // +16
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q1\n"                                                      // >>5
      "ee.vadds.s16 q7, q7, q4\n"                                                                                   // oG
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 96\n ee.vld.128.ip q5, %[ad], 0\n ee.vmul.s16 q7, q7, q5\n" // oG<<5 (c32)
      "ee.orq q6, q6, q7\n"
      // R channel (bits 11-15): mask 0x1F, repack <<11
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q5, %[ad], 0\n"                         // q5 = mask1F
      "movi %[t], 11\n wsr.sar %[t]\n ee.vmul.s16 q4, q0, q1\n ee.andq q4, q4, q5\n" // bgR
      "ee.vmul.s16 q7, q2, q1\n ee.andq q7, q7, q5\n"                                // fgR (SAR still 11)
      "ee.vsubs.s16 q7, q7, q4\n"
      "movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q3\n"                                                      // diff*a5 (raw)
      "addi %[ad], %[cb], 112\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q7, q7, q5\n"                             // +16
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q1\n"                                                      // >>5
      "ee.vadds.s16 q7, q7, q4\n"                                                                                   // oR
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 80\n ee.vld.128.ip q5, %[ad], 0\n ee.vmul.s16 q7, q7, q5\n" // oR<<11 (c2048)
      "ee.orq q6, q6, q7\n"                                                                                         // q6 = oN (normal)
      // swap oN -> panel, store
      "movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q4, q6, q1\n addi %[ad], %[cb], 48\n ee.vld.128.ip q5, %[ad], 0\n ee.andq q4, q4, q5\n"
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 64\n ee.vld.128.ip q7, %[ad], 0\n ee.vmul.s16 q7, q6, q7\n ee.orq q6, q4, q7\n"
      "ee.vst.128.ip q6, %[d], 16\n" // store result + advance dst by 8 px
      "addi %[n], %[n], -1\n bnez %[n], 1b\n"
      : [d] "+r"(dst), [f] "+r"(fgN), [a] "+r"(a5), [n] "+r"(count8), [t] "=&r"(t), [ad] "=&r"(ad)
      : [cb] "r"(cb2)
      : "memory");
}
#endif // GEA_DISPLAY_HAS_PIE

// ── face-drawer hooks (consumed by render.cpp via weak symbols) ──────────────
// The PIE vector regs aren't preserved across FreeRTOS context switches, so a
// mid-kernel preemption corrupts the blend. The critical section below makes each
// kernel call run uninterrupted on this core (no context switch) → PIE state safe.
// Fast-RAM scratch for the renderer's hot lookup tables (see gea_render_fast_scratch
// in core/packages/engine/ui/render.cpp). This board sets
// CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=0, so a plain `new` goes to the PSRAM heap --
// which put the transformed-gradient LUT bank, read ONCE PER PIXEL in the engine's
// hottest loop, behind a cache miss. It used to live in .bss (internal SRAM) before
// it was made lazily heap-allocated. Hand back internal RAM, but only while a
// comfortable DMA reserve remains: the display staging buffers, USB host enumeration
// and the WiFi RX path all come out of the same internal heap, and starving them is
// worse than a slow gather. Allocated once, never freed.
extern "C" void *gea_render_fast_scratch(int bytes, int align)
{
  if (bytes <= 0)
    return nullptr;
  constexpr std::size_t kInternalReserveBytes = 48 * 1024;
  const std::size_t want = static_cast<std::size_t>(bytes);
  const std::size_t freeInternal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (freeInternal < want + kInternalReserveBytes)
  {
    std::printf("[fastram] declined %u B (internal free %u B)\n", static_cast<unsigned>(want),
                static_cast<unsigned>(freeInternal));
    return nullptr;
  }
  std::size_t alignment = align > 0 ? static_cast<std::size_t>(align) : sizeof(void *);
  if (alignment < sizeof(void *))
    alignment = sizeof(void *);
  // MALLOC_CAP_DMA: main SRAM, never the S31/P4 LP RAM (slower than PSRAM).
  void *p = heap_caps_aligned_alloc(alignment, want, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
  std::printf("[fastram] %s %u B at %p (internal free %u B)\n", p ? "granted" : "failed",
              static_cast<unsigned>(want), p, static_cast<unsigned>(freeInternal));
  return p;
}

#if GEA_DISPLAY_HAS_PIE
extern "C" bool gea_pie_blend_available() { return true; }
// Half opacity: ceil((a+b)/2) in each RGB565 channel equals
// (a|b) - (((a^b)>>1) & 0x7bef). Bias the unsigned minuend by
// 0x8000 so the signed saturating subtract never clips.
extern "C" void gea_pie_half_span8(std::uint16_t *dst, const std::uint16_t *fg, int count)
{
  alignas(16) static const std::uint16_t constants[5][8] = {
      {1,1,1,1,1,1,1,1},
      {255,255,255,255,255,255,255,255},
      {256,256,256,256,256,256,256,256},
      {0x7bef,0x7bef,0x7bef,0x7bef,0x7bef,0x7bef,0x7bef,0x7bef},
      {0x8000,0x8000,0x8000,0x8000,0x8000,0x8000,0x8000,0x8000}};
  const auto *p = &constants[0][0];
  static portMUX_TYPE locks[2] = {portMUX_INITIALIZER_UNLOCKED, portMUX_INITIALIZER_UNLOCKED};
  auto *lock = &locks[xPortGetCoreID() & 1];
  taskENTER_CRITICAL(lock);
  int t;
  asm volatile(
      "ee.vld.128.ip q1, %[p], 16\n ee.vld.128.ip q3, %[p], 16\n"
      "ee.vld.128.ip q4, %[p], 16\n ee.vld.128.ip q5, %[p], 16\n ee.vld.128.ip q6, %[p], 0\n"
      "1:\n ee.vld.128.ip q0, %[d], 0\n ee.vld.128.ip q2, %[f], 16\n"
      // Panel byte order to normal RGB565.
      "movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q7, q0, q1\n ee.andq q7, q7, q3\n"
      "movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q0, q0, q4\n ee.orq q0, q0, q7\n"
      "ee.xorq q7, q0, q2\n ee.orq q0, q0, q2\n ee.xorq q0, q0, q6\n"
      "movi %[t], 1\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q1\n ee.andq q7, q7, q5\n"
      "ee.vsubs.s16 q0, q0, q7\n ee.xorq q0, q0, q6\n"
      // Back to panel byte order.
      "movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q7, q0, q1\n ee.andq q7, q7, q3\n"
      "movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q0, q0, q4\n ee.orq q0, q0, q7\n"
      "ee.vst.128.ip q0, %[d], 16\n addi %[n], %[n], -1\n bnez %[n], 1b\n"
      : [d] "+r"(dst), [f] "+r"(fg), [p] "+r"(p), [n] "+r"(count), [t] "=&r"(t)
      :
      : "memory");
  taskEXIT_CRITICAL(lock);
}

extern "C" void gea_pie_blend_span8(std::uint16_t *dst, const std::uint16_t *fgN, const std::int16_t *a5, int count8)
{
  // Statically initialized (each row broadcasts one constant across all 8 lanes):
  // {ones, mask5, mask6, mask8, <<8, <<11, 32, +16-round}. A runtime lazy fill would
  // race when both render cores first call this concurrently (one sees inited=true
  // while the other is mid-fill → reads a half-written table).
  alignas(16) static const std::int16_t cb2[8][8] = {
      {1, 1, 1, 1, 1, 1, 1, 1},
      {0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F},
      {0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F, 0x3F},
      {0x00FF, 0x00FF, 0x00FF, 0x00FF, 0x00FF, 0x00FF, 0x00FF, 0x00FF},
      {256, 256, 256, 256, 256, 256, 256, 256},
      {2048, 2048, 2048, 2048, 2048, 2048, 2048, 2048},
      {32, 32, 32, 32, 32, 32, 32, 32},
      {16, 16, 16, 16, 16, 16, 16, 16},
  };
  // PER-CORE critical section — REQUIRED (proven empirically). The renderer offloads
  // the bottom row-band to the worker on core 0, where ESP-IDF pins WiFi/system tasks
  // that preempt it; without this guard the blend's PIE vector regs (q0-q7, not saved
  // across a FreeRTOS context switch) get clobbered mid-span → horizontal corruption
  // stripes in the worker band (0/4 clean captures vs. clean frames with the guard).
  // Per-core lock (indexed by core id): the two render cores never serialize on it,
  // so the parallel fill is preserved. Cost is only ~2fps; a fully-dedicated render
  // core would avoid it but isn't possible (system tasks are pinned to core 0).
  static portMUX_TYPE pieMux[2] = {portMUX_INITIALIZER_UNLOCKED, portMUX_INITIALIZER_UNLOCKED};
  portMUX_TYPE *mux = &pieMux[xPortGetCoreID() & 1];
  taskENTER_CRITICAL(mux);
  pieBlendSpan8(dst, fgN, a5, count8, &cb2[0][0]);
  taskEXIT_CRITICAL(mux);
}

// ── FUSED gradient-colour + over-blend (8 px/op) ─────────────────────────────
// Computes the gradient colour INLINE via a per-channel integer DDA (no pieFg
// gather, no scratch round-trip) and over-blends it into the framebuffer in ONE
// SIMD pass — collapsing the scalar 1-px/iter LUT gather (the proven translucent
// bottleneck) into the existing 8-px/op blend. For a 2-stop, constant-alpha linear
// gradient (the glassy cube faces) the DDA colour is RGB565-identical to the LUT to
// within ≤1 LSB/channel (sub-perceptual). cb layout (each row = one s16 lane vector):
//   [0]ones [1]0x1F [2]0x3F [3]0x00FF [4]<<8(256) [5]<<11(2048) [6]<<5(32) [7]+16round
//   [8]a5(0..32, broadcast)  [9]rVec [10]gVec [11]bVec (Q8 seeds, MUTATED in place)
//   [12]rStep8 [13]gStep8 [14]bStep8 (per-group advance = 8*per-px-step, broadcast)
static void pieGradBlendSpan8(std::uint16_t *dst, std::int16_t *cb, int count8)
{
  int t, ad;
  asm volatile(
      "addi %[ad], %[cb], 0\n ee.vld.128.ip q1, %[ad], 0\n"   // q1 = ones (persist)
      "addi %[ad], %[cb], 128\n ee.vld.128.ip q3, %[ad], 0\n" // q3 = a5 const (persist)
      "1:\n"
      // ---- compute fgN (gradient colour) into q2 via per-channel DDA ----
      "addi %[ad], %[cb], 144\n ee.vld.128.ip q4, %[ad], 0\n movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q4, q4, q1\n"   // rVec>>8
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q5, %[ad], 0\n ee.andq q4, q4, q5\n"                                      // &0x1F
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 80\n ee.vld.128.ip q5, %[ad], 0\n ee.vmul.s16 q2, q4, q5\n"     // r<<11 -> q2
      "addi %[ad], %[cb], 160\n ee.vld.128.ip q6, %[ad], 0\n movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q6, q6, q1\n"    // gVec>>8
      "addi %[ad], %[cb], 32\n ee.vld.128.ip q5, %[ad], 0\n ee.andq q6, q6, q5\n"                                      // &0x3F
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 96\n ee.vld.128.ip q5, %[ad], 0\n ee.vmul.s16 q6, q6, q5\n"     // g<<5
      "ee.orq q2, q2, q6\n"
      "addi %[ad], %[cb], 176\n ee.vld.128.ip q6, %[ad], 0\n movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q6, q6, q1\n"    // bVec>>8
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q5, %[ad], 0\n ee.andq q6, q6, q5\n"                                      // &0x1F
      "ee.orq q2, q2, q6\n"                                                                                            // q2 = fgN (normal)
      // ---- load + swap dst (bg, panel) -> bgN in q0 ----
      "ee.vld.128.ip q0, %[d], 0\n"
      "movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q4, q0, q1\n addi %[ad], %[cb], 48\n ee.vld.128.ip q5, %[ad], 0\n ee.andq q4, q4, q5\n"
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 64\n ee.vld.128.ip q7, %[ad], 0\n ee.vmul.s16 q7, q0, q7\n ee.orq q0, q4, q7\n" // q0 = bgN
      // ---- over-blend (identical math to pieBlendSpan8): oCh = bgCh + ((fgCh-bgCh)*a5+16)>>5 ----
      // B channel (bits 0-4)
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q5, %[ad], 0\n ee.andq q4, q0, q5\n ee.andq q7, q2, q5\n ee.vsubs.s16 q7, q7, q4\n"
      "movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q3\n addi %[ad], %[cb], 112\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q7, q7, q5\n"
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q1\n ee.vadds.s16 q6, q7, q4\n"
      // G channel (bits 5-10)
      "addi %[ad], %[cb], 32\n ee.vld.128.ip q5, %[ad], 0\n movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q4, q0, q1\n ee.andq q4, q4, q5\n"
      "ee.vmul.s16 q7, q2, q1\n ee.andq q7, q7, q5\n ee.vsubs.s16 q7, q7, q4\n"
      "movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q3\n addi %[ad], %[cb], 112\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q7, q7, q5\n"
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q1\n ee.vadds.s16 q7, q7, q4\n"
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 96\n ee.vld.128.ip q5, %[ad], 0\n ee.vmul.s16 q7, q7, q5\n ee.orq q6, q6, q7\n"
      // R channel (bits 11-15)
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q5, %[ad], 0\n movi %[t], 11\n wsr.sar %[t]\n ee.vmul.s16 q4, q0, q1\n ee.andq q4, q4, q5\n"
      "ee.vmul.s16 q7, q2, q1\n ee.andq q7, q7, q5\n ee.vsubs.s16 q7, q7, q4\n"
      "movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q3\n addi %[ad], %[cb], 112\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q7, q7, q5\n"
      "movi %[t], 5\n wsr.sar %[t]\n ee.vmul.s16 q7, q7, q1\n ee.vadds.s16 q7, q7, q4\n"
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 80\n ee.vld.128.ip q5, %[ad], 0\n ee.vmul.s16 q7, q7, q5\n ee.orq q6, q6, q7\n"
      // swap oN(q6) -> panel, store, advance dst
      "movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q4, q6, q1\n addi %[ad], %[cb], 48\n ee.vld.128.ip q5, %[ad], 0\n ee.andq q4, q4, q5\n"
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 64\n ee.vld.128.ip q7, %[ad], 0\n ee.vmul.s16 q7, q6, q7\n ee.orq q6, q4, q7\n"
      "ee.vst.128.ip q6, %[d], 16\n"
      // ---- advance the per-channel DDA accumulators by 8*step (in cb) ----
      "addi %[ad], %[cb], 144\n ee.vld.128.ip q4, %[ad], 0\n addi %[ad], %[cb], 192\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q4, q4, q5\n addi %[ad], %[cb], 144\n ee.vst.128.ip q4, %[ad], 0\n"
      "addi %[ad], %[cb], 160\n ee.vld.128.ip q4, %[ad], 0\n addi %[ad], %[cb], 208\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q4, q4, q5\n addi %[ad], %[cb], 160\n ee.vst.128.ip q4, %[ad], 0\n"
      "addi %[ad], %[cb], 176\n ee.vld.128.ip q4, %[ad], 0\n addi %[ad], %[cb], 224\n ee.vld.128.ip q5, %[ad], 0\n ee.vadds.s16 q4, q4, q5\n addi %[ad], %[cb], 176\n ee.vst.128.ip q4, %[ad], 0\n"
      "addi %[n], %[n], -1\n bnez %[n], 1b\n"
      : [d] "+r"(dst), [n] "+r"(count8), [t] "=&r"(t), [ad] "=&r"(ad)
      : [cb] "r"(cb)
      : "memory");
}

// Scalar reference for the fused kernel (over-blend of a DDA colour onto dst), used
// once at boot to prove the asm matches before trusting it (no screen to eyeball).
static void gradBlendSelfCheck()
{
  alignas(16) std::int16_t cb[15][8];
  alignas(16) std::uint16_t dst[64], ref[64];
  auto bc = [&](int idx, int v) { for (int i = 0; i < 8; i++) cb[idx][i] = static_cast<std::int16_t>(v); };
  bc(0, 1); bc(1, 0x1F); bc(2, 0x3F); bc(3, 0x00FF); bc(4, 256); bc(5, 2048); bc(6, 32); bc(7, 16);
  const int a5 = 16; // α=0.5
  bc(8, a5);
  const int rS = 4 << 8, gS = 50 << 8, bS = 28 << 8;
  const int rStep = ((20 - 4) << 8) / 63, gStep = ((10 - 50) << 8) / 63, bStep = ((6 - 28) << 8) / 63;
  bc(12, rStep * 8); bc(13, gStep * 8); bc(14, bStep * 8);
  for (int i = 0; i < 8; i++) { cb[9][i] = static_cast<std::int16_t>(rS + i * rStep); cb[10][i] = static_cast<std::int16_t>(gS + i * gStep); cb[11][i] = static_cast<std::int16_t>(bS + i * bStep); }
  // dst seeded panel-order (swap of a normal pattern); ref computed in normal space.
  for (int i = 0; i < 64; i++) { const std::uint16_t n = static_cast<std::uint16_t>((i * 1031) & 0xFFFF); dst[i] = static_cast<std::uint16_t>((n >> 8) | (n << 8)); ref[i] = n; }
  for (int i = 0; i < 64; i++)
  {
    const int fr = ((rS + i * rStep) >> 8) & 0x1F, fg = ((gS + i * gStep) >> 8) & 0x3F, fb = ((bS + i * bStep) >> 8) & 0x1F;
    const int br = (ref[i] >> 11) & 0x1F, bgc = (ref[i] >> 5) & 0x3F, bb = ref[i] & 0x1F;
    const int oR = br + (((fr - br) * a5 + 16) >> 5), oG = bgc + (((fg - bgc) * a5 + 16) >> 5), oB = bb + (((fb - bb) * a5 + 16) >> 5);
    ref[i] = static_cast<std::uint16_t>((oR << 11) | (oG << 5) | oB);
  }
  pieGradBlendSpan8(dst, &cb[0][0], 8);
  int maxErr = 0;
  for (int i = 0; i < 64; i++)
  {
    const std::uint16_t got = static_cast<std::uint16_t>((dst[i] >> 8) | (dst[i] << 8)); // panel->normal
    const int er = std::abs(((got >> 11) & 0x1F) - ((ref[i] >> 11) & 0x1F));
    const int eg = std::abs(((got >> 5) & 0x3F) - ((ref[i] >> 5) & 0x3F));
    const int eb = std::abs((got & 0x1F) - (ref[i] & 0x1F));
    const int e = er > eg ? (er > eb ? er : eb) : (eg > eb ? eg : eb);
    if (e > maxErr) maxErr = e;
  }
  std::printf("[gradblend] selfcheck maxErr=%d %s\n", maxErr, maxErr <= 1 ? "PASS" : "FAIL");
}

extern "C" bool gea_pie_grad_blend_available() { return true; }

// Fused gradient-colour + over-blend of `count8`*8 px into dst (panel-order framebuffer).
// a5 = 0..32 alpha; r/g/b StartQ = Q8 channel value at px0; *StepQ = per-px Q8 delta.
extern "C" void gea_pie_grad_blend_span8(std::uint16_t *dst, int a5, int rStartQ, int rStepQ,
                                         int gStartQ, int gStepQ, int bStartQ, int bStepQ, int count8)
{
  static volatile bool checked = false;
  if (!checked) { checked = true; gradBlendSelfCheck(); }
  const int core = xPortGetCoreID() & 1;
  alignas(16) static std::int16_t cbStore[2][15][8]; // 16-byte aligned: ee.vld.128 requires it
  static bool cinit[2] = {false, false};
  std::int16_t(*cb)[8] = cbStore[core];
  auto bc = [&](int idx, int v) { for (int i = 0; i < 8; i++) cb[idx][i] = static_cast<std::int16_t>(v); };
  if (!cinit[core]) { bc(0, 1); bc(1, 0x1F); bc(2, 0x3F); bc(3, 0x00FF); bc(4, 256); bc(5, 2048); bc(6, 32); bc(7, 16); cinit[core] = true; }
  bc(8, a5);
  bc(12, rStepQ * 8); bc(13, gStepQ * 8); bc(14, bStepQ * 8);
  for (int i = 0; i < 8; i++) { cb[9][i] = static_cast<std::int16_t>(rStartQ + i * rStepQ); cb[10][i] = static_cast<std::int16_t>(gStartQ + i * gStepQ); cb[11][i] = static_cast<std::int16_t>(bStartQ + i * bStepQ); }
  static portMUX_TYPE gbMux[2] = {portMUX_INITIALIZER_UNLOCKED, portMUX_INITIALIZER_UNLOCKED};
  portMUX_TYPE *mux = &gbMux[xPortGetCoreID() & 1];
  taskENTER_CRITICAL(mux);
  pieGradBlendSpan8(dst, &cb[0][0], count8);
  taskEXIT_CRITICAL(mux);
}

// ── OPAQUE gradient SIMD store (8 px/op) ─────────────────────────────────────
// The opaque-overwrite path (row[x]=colorNative[bk]) is pure SCALAR 1-px/iter — the
// only un-vectorized fill in the engine. This computes 8 colours via the same DDA
// and stores them straight to the framebuffer (panel order) — no dst read, no blend,
// no scratch round-trip (the clean case the translucent gather wasn't). cb layout
// reuses the blend table: [0]ones [1]0x1F [2]0x3F [3]mask8 [4]<<8 [5]<<11 [6]<<5
// [9]rVec [10]gVec [11]bVec [12]rStep8 [13]gStep8 [14]bStep8.
static void pieGradStoreSpan8(std::uint16_t *dst, const std::int16_t *cb, int count8)
{
  int t, ad;
  asm volatile(
      "addi %[ad], %[cb], 0\n ee.vld.128.ip q1, %[ad], 0\n"   // q1 = ones (persist)
      "addi %[ad], %[cb], 144\n ee.vld.128.ip q0, %[ad], 0\n" // q0 = rVec
      "addi %[ad], %[cb], 160\n ee.vld.128.ip q5, %[ad], 0\n" // q5 = gVec
      "addi %[ad], %[cb], 176\n ee.vld.128.ip q6, %[ad], 0\n" // q6 = bVec
      "1:\n"
      // R: q3 = ((rVec>>8)&0x1F)<<11
      "addi %[ad], %[cb], 0\n ee.vld.128.ip q7, %[ad], 0\n movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q3, q0, q7\n"
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q7, %[ad], 0\n ee.andq q3, q3, q7\n"
      "addi %[ad], %[cb], 80\n ee.vld.128.ip q7, %[ad], 0\n movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q3, q3, q7\n"
      // G: q4 = ((gVec>>8)&0x3F)<<5 ; q3 |= q4
      "addi %[ad], %[cb], 0\n ee.vld.128.ip q7, %[ad], 0\n movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q4, q5, q7\n"
      "addi %[ad], %[cb], 32\n ee.vld.128.ip q7, %[ad], 0\n ee.andq q4, q4, q7\n"
      "addi %[ad], %[cb], 96\n ee.vld.128.ip q7, %[ad], 0\n movi %[t], 0\n wsr.sar %[t]\n ee.vmul.s16 q4, q4, q7\n"
      "ee.orq q3, q3, q4\n"
      // B: q4 = (bVec>>8)&0x1F ; q3 |= q4
      "addi %[ad], %[cb], 0\n ee.vld.128.ip q7, %[ad], 0\n movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q4, q6, q7\n"
      "addi %[ad], %[cb], 16\n ee.vld.128.ip q7, %[ad], 0\n ee.andq q4, q4, q7\n"
      "ee.orq q3, q3, q4\n" // q3 = NORMAL RGB565
      // swap normal -> panel: q3 = ((q3>>8)&0xFF) | (q3<<8)
      "movi %[t], 8\n wsr.sar %[t]\n ee.vmul.s16 q4, q3, q1\n addi %[ad], %[cb], 48\n ee.vld.128.ip q7, %[ad], 0\n ee.andq q4, q4, q7\n"
      "movi %[t], 0\n wsr.sar %[t]\n addi %[ad], %[cb], 64\n ee.vld.128.ip q7, %[ad], 0\n ee.vmul.s16 q7, q3, q7\n ee.orq q3, q4, q7\n"
      "ee.vst.128.ip q3, %[d], 16\n" // store 8 panel-order px, advance dst
      // advance DDA accumulators by 8*step
      "addi %[ad], %[cb], 192\n ee.vld.128.ip q7, %[ad], 0\n ee.vadds.s16 q0, q0, q7\n"
      "addi %[ad], %[cb], 208\n ee.vld.128.ip q7, %[ad], 0\n ee.vadds.s16 q5, q5, q7\n"
      "addi %[ad], %[cb], 224\n ee.vld.128.ip q7, %[ad], 0\n ee.vadds.s16 q6, q6, q7\n"
      "addi %[n], %[n], -1\n bnez %[n], 1b\n"
      : [d] "+r"(dst), [n] "+r"(count8), [t] "=&r"(t), [ad] "=&r"(ad)
      : [cb] "r"(cb)
      : "memory");
}

// Validate the store kernel matches a scalar reference (panel-order) within 1 LSB.
static void gradStoreSelfCheck()
{
  alignas(16) std::int16_t cb[15][8];
  alignas(16) std::uint16_t out[64];
  auto bc = [&](int idx, int v) { for (int i = 0; i < 8; i++) cb[idx][i] = static_cast<std::int16_t>(v); };
  bc(0, 1); bc(1, 0x1F); bc(2, 0x3F); bc(3, 0x00FF); bc(4, 256); bc(5, 2048); bc(6, 32);
  const int rS = 3 << 8, gS = 55 << 8, bS = 30 << 8;
  const int rStep = ((25 - 3) << 8) / 63, gStep = ((5 - 55) << 8) / 63, bStep = ((2 - 30) << 8) / 63;
  bc(12, rStep * 8); bc(13, gStep * 8); bc(14, bStep * 8);
  for (int i = 0; i < 8; i++) { cb[9][i] = static_cast<std::int16_t>(rS + i * rStep); cb[10][i] = static_cast<std::int16_t>(gS + i * gStep); cb[11][i] = static_cast<std::int16_t>(bS + i * bStep); }
  pieGradStoreSpan8(out, &cb[0][0], 8);
  int maxErr = 0;
  for (int i = 0; i < 64; i++)
  {
    const int r = ((rS + i * rStep) >> 8) & 0x1F, g = ((gS + i * gStep) >> 8) & 0x3F, b = ((bS + i * bStep) >> 8) & 0x1F;
    const std::uint16_t refN = static_cast<std::uint16_t>((r << 11) | (g << 5) | b);
    const std::uint16_t gotN = static_cast<std::uint16_t>((out[i] >> 8) | (out[i] << 8)); // panel->normal
    const int er = std::abs(((gotN >> 11) & 0x1F) - r), eg = std::abs(((gotN >> 5) & 0x3F) - g), eb = std::abs((gotN & 0x1F) - b);
    const int e = er > eg ? (er > eb ? er : eb) : (eg > eb ? eg : eb);
    if (e > maxErr) maxErr = e;
    (void)refN;
  }
  std::printf("[gradstore] selfcheck maxErr=%d %s\n", maxErr, maxErr <= 1 ? "PASS" : "FAIL");
}

extern "C" bool gea_pie_grad_store_available() { return true; }

// Opaque gradient SIMD store: writes count8*8 panel-order px straight to the framebuffer.
extern "C" void gea_pie_grad_store_span8(std::uint16_t *dst, int rStartQ, int rStepQ,
                                         int gStartQ, int gStepQ, int bStartQ, int bStepQ, int count8)
{
  static volatile bool checked = false;
  if (!checked) { checked = true; gradStoreSelfCheck(); }
  const int core = xPortGetCoreID() & 1;
  alignas(16) static std::int16_t cbStore[2][15][8];
  static bool cinit[2] = {false, false};
  std::int16_t(*cb)[8] = cbStore[core];
  auto bc = [&](int idx, int v) { for (int i = 0; i < 8; i++) cb[idx][i] = static_cast<std::int16_t>(v); };
  if (!cinit[core]) { bc(0, 1); bc(1, 0x1F); bc(2, 0x3F); bc(3, 0x00FF); bc(4, 256); bc(5, 2048); bc(6, 32); cinit[core] = true; }
  bc(12, rStepQ * 8); bc(13, gStepQ * 8); bc(14, bStepQ * 8);
  for (int i = 0; i < 8; i++) { cb[9][i] = static_cast<std::int16_t>(rStartQ + i * rStepQ); cb[10][i] = static_cast<std::int16_t>(gStartQ + i * gStepQ); cb[11][i] = static_cast<std::int16_t>(bStartQ + i * bStepQ); }
  static portMUX_TYPE gsMux[2] = {portMUX_INITIALIZER_UNLOCKED, portMUX_INITIALIZER_UNLOCKED};
  portMUX_TYPE *mux = &gsMux[xPortGetCoreID() & 1];
  taskENTER_CRITICAL(mux);
  pieGradStoreSpan8(dst, &cb[0][0], count8);
  taskEXIT_CRITICAL(mux);
}

extern "C" void gea_pie_bench()
{
  constexpr int N = 8192;
  auto *a = static_cast<std::int16_t *>(heap_caps_aligned_alloc(16, N * sizeof(std::int16_t), MALLOC_CAP_SPIRAM));
  auto *b = static_cast<std::int16_t *>(heap_caps_aligned_alloc(16, N * sizeof(std::int16_t), MALLOC_CAP_SPIRAM));
  auto *ref = static_cast<std::uint16_t *>(heap_caps_aligned_alloc(16, N * sizeof(std::uint16_t), MALLOC_CAP_SPIRAM));
  if (!a || !b || !ref)
  {
    std::printf("[pie] alloc fail\n");
    if (a)
      heap_caps_free(a);
    if (b)
      heap_caps_free(b);
    if (ref)
      heap_caps_free(ref);
    return;
  }
  alignas(16) std::int16_t c8[8] = {3, 3, 3, 3, 3, 3, 3, 3};
  alignas(16) std::int16_t d8[8] = {7, 7, 7, 7, 7, 7, 7, 7};
  for (int i = 0; i < N; i++)
    a[i] = static_cast<std::int16_t>(i & 0x7FFF);
  volatile std::int16_t sink = 0;
  const int reps = 100;
  std::int64_t t0 = esp_timer_get_time();
  for (int r = 0; r < reps; r++)
    for (int i = 0; i < N; i++)
    {
      std::int16_t v = a[i];
      v = static_cast<std::int16_t>(v * 3 + 7);
      v = static_cast<std::int16_t>(v * 3 + 7);
      v = static_cast<std::int16_t>(v * 3 + 7);
      v = static_cast<std::int16_t>(v * 3 + 7);
      b[i] = v;
    }
  std::int64_t scalarUs = esp_timer_get_time() - t0;
  sink = b[N - 1];
  t0 = esp_timer_get_time();
  for (int r = 0; r < reps; r++)
    pieMulAddBuf(b, a, c8, d8, N / 8);
  std::int64_t pieUs = esp_timer_get_time() - t0;
  sink = b[N - 1];
  (void)sink;
  std::printf("[pie] %dpx x%d (4 mul-add/elem)  scalar=%lldus  pie=%lldus  ratio=%.2fx\n", N, reps,
              static_cast<long long>(scalarUs), static_cast<long long>(pieUs),
              pieUs ? static_cast<double>(scalarUs) / static_cast<double>(pieUs) : 0.0);

  // ── real RGB565 over-blend: bit-exact vs scalar + speed ──────────────────
  {
    const std::uint16_t fg = 0xF800; // bright red — R5=31 (bit 15 set) exercises sign handling
    const int a5 = 20;               // ~0.625 alpha, 0..32
    const int fgR = fg >> 11, fgG = (fg >> 5) & 0x3F, fgB = fg & 0x1F, inv = 32 - a5;
    alignas(16) std::int16_t cb[9][8];
    auto fillv = [&](int idx, int v)
    {
      for (int i = 0; i < 8; i++)
        cb[idx][i] = static_cast<std::int16_t>(v);
    };
    fillv(0, 1);
    fillv(1, inv);
    fillv(2, fgR * a5);
    fillv(3, fgG * a5);
    fillv(4, fgB * a5);
    fillv(5, 0x3F);
    fillv(6, 0x1F);
    fillv(7, 2048);
    fillv(8, 32);
    auto *sp = reinterpret_cast<std::uint16_t *>(a);
    auto *dp = reinterpret_cast<std::uint16_t *>(b);
    for (int i = 0; i < N; i++)
      sp[i] = static_cast<std::uint16_t>((static_cast<unsigned>(i) * 2654435761u) >> 16);
    for (int i = 0; i < N; i++)
    {
      int R = sp[i] >> 11, G = (sp[i] >> 5) & 0x3F, B = sp[i] & 0x1F;
      int oR = (fgR * a5 + R * inv) >> 5, oG = (fgG * a5 + G * inv) >> 5, oB = (fgB * a5 + B * inv) >> 5;
      ref[i] = static_cast<std::uint16_t>((oR << 11) | (oG << 5) | oB);
    }
    pieBlendConst(dp, sp, N / 8, &cb[0][0]);
    int mism = 0, firstBad = -1;
    for (int i = 0; i < N; i++)
      if (dp[i] != ref[i])
      {
        mism++;
        if (firstBad < 0)
          firstBad = i;
      }
    std::int64_t st0 = esp_timer_get_time();
    for (int r = 0; r < reps; r++)
      for (int i = 0; i < N; i++)
      {
        int R = sp[i] >> 11, G = (sp[i] >> 5) & 0x3F, B = sp[i] & 0x1F;
        int oR = (fgR * a5 + R * inv) >> 5, oG = (fgG * a5 + G * inv) >> 5, oB = (fgB * a5 + B * inv) >> 5;
        dp[i] = static_cast<std::uint16_t>((oR << 11) | (oG << 5) | oB);
      }
    std::int64_t bScalarUs = esp_timer_get_time() - st0;
    st0 = esp_timer_get_time();
    for (int r = 0; r < reps; r++)
      pieBlendConst(dp, sp, N / 8, &cb[0][0]);
    std::int64_t bPieUs = esp_timer_get_time() - st0;
    std::printf("[pie-blend] mismatch=%d/%d (first@%d)  scalar=%lldus pie=%lldus ratio=%.2fx\n", mism, N, firstBad,
                static_cast<long long>(bScalarUs), static_cast<long long>(bPieUs),
                bPieUs ? static_cast<double>(bScalarUs) / static_cast<double>(bPieUs) : 0.0);
  }

  // ── general span: per-pixel fg gradient + per-pixel alpha + panel-endian ──
  {
    constexpr int M = 256;
    alignas(16) std::uint16_t bg[M], fgN[M], ref[M];
    auto *work = reinterpret_cast<std::uint16_t *>(b); // PSRAM, in-place — matches the drawer (framebuffer)
    alignas(16) std::int16_t a5[M];
    alignas(16) std::int16_t cb2[8][8];
    auto fv = [&](int idx, int v)
    {
      for (int i = 0; i < 8; i++)
        cb2[idx][i] = static_cast<std::int16_t>(v);
    };
    fv(0, 1);
    fv(1, 0x1F);
    fv(2, 0x3F);
    fv(3, 0x00FF);
    fv(4, 256);
    fv(5, 2048);
    fv(6, 32);
    fv(7, 16);
    for (int i = 0; i < M; i++)
    {
      fgN[i] = static_cast<std::uint16_t>((static_cast<unsigned>(i) * 1103515245u) >> 16); // fg (normal RGB565)
      bg[i] = static_cast<std::uint16_t>((static_cast<unsigned>(i) * 2654435761u) >> 16);  // bg (panel-endian)
      a5[i] = static_cast<std::int16_t>(i % 33);                                           // per-pixel alpha 0..32 (incl. 32)
      work[i] = bg[i];
    }
    for (int i = 0; i < M; i++)
    {
      std::uint16_t bgn = static_cast<std::uint16_t>((bg[i] >> 8) | (bg[i] << 8));
      int bR = bgn >> 11, bG = (bgn >> 5) & 0x3F, bB = bgn & 0x1F;
      int fR = fgN[i] >> 11, fG = (fgN[i] >> 5) & 0x3F, fB = fgN[i] & 0x1F;
      int A = a5[i], iv = 32 - A;
      int oR = (fR * A + bR * iv + 16) >> 5, oG = (fG * A + bG * iv + 16) >> 5, oB = (fB * A + bB * iv + 16) >> 5;
      std::uint16_t on = static_cast<std::uint16_t>((oR << 11) | (oG << 5) | oB);
      ref[i] = static_cast<std::uint16_t>((on >> 8) | (on << 8));
    }
    pieBlendSpan8(work, fgN, a5, M / 8, &cb2[0][0]);
    int mism = 0, firstBad = -1;
    for (int i = 0; i < M; i++)
      if (work[i] != ref[i])
      {
        mism++;
        if (firstBad < 0)
          firstBad = i;
      }
    std::printf("[pie-span] mismatch=%d/%d (first@%d)  [%04x vs %04x]\n", mism, M, firstBad,
                firstBad >= 0 ? work[firstBad] : 0, firstBad >= 0 ? ref[firstBad] : 0);
  }
  heap_caps_free(a);
  heap_caps_free(b);
  heap_caps_free(ref);
}
#endif // GEA_DISPLAY_HAS_PIE

// Full-screen PSRAM scratch for the static-backdrop cache (bg gradient + stage +
// dithered floor baked once). Separate from gea_bg_cache so the Phase-1 gradient
// cache is undisturbed. Bound as a width-strided canvas during the bake, blitted
// per frame thereafter.
extern "C" std::uint16_t *gea_backdrop_cache(int *cap_px)
{
#if GEA_EMBEDDED_DISPLAY_BANDED_UI || !GEA_EMBEDDED_DISPLAY_STATIC_BACKDROP
  // Backdrop cache off for this board: returning nullptr is the engine's own weak
  // default and switches off the whole path -- bake, per-frame blit, AND the
  // transform reproject (which is gated on staticBackdropActive()). css-3d-cube's
  // 62-74fps July measurements ran exactly this shape: full display-list record
  // every frame (recprobe fullrebuilds:90/90) with a partial ~22k px dirty flush,
  // and no [bdrop] line in any log.
  //
  // Do NOT read "no [bdrop] line in the log" as "the path never engaged" -- it means
  // the opposite. The cache bakes once at settle and a kQuiet frame keeps it, so a
  // healthy steady state logs nothing; a line appears only on a bake or a drop.
  // Measured on css-3d-cube translucent (2026-09-15): cache ON 50-56 fps, OFF 31-44.
  // Turning it off also switches off the transform reproject. An earlier note here
  // blamed the per-frame blit window for stranding the CO5300's dropped column along
  // the cube's seams -- that was WRONG; those pixels were a byte-swapped write in
  // render.cpp's scalarPx. See the board CMakeLists for the full account.
  if (cap_px)
    *cap_px = 0;
  return nullptr;
#else
  // (gea_pie_bench() was a one-time SIMD validation probe — disabled now that the
  // SIMD path is parked; left in the TU for reference / future re-enable.)
  static std::uint16_t *buffer = nullptr;
  static bool attempted = false;
  constexpr int kCapPx = platform_display::kWidth * platform_display::kHeight;
  if (!attempted)
  {
    attempted = true;
    buffer = static_cast<std::uint16_t *>(heap_caps_malloc(
        static_cast<std::size_t>(kCapPx) * sizeof(std::uint16_t), MALLOC_CAP_SPIRAM));
  }
  if (cap_px)
    *cap_px = buffer ? kCapPx : 0;
  return buffer;
#endif
}

// ── 2nd-core render worker ─────────────────────────────────────────────────
// The renderer is single-core (main task on CPU0); CPU1 is idle. For a scanline
// fill the renderer offloads the bottom row-band to this worker (pinned to the
// other core) via gea_render_parallel_submit(), fills the top band itself, then
// gea_render_parallel_wait()s. The worker BLOCKS on its own task-notification
// when idle (so the worker core's idle task still runs — keeps the task watchdog
// fed); the renderer SPINS on an atomic done flag for the sub-millisecond join.
// The submitted band callback must be re-entrant (it runs concurrently with the
// renderer over a DISJOINT row range — disjoint framebuffer rows + its own dirty
// accumulator; all other state it touches is read-only during the fill).
namespace
{
  struct GeaRenderWorker
  {
    TaskHandle_t task = nullptr;
    void (*volatile fn)(void *, int, int) = nullptr;
    void *volatile ctx = nullptr;
    volatile int y0 = 0;
    volatile int y1 = 0;
    std::atomic<std::uint32_t> jobSeq{0}; // bumped per submit; the worker spins on it
    std::atomic<bool> done{true};
    TaskHandle_t submitter = nullptr;     // notified on done for the blocking wait path
    bool attempted = false;
    bool stackExternal = false;           // created with caps -> must be deleted with caps
  };
  GeaRenderWorker g_geaRenderWorker;
  // DIAG: concurrency timing — startup latency (submit→worker-start), band time,
  // and the main's wait time. Distinguishes "worker starts late" from "contention".
  volatile std::int64_t g_wkSubmitUs = 0;
  std::int64_t g_wkStartLatUs = 0, g_wkBandUs = 0, g_wkWaitUs = 0;
  std::int64_t g_wkFinishUs = 0; // Published by the worker through done.store(release).
  int g_mainSharePermille = 500;     // adaptive main-core row share (see the controller in wait())
  int g_wkJobs = 0;
  // The worker does not only fill rows: replayDirectDirtyRegion /
  // replaySimpleClippedDirtyRegion walk the retained tree recursively for the
  // bottom band, so its depth follows the app's tree depth. 8KB overflowed on
  // sonora (M5Stack StopWatch) ~2s after boot. Matches the per-board drivers.
  constexpr std::uint32_t kRenderWorkerStackBytes = 12288;
// GEA_EMBEDDED_RENDER_WORKER_STACK_EXTERNAL=1 takes the worker's stack from
// external RAM. The worker only replays raster bands into the framebuffer and
// never runs with the flash cache disabled, so the stack may live there; on a
// board whose internal SRAM is committed elsewhere the internal allocation
// otherwise fails and all raster work silently stays on the render core.
// Needs CONFIG_SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY.
#ifndef GEA_EMBEDDED_RENDER_WORKER_STACK_EXTERNAL
#define GEA_EMBEDDED_RENDER_WORKER_STACK_EXTERNAL 0
#endif

  void geaRenderWorkerTask(void *arg)
  {
    // The job sequence when this task was created, not 0: the sequence keeps
    // counting across gea_render_parallel_release, and a re-created worker
    // that started from 0 ran the last job again at once -- its fn with a ctx
    // pointing into a stack frame long gone (a load fault on core 1 after an
    // app switch on the mosaico).
    std::uint32_t seen = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(arg));
    std::int64_t idleSince = esp_timer_get_time();
    for (;;)
    {
      // Wait for the next band. SPIN so a band submitted mid-frame is picked up with
      // ~zero latency — a cross-core notify wake measured ~500us (≈ half a tick), which
      // wasted most of the parallel win. After a few ms idle (between frames) fall back
      // to blocking so CPU1's idle task + the task watchdog still run.
      while (g_geaRenderWorker.jobSeq.load(std::memory_order_acquire) == seen)
      {
#if defined(GEA_EMBEDDED_APP_USES_AUDIO) && GEA_EMBEDDED_APP_USES_AUDIO
        // Audio/video workloads need this core between raster jobs. Submit
        // publishes the sequence before notifying, so blocking has no lost
        // wakeup and does not require an idle spin window.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#else
        // Consecutive column jobs keep the spin window alive for an entire
        // flight. Park after the last column to let USB control run between frames.
        if (gColumnFrameDone.load(std::memory_order_acquire) || esp_timer_get_time() - idleSince > 4000)
        {
          ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
          idleSince = esp_timer_get_time();
        }
#endif
      }
      seen = g_geaRenderWorker.jobSeq.load(std::memory_order_acquire);
      const std::int64_t s = esp_timer_get_time();
      g_wkStartLatUs += s - g_wkSubmitUs;
      void (*fn)(void *, int, int) = g_geaRenderWorker.fn;
      if (fn)
        fn(g_geaRenderWorker.ctx, g_geaRenderWorker.y0, g_geaRenderWorker.y1);
      g_wkFinishUs = esp_timer_get_time();
      g_wkBandUs += g_wkFinishUs - s;
      g_geaRenderWorker.done.store(true, std::memory_order_release);
      // Wake a submitter parked in the blocking wait (the gea3d present pipeline,
      // which yields core 0 to the app task while a chunk rasters). Harmless for
      // spin-waiters — they never park. Latches, so no lost wakeup if it wasn't
      // waiting yet.
      if (TaskHandle_t sub = g_geaRenderWorker.submitter)
        xTaskNotifyGive(sub);
      idleSince = esp_timer_get_time(); // start the spin window after finishing a band
    }
  }
} // namespace

extern "C" bool gea_render_parallel_submit(void (*fn)(void *, int, int), void *ctx, int y0, int y1)
{
  if (!g_geaRenderWorker.attempted)
  {
    g_geaRenderWorker.attempted = true;
    const BaseType_t renderCore = xPortGetCoreID();
    const BaseType_t workerCore = (renderCore == 0) ? 1 : 0;
    const UBaseType_t prio = uxTaskPriorityGet(nullptr); // symmetric with the render task
    void *const startSeq = reinterpret_cast<void *>(
        static_cast<std::uintptr_t>(g_geaRenderWorker.jobSeq.load(std::memory_order_acquire)));
    // Stack in bytes. Internal RAM first; when the largest internal block cannot
    // hold it (bubble-grid-jsx has ~9.7KB free at first moving replay) fall back
    // to a PSRAM stack rather than silently disabling the split path. The worker
    // only replays bands and never runs with the flash cache disabled, so an
    // external stack is safe.
    BaseType_t created = pdFAIL;
    g_geaRenderWorker.stackExternal = false;
#if !GEA_EMBEDDED_RENDER_WORKER_STACK_EXTERNAL
    // MALLOC_CAP_DMA: main SRAM only. A plain internal stack can land in the
    // S31's and P4's LP RAM, which every band's stack traffic would crawl in.
    created = xTaskCreatePinnedToCoreWithCaps(geaRenderWorkerTask, "gea_rwrk",
                                              kRenderWorkerStackBytes, startSeq, prio,
                                              &g_geaRenderWorker.task, workerCore,
                                              MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
#endif
#if GEA_EMBEDDED_RENDER_WORKER_STACK_EXTERNAL || CONFIG_SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY
    if (created != pdPASS || !g_geaRenderWorker.task)
    {
      g_geaRenderWorker.task = nullptr;
      created = xTaskCreatePinnedToCoreWithCaps(geaRenderWorkerTask, "gea_rwrk",
                                                kRenderWorkerStackBytes, startSeq, prio,
                                                &g_geaRenderWorker.task, workerCore,
                                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      g_geaRenderWorker.stackExternal = (created == pdPASS && g_geaRenderWorker.task);
    }
#endif
    std::printf("[render-worker] task=%p create=%d renderCore=%d workerCore=%d prio=%u stack=%u %s\n",
                static_cast<void *>(g_geaRenderWorker.task), static_cast<int>(created),
                static_cast<int>(renderCore),
                static_cast<int>(workerCore), static_cast<unsigned>(prio),
                static_cast<unsigned>(kRenderWorkerStackBytes),
                g_geaRenderWorker.stackExternal ? "external" : "internal");
    if (created != pdPASS || !g_geaRenderWorker.task)
    {
      multi_heap_info_t info{};
      heap_caps_get_info(&info, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
      std::printf("[render-worker] create failed: create=%d stack=%u internal_free=%u internal_largest=%u internal_min=%u free_blocks=%u alloc_blocks=%u total_blocks=%u\n",
                  static_cast<int>(created), static_cast<unsigned>(kRenderWorkerStackBytes),
                  static_cast<unsigned>(info.total_free_bytes),
                  static_cast<unsigned>(info.largest_free_block),
                  static_cast<unsigned>(info.minimum_free_bytes),
                  static_cast<unsigned>(info.free_blocks),
                  static_cast<unsigned>(info.allocated_blocks),
                  static_cast<unsigned>(info.total_blocks));
    }
  }
  if (!g_geaRenderWorker.task)
    return false;
  // Record the render core (the submitting core) so the display backend routes the
  // worker core's replay to its own band-canvas. Re-set each submit in case the
  // render task ever migrates cores.
  gea::platform::esp32::display::DisplayBackend::instance().setRenderCore(static_cast<int>(xPortGetCoreID()));
  g_geaRenderWorker.fn = fn;
  g_geaRenderWorker.ctx = ctx;
  g_geaRenderWorker.y0 = y0;
  g_geaRenderWorker.y1 = y1;
  g_geaRenderWorker.submitter = xTaskGetCurrentTaskHandle();
  g_geaRenderWorker.done.store(false, std::memory_order_release);
  gColumnFrameDone.store(false, std::memory_order_release);
  g_wkSubmitUs = esp_timer_get_time();
  g_geaRenderWorker.jobSeq.fetch_add(1, std::memory_order_release); // publish job (worker spins on this)
  xTaskNotifyGive(g_geaRenderWorker.task);                          // also wake it if it fell back to blocking
  return true;
}

extern "C" void gea_render_parallel_merge_dirty()
{
  gea::platform::esp32::display::DisplayBackend::instance().absorbWorkerDirty();
}

// Render core id for per-core scratch indexing in the shared renderer (render.cpp).
extern "C" int gea_current_render_core() { return static_cast<int>(xPortGetCoreID()); }

extern "C" void gea_render_parallel_wait()
{
  if (!g_geaRenderWorker.task)
    return;
  // Keep the borrowed band context alive until completion, including when
  // higher-priority audio work delays the worker beyond the slow-job threshold.
  const std::int64_t w0 = esp_timer_get_time();
  gea::platform::esp32::display::detail::joinRenderWorker(g_geaRenderWorker.done,
      [] {
#if defined(GEA_EMBEDDED_APP_USES_AUDIO) && GEA_EMBEDDED_APP_USES_AUDIO
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
#endif
      },
      [] { return esp_timer_get_time(); },
      [](std::int64_t elapsed, bool stuck) {
        std::printf("[render-worker] WAIT %s after %lld us; job still pending\n",
                    stuck ? "STUCK" : "SLOW", static_cast<long long>(elapsed));
      });
  const std::int64_t waitThis = esp_timer_get_time() - w0;
  g_wkWaitUs += waitThis;
  // Measure both sides of the imbalance. Join duration alone cannot tell
  // whether the worker finished a few microseconds or a whole band early.
  // Positive skew means the worker finished last, so give the main more rows.
  {
    const int errUs = static_cast<int>(g_wkFinishUs - w0);
    gLastWorkerSkewUs = errUs;
    int step = errUs / 40; // ~1 permille per 40us of imbalance
    if (step > 8)
      step = 8;
    else if (step < -8)
      step = -8;
    g_mainSharePermille += step;
    if (g_mainSharePermille < 350)
      g_mainSharePermille = 350;
    else if (g_mainSharePermille > 700)
      g_mainSharePermille = 700;
  }
  if (++g_wkJobs >= 300)
  {
    std::printf("[worker] startLat=%dus band=%dus wait=%dus share=%d (avg/300)\n",
                static_cast<int>(g_wkStartLatUs / 300), static_cast<int>(g_wkBandUs / 300),
                static_cast<int>(g_wkWaitUs / 300), g_mainSharePermille);
    g_wkStartLatUs = g_wkBandUs = g_wkWaitUs = 0;
    g_wkJobs = 0;
  }
}

extern "C" void gea_render_parallel_wait_blocking()
{
  if (!g_geaRenderWorker.task)
    return;
  gea::platform::esp32::display::detail::joinRenderWorker(g_geaRenderWorker.done,
      [] { ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2)); },
      [] { return esp_timer_get_time(); },
      [](std::int64_t elapsed, bool stuck) {
        std::printf("[render-worker] BLOCKING WAIT %s after %lld us; job still pending\n",
                    stuck ? "STUCK" : "SLOW", static_cast<long long>(elapsed));
      });
}

// Stops the worker once nothing is submitted to it; the next split frame
// starts it again. Its loop holds no lock between jobs, so deleting it while
// it waits or spins for the next job is safe.
extern "C" void gea_render_parallel_release()
{
  if (!g_geaRenderWorker.task)
  {
    g_geaRenderWorker.attempted = false;
    return;
  }
  gea_render_parallel_wait_blocking();
  // Every stack is created WithCaps now (main SRAM, else PSRAM).
  vTaskDeleteWithCaps(g_geaRenderWorker.task);
  g_geaRenderWorker.stackExternal = false;
  g_geaRenderWorker.task = nullptr;
  g_geaRenderWorker.submitter = nullptr;
  g_geaRenderWorker.attempted = false;
}

// Adaptive main-core row share for the 2-core replay split (overrides the renderer's
// weak 500-permille default). Updated each frame by the controller in gea_render_parallel_wait().
extern "C" int gea_render_parallel_main_share_permille() { return g_mainSharePermille; }
