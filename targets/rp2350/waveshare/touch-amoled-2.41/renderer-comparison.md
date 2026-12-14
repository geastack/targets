# Bouncing Balls JSX on Waveshare AMOLED

This comparison covers the S3 2.06 and RP2350 2.41 builds with compiler 1.0.96.
The S3 column comes from its build artifacts. No S3 frame rate is inferred from them.

| Area | ESP32-S3 2.06 | RP2350 2.41 |
|---|---|---|
| Panel | CO5300, 410 × 502, 205,820 pixels | RM690B0, 450 × 600, 270,000 pixels (+31.2%) |
| Transport | ESP-IDF SPI master, 80 MHz QSPI | PIO and DMA, 200 MHz PIO target for ~100 MHz SCLK |
| Full-screen RGB565 payload | 411,640 bytes | 540,000 bytes |
| Frame request | 120 Hz, vsync off | Same request, no guarantee of achieved throughput |
| Common rendering | 1.5 DPR, full runtime, panel-endian RGB565, fused replay, 64 rows × 2 buffers | Same |
| Execution | FreeRTOS frame task | Pico cooperative runtime, input polling, FIFO worker |
| Heap | ESP-IDF PSRAM-aware malloc, internal DMA staging | Pico startup SRAM, then locked external TLSF for ordinary allocations, static DMA buffers |
| Text | Four entries per active bank, internal hot staging | One current entry per active bank, hot staging via ordinary malloc |
| Renderer feature analysis | Versioned app capability proofs | Now shares the S3 CLI helper. Previously used only the worker flag |
| Style and damage | Shared styles, skip inline position recording and subtree reveal checks, broad bounds | Opted in for this app and board only. Other apps retain their checks |
| Window selection | Adaptive coalescing | Board-specific merge and density tests after the common engine pass |
| Split eligibility | 48 rows and 24,000 pixels | Engine defaults of 96 rows and 65,536 pixels. Clipped fused replay explicitly disables splitting on both |
| Numeric mode | Float32 requested | Default precision. The generated FPS signal is double on both |

The common engine entry in `ui/render.cpp` passes `allowSplit=false` because
the submitting canvas owns the DMA offset, stride and clip. The separate RP
direct-present path splits raster rows explicitly. A second core alone does
not imply two populated text caches.

### Same-size S3 reference

The S3 2.41 V1 target has the same 450 × 600 resolution and 1.5 DPR as the
RP2350. Its RM69080 uses the SH8601 binding at 80 MHz with no partial-window
padding. Each band sets its own window because continuing across the panel
gap caused horizontal drift. The 2.41 S3 settings leave adaptive coalescing
and broad bounds off. This is a source comparison against the board CMake
file and build-config.json. The 31.2% pixel difference applies only to the 2.06.

### Allocation path

On Pico SDK 2.3.1 the four-label workload failed while growing a 37,202-byte
coverage mask, despite available external memory. The old allocator routed
C++ new to PSRAM but left the canvas realloc calls on the Pico heap.
With the Waveshare wrappers enabled, the same size returned 0x112D87E8.
Reallocations of pre-initialization SRAM pointers stay on the original heap.
The allocator lock covers pool metadata and counters. It is released before
copying payloads. DMA storage remains in SRAM.

## Compiled layouts

Bytes per C++ type from the debug information in the UI objects. Shared
styles use separate records, so these numbers cannot be added to estimate heap usage.

| Type | RP before | RP after | S3 |
|---|---:|---:|---:|
| Node | 348 | 48 | 48 |
| ComputedStyle | 172 | 40 | 40 |
| LayoutBox | 52 | 18 | 18 |
| TreeState | 191704 | 33888 | 33888 |
| DisplayCommand | 76 | 76 | 76 |

## Explicit Gea compiler definitions

Compared the S3 tree_render.cpp command in compile_commands.json with the RP
app target CXX_DEFINES in flags.make. A dash means no explicit definition.
Source defaults can still apply. Canvas-only settings are described above.
118 shared definitions agree.

| Definition | S3 | RP |
|---|---|---|
| `GEA_BOARD_HAS_BUTTONS` | 1 | — |
| `GEA_CPP_ENABLE_REGEX` | 0 | — |
| `GEA_CPP_USE_TO_CHARS_DOUBLE` | 0 | — |
| `GEA_EMBEDDED_APP_FRAME_TASK_CORE` | 0 | — |
| `GEA_EMBEDDED_APP_FRAME_TASK_PRIORITY` | 23 | — |
| `GEA_EMBEDDED_AUDIO_UNUSED` | 1 | — |
| `GEA_EMBEDDED_BOARD_ID` | "esp32-s3-touch-amoled-2.06" | — |
| `GEA_EMBEDDED_CO5300_SPI_MANUAL_DMA_ALIGN_FLAG` | 0 | — |
| `GEA_EMBEDDED_CPP_BOARD` | 1 | — |
| `GEA_EMBEDDED_CSS_LAYOUT_DEVICE_PIXEL_RATIO` | 1.5 | — |
| `GEA_EMBEDDED_DEFAULT_FRAME_INTERVAL_US` | — | 8333 |
| `GEA_EMBEDDED_DIAGNOSTICS_ENABLED` | 1 | — |
| `GEA_EMBEDDED_DIRECT_CANVAS_CONTEXT` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_CS_HELD_STREAM` | 1 | — |
| `GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH` | 1 | — |
| `GEA_EMBEDDED_DISPLAY_CO5300_PRESENT_CS_HELD_STREAM` | 1 | — |
| `GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_CORNER_RADIUS` | 70 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGN_TRANSFERS` | 1 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM` | 1 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_EDGE_GUARD_BYTES` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_MAX_TRANSFER_BYTES` | 32256 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_PADDED_ROW_STREAM` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE` | 1 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_REQUIRE_LENGTH_ALIGNMENT` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STAGED_PREFIX_ROWS` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE_IDLE_FLUSH` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_FLUSH_POOL_BYTES` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_FUSE_INTERLEAVED_REPLAY_FLUSH` | — | 1 |
| `GEA_EMBEDDED_DISPLAY_FUSE_REPLAY_CLEAR_RGB565` | — | -1 |
| `GEA_EMBEDDED_DISPLAY_HEIGHT` | 502 | 600 |
| `GEA_EMBEDDED_DISPLAY_NATIVE_HEIGHT` | — | 600 |
| `GEA_EMBEDDED_DISPLAY_NATIVE_WIDTH` | — | 450 |
| `GEA_EMBEDDED_DISPLAY_NODE_SCRATCH_IN_SRAM` | — | 1 |
| `GEA_EMBEDDED_DISPLAY_PANEL_POWER` | 1 | — |
| `GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_PX` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_QSPI_PCLK_HZ` | 80000000 | — |
| `GEA_EMBEDDED_DISPLAY_RECORD_CHILDREN_IN_SRAM` | — | 1 |
| `GEA_EMBEDDED_DISPLAY_REPLAY_CLIP_STACK_IN_SRAM` | — | 1 |
| `GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_PADDED_STRIDE` | 0 | — |
| `GEA_EMBEDDED_DISPLAY_STATIC_BACKDROP` | 1 | — |
| `GEA_EMBEDDED_DISPLAY_WIDTH` | 410 | 450 |
| `GEA_EMBEDDED_FLUSH_ADAPTIVE_COALESCE` | 1 | — |
| `GEA_EMBEDDED_FLUSH_ANCHOR_LEFT_PARTIAL_RECTS` | — | 1 |
| `GEA_EMBEDDED_FRAME_SCHEDULER_DROP_CATCHUP_FRAMES` | 0 | — |
| `GEA_EMBEDDED_FRAME_SCHEDULER_PERF_LITE` | 0 | — |
| `GEA_EMBEDDED_FRAME_SCHEDULER_PERF_LOG` | 0 | — |
| `GEA_EMBEDDED_GRADIENT_LUT_SLOTS` | — | 6 |
| `GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG` | 0 | — |
| `GEA_EMBEDDED_OTA_DISABLED` | 1 | — |
| `GEA_EMBEDDED_RAF_PERF` | — | 0 |
| `GEA_EMBEDDED_RARE_STYLE_INLINE` | 1 | — |
| `GEA_EMBEDDED_RENDER_HOT_SRAM` | — | 1 |
| `GEA_EMBEDDED_RENDER_PARALLEL_MIN_PIXELS` | 24000 | — |
| `GEA_EMBEDDED_RENDER_PARALLEL_MIN_ROWS` | 48 | — |
| `GEA_EMBEDDED_RTC_UNUSED` | 1 | — |
| `GEA_EMBEDDED_RUNTIME_TASK_STACK_BYTES` | 32768 | — |
| `GEA_EMBEDDED_RUNTIME_TASK_STACK_EXTERNAL` | 1 | — |
| `GEA_EMBEDDED_SINGLE_THREAD_IMAGE_STORE` | — | 1 |
| `GEA_EMBEDDED_TEXT_SPRITE_DIAG` | 0 | — |
| `GEA_EMBEDDED_WEBSOCKET_DISABLED` | 1 | — |
| `GEA_EMBEDDED_WIFI_DISABLED` | 1 | — |
| `GEA_HOST_COOPERATIVE_THREADS` | — | 1 |
| `GEA_NUMBER_FLOAT` | 1 | — |
| `GEA_PICO_SDK` | — | 1 |
| `GEA_RP2350_DEFAULT_DISPLAY_COMMAND_BUFFER_COMMANDS` | — | 192 |
| `GEA_RP2350_FRAME_PHASE_PERF` | — | 0 |
| `GEA_RP2350_HAS_BUTTONS` | — | 1 |
| `GEA_RP2350_PSRAM_SIZE_BYTES` | — | 8388608 |
| `GEA_RP2350_REFRESH_DETAIL_PERF` | — | 0 |
| `GEA_RP2350_RENDER_CORE1` | — | 1 |
| `GEA_RP2350_RENDER_CORE1_STACK_BYTES` | — | 12288 |
| `GEA_RP2350_RENDER_CORE1_WAIT_TIMEOUT_US` | — | 100000 |
| `GEA_STORAGE_SPIFFS` | 1 | — |

## Device measurements

Measured on one Waveshare RP2350 with Pico SDK 2.3.1 and the unchanged
64-ball scene. Rates use total frames divided by elapsed time. The ranges
are rounded one-second serial readings. They do not measure optical refresh.

| Configuration | Windows | Mean FPS | Range |
|---|---:|---:|---:|
| One entry, original SRAM allocation | 98 | 49.54 | 49–51 |
| External allocation with diagnostic logging | 73 | 47.79 | 46–50 |
| Shared S3 renderer analysis and broad bounds | 16 | 56.21 | 55–58 |
| Selected replay buffers and functions in SRAM | 17 | 56.57 | 56–59 |
| Same settings with sparse bounds | 22 | 57.35 | 55–60 |
| Broad bounds with asynchronous final DMA chunk | 36 | 59.90 | 59–62 |
| Previous row plus canvas code in SRAM | 34 | 61.96 | 60–65 |

The final link moved the SRAM end from 0x20047b64 to 0x20055464
(55,552 extra bytes) and left 175,004 bytes to the linker stack limit.
Only the Waveshare application moves the canvas code. Moving the entire
replay module as well cost too much internal memory for the observed gain.
The DMA source is static. All drawing finishes before the callback returns
and the next panel operation drains pending DMA before touching either buffer.
