# Waveshare RP2350 Touch AMOLED 2.41

Gea target for the Waveshare RP2350-Touch-AMOLED-2.41 board.

## Hardware

- MCU: RP2350
- Display: 450x600 AMOLED, RM690B0-compatible QSPI command set
- Touch: FT6336 at I2C address `0x38`
- IMU: QMI8658 at I2C address `0x6B`
- RTC: PCF85063 at I2C address `0x51`
- Power: ETA6098 power path, GPIO power hold/key, ADC battery sense
- Memory: 16 MB flash, 8 MB PSRAM (APS6408, KGD `0x5d`, EID `0x53`)

Note: `GEA_RP2350_PSRAM_SIZE_BYTES` in `CMakeLists.txt` sets the PSRAM pool.
It is set to the full 8 MB that the chip's EID density decode reports. A
smaller value caps the heap, and memory-heavy apps such as typography then
panic with `Out of memory` at boot (black screen).

## Hardware landscape

The default orientation is portrait (450 × 600). To request 600 × 450 at
startup, set `"GEA_RP2350_RM690B0_LANDSCAPE": 1` in the app's `gea.defines`.
Gea passes the same viewport to the font generator, UI and panel. The
RM690B0 consumes landscape rows directly. By default the two DMA buffers total
115,200 bytes, with 48 rows per buffer in landscape and 64 in portrait.

The controller sequence follows [Waveshare's 2.41-inch Rotate_90 example](https://github.com/waveshareteam/ESP32-S3-Touch-AMOLED-2.41-V2/blob/main/02_Example/ESP-IDF/10_FactoryProgram/main/example_qspi_with_ram.c).
After display-on, write `0x30` to `0x36` and move the 16-pixel address
offset from X to Y. This board's FT6336 still reports portrait pixels.
Both contacts map to `(599 - y, x)` before clipping. Gea device-control
gestures already use display coordinates. To exercise either orientation
without hardware, run `node test/test_rp2350_target_config.mjs` here.

## Native apps with large SRAM requirements

The opt-in `GEA_RP2350_COMPACT_SRAM=1` layout keeps the XIP cache enabled
for flash and PSRAM. Use it with this board's 8 MiB PSRAM. The final
256 KiB are reserved for initialized Gea data (64 KiB), zeroed workspaces
(128 KiB) and the foreground thread stack (64 KiB). USB, interrupt stacks,
DMA buffers, atomics and native application state stay in SRAM. Inspect
the link map after changing Gea data structures or the SDK linker script.
The external sections have link-time size assertions.

Name a native source `*.ram.cpp` to copy its hot code and constants to
SRAM before invoking the app. Assembly can use the SDK's
`.time_critical.*` sections. Add native `.pio` files to `gea.nativeSources`
for SDK header generation. Set `GEA_RP2350_PANEL_CHUNK_ROWS` to reduce
the two staging buffers if necessary. Two rows in landscape use 4,800
bytes total. `GEA_RP2350_PANEL_DMA_CHANNEL` lets an app reserve a specific
channel for panel transfers when other engines need fixed DMA channels.

For a full RGB565 framebuffer on this board, `GEA_RP2350_STREAM_FRAMEBUFFER=1`
uses an uncached PSRAM view and sends contiguous full-width rows through
the XIP stream FIFO to the panel PIO on the same display DMA channel.
Reserve the stream FIFO for the panel when using this option. Partial rows
use the usual staging buffers. The renderer can clear a spare image during
idle frames and swap it in on a full black clear. Allow for two framebuffers
in the PSRAM pool (1,080,000 bytes for 600 × 450). Keep the default path
for apps that need cached access or use the stream FIFO for other data.

## Pin Map

| Function | Pin |
| --- | ---: |
| I2C1 SDA | GP6 |
| I2C1 SCL | GP7 |
| Touch IRQ | GP4 |
| Touch reset | GP5 |
| QMI8658 IRQ | GP8 |
| Display CS | GP9 |
| Display SCLK | GP10 |
| Display D0-D3 | GP11-GP14 |
| Display reset | GP15 |
| Power key | GP24 |
| Power hold/control | GP25 |
| Battery ADC | GP40 / ADC0 |

## Status

This target builds either the Pico SDK bring-up app (power hold, I2C probes,
QMI8658/FT6336/PCF85063 cores, battery ADC, RM690B0 link check) or, with
`--app <id>`, a full Gea app compiled by geatsc into the firmware.

Building needs the Raspberry Pi Pico SDK with `PICO_SDK_PATH` exported, an Arm
GNU toolchain, and `picotool` (or the board in BOOTSEL mode) to flash. Register
the board with `npx gea setup` (choose **Waveshare RP2350 Touch AMOLED 2.41**;
the suggested alias is `waveshare-rp2350-amoled-2.41`), then from a checkout
of [geastack/examples](https://github.com/geastack/examples) (run `npm install` at its root first), which
holds the `typography` app:

```sh
npx gea run --board waveshare-rp2350-amoled-2.41 --app typography
```

## Fonts: baked atlases vs runtime TTF

`GEA_EMBEDDED_TTF_RUNTIME_FONTS` (CMake option, **default OFF**) picks how app
fonts are shipped:

- **OFF (default, recommended):** geatsc bakes rasterized glyph atlases into
  the firmware at build time.
- **ON (experimental):** the firmware embeds the deflate-compressed TTFs and
  rasterizes glyphs on demand via stb_truetype into a runtime slot cache
  (`core/packages/engine/rasterized_font.cpp`).

Measured on typography (dpr 1.5, 450x600):

| | atlases (OFF) | runtime TTF (ON) |
| --- | ---: | ---: |
| flash image | 3.48 MB | 2.00 MB |
| PSRAM peak | 1.89 MB | 2.82 MB |
| idle fps | 59 | 59 |
| scroll | smooth | visibly janky |

Runtime TTF is OFF by default because it scrolls much worse on text-heavy
screens: `presentDirectToPanel()` in `rp2350_gea_platform.cpp`
refuses frames containing `FillText` when runtime fonts are enabled (runtime
slot atlases can be reallocated mid-replay, so glyph pointers would dangle),
which drops every scroll frame to the full-framebuffer path, and glyphs are
additionally rasterized lazily inside scroll frames on first use. The runtime
path is the option when flash is tight or font/size combinations are too
numerous to bake.

## Boot memory constraints (read before porting a new app)

Until `main()` runs `memoryInit()`, the only heap is the newlib SRAM heap
(~200-260 KB after .data/.bss), and pico_malloc panics on a failed allocation.
An allocation that fails before or during boot leaves the board dark with no
USB. Three things allocate at that stage and are handled as follows:

1. **CSS/prelude registration.** The codegen emits it as a function via
   `--cpp-prelude-symbol gea_plugin_cpp_register_prelude` (see the
   `add_custom_command`), and `main()` calls it right after `memoryInit()`, so
   the stylesheet allocates from PSRAM. As a file-scope static constructor it
   would run before `main()` in SRAM, where a large stylesheet (weather's)
   runs out of memory.
2. **geatsc's `gea_cpp_shared_vector`.** Its default constructor is
   constexpr and allocates lazily, so emitted `inline static` members (the
   dynamic-prop sidecars) constant-initialize into .bss instead of allocating
   before `main()`.
3. **stb_image decode buffers.** `core/packages/engine/image_store.cpp` routes
   `STBI_MALLOC` through `Allocator::allocatePreferSpiram` instead of plain
   `malloc` (SRAM).

Boot diagnostics live in `targets/rp2350/shared/app.cpp` and stay compiled in: a HardFault
handler and a pre-main hang detector report via watchdog-scratch on the next
boot, a 1 ms PC sampler records where a locked-up boot was stuck, and
`PICO_PANIC_FUNCTION=gea_panic` broadcasts panic messages over USB for 8 s and
then reboots (instead of wedging with dead USB) — which also keeps a live
USB window every cycle so `picotool load -f` can reflash a crashing firmware
without touching BOOTSEL.

Networked apps: this board has no radio. `targets/rp2350/shared/rp2350_host_fetch_stub.cpp`
resolves every `gea::host::fetch` as a failed "offline" response, so apps run
in their placeholder/offline states; `host/image.cpp` is compiled in for
embedded-asset image loading (weather's icons).

## Scroll performance

The RM690B0 on this board does not implement DCS vertical scrolling
(`0x33`/`0x37` are ignored), so the platform fakes a
scroll register in software (`GEA_RP2350_SOFTWARE_SCROLL_REGISTER`: circular
framebuffer row remap) and every scroll frame re-streams the full region to
GRAM (~540 KB). The QSPI link (PIO at clkdiv 1, 4-bit @ 200 MHz ≈ 50 MB/s)
makes that ~10.8 ms/frame of TX at minimum.

Two optimizations bring sustained scroll on typography to ~56 fps (measured
with `tools/rp2350-scroll-bench.py`, which drives the firmware's `GEADEV DRAG`
synthetic touch; pass `--port <serial-device>`, or it probes attached USB
serial devices for the RP2350's stats output):

1. **Zero-copy span flush.** The scroll-region flush streams as ≤2 contiguous
   full-width framebuffer spans via 32-bit byte-swapped DMA from the uncached
   PSRAM alias (`panelFlushFullWidthSpans`), with the PIO autopull threshold
   switched 8→32 around the burst (the SM's shift state must be restarted at
   the switch or 24 stale bits misalign the stream — uniform hue corruption).
   No CPU copies; ~45 MB/s effective.
2. **Translate-only display-list maintenance** (engine,
   `RootScrollOnlyRefresh`): instead of a full clear()+recordNode() every
   scroll frame (~2.1 ms), the entire scroll content is pre-recorded once
   (record clip expanded to the content bounds), then each scroll frame just
   translates the scroll subtree's commands in place, un-translates the
   scroll node's own box, and patches the scrollbar thumb
   (`DisplayList::patchScrollbarThumb`). Scrolling never re-records; only a
   content change (dirty nodes → the plain rebuild path) or another record
   (`recordSerial()`) invalidates coverage. Content taller than ~16k px
   (int16 command coords) or a command-buffer overflow
   (`DisplayList::commandOverflow()`) falls back to a ±512 px window around
   the viewport. Verified pixel-identical to the rebuild path at both scroll
   clamps (`tools/rp2350-scroll-parity.py`);
   `GEA_EMBEDDED_ROOT_SCROLL_TRANSLATE=0` restores the rebuild path.

Remaining scroll frame costs: ~12 ms TX-bound flush (the QSPI link is the
limit) + ~1.5 ms strip replay + ~0.6 ms scrollbar damage replay. DMA through the
cached window thrashes the 16 KB XIP cache, and uncached byte-wide DMA runs at
~15 MB/s, so the flush uses the uncached 32-bit span path above.
