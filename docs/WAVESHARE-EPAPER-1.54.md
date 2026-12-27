# Waveshare ESP32-S3-ePaper-1.54

The target `esp32-s3-epaper-1.54` drives a 200×200 SSD1681 black-and-white
panel. By default every update runs the vendor partial waveform over the whole
panel, with a flashing full refresh every 30 partials (240 during a fast
streak). `Display.setEpaperRefreshConfig` retunes that policy, swaps the
waveforms, switches to 4-level grayscale, or turns on pixel drive.

## Pixel drive

`Display.setEpaperRefreshConfig({ pixelDrive: true })` drives only the pixels
whose value changed. The two RAM planes carry drive masks instead of images,
under a one-frame cut of the partial waveform:

- A changed pixel gets 8 drive scans toward its new color, then holds.
- Unchanged pixels see no voltage, and the analog supply is off while nothing
  is left to drive.
- `Display.epaperFullRefresh()` re-drives every pixel for its full budget
  instead of flashing, which clears leftover gray after a screen change.
- Turning it off finishes the pulses already in flight, ignores newer frames
  until then, and hands the newest frame to the standard waveform without a
  flash. Grayscale mode ignores the option.
- If a scan, its LUT load or its analog power-up fails (an SPI error or BUSY
  stuck for 5 s), no pulse is counted and a flashing full refresh rebuilds
  the panel. A scan whose mask write fails sends no update. A failed
  power-down is retried at once, also while drive turns off, and reloads the
  LUT before the next pulse, which raises the supply again. After 3 failures
  in a row (scans, setups, rebuilds or power-downs), the driver stops
  retrying and tries again on each new frame, so a panel that has stopped
  answering does not keep the worker busy.

The method follows PaperBoy (Zephray) and InkBoy's `esp32-ws154` driver
(kuslota, MIT). No code or waveform table is copied.

### Measured rate

One scan takes 20 to 25 ms including the SPI transfer, so an animation runs at
about 40 scans per second. Measured on one Waveshare ESP32-S3-ePaper-1.54 V2,
ESP-IDF 6.0.2, with a 1 kHz scope trace. Contrast is slightly lighter than
with the standard waveform. Not tried on the V1 board.

The worker logs a 64-scan average at debug level under the `epaper_display`
tag. To see it, build with `CONFIG_LOG_MAXIMUM_LEVEL` at Debug, then call
`esp_log_level_set("epaper_display", ESP_LOG_DEBUG)`.

### Cleaning

Short drives build up ghosting, so pixel drive still runs a flashing full
refresh, counted in scans since the last full refresh:

| Option | Default | Effect |
| :- | :- | :- |
| `pixelDriveCleanScans` | 2400 (about 1 min of animation) | Flash at the first moment nothing is left to drive. |
| `pixelDriveHardCapScans` | 7200 (about 3 min) | Flash even while pixels are still being driven, so a non-stop animation is still cleaned. |

`0` turns either off. With `pixelDriveHardCapScans: 0`, a screen that never
stops changing is never cleaned.

### Memory

All in PSRAM; the scarce DMA-capable internal RAM is untouched.

- 5 KB frame snapshot for the refresh worker, allocated at boot, pixel drive on
  or off.
- About 35 KB of pulse counters and drive masks, allocated on the first
  enable and kept until reboot, so toggling never fragments the heap.

## Verification

Pixel drive has run on one panel for all rendering of a retained TSX app with
six screens: text, charts and a 1 kHz scope trace.
`test/pixel-drive.test.mjs` runs the production worker against a simulated
panel. It covers enable and disable during animation, switching to grayscale
mid-drive, power-down on entry, LUT changes, BUSY timeouts, failed LUT loads,
mask writes, analog power-ups and power-downs, rebuilds and exits, a panel
that keeps failing, and the cleaning cadence.
