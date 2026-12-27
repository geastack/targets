# ESP32 Chip Bindings

This folder contains ESP-IDF bindings for standalone chips.

The chips themselves are not board-specific and not owned by ESP32. Generic
chip declarations and shared, target-independent logic live in the
`@geastack/chips` package (`packages/chips/<category>/<chip>` in the `core`
repository), a dependency of this package; this README writes that location as
`chips/<category>/<chip>`.

Files here are the ESP32 handoff for those chips:

- They may include ESP-IDF headers.
- They may use ESP32 services such as I2C, I2S, GPIO, tasks, or interrupts.
- They read board composition from the active board target's `board.h`.
- They implement framework platform surfaces such as display, power, touch,
  audio, and sensors by wiring the selected chip to ESP-IDF.

Another ESP32 board that uses the same chip should reuse these bindings and
provide a different board composition. A non-ESP target should keep the same
generic chip declarations from `@geastack/chips` and add its own target
binding under its target folder.

The long-term shape is:

```text
chips/audio/es8311/              (@geastack/chips)
  es8311.h / es8311.cpp          target-independent codec protocol or formats

targets/esp32/chip_bindings/audio/es8311.cpp
  ESP-IDF I2C/I2S/GPIO adapter using the generic ES8311 driver

targets/<other-platform>/chip_bindings/audio/es8311.cpp
  that platform's I2C/I2S/GPIO adapter using the same generic ES8311 driver
```

So a non-ESP board does not reuse the ESP-IDF binding. It reuses the generic
chip driver and supplies a platform binding for its bus/runtime APIs.

Any register maps, chip initialization sequences, sample conversion, packet
formatting, and chip-level state machines that are not inherently ESP-IDF
specific should be pulled down into `@geastack/chips`. Code in this folder should become
thin transport glue.

Concrete examples in the current tree:

- `displays/qspi_panel.h` is the shared interface `display.cpp` depends on.
  Each QSPI LCD binding (`co5300.cpp`, `sh8601.cpp`, …) implements `QspiPanel`
  and exports `displays::qspiPanel()` / `qspiPanelDriverName()`. Board targets
  pick the driver by linking one binding source file — no `#if` chains in
  `display.cpp`.
- `power/axp2101.cpp` adapts ESP-IDF I2C to `gea::chips::axp2101::RegisterBus`.
- `imu/qmi8658.cpp` adapts ESP-IDF I2C and FreeRTOS delay to
  `gea::chips::qmi8658::Driver`.
- `touch/ft3168.cpp` adapts ESP-IDF I2C, GPIO, interrupts, and task delivery to
  `gea::chips::ft3168::ControllerCore`.
- `touch/gt911.cpp` does the same for `gea::chips::gt911::ControllerCore`, and
  also answers the `Touchscreen` surface itself, so a composed board links it
  with no board-local glue. Its reset line may be a GPIO or a pin on the
  board's I/O expander; INT is driven low across reset to fix the I2C address.
- `touch/cst826.cpp` answers the `Touchscreen` surface itself: one task reads
  the single-touch report over I2C when INT falls.
- `displays/gc9b72.cpp` is a `QspiPanel` that also owns the LCD's PWM backlight.
  With the glass mounted upside down it turns the panel's memory around, and
  `display.cpp` uploads bottom row first (`GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP`).
- `power/adc_battery.cpp` has no chip behind it: it samples the battery through
  a divider on an ADC pin (`board::battery`).
- `displays/rgb_panel.cpp` is a whole `Display` for a bare parallel RGB (DPI)
  panel on the ESP32-S3 and the ESP32-P4: the chip's LCD peripheral scans a
  PSRAM framebuffer out and there is no controller to talk to, so it does not sit behind `qspi_panel.h`. Timings and
  pins come from `board::display` (an `RgbPanelDisplayConfig`); the backlight
  is a LEDC-driven GPIO or an expander pin.
- `expanders/io_expander.h` is the interface for a board's I/O expander --
  the slow control lines (backlight enable, touch and panel resets) a board
  ran out of GPIOs for. `expanders/ch422g.cpp` implements it over
  `gea::chips::ch422g::Driver`; `board::expander` names which expander pin
  carries which line, and bindings that need a line guard on
  `GEA_BOARD_HAS_EXPANDER`.

If a future non-ESP board uses one of those chips, it should implement the same
small bus/runtime interfaces in its own target folder and reuse the code in
`@geastack/chips`.
