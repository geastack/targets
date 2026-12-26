# Espressif ESP-Mosaico

Target ID: `esp32-s31-espressif-mosaico`. Select **Espressif ESP-Mosaico
(V1.2)** in `gea setup`; the suggested board alias is `mosaico`.

This target supports hardware **V1.2** (V1.1 shares the pin mapping). The board
is an ESP32-S31 (dual-core RISC-V at 320 MHz) with 16 MB in-package octal
PSRAM, 16 MB quad NOR flash, a 480x480 CO5300 QSPI AMOLED with CST9220 touch,
an ES8311 codec with NS4150B amplifier, a BMI270 IMU, two BMM150
magnetometers, a BQ27220 fuel gauge and 128 MB SPI NAND. V1.0 swaps the LCD
clock and reset lines and moves the onboard I2C bus, so it is not supported.

The board is composed on the shared ESP32-S31 base (`../../base`): `../mosaico.json`
names its chips and pins, and this folder is the definition's `extension`, the
code only this board has. `board.cmake` adds the VCC_3V3 rail and USB console
(`board_power.cpp`), the SPI NAND (`nand_mount.cpp`), the fuel gauge
(`battery.cpp`), the magnetometers, the camera (`camera.cpp`) and the peer
UART to the base's build; `sdkconfig.defaults` and `gea-dependencies.json` are
read after the base's.

Pins come from Espressif's board support package
([esp-mosaico-bsp](https://github.com/esp-mosaico/esp-mosaico-bsp)) and the
V1.2 user guide; see `../mosaico.json` and `include/board_extension.h`.

## Toolchain

The ESP32-S31 exists only in ESP-IDF master (6.2-dev, a preview target).
`targets.json` pins this target to `idfVersion: "6.2"`, so the CLI selects an
installed ESP-IDF 6.2 checkout for it, and keeps the newest stable install for
every other board. Install one next to your other IDF versions, for example
`~/esp32/esp-idf-v6.2-dev`, with `./install.sh esp32s31`.

## Flashing

From an application directory:

```sh
npx gea build --board mosaico
npx gea flash --board mosaico
```

The USB-C port is the S31's high-speed USB OTG controller, not a ROM console:
it has no DTR/RTS reset circuit, V1.2 ships with automatic download mode
disabled, and a software reset into the downloader leaves the ROM silent on
that port until a power cycle. So `gea flash` installs the app through the app
already running (`usbAppUpdate: "geadev-ota"`): the image goes over the USB
console into the next OTA slot and the board restarts into it. No buttons.

The ROM downloader is still needed for the first flash, or when no gea app is
running: **hold BOOT while powering the board on** (POWER until dark, hold
BOOT, press POWER, release BOOT), then `gea flash --board mosaico --manual-boot`.
`gea flash` falls back to that by itself when no app answers.

## Console

There is no ROM console on the USB-C port. The firmware brings up a TinyUSB
CDC-ACM interface and routes the console through it. Its USB serial number is
the chip MAC in the `AA:BB:CC:DD:EE:FF` form the S3 boards report, so register
the board by that serial and `--board mosaico` resolves the port the usual way.
UART0 keeps early boot output.

## Board bring-up

Everything on the panel side is behind VCC_3V3, a high-side switch enabled by
GPIO60 (active low). `board_power.cpp` soft-starts it through an LEDC
fade, as the BSP does, and releases the PWR_SW power-off request on GPIO57
before display init touches the panel.

The panel's TE line is wired on GPIO43, so apps that ask for vsync
(`Display.setVSync(true)`) render locked to the panel's ~60 Hz refresh.

The 128 MB SPI NAND provides file storage at `/nand`, using FAT with Dhara
wear levelling. `nand_mount.cpp` installs the storage provider; file
operations mount it as needed, and a blank chip is formatted on first mount.
Assets can be uploaded with `gea devctl push <file> /nand/...`.

`Magnetometer.open()` enables both BMM150 sensors on the existing onboard
I2C bus. Index 0 is the right sensor at 0x11; index 1 is the left at 0x12.
`Magnetometer.read(index)` returns compensated integer microtesla, validity,
axis saturation bits and a microsecond timestamp. Native `readAll()` samples
both back-to-back with a shared completion timestamp. Overflow sentinels are
preserved for the magnetic classifier; saturated values are not field strength.
The driver uses the pinned BSD-3-Clause `espressif/bmm150` 1.1.0 component and
never owns or removes the shared bus. Call it from a sensor task, not audio I/O.

The BQ27220 fuel gauge (0x55) reports charge and external power through
Espressif's `bq27220` driver, loaded with the BSP's profile for the board's cell
(`battery.cpp`).

## Camera module

The optional camera plugs into the **left expansion slot**. The official
`mosaico_module_camera` driver detects the included SC101IOT module and the
older OV3640 module. Gea downloads its pinned BSP dependencies only for apps
whose compiler analysis reaches the `Camera` binding. The BSP owns the separate
expansion I2C1 bus on GPIO0/1; Gea continues to own the onboard I2C0 bus, panel,
touch and audio. The Type-C USB-OTG console works while DVP capture is active.

`Camera.open()` starts continuous UYVY capture on a native worker. The SC101IOT
streams 640 × 480, its default mode in `sdkconfig.defaults`: the stream's two
buffers and the DVP driver's backup frame are each a whole frame, and three
1.8 MB frames at 1280 × 720 often do not fit in PSRAM beside a loaded app, so the
open failed. The preview takes every frame at the sensor's 15 fps. The worker
returns each borrowed camera buffer immediately after downsampling, and JPEG
encoding runs at most once every two seconds. `Camera.captureFrame()` consumes
the newest JPEG data URL without waiting; it returns an empty string when no
fresh image is ready. There is one pending image, so a disconnected consumer
cannot accumulate frames.

Images are rotated counter-clockwise by 90 degrees to correct the module's
mounting orientation, then fit inside **320 × 240 pixels** at JPEG quality 70.
The encoder uses whole 16-pixel blocks: the SC101IOT's 640 × 480 stream becomes
an upright **176 × 240** image, as does the OV3640's 1024 × 768 default. Encoded images are capped at 96 KiB before base64 encoding.
Local preview and still captures retain the sensor's original capture aspect
ratio at 160 pixels wide (160 × 120 on both), without
the upload's portrait rotation or JPEG block alignment. `Camera.orientation`
reports the configured 180° mounting; preview pixels are already corrected for it.
The two paths transform the raw sensor frame differently: the upload rotates it
90° counter-clockwise into portrait (`uyvyToRgb888Ccw90` in `camera.cpp`), while
the preview flips it 180° on both axes to undo the upside-down mounting.
The module has no hinge-angle sensor, so this value does not detect folding
between front-facing and rear-facing positions.
Preview uses nearest-neighbor pixel sampling, with no averaging filter. A visible native
`<camera fit="contain">` preview refreshes up to ten times per second;
JPEG uploads remain limited to one every two seconds. Video recording,
zoom and manual sensor tuning are not implemented by this backend.

`Camera.close()` stops the worker, releases the module lease and capture
buffers, deletes the JPEG encoder and clears the pending image. Sensor reads
retain the SDK's 1000 ms timeout, including the first frames discarded during
stream startup, and encoding times out after 500 ms. The worker join waits at most 2000 ms;
if the SDK stalls during shutdown, it logs the failure and retains the live resources so that a
later close/open can safely retry.
After three consecutive capture timeouts, the capture worker calls the SDK's
stream restart with no borrowed frames to recover a stalled DVP queue.

The pinned official camera component applies its ESP-IDF DVP and SC101IOT
stability patches during configuration. The target scopes Git discovery to
prevent an enclosing consumer repository from silently skipping the sensor patch.
Check configuration output for patch
warnings: a failed patch application means those workarounds are absent.
