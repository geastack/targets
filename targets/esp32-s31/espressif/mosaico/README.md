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

The CLI uses ESP-IDF v6.1.1 for all ESP32 targets. Run `gea setup --esp-idf`
to install or verify the shared SDK. ESP32-S31 support is in preview.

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

The upstream camera BSP targets ESP-IDF 6.2. For 6.1.1, `camera.cmake`
downloads the pinned archive, verifies its SHA-256 digest and builds the
camera components in the app's build directory. It adapts the DVP patch to
the 6.1 alignment macros and applies the SC101IOT clock delay patch to a
local copy of the sensor source. Configuration fails if either patch is
missing. Neither patch modifies the shared SDK.

`Camera.open()` starts continuous UYVY capture on a native worker. The SC101IOT
streams 1280 × 720 at 15 fps. The two stream buffers and DVP backup buffer
each use 1,843,200 bytes. The capture worker reuses one aligned RGB buffer
for preview conversion and uploads. Its S31 PPA client rotates
the upside-down UYVY sensor image 180°. Video at 1× and default brightness
uses PPA YUV420 output directly as input to the JPEG encoder. Preview, stills
and digitally adjusted video use RGB565. The module
has no hinge sensor, so folding the module does not change this rotation.

At 1× the 320 × 180 live preview contains the entire field of view. A separate
PPA client scales it to 480 × 270 on the square display with 105 pixels above
and below. While Gallery is visible, the worker drains DVP and skips preview conversion
until the UI requests the next frame.
The still and recording paths convert the original sensor buffer independently.
Only the optional network upload uses a 90° counter-clockwise portrait rotation
and a small JPEG at quality 70. `Camera.captureFrame()` takes the latest such
data URL without blocking. It returns an empty string if the slot is empty
or older than two seconds. A full slot suppresses further upload encoding
until consumed.
The preview log distinguishes received frames, rejected reads, distinct
frames copied to the UI, and redraws of the same frame. The camera supplies
about 15 distinct frames per second even when the UI repaints at 30 Hz.
Camera-enabled builds leave 32 KiB of internal DMA memory available when
choosing display strip sizes so the sensor and JPEG engine can initialize.
The reserve applies at allocation time and is shared with other drivers.

JPEG uploads remain limited to one every two seconds. Camera Studio uses
the entire sensor at 1× and a centered digital crop at 2× and 3×. Bright
and Dark change digital brightness while the sensor stays in auto exposure.
`Camera.capturePhoto()` returns a native-size image handle. Camera Studio
uses a single-frame JPEG sink for CAP (`/nand/photo-<timestamp>.jpg`, quality
92) and a Motion JPEG sink for REC (`/nand/clip-<timestamp>.mjpeg`, adaptive
JPEG quality, no audio). Both save 1280 × 720 on the SC101IOT. A separate
writer drains a 512 KiB queue into NAND. The encoder adjusts JPEG quality
based on frame size and queued bytes. The recording plane and queue are
released on stop so Gallery has room to decode a full 720p frame.
Each video frame carries an APP15 marker with the four bytes GEA1 followed by little-endian uint32
frame length (including the marker) and capture time in milliseconds since
start. Gallery shows four thumbnails per page in newest-first order.
Video badges show the duration estimated from frame timestamps or the
legacy frame count. Playback follows the recorded timestamps and accepts older
untimed preview clips at 15 fps. It retries the same frame up to twice on
a decode failure.

`Camera.close()` stops the worker, releases the module lease and capture
buffers, deletes the JPEG encoder and clears the pending image. Sensor reads
retain the SDK's 1000 ms timeout, including the first frames discarded during
stream startup, and encoding times out after 500 ms. The worker join waits at most 2000 ms;
if the SDK stalls during shutdown, it logs the failure and retains the live resources so that a
later close/open can safely retry.
After three consecutive capture timeouts, the capture worker calls the SDK's
stream restart with no borrowed frames to recover a stalled DVP queue.
