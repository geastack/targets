# Waveshare ESP32-S3-ePaper-1.69-ER2 with GeaStack

Build a six-color photo frame in TypeScript, upload pictures from a phone, and let the board play them from microSD. The ER2 creates its own Wi-Fi network. Once the photos are saved, the slideshow runs without a phone, router, or cloud service.

[Get started](#get-started) · [Hardware check](#run-the-hardware-check) · [Photo Frame](#turn-the-er2-into-a-photo-frame) · [Display driver](#how-the-display-works) · [Pin map](#hardware-reference) · [Troubleshooting](#troubleshooting)

| Board | GeaStack configuration |
| --- | --- |
| Target ID | `esp32-s3-epaper-1.69-er2` |
| Setup menu and suggested alias | **ESP32-S3 ePaper 1.69 ER2** · `er2` |
| Processor and memory | ESP32-S3 at 240 MHz, 32 MB QIO flash, 8 MB octal PSRAM |
| Display | 1.69-inch round e-paper, 400 × 400 pixels, six colors, no backlight or touch input |
| Connectivity | 2.4 GHz Wi-Fi, Bluetooth LE, native USB Serial/JTAG |
| Peripherals | microSD, microphone, speaker, accelerometer, gyroscope, real-time clock, battery and charging monitor |

GeaStack compiles the device's TypeScript and JSX to C++ and builds the firmware with ESP-IDF. The photo editor runs in the phone's browser. Both use Gea components and stores. The board-specific code stays in the target, so the same [Photo Frame source](https://github.com/geastack/examples/tree/main/apps/photo-frame) can also build for an AMOLED display.

> **Allow about 18 seconds for a picture to settle.** The panel keeps its last image when power is removed. An old picture can remain visible during a successful flash or reboot.

## Get started

### 1. Prepare the board

Use a USB-C **data** cable. Insert a writable FAT-formatted microSD card for Photo Frame. A compatible battery is useful for checking charge status. The hardware check can run on USB without a card, but it will report the missing storage.

Flashing replaces the installed firmware and writes the GeaStack partition table. Back up anything you need first. Waveshare publishes its [factory firmware](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/tree/main/firmware) and [restoration instructions](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2#readme).

### 2. Install Photo Frame

Use Node.js 22.12 or later and npm. Open a terminal at the root of the GeaStack Waveshare project (the directory containing `epaper-1.69-er2`). If you received a ZIP, extract it first.

```sh
npm i -g @geastack/cli
cd epaper-1.69-er2/photo-frame
npm install
```

This app includes its own lockfile. Run setup and flash from this directory.

<details>
<summary>Alternative installation from the public GeaStack Examples repository</summary>

The [generic app](https://github.com/geastack/examples/tree/main/apps/photo-frame) also runs on the ER2. Start in a new terminal with Git, Node.js and the GeaStack CLI installed. Run the package update because the [tested revision](https://github.com/geastack/examples/tree/7244530875acc8e2da4ac9969d07e01daddda6f4) pins packages that predate ER2 support.

```sh
git clone --depth 1 https://github.com/geastack/examples.git
cd examples
npm install
npm update @geastack/core @geastack/host @geastack/engine @geastack/targets \
  @geastack/compiler @geastack/geatsc-plugin-gea @geastack/cli \
  @geastack/elements @geastack/chips
```

Continue with setup and flashing from the Examples root.

</details>

### 3. Register the ER2

If you already registered the board, check the USB serial number with `gea boards show er2` and skip to [flashing Photo Frame](#turn-the-er2-into-a-photo-frame). For a new board, start the interactive wizard.

```sh
gea setup
```

Use the arrow keys to select an option and press Enter to confirm.

1. Choose **Known supported board**, then **ESP32-S3 ePaper 1.69 ER2**.
2. Accept **er2** as the board alias. If you choose another name, use it in the commands below.
3. Connect the board by USB and answer **Yes** when asked if it is connected. If several devices appear, select the ER2 by its USB serial number.
4. Leave **OTA host/IP** blank for USB flashing.
5. Check the target ID and USB serial number, then choose **Yes** to save.
6. If prompted to install ESP-IDF 6.0.2, choose **Yes** and wait for installation to finish.
7. The standalone project selects **photo-frame** automatically. In Examples, select **photo-frame** when prompted. Wait for configuration to finish. Setup leaves the firmware in place.

## Turn the ER2 into a photo frame

```sh
gea flash --board er2 --app photo-frame
```

1. **Join the frame.** Wait for the two QR codes. Scan **1. Wi-Fi** and accept the connection to `Frame-XXXX`. The network name and password also appear on the panel. Stay connected if the phone reports no internet.
2. **Open the album.** Scan **2. Photos** or open [http://192.168.4.1/](http://192.168.4.1/) in a regular browser. On macOS, the Wi-Fi Join window can block file selection. The app avoids captive redirects for this reason.
3. **Choose photos.** Tap **Add photos** and choose up to five. Tap a thumbnail to inspect the circular crop. Set each duration from 1 to 15 minutes. The default is three minutes.
4. **Save and play.** Wait for confirmation before disconnecting. Photos play in slot order and wrap back to the first. A one-minute interval means 60 seconds between refresh starts, including the time the panel spends changing. One saved photo stays on screen without periodic redraws.
5. **Return to setup.** Press KEY or use **Show QR** in the browser. Press KEY again to resume. After boot or a return to setup, a saved album resumes automatically after 90 seconds. An empty album stays on the QR screen.

The browser crops and resizes each original to 400 × 400, applies Floyd–Steinberg dithering against the six inks, and uploads a standard 4-bit indexed PNG. The original file and EXIF metadata stay on the client. The frame checks the dimensions, decodes the upload, writes it to microSD, and verifies the bytes before selecting the new copy.

| Location | Contents |
| --- | --- |
| `/sdcard/photo-frame/` | PNG files and two-byte `.idx` records containing the active copy and duration for each slot |
| `/storage/photo-frame.key` | Random bytes used to derive the frame's Wi-Fi password |

The access point stays available during playback. Anyone who joins it can view, replace, or delete photos. Deletion takes effect immediately. Uploads and duration changes take effect on **Save & play**. Keep the Wi-Fi QR code and password out of public screenshots.

For the browser build, storage format, and upgrade behavior, see the [Photo Frame guide](https://github.com/geastack/examples/blob/main/apps/photo-frame/README.md).

## Run the hardware check

[`er2-check`](https://github.com/geastack/examples/tree/main/apps/er2-check) exercises the board in about 30 seconds. It plays a short tone, records about a second of audio locally, checks the recording, and requests deletion. It also writes temporary storage probes, scans nearby Wi-Fi networks, and briefly advertises over BLE.

This optional diagnostic replaces Photo Frame. Use the public Examples installation in step 2 and run the command below from its root. To restore the slideshow, repeat the Photo Frame flash command above.

```sh
gea run --board er2 --app er2-check
```

This builds, flashes, and opens the USB monitor. Leave it open through the test. The first few checks finish while the panel is still refreshing.

| When | What to look for |
| --- | --- |
| About 2.5 seconds after startup | Clock, battery level, and charging state. Both `/storage` and `/sdcard` should report `readback=true` and `cleanup=true` when available. |
| About 3–4 seconds | Tilt the board gently. Check the three acceleration and gyroscope values. Listen for a 660 Hz tone lasting 250 ms. Look for `mic WAV bytes=`, a nonzero `peak`, and `cleanup=true`. |
| About 15 seconds | The scan reports a network count. The app turns Wi-Fi off and starts advertising as `ER2 check`. |
| About 18–21 seconds | The display settles on **ER2**, two black bands, and **400 x 400**. Look for `refresh complete`. |
| About 30 seconds | The app reports the BLE name and stops advertising. |
| After the first image settles | Briefly press and release BOOT, KEY, and PWR. Check the `down=` and `up=` entries. The first KEY press inverts the pattern once per boot. Allow another full refresh. |

The buttons use `onKeyDown` and `onKeyUp`. The app does not poll GPIOs. Stop the monitor with **Ctrl+C** before flashing another app.

## Write an app for this display

The [target definition](../../../../targets.json) selects the board. Application code reads the panel properties through `Display`.

```ts
import { Display } from '@geastack/core'

const panel = {
  width: Display.width,
  height: Display.height,
  cornerRadius: Display.cornerRadius,
  palette: Display.palette,
  refreshTime: Display.refreshTime,
}
```

| Property | ER2 value | How an app can use it |
| --- | --- | --- |
| `width` × `height` | 400 × 400 | Size the canvas or crop a photo before upload. |
| `cornerRadius` | 200 px | Clip the preview to a circle. System UI insets are available separately through `Display.safeAreaInsets`. |
| `palette` | `#000000`, `#ffffff`, `#ffff00`, `#ff0000`, `#0000ff`, `#00ff00` | Quantize artwork to the nominal inks. A continuous-color panel returns an empty array. |
| `refreshTime` | 18,000 ms | Show an estimated wait. Zero means no estimate is supplied. |

Photo Frame serves these values at `GET /album`. Its offline editor uses the same dimensions and corner radius for the preview. On a continuous-color screen, it sends a JPEG instead. On the device, the [Frame component](https://github.com/geastack/examples/blob/main/apps/photo-frame/src/components/Frame.tsx) displays the current file directly.

```tsx
{frame.source && <img src={frame.source} />}
```

A store changes `frame.source` when the next slide is due. There is no application-level pixel packing. For dashboards, labels, or schedules, collect related changes and present one complete page. Keep important text inside the circle and let background artwork extend to the edges.

## How the display works

The [panel driver](main/epaper.cpp) follows Waveshare's [ESP-IDF e-paper example](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/tree/d4b22e44d9eabe4c4291299a399ba8fdb9410d6b/examples/esp-idf/06_E-Paper_Test/components/epaper_port). It accepts a normal RGB565 framebuffer and runs the slow panel sequence on a background task.

1. **Check for changes.** Compare the incoming 320,000-byte RGB565 image with the previous image. An identical frame skips color conversion.
2. **Choose inks.** The [packer](main/include/ink.h) maps each pixel to the nearest nominal ink. Black, white, yellow, red, blue, and green use controller codes `0, 1, 2, 3, 5, 6`. The PNG palette index and the physical controller code are separate values.
3. **Split the columns.** The primary controller receives odd columns and the secondary receives even columns, counting from zero. Each receives 200 × 400 pixels at two pixels per byte, or 40,000 bytes. Active and pending frames each occupy 80,000 bytes in PSRAM.
4. **Refresh.** The worker reads panel temperature, VCOM, and factory calibration, configures both controllers, transfers the two halves, powers on the panel, and sends the display refresh command (DRF, `0x12`). BUSY goes low during the refresh.
5. **Power down.** After BUSY releases, the driver powers off the panel, puts both controllers to sleep, and disables the panel supply. The image remains visible. The ESP32 can continue running Wi-Fi and the app.

If several frames arrive while the panel is busy, the worker keeps the latest pending frame. It skips a second refresh if the packed inks are unchanged. After a successful refresh the worker waits two seconds before processing another update. A 60-second BUSY timeout or failed refresh stops the worker until restart.

### Why black and white still takes about 18 seconds

The current driver uses the same full-panel waveform for every image. Selecting only black and white changes the image data. It does not select a faster waveform. The [panel manual](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/blob/d4b22e44d9eabe4c4291299a399ba8fdb9410d6b/hardware/datasheet/1.69inch-e-Paper-E-Datasheet.pdf) gives a typical refresh time of 18 seconds at 25 °C. The reference header mentions partial refresh, but the reviewed example does not provide a working fast partial-refresh sequence for this panel. GeaStack currently supports full refresh only.

### Measurements on one ER2

| Test | Transfer and power-on | DRF to BUSY release |
| --- | ---: | ---: |
| Waveshare demo, color image | — | ~17 s |
| Waveshare demo, graphics | — | ~18 s |
| Waveshare demo, white clear | — | ~17 s |
| GeaStack hardware check, two black bands | 669 ms | 17,025 ms |
| GeaStack Photo Frame, setup codes | 669 ms | 17,236 ms |
| GeaStack Photo Frame, first photo | 669 ms | 17,244 ms |
| GeaStack Photo Frame, second photo | 668 ms | 17,244 ms |

The reference demo timings use USB timestamps with one-second resolution. GeaStack measures the two intervals in the driver. They exclude app startup, calibration, and shutdown. Timing varies with operating conditions.

The driver began the two photo refresh sequences 59.995 seconds apart. Both USB framebuffer captures matched all 160,000 expected pixels. Both setup QR codes decoded from the capture. These checks verify the source pixels and panel completion signal. They do not measure the optical color accuracy of the physical inks.

## Hardware reference

GPIO numbers below refer to the ESP32-S3. Audio directions are from the ESP32-S3's perspective. See [board.h](main/include/board.h), the [build configuration](main/CMakeLists.txt), and the [Waveshare schematic](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/blob/d4b22e44d9eabe4c4291299a399ba8fdb9410d6b/hardware/schematic/ESP32-S3-ePaper-1.69-ER2-Schematic.pdf).

| Function | Wiring and addresses |
| --- | --- |
| E-paper control | BUSY 6, RESET 7, D/C 8, CS0 9, CS1 10, MS 13 |
| E-paper data | Clock 11, bidirectional data 12 |
| Shared I²C | SDA 18, SCL 17 |
| AXP2101 power management | `0x34`, interrupt 38, ALDO1 for audio, ALDO2 for the panel |
| PCF85063 real-time clock | `0x51`, interrupt 14 |
| QMI8658 accelerometer and gyroscope | `0x6B`, interrupts 15 and 16 |
| ES8311 speaker output and ES7210 microphone input | `0x18` and `0x40` respectively. MCLK 39, DIN 40, DOUT 41, BCLK 42, WS 45, amplifier enable 46 |
| microSD | One-bit SDMMC, D0 2, CLK 3, CMD 4 |
| BOOT | GPIO 0, active low, event code `Boot`, key `Escape` |
| KEY | GPIO 1, active low, event code `User`, key `Enter` |
| PWR | AXP2101, event code `Power` |
| RESET | Hardware reset only |
| USB-C | ESP32-S3 native USB Serial/JTAG |

The [SDK defaults](sdkconfig.defaults) configure 80 MHz octal PSRAM. The [flash layout](partitions.csv) reserves two 8 MiB application slots and a LittleFS storage partition. The runtime task uses a 32 KiB stack in PSRAM. In the combined audio and radio test, this raised free DMA-capable memory before Wi-Fi startup from 19,208 to 54,016 bytes.

### What was tested

| Subsystem | Observed on hardware |
| --- | --- |
| Display and controls | Test pattern and tone confirmed in person. All three button presses and releases reached the app. |
| Motion and time | Acceleration and gyroscope samples received. The RTC retained host-set time across reset. |
| Power | Battery percentage and charging status reported. Battery life was not measured. |
| Audio | A 34,604-byte WAV contained a nonzero PCM peak. |
| Storage | Internal flash and microSD passed write, readback, and deletion. The renamed Photo Frame app resumed the saved album. |
| Wi-Fi | Two scans found 10 and 9 networks. A Mac joined the board's access point and uploaded three photos. All three files matched on readback. |
| Bluetooth LE | NimBLE reported that advertising started. A connected GATT session was not tested. |

Station-mode association and over-the-air updates remain unverified. The [bring-up report](../../../../docs/WAVESHARE-EPAPER-1.69-ER2.md) records the original vendor comparison and diagnostics.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| `Unknown setting platform defaults.renderer.framebuffer` | Run `gea --version`. Use the global CLI from step 2. The workspace CLI 0.1.149 rejected this setting during a dry run. |
| The board is missing from setup | Use a known data cable and a direct USB port. With USB connected, hold BOOT, press and release RESET, then release BOOT. Run `gea boards discover` again. |
| The port is busy | Close other serial monitors. Verify the USB serial with `gea boards show er2`. |
| The previous image is still visible | Wait through the full refresh. Run `gea monitor --board er2` and look for the temperature, refresh timing, and completion messages. |
| The log says `refresh failed, stopping panel worker` | Check power and the preceding BUSY or calibration messages. Reset the board to restart the worker. |
| The motion demo prints readings but shows no image | Waveshare's [Arduino QMI8658 sketch](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/tree/d4b22e44d9eabe4c4291299a399ba8fdb9410d6b/examples/arduino/examples/02_qmi8658_example) uses USB serial. Use `er2-check` for the display test. |
| Photo Frame reports `No microSD` | Check the card format and write access, reseat the card with the board powered down, then restart. |
| **Add photos** does nothing | Stay on the frame's Wi-Fi and open `http://192.168.4.1/` in Safari or Chrome outside the operating system's Wi-Fi window. |
| The album advances but the QR codes remain | Check `http://192.168.4.1/album` while connected. If `current` advances and `setup` is false, update the GeaStack packages and rebuild. Older builds could skip the image when the initial source was empty. |

To inspect the rendered image independently of the physical panel, close the monitor and run the following command. Treat a capture of the setup page as a Wi-Fi credential.

```sh
gea screenshot er2.png --board er2 --transport usb
```

## References

- [Waveshare product page](https://www.waveshare.com/ESP32-S3-ePaper-1.69-ER2.htm) and [board documentation](https://docs.waveshare.com/ESP32-S3-ePaper-1.69-ER2/)
- [Waveshare firmware, hardware files, and examples at the revision used for bring-up](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/tree/d4b22e44d9eabe4c4291299a399ba8fdb9410d6b)
- [GeaStack CLI](https://github.com/geastack/cli), [hardware check](https://github.com/geastack/examples/tree/main/apps/er2-check), and [Photo Frame](https://github.com/geastack/examples/tree/main/apps/photo-frame)
