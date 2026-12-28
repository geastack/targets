# Waveshare ESP32-S3 ePaper 1.69 ER2

Target `esp32-s3-epaper-1.69-er2`, suggested alias `er2`. This is a separate board from the 200 × 200 monochrome 1.54.

## Wiring

| Hardware | Connection |
| --- | --- |
| Six-color 400 × 400 e-paper | BUSY 6, RESET 7, DC 8, CS0 9, CS1 10, SCLK 11, bidirectional data 12, MS 13 |
| I²C | SDA 18, SCL 17 |
| AXP2101 | 0x34, interrupt 38, ALDO1 audio, ALDO2 panel, PWR key via PMU |
| PCF85063 | 0x51, interrupt 14 |
| QMI8658 | 0x6b, interrupts 15 and 16 |
| ES8311 output and ES7210 input | MCLK 39, DIN 40, DOUT 41, BCLK 42, WS 45, amplifier enable 46 |
| microSD | SDMMC one-bit, D0 2, CLK 3, CMD 4 |
| Buttons | BOOT 0, KEY 1, PWR via AXP2101, RESET hardware only |
| USB-C | ESP32-S3 native USB Serial/JTAG |

The board has Wi-Fi and BLE, no touch controller and no backlight. The panel retains its last image without power. The renderer converts RGB565 to black, white, yellow, red, blue and green. Odd columns go to the primary controller. A background task coalesces updates, skips identical frames, reads temperature and factory calibration before driving the panel, then powers it down. A BUSY timeout stops further transfers until restart.

## Sources and configuration

The [vendor repository](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/tree/d4b22e44d9eabe4c4291299a399ba8fdb9410d6b) includes the schematic in `hardware/schematic`, the panel protocol in `examples/esp-idf/06_E-Paper_Test/components/epaper_port` and Arduino settings in `.github/product.json`.

Use 32 MB QIO flash at 80 MHz and 8 MB octal PSRAM at 80 MHz. The saved IDF panel example selects 4 MB, 160 MHz CPU and 16/32 KB instruction/data caches. Geastack uses the board's 32 MB layout, 240 MHz CPU and 32/64 KB caches. Both use a 32-byte instruction cache line. Geastack uses 64-byte data lines. The panel example's saved configuration originated on IDF 5.5.1. The vendor CI and Geastack use IDF 6.0.2.

## Hardware check

From the examples project, use `gea boards discover` and verify the serial with `gea boards show er2`. Close any open monitor before running `gea run --board er2 --app er2-check`.

Use a FAT-formatted microSD and compatible battery to exercise removable storage and battery reporting. Expect a black-and-white ER2 card with two bands. Once it settles, press KEY to invert it once. The log measures the refresh command to BUSY release. The vendor specifies a typical 18 seconds at 25 °C and supplies no fast monochrome waveform. The app tests storage, reports motion, samples the microphone for about a second while playing a short tone, scans Wi-Fi and advertises over BLE for 15 seconds. The check writes a WAV locally, measures the peak and requests deletion. Check the serial cleanup result. Press BOOT, KEY and PWR briefly to check button events. Avoid long presses, which can enter the launcher or turn off the board.

The [vendor Arduino motion sketch](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/tree/main/examples/arduino/examples/02_qmi8658_example) waits for USB serial. Open `gea monitor --board er2` to see its self-tests and readings. It never writes to the panel.

## Measurements on the ER2

Waveshare's Arduino 3.2.0 QMI8658 demo passed both self-tests. The stock display demo took 17 seconds for its color image, 18 seconds for graphics and 17 seconds for its final plain white clear, measured from DRF to BUSY release with one-second USB timestamps. The first clear began before the monitor connected.

Geastack's black-and-white card took 669 ms for transfer and power-on, followed by 17,025 ms from DRF to BUSY release. The inverse frame used the same refresh path. The panel read 31 °C during inversion. The [board documentation](https://docs.waveshare.com/ESP32-S3-ePaper-1.69-ER2) lists 17 seconds. The matching [panel manual](https://github.com/waveshareteam/ESP32-S3-ePaper-1.69-ER2/blob/main/hardware/datasheet/1.69inch-e-Paper-E-Datasheet.pdf) gives 18 seconds typical at 25 °C. Its mechanical drawing labels the two drivers “503*2”. It lists OTP waveform storage and gives no programmable waveform protocol or fast two-color mode. The IDF header defines Partial_refresh, but neither the firmware nor its command sequence selects it.

I²C scan returned ES8311 at 0x18, AXP2101 at 0x34, ES7210 at 0x40, PCF85063 at 0x51 and QMI8658 at 0x6B. Geastack received motion samples, battery percentage and charging status, all three button presses and releases, and a 34,604-byte WAV with a nonzero PCM peak. Internal storage and SD passed write, readback and deletion. The test image and tone were confirmed on the physical board.

The initial combined audio/radio build failed Wi-Fi initialization with ESP_ERR_NO_MEM. Moving the runtime stack to PSRAM raised free DMA-capable memory before Wi-Fi startup from 19,208 to 54,016 bytes. Two scans found 10 and 9 networks. The scan-only check disables Wi-Fi at 15 seconds and the station worker logged a connection timeout. Association and OTA have not been verified. NimBLE reported advertising started. The RTC retained host-set wall time across reset. Two further black-and-white refreshes measured 17,210 and 17,209 ms, plus 659 ms for upload and power-on. Skipping palette conversion on unchanged frames reduced the average trailing flush from roughly 99 to 9 ms without changing the physical refresh cycle.
