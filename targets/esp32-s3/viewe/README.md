# VIEWE UEDX80480050E-WB-B

This 5-inch board uses the shared ESP32-S3 base. Its [definition](uedx80480050e-wb-b.json) supplies the wiring. Use a separate definition for each new model after checking its schematic and examples. The panel size alone does not establish a pinout.

## Hardware references

[VIEWE's BSP at f97ece9](https://github.com/VIEWESMART/UEDX80480050ESP32-5inch-Touch-Display/tree/f97ece951d035a859573727c264993b9fe28fef6) includes the schematic in `Schematic/5.0.png`, the net list in `image/GPIO.png` and the ESP-IDF examples under `examples/esp_idf`.

* The LVGL v9 demo initializes the RGB panel before touch. It uses RGB565 in PSRAM, a 19 MHz falling-edge pixel clock, 64-byte DMA bursts and 20-row bounce buffers. Gea uses two scan buffers. The Gea profile requests 24 MHz (about 55 Hz) and 20 rows per buffer, with IDF selecting each buffer and its pixel offset. Gea fills it through the ring mapping so a vertical scroll can move rows without copying the entire viewport. Gea's custom refill path estimates the current band from VSYNC and was restarting DMA on every frame on this panel. With BLE initialized, the default 32 KB startup stack left space for only two rows in Diagnostics. The board requests a 12 KB startup stack and keeps the separate 32 KB runtime stack in PSRAM. The GPIO2 backlight supports PWM.
* The stock GT911 uses SDA19, SCL20 and reset 38. Leave GPIO18 free with R28 fitted. R33 would need to replace R28 for INT. Poll at the vendor's 100 kHz bus rate. The native USB data pins serve touch.
* Use the UART connector for flashing and the 115200 baud console on GPIO43/44. The bridge may lack a USB serial number. Check `gea boards discover` and `gea boards show viewe-5` after moving the cable. A port-based alias identifies the USB location.
* The SPI card slot uses CS10, MOSI11, CLK12 and MISO13 as in `sd_card_spi/sdkconfig`. The FAT and exFAT mount point is `/sdcard`. Mount failure never requests formatting.
* BOOT and the single WS2812B share GPIO0. Use `Led.set(0, r, g, b)` with BOOT released. The shared-pin driver uses open drain and releases the line after each frame. RESET is wired to CHIP-EN. GPIO17 and, on stock hardware, GPIO18 are available for expansion.
* Both the IDF 5.5.3 vendor config and the Gea IDF 6.0.2 build use 16 MB flash, 8 MB octal PSRAM with XIP, a 240 MHz CPU, 32 KB instruction cache with 32-byte lines and 64-byte data cache lines. The vendor demo uses a 64 KB data cache. Gea defaults to 32 KB for networked apps on this board to free SRAM for Wi-Fi and uses 64 KB otherwise. Gea uses its own OTA partition table and runtime.

## Clock comparison

At a 24 MHz pixel clock, Diagnostics refreshed at about 55 Hz with both memory settings. In two six-swipe runs per setting, the panel counter recorded no additional missed frame completions during the swipes. With 80 MHz PSRAM and 80 MHz flash, it recorded eight misses before the first run and two between runs. With 120 MHz PSRAM and 40 MHz flash, the boot memory test passed and the first 6,227 refreshes had no misses. These counters measure panel scanout. Application frame rate and physical image stability require separate checks.

At 28 MHz with 120 MHz PSRAM and 40 MHz flash, six swipes measured 63.97 Hz. The counter showed three misses before the swipes and no additional misses during them. Neon Drift showed visible glitches during fast motion at 28 MHz. The WB-B profile uses 120 MHz octal PSRAM with 40 MHz QIO flash. The vendor demo uses 80 MHz DIO flash and 80 MHz PSRAM. The ST72611 specifies a 27 MHz maximum pixel clock (section 7.2.4).

The experimental combination pairs `psram.speed` of 120 with top-level `flashFreq` of 40 because the two devices share the MSPI clock. [Espressif documents the temperature sensitivity of 120 MHz octal PSRAM](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/kconfig.html#config-spiram-speed). Verify across the intended operating temperature range before deployment.

## Bring-up

From the examples project with the board registered as `viewe-5`, run `gea flash --board viewe-5 --app diagnostics --flash-baud 460800`. Check the panel ramps and LED cycle in Display, drag across the edges in Touch, and test BOOT before and after the LED test. Exercise SD with a card inserted, then run the Wi-Fi scan and BLE advertising tests. Use `gea devctl panel --board viewe-5` to compare VSYNC and frame-complete counts. Check physical scanout under load because a framebuffer screenshot cannot reveal DMA underruns.
