# VIEWE UEP4S070H1024V600C-WBA

The [vendor BSP](https://github.com/VIEWESMART/7-1024X600-ESP32-P4-C6-TOUCH-DISPLAY/tree/0e94d84/examples/esp-idf/11_7inch_lvgl_demo_v9) selects the JD9165. Its command table is covered by [VIEWESMART's MIT license](LICENSE-VIEWESMART). The EK79007 example uses another panel.

The tested unit has P4 revision 1.3, 16 MB QIO flash at 40 MHz and 32 MB PSRAM. Use UART0 over the USB bridge. Its port can be reused by other boards, so check the connected model before flashing.

## Display

Enable the 1.8 V rail on GPIO4, wait 30 ms, then enable 3.3 V on GPIO5. LDO3 supplies the PHY at 2.5 V. Reset is GPIO22 and the 5 kHz PWM backlight is GPIO23. Two 600 Mbps lanes carry RGB565 with a 50 MHz DPI clock. Gea uses two scan buffers where the vendor LVGL example uses one. The GT911 polls over GPIO7/8 at 400 kHz without dedicated reset or interrupt pins.

## Clocks and stability

Gea runs this board's CPU at 320 MHz (`cpuFreq` in the board definition) and the PSRAM at 200 MHz. VIEWE's examples run the CPU at 360 MHz, and **the unmodified board is not stable at 360 MHz.** It hangs or resets in a different place each time, after minutes of interface use and sooner under memory load.

VIEWE's schematic (12 November 2025) fits a feedback divider on the core converter U2: R33 and R34 at 33 kΩ, with C23 at 100 pF. Espressif's [advisory AR2025-005, issue 1](https://documentation.espressif.com/AR2025-005_Bug_Advisory_Concerning_ESP32-P4_DC-DC_Design_and_Deep%E2%80%91Sleep_Wake%E2%80%91up_Stability.pdf) covers chip revision 1.3 and earlier: such a divider limits the core voltage, makes 360 MHz unstable, and should be removed. On the tested unit the chip's voltage loop sits at its maximum, with a gate-delay count near 144 against IDF's target of 157 to 164. Lowering the voltage further brings the crashes on within seconds. At 320 MHz the same loads ran without a failure, and interface work takes about 5% longer. Frequency scaling (`CONFIG_PM_ENABLE`) and light sleep are not available at 320 MHz.

The board has not been tested with the divider removed. R33, R34 and C23 have to come off together: with only one of the resistors gone, the converter's feedback is wrong. To try 360 MHz on a modified board, remove `cpuFreq` from the definition and set `cpu` to 360 in this board's `build-config.json` profile.

Turning on the chip's core LDO beside the converter does not help. It raises the average voltage but heats the chip, and the board failed sooner.

Cache autoload (hardware prefetch over PSRAM) stays off: with it on, this board read wrong data within seconds. The P4 base turns it on only for revision 3 silicon. The 400 MHz option in ESP-IDF does not apply to this revision either.

## Other connections

The BSP maps the C6 to SDIO1 on GPIO14–19 with reset on GPIO54. The SD slot uses GPIO43/44/39 in 1-bit mode. The NS4168 uses GPIO31–34 and the MSM261D uses GPIO26/27. BOOT is GPIO35. The WS2812 uses GPIO30. The camera connector needs a separately identified camera. The schematic labels UART1 RX/TX as GPIO11/12 while the RS485 example selects GPIO26/27, which conflict with the microphone. Verify the routing before using RS485.
