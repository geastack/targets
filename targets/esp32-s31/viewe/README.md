# VIEWE DesKnob

The SFG-VIEWE-DesKnob is an ESP32-S31 in a rotary knob with a round 2.1 inch 360×360 LCD. It uses the shared ESP32-S31 base. Its [definition](desknob.json) supplies the wiring.

| Part | Driver | Pins |
| --- | --- | --- |
| GC9B72 LCD, QSPI | `gc9b72` | CS17 CLK18 D0-D3 16/15/14/13 RST12 TE19, backlight 7 |
| CST826 touch | `cst826` | SDA10 SCL9 RST8 INT11 |
| Knob, one switch per direction | `controls.knob` | 2 clockwise, 3 counter-clockwise |
| Twelve WS2812s | `Led` on GPIO61 | 61, shared with BOOT |
| ES8311 codec, microphone, speaker | `es8311` | SDA40 SCL35, BCLK43 WS45 DOUT46 DIN44, amplifier 47 |
| microSD, 4-bit | `storage.microSD` | CLK24 CMD25 D0-D3 20-23 |
| Battery voltage | `adc_battery` | 51, through 15 kΩ over 10 kΩ |
| High-speed USB device port | `usb.device` | the socket's second side |

The schematic also has a DRV2605L vibration driver, which is not fitted. The charger's status pin is not wired, so charging is inferred from the battery voltage. The board has no motion sensor, clock chip or camera.

On USB power the battery level reads -1, unknown, until the knob has run on the battery alone once since it started. The clock is lost at every restart.

## USB

The USB-C socket keeps the data pairs of its two sides apart. One way up, the plug reaches the ESP32-S31's USB Serial/JTAG port, which carries the console and flashing. The other way up it reaches the high-speed device port, where `UsbDrive` shows the memory card to a computer as a drive. The two ports are independent. If the board has power but no serial port appears, turn the plug over at the knob. The slide switch cuts both USB and battery power to the chip. Flashing over that serial port needs no button: BOOT is on the dock board inside the case. It is only needed to recover firmware that no longer brings the port up; slide the switch off, hold BOOT and slide it on.

## Cores

Only core 1 of the ESP32-S31 has the vector unit. A task that runs one vector instruction on core 0 is moved to core 1 and stays there, without a message. The UI starts on core 0 and the first worker on core 1, so vector work belongs in the worker: if both use it, they share one core.

## Sound

Speaker and microphone share the ES8311 and take turns. An app that plays and records at the same time sets `"defines": ["GEA_AUDIO_FULL_DUPLEX=1"]` in its `package.json`; both then run at one sample rate.

## USB drive

`UsbDrive.start()` gives the memory card to the computer on the high-speed port, and `UsbDrive.stop()` takes it back. In between, files under `/sdcard` cannot be opened. Eject the drive on the computer before stopping. Known problem: a computer can read the card, but writing to it can hang the card VIEWE ships with the knob. The computer then reports a write error, and the card answers again only after the board has been switched off. Apps on the board read and write the same card without trouble.

## Radios

Wi-Fi, Bluetooth LE, Classic Bluetooth and IEEE 802.15.4 share one antenna. Each is built only into an app that uses it.

- `BluetoothSpeaker` makes the knob a loudspeaker for a phone, with the phone's titles, transport keys and volume. The [bluetooth-speaker example](https://github.com/geastack/examples/tree/main/apps/bluetooth-speaker) shows it. The chip runs one Bluetooth stack per firmware, so an app cannot use it together with the Bluetooth LE APIs.
- `EspNow` sends short messages straight to other ESP32 boards, without a router.
- `Ieee802154` sends and receives the frames that Thread and Zigbee are made of. The Thread and Zigbee protocols themselves are not included.

## LEDs

The twelve LEDs and BOOT share GPIO61. Release BOOT while an app writes them:

```ts
Led.attach(61, 12)
Led.setPixel(0, 32, 0, 0)
Led.show()
```

Their numbering runs against the clock. VIEWE advises limiting the brightness, because full white can pull the supply down.

## Sources

Pins and settings come from [VIEWE's DesKnob repository at 5fe04a1](https://github.com/VIEWESMART/VIEWE-DesKnob) and its `viewe_desknob` 0.1.2, `esp_lcd_gc9b72` 1.0.0 and `esp_lcd_touch_cst826` 1.0.0 components (Apache-2.0). The GC9B72 initialization list is VIEWE's, value for value.
