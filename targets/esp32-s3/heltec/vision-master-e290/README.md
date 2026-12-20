# Heltec Vision Master E290 v0.3.2

Target `esp32-s3-heltec-vision-master-e290`, alias `e290`. This is the
three-button, black-and-white model with the optional 863–928 MHz module.
The later roller/GNSS board has different wiring.

| Part | Geastack support |
| --- | --- |
| ESP32-S3R8 | Dual core at 240 MHz, 8 MiB octal PSRAM at 80 MHz, 16 MiB QIO flash at 80 MHz, two 7 MiB OTA slots, SPIFFS, native USB Serial/JTAG, Wi-Fi and BLE |
| E-paper | DEPG0290 family, 296 × 128, monochrome. SPI3 mode 0 at 6 MHz. MOSI 1, CLK 2, CS 3, DC 4, RST 5, active-high BUSY 6 |
| Keys | BOOT GPIO0 (Escape / launcher) and USER GPIO21 (Enter), active low. RESET drives EN directly |
| LEDs | Active-high indicator on GPIO45 via Gpio. Orange charging indicator is hardware-controlled |
| Power | GPIO18 enables Vext shared by the panel and QuickLink. GPIO46 enables the battery divider. GPIO7 is ADC1 channel 6 |
| Expansion | Two QuickLink sockets share I²C SDA 39 and SCL 38. UART TX 43 and RX 44. USB D− 19 and D+ 20 |
| HT-RA62 | SX1262 on SPI2 at SCK 9, MOSI 10, MISO 11, NSS 8, reset 12, BUSY 13, DIO1 14. DIO3 powers the 1.8 V TCXO. DIO2 switches RF |

No touch digitizer, backlight, wheel, GNSS, environmental sensor, motion
sensor, SD slot, speaker, microphone or haptics are fitted. Battery level
is an estimate. With USB and no cell, the charger can drive the ADC input.
Use the indicator LED through `new Gpio(45, { mode: 'output' })`.

The display boots landscape-primary. Display.setOrientation supports all
four rotations. The panel worker packs columns in Heltec's ANGLE_0 order,
coalesces updates, skips unchanged frames and caps the BUSY wait. The FPC-7519revb
panel uses its built-in differential waveform after a full startup refresh.
Partial writes use the byte-aligned bounding rectangle of all
changed pixels. Landscape columns map to descending controller Y addresses. During a burst the driver loads the temperature-selected factory waveform
once and keeps the analog supply and clock active between frames. It requests
power-down after 40 ms without another pending frame, on an unchanged
frame, or before a full refresh. BUSY still gates every display update.
A change affecting at least a third of the pixels, or the next change after
twenty partial updates, triggers a full refresh. A partial SPI or BUSY failure
disables fast mode until reboot and schedules a full redraw.
For the [other v0.3.2 panel](https://github.com/meshtastic/firmware/issues/12109)
marked 15-22243, prefix the flash command with `GEA_E290_FULL_ONLY=1`.
The driver cannot identify the flex cable over write-only SPI.
BOARDINFO reports cumulative partial updates, last full and partial worker
times in ms (including reset when needed), the pixel change count and bytes per plane. USB screenshots capture the submitted image,
which may be ahead of the glass. Use `gea devctl boardinfo --board e290`
to inspect panel refresh and error counters, battery, buttons and radio.

### Optional FPC-7519revb animation mode

Set `GEA_E290_FAST_LUT=1` when flashing to enable an experimental
volatile differential waveform for windows up to 512 bytes per plane.
Leave it unset to build with factory waveforms only. Full-only takes
precedence. This is for short animations at room temperature. It can leave
ghosting or lose contrast. Continuous use and panel lifetime are untested.

The driver writes 153 bytes to the [controller waveform register](https://cdn-learn.adafruit.com/assets/assets/000/097/631/original/SSD1680_Datasheet.pdf)
(0x32). It does not program OTP or override voltage registers. During icon
updates the idle cutoff is 230 ms. Larger updates reload the factory
waveform. The cleanup budget is 60 units, one per small update and three
per factory partial. The next changed frame triggers a full refresh once
the budget is exhausted. BOARDINFO reports the most recent icon burst.
Calculate its completion rate as `1000 * (frames - 1) / span_ms` for two
or more frames. This measures controller completion, not optical contrast.

The two Vision Masters use the same [LoRa, secure P2P and LoRaWAN APIs](../vision-master-t190/README.md#radio).
Using `LoRa` or `LoRaWAN` automatically includes RadioLib and the shared driver,
which starts with receive-only CAD. Apps using neither API skip the radio probe
and report `radio=disabled` in BOARDINFO. Attach a matching antenna
before transmitting. For the garden example, see the examples workspace
under `apps/lora-garden-sensor`.

## Reference comparison

- [Heltec resources](https://resource.heltec.cn/download/HT-VME290/) include the v0.3.1 schematic, pin map and panel datasheet. No separate v0.3.2 schematic was listed.
- [Arduino variant](https://github.com/Heltec-Aaron-Lee/WiFi_Kit_series/tree/79b7781/variants/heltec_vision_master_e290) and [factory test](https://github.com/HelTecAutomation/Heltec_ESP32/tree/6ab5cf9/examples/Factory_Test/Vision_Master_E290_FactoryTest).
- The Arduino board menu defaults to 8 MB and quad PSRAM. The schematic
  specifies W25Q128 and S3R8. The connected unit reports 8 MiB embedded
  PSRAM. The BSP's IDF 5.5 SDK and the IDF 6.0.2 build agree on CPU speed,
  flash and PSRAM clocks, 32 KiB instruction cache with 32-byte lines and
  64 KiB data cache with 64-byte lines. This target selects octal PSRAM.
- Vext and the ADC switch come up before the display. Geastack probes the
  radio independently of the display task. The factory sketch uses a
  battery multiplier of 4.01. Geastack uses the schematic's 390 kΩ / 100 kΩ
  divider and a calibrated, averaged ADC reading.

For a link check, run `gea devctl boardinfo --board t190` once to start a
35-second RSSI sample window, then repeat after the next sensor update.
The worker refreshes radio registers asynchronously. The first snapshot
can contain zeros. `peak` is sampled channel power and `rx_dbm` is the
last packet's RSSI. `rx_irq` preserves flags before RadioLib clears them.
`crc_errors` and `header_errors` distinguish errors that RadioLib reports
with the same status. Compare `rx`, `accepted` and `delivered` to distinguish
a received frame, inbox admission and application retrieval. The sender's
`tx` counter only records local transmission completion.


## QuickLink and power

```ts
import I2C from 'embedded:io/i2c'
import { Display, Power } from '@geastack/core'

// Example for an attached BME280 at 0x76.
const sensor = new I2C(0x76)
try {
  const id = sensor.readRegister(0xd0)
  const samples = sensor.readRegisters(0xf7, 8)
} finally {
  sensor.close()
}

Display.sleep()
Display.wake()
if (Power.wakeReason() === 'cold') Power.deepSleep({ seconds: 60, wakePin: 21 })
```

The ECMA-419 subset also exports `I2C` from `@geastack/core`.
Use `readRegister` for one byte, `readRegisters` for a Uint8Array and
`writeRegister(register, value)` for a one-byte write. These helpers use
8-bit register addresses. For custom protocols use `writeRead` directly.
`new I2C(0x76)` is shorthand for `new I2C({ address: 0x76 })`.
Omit both pins to use QuickLink at 100 kHz, or pass `data`, `clock` and `hz`.
Writes and in-place reads accept `ArrayBuffer`, `SharedArrayBuffer`,
`Uint8Array`, `Int8Array` and `DataView`. Views transfer only the selected
bytes. A numeric read length returns an `ArrayBuffer`.

Set `port` to select an ESP32 I²C controller. A shared bus must already use
that controller. The device exposes the original `target` and accepts only
`'buffer'` for its writable `format`. Zero-length reads and writes send
the address with the corresponding direction bit.

`writeRead(tx, rx)` uses a repeated START. Pass `true` as the third argument
for a STOP between phases. Both forms end with STOP. Synchronous
`writeRead(tx, view)` returns the supplied view per ECMA-419 Annex A.9.
The Promise overload still resolves to the read count. To keep the bus across
separate calls, pass `false` as the second argument to `write` or `read`.
The next transfer on the same handle starts with a repeated START. This
works for both synchronous and asynchronous devices.

```ts
const device = new I2C.Async(0x76)
try {
  await device.write(new Uint8Array([0xd0]), false)
  const id = await device.read(1)
} finally {
  device.close()
}
```

A held bus rejects other Geastack I²C devices on that bus. Finish the chain
promptly. A final STOP (the default), a transfer error or closing the device
releases it. After 250 ms idle the driver aborts the chain and the next
transfer on that handle reports an error. The example sensor is external.

On ESP32, use `new I2C.Async(0x76)` in place of the synchronous constructor
to queue transfers on a native worker. The application thread receives
completions in submission order. A callback is optional for `read`, `write`
and `writeRead`. Without it these methods return Promises. Register helpers
always return Promises.

Ordinary callbacks receive the device as `this`. On failure the only argument
is the error. On success the arguments are `(null, result, count)`.
For `read`, the result is the allocated buffer or the number read into a
supplied view (§10.6), and count is the number read. For `write` the result
is the original transmit buffer. For `writeRead` it is the receive buffer.
Both write operations report the number transmitted as count (Annex A).
`close(callback)` invokes the callback asynchronously with `null` after
accepted transfers complete.

```ts
const sensor = new I2C.Async(0x76)
try {
  const id = await sensor.readRegister(0xd0)
  sensor.writeRead(new Uint8Array([0xf3]), 1, (error, data) => {
    if (!error && data) console.log(new Uint8Array(data)[0])
  })
} finally {
  sensor.close()
}
```

The shared queue accepts eight outstanding operations. Overflow reports an
error. Transmit bytes are copied at submission. Keep receive buffers attached
until completion. Close rejects new requests and lets accepted work finish.
Wait for completion before cutting power or entering deep sleep.

Deep sleep restarts the app. A timer or a wake-capable pin is required.
The default wake level is low (USER on GPIO21). Release the button before
sleep. With both sources, either can wake the board. USB disconnects during
sleep. Close any active LoRa or LoRaWAN session first. Shutdown puts
the panel to sleep and disables the external rail. With a radio present, shutdown
requires a radio sleep hook and fails if it is unavailable or refuses sleep.

The panel shares Vext with QuickLink. `Power.setExternalPower(false)` sleeps the panel first. `Display.wake()` restores Vext and performs a full refresh.
