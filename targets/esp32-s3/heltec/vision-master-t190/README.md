# Heltec Vision Master T190 v1.2

Target `esp32-s3-heltec-vision-master-t190`, suggested alias `t190`. This profile is for
the button version with the 863–928 MHz HT-RA62. It has no touchscreen, wheel,
GPS, IMU, audio, haptic motor or SD slot. RESET is wired to EN. The orange
charge LED belongs to the charger and has no software control.

## Hardware

The connected ESP32-S3R8 revision 0.2 reports 8 MiB embedded octal PSRAM,
16 MiB quad flash and a 40 MHz crystal. The two LX7 cores run at 240 MHz.
There are 512 KiB of internal SRAM, 16 KiB of RTC SRAM and 384 KiB of ROM.
Two 7 MiB OTA slots share flash with NVS, OTA metadata, PHY data and SPIFFS.

| Function | Wiring and behavior |
| --- | --- |
| ST7789V3 LCD | SPI3 mode 0, SCLK 38, MOSI 48, CS 39, DC 47, reset 40. Native 170 × 320, X offset 35 in 240 × 320 GRAM. |
| Display power | GPIO7 low enables TFT, GPIO17 drives active-high PWM backlight via Display.setBrightness. Boot brightness is 50%. |
| Keys | BOOT on GPIO0 (Boot / Escape, also the system launcher), USER on GPIO21 (User / Enter). Both active low. |
| HT-RA62 | SPI2 SCLK 9, MISO 11, MOSI 10, NSS 8, reset 12, BUSY 13, DIO1 14. DIO3 supplies the 1.8 V TCXO, DIO2 switches RF. |
| QuickLink | Primary I²C SDA 2, SCL 1. GPIO5 high enables Vext. Use Power.setExternalPower(enabled). |
| Battery | GPIO46 enables the 390 kΩ / 100 kΩ divider. GPIO6 is ADC1 channel 5. The calibrated reading is averaged over 16 samples. |
| Expansion | GPIO3, 4, 15, 16 and UART TX 43 / RX 44. Check strapping restrictions before adding pull resistors. GPIO8–14 are shared with the fitted radio. |
| Connectivity | ESP32-S3 Wi-Fi and BLE enabled by app capabilities. USB-C uses native USB Serial/JTAG on GPIO19/20. |

The battery percentage is a voltage estimate for a single Li-ion cell. The
charger can drive VBAT while on USB with no cell connected. There is no
independent cell-presence or charge-status input. Do not treat the reading
as proof that a battery is installed.

## Display

The board boots in `landscape-primary` (320 × 170). Use
`Display.setOrientation('portrait-primary')` or either secondary orientation
to change it. No motion sensor is fitted for automatic rotation.

The T190 uses ST7789 hardware rotation and a 108,800-byte RGB565 framebuffer
in PSRAM by default. To render retained scenes directly into DMA strips, set
`framebuffer` to `"none"` under
`gea.targets.esp32.boards.esp32-s3-heltec-vision-master-t190.build.renderer`
in package.json. Banded mode keeps the displayed pixels on the panel and
replays screenshots in strips. It never switches to a framebuffer. Use the
default mode for direct Canvas, full-screen pixel storage or CSS blur.

The target enables an 80 MHz SPI overclock. This exceeds the
[ST7789V3 16 ns minimum write cycle](https://files.waveshare.com/wiki/common/ST7789V3_V0.1.pdf#page=38).
For rated operation set `CONFIG_GEA_T190_LCD_OVERCLOCK=n` in the app's
`gea.targets.esp32.sdkconfig` defaults file. The S3 SPI peripheral has an
80 MHz APB source and integer dividers. IDF selects 80 MHz when asked for
62.5 MHz, so the conservative setting uses 40 MHz.

## Radio

The build includes RadioLib and the SX1262 driver automatically when the app
uses `LoRa` or `LoRaWAN`. No app name or radio setting is required. Other apps
skip radio initialization and report `radio=disabled` in BOARDINFO.

With the driver included, boot runs a bounded receive-only channel activity check. Missing hardware
leaves LoRa unavailable and the rest of the board operational. Raw and secure
peers should share the same modulation settings. Each radio chooses
its own transmit power. Only transmit with
the correct antenna attached and on channels permitted at your location.

```ts
import { LoRa } from '@geastack/core'

await LoRa.open(868_500_000)
const stop = LoRa.onMessage(packet => {
  console.log(packet.data, packet.rssi, packet.snr)
})
await LoRa.send(new Uint8Array([42]))
// During teardown, call stop() and await LoRa.close().
```

Both modes also accept radio settings in an object. Leave out both
credentials for raw packets. Supply both `address` and `key` for secure
P2P. The numeric form above uses the same defaults as this object.

```ts
await LoRa.open({
  frequency: 868_500_000,
  spreadingFactor: 7,
  bandwidth: 125_000,
  codingRate: 5,
  transmitPower: 10,
  preambleLength: 8,
  syncWord: 0x12,
  crc: true,
})
```

| Setting | Accepted values on the high-band Vision Masters |
| --- | --- |
| frequency | 863000000–928000000 Hz, required |
| spreadingFactor | 5–12 |
| bandwidth | 7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000 or 500000 Hz |
| codingRate | 5–8 for 4/5 through 4/8 |
| transmitPower | −9 to 22 dBm, subject to local limits |
| preambleLength | 1–65535 symbols. SF5 and SF6 require at least 12 and default to 12 |
| syncWord | 0–255 |
| crc | Boolean. Disabling payload CRC leaves secure authentication enabled |

Numeric settings must be integers. Close before reopening. Omitted settings
return to defaults on every open. These settings do not configure LoRaWAN.
Check airtime and power limits for your region before transmitting.

Raw LoRa, secure LoRa and LoRaWAN share a nine-slot native FIFO. Each
submission copies its bytes into a slot. The worker starts the next request
as soon as the previous radio operation finishes, even on failure. LoRaWAN
still observes receive windows and airtime limits. Radio events wake the
app thread to settle promises in order, release slots and run microtasks
without requesting a frame. Rendering remains on its own schedule. If the
app event queue fills or the UI pauses, the next frame also checks for
pending results. A full radio queue rejects the newest request with
`Radio queue full`.

For the two-board test, start `lora-queue-receiver` on the T190, then
`lora-queue-sender` on the E290. The sender reuses a four-byte buffer for
three sends before awaiting them together. On the sender, `gea devctl
boardinfo --board e290` reports `burst_packets` and `burst_us` for the
last group of consecutive raw or secure transmissions. The worker timer
includes radio setup and receive rearming. The sender display measures
time through Promise completion, including app task scheduling. The receiver
measures the span from the first packet callback to the third.

Both examples request 1 FPS. Their top row shows the number of 10 ms
interval callbacks in a 505 ms window, the actual window length, and the
elapsed time for a 20 ms timeout followed by a Promise continuation and a
15 ms timeout. Expect around 50 ticks and 35 ms for the nested timeouts
when idle. The app task serializes callbacks with drawing, so a long draw
or synchronous handler can still delay a deadline.
Await open or join before sending if later work depends on its success.
Close the current mode before switching. Each call returns its own Promise.

```ts
await LoRa.open(868_500_000)
const first = LoRa.send(new Uint8Array([1]))
const second = LoRa.send(new Uint8Array([2]))
await Promise.all([first, second])
await LoRa.close()
```

Raw send accepts 1–255 bytes and
completes after local transmission. It cannot confirm delivery.
DIO1 wakes the worker for RX and TX completion. Received packets trigger
an app event with RSSI in dBm and SNR in dB. Raw RX has one buffered
packet slot, so bursts can drop packets if the app thread is busy. Each mode supports one handler. A new subscription
replaces the previous one. Unsubscribe when leaving the screen.

For native-only custom modulation, include `"RadioLib"` in
`gea.targets.esp32.componentRequires`. Native code may take exclusive ownership of the
SX1262 through `gea::platform::t190::radio()` in `t190.h`. Do not mix
native ownership with either TypeScript interface.

## Secure point-to-point LoRa

Use the same dedicated random 32-byte key on both devices, provisioned
out of band. Choose different addresses of 1–16 ASCII letters, digits,
underscores or hyphens. The two examples run on separate boards.

```ts
// Garden sensor
await LoRa.open({ frequency: 868_500_000, address: 'garden', key })
await LoRa.sendTo('dashboard', new Uint8Array([42]))
await LoRa.close()
```

```ts
// Dashboard
await LoRa.open({ frequency: 868_500_000, address: 'dashboard', key })
const stop = LoRa.onMessage(packet => {
  if (packet.from === 'garden' && packet.data.length === 1) {
    console.log(packet.data[0], packet.rssi, packet.snr)
  }
})
// Call stop() and await LoRa.close() during teardown.
```

Secure mode rejects plain send. Numeric open selects ordinary raw mode,
which rejects sendTo and reports an empty sender. Closing the radio removes the listener. An address routes messages. Everyone with the key can
decrypt them and claim any sender name. Use unique keys per pair. This
protocol does not provide key exchange, forward secrecy or delivery receipts.

The Geastack v1 frame uses AES-256-GCM. The 45-byte authenticated header
contains version 1, two zero-padded 16-byte source and destination names,
the 6-byte factory base MAC and a 6-byte big-endian sequence number.
The MAC and sequence form the 96-bit nonce. The encrypted payload is
1–194 bytes, followed by a 16-byte authentication tag. Observers can see
the addresses, hardware ID, sequence, packet size and timing. Raw packets,
wrong destinations, invalid tags and stale sequences are silently dropped.

The dedicated 56 KiB p2p_state partition occupies the gap before ota_0.
The worker commits a device-wide sequence before encrypting and persists
the highest authenticated sequence per key and sending MAC before delivery.
Out-of-order packets are discarded. Storage errors fail closed. Error
-20003 indicates secure setup, sealing or radio state failure.
After an RX restart failure, close and reopen the radio. Never clone or roll back
counter storage. **Provision a fresh key on both ends after an erase,
restore or loss of counter state.** An empty partition looks like first use.
Do not reuse the key for another protocol. Protect device flash separately.

Radio Check runs an offline two-endpoint test using disposable keys.
It covers wrong keys, changed header and ciphertext bytes, destination
filtering, tag failures, replay across reopen and both payload size limits.
It uses the board crypto and flash without starting a radio transmission.

## LoRaWAN

`LoRaWAN` uses RadioLib 8.0.0 for Class A OTAA. The high-band driver accepts EU868, US915, AU915, AS923, AS923_2, AS923_3, AS923_4, KR920 and IN865. Only US915 and AU915 accept a nonzero `subBand` (1–8). Use the plan assigned by your network. The local demo uses EU868. Close raw LoRa
before joining. Use 8-byte EUIs in printed order and a 16-byte AppKey.
For 1.1 include a 16-byte `nwkKey` in the options. Keep credentials
out of source control.

```ts
import { LoRaWAN } from '@geastack/core'

await LoRaWAN.join({ region: 'EU868', joinEui, devEui, appKey })
const stop = LoRaWAN.onMessage(packet => {
  console.log(packet.port, packet.data)
})
await LoRaWAN.send(1, new Uint8Array([42]))
// During teardown, call stop() and await LoRaWAN.close().
```

Join resolves after activation or session restoration. Send waits for the
Class A exchange, including the applicable receive windows. A rejection
can include a RadioLib error or -20001 for persistence failure. Use ports
1–223 and a payload that fits the current data rate. The third argument
to send requests a confirmed uplink. EU868 duty-cycle enforcement is enabled.

NVS namespace `gea_lorawan` stores RadioLib's nonces and serialized session
(including session keys) for one provisioned identity. Use encrypted NVS
for sensitive deployments. Calling join restores a valid session before
trying the air. A mismatched or corrupted record fails closed. Coordinate
any reprovisioning or NVS erase with the network server to avoid DevNonce
reuse. An interrupted uplink with no recoverable session requires a fresh
join. Radio Check verifies rejection of an all-zero DevEUI and sends
on closed radios, then counts frames during raw open, close and reopen.
It never starts an over-the-air exchange.

## Local checkout

From the Geastack workspace root with the CLI installed and alias registered,
select the local packages until the target and host API are published.

```sh
export GEA_TARGETS_ROOT="$PWD/targets"
export GEA_CORE_DIR="$PWD/core/packages/core" GEA_HOST_DIR="$PWD/core/packages/host"
export GEA_ENGINE_DIR="$PWD/core/packages/engine" GEA_PLUGIN_DIR="$PWD/core/packages/geatsc-plugin-gea"
export GEA_EXTRA_APP_DIRS="$GEA_TARGETS_ROOT/targets/esp32-s3/heltec/vision-master-t190/test/radio-check"
gea flash --project examples --board t190 --app radio-check
cli/bin/gea.mjs devctl boardinfo --project examples --board t190
gea flash --project examples --board t190 --app bouncing-balls-jsx
```

BOARDINFO reports the boot CAD result (-15 clear, -702 detected), live key
levels, orientation and sensed VBAT in mV. Radio Check listens on 868.5 MHz,
counts incoming packets, scans Wi-Fi, enables BLE and shows held buttons.
Neither image automatically transmits LoRa packets.

## Reference comparison

- [Heltec schematic, datasheet and pin map](https://wiki.heltec.org/docs/devices/open-source-hardware/esp32-series/vision-master/vison-master-t190/)
- [Heltec Arduino BSP](https://github.com/Heltec-Aaron-Lee/WiFi_Kit_series/tree/79b7781/variants/heltec_vision_master_t190) and [factory test](https://github.com/HelTecAutomation/Heltec_ESP32/tree/6ab5cf9/examples/Factory_Test/Vision_Master_T190_FactoryTest). Use the original test for v1.2. The v1.4.1 test includes different peripherals.
- Heltec's Arduino 3.3.8 profile defaults to 8 MiB flash and QSPI PSRAM.
  The actual JEDEC capacity and S3R8 eFuses override those defaults here.
  The Arduino IDF 5.5 S3 library configuration and Gea IDF 6.0.2 configuration
  agree on QIO flash at 80 MHz, 80 MHz PSRAM, 240 MHz CPU, 32 KiB instruction
  cache with 32-byte lines and 64 KiB data cache with 64-byte lines.
  Gea switches the rails on before initializing the buses, leaves backlight
  control to LEDC and initializes the external I²C bus on demand.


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
the panel to sleep and disables the external rail. With the radio initialized, shutdown
requires a radio sleep hook and fails if it is unavailable or refuses sleep.

Panel sleep turns off the backlight and puts the controller into sleep mode. Wake restores the selected brightness and redraws the framebuffer.
