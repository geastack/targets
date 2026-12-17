import { BLE, Buttons, Component, Display, LoRa, LoRaWAN, Store, WiFi, mount } from '@geastack/core'
import './styles.css'

class RadioState extends Store {
  radio = 'No radio'
  networks = 'Scanning'
  bluetooth = 'Off'
  keys = ''
  packets = 0
}

const state = new RadioState()
let frames = 0
async function startRadio() {
  try {
    await LoRaWAN.join({region: 'EU868', joinEui: new Uint8Array(8), devEui: new Uint8Array(8), appKey: new Uint8Array(16)})
    state.radio = 'Invalid EUI accepted'
    return
  } catch {
    state.radio = 'Opening'
  }
  // Closed radios must reject before touching the transmitter.
  const off = LoRaWAN.onMessage(packet => { state.keys = 'Unexpected port ' + packet.port })
  try {
    await LoRaWAN.send(1, new Uint8Array([42]))
    state.radio = 'Unexpected uplink'
    return
  } catch {
    off()
  }
  try {
    await LoRa.send(new Uint8Array([42]))
    state.radio = 'Unexpected TX'
    return
  } catch {
    state.radio = 'Opening RX'
  }
  try {
    await LoRa.sendTo('dashboard', new Uint8Array([42]))
    state.radio = 'Unexpected P2P TX'
    return
  } catch {
    state.radio = 'Opening secure RX'
  }
  const start = frames
  try {
    const testKey = new Uint8Array(32)
    testKey[0] = 123
    await LoRa.open({ frequency: 868500000, address: 'garden', key: testKey, spreadingFactor: 9, bandwidth: 250000, codingRate: 6, transmitPower: 0, preambleLength: 12, syncWord: 0x34, crc: false })
    await LoRa.close()
    await LoRa.open({ frequency: 868500000, spreadingFactor: 8, crc: false })
    await LoRa.close()
    await LoRa.open(868500000)
    state.radio = 'P2P + RX, frames ' + (frames - start)
    LoRa.onMessage(packet => { if (packet.data.length > 0) state.packets++ })
  } catch {
    state.radio = 'Open failed'
  }
  WiFi.setEnabled(true)
  WiFi.startScan()
  BLE.init('Gea Radio Check')
  BLE.setEnabled(true)
}
Display.setFrameRate(60)

class App extends Component {
  template() {
    return (
      <div class="screen">
        <span class="title">RADIO CHECK</span>
        <span>LoRa   {state.radio}</span>
        <span>Packets   {state.packets}</span>
        <span>Wi-Fi   {state.networks}</span>
        <span>BLE   {state.bluetooth}</span>
        <span class="keys">{state.keys}</span>
      </div>
    )
  }
}

mount(App)
startRadio()
requestAnimationFrame(function poll() {
  frames++
  if (!WiFi.scanning()) state.networks = WiFi.scanCount() + ' networks'
  state.bluetooth = BLE.enabled() ? 'Enabled' : 'Off'
  state.keys = (Buttons.pressed('Boot') ? 'BOOT ' : '') + (Buttons.pressed('User') ? 'USER' : '')
  requestAnimationFrame(poll)
})
