// Ieee802154: the chip's own 802.15.4 radio, frame by frame. The radio adds and
// checks the checksum, waits for a free channel, and acknowledges frames sent to
// this address by itself.
#include "platform/ieee802154.h"

#include <atomic>
#include <cstdint>
#include <cstring>
#include <exception>

#include "esp_attr.h"
#include "esp_ieee802154.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "platform/internal_stack.h"
#include "sdkconfig.h"
#if CONFIG_ESP_WIFI_ENABLED && CONFIG_ESP_COEX_SW_COEXIST_ENABLE
#include "esp_coexist.h"
#endif

namespace {
using namespace gea::platform::ieee802154;
constexpr char kTag[] = "ieee802154";
constexpr unsigned kQueue = 32;
constexpr int kChecksum = 2;
constexpr int kMicrosecondsPerSymbol = 16;

// Filled in the radio's interrupt, emptied by the app: internal RAM.
Frame queue[kQueue];
std::atomic<unsigned> filled{0}, taken{0}, received{0}, dropped{0};
std::atomic<int> sent{static_cast<int>(Sent::None)};
std::atomic<int> energy{kNoReading};
std::atomic<bool> measuring{false};
// Wi-Fi and Bluetooth share the antenna and can take it away in the middle of an
// operation, which the radio does not always report. Neither outlives its time.
std::int64_t sendEnds = 0, measurementEnds = 0;
int measurementMs = 0;
constexpr std::int64_t kSendUs = 100'000, kMeasurementGraceUs = 10'000;
// The radio reads the frame while it goes out: length byte, frame, checksum room.
DMA_ATTR std::uint8_t outgoing[1 + kMaximumFrame + kChecksum];
bool opened = false;

void IRAM_ATTR onReceived(std::uint8_t *data, esp_ieee802154_frame_info_t *info)
{
	const int size = data[0] - kChecksum;
	const unsigned w = filled.load(std::memory_order_relaxed);
	if (size > 0 && size <= static_cast<int>(kMaximumFrame)) {
		if (w - taken.load(std::memory_order_acquire) < kQueue) {
			Frame &frame = queue[w % kQueue];
			std::memcpy(frame.bytes.data(), data + 1, size);
			frame.size = size;
			frame.rssi = info->rssi;
			frame.lqi = info->lqi;
			frame.channel = info->channel;
			filled.store(w + 1, std::memory_order_release);
			received.fetch_add(1, std::memory_order_relaxed);
		} else {
			dropped.fetch_add(1, std::memory_order_relaxed);
		}
	}
	esp_ieee802154_receive_handle_done(data);
}

void IRAM_ATTR onSent(const std::uint8_t *, const std::uint8_t *ack, esp_ieee802154_frame_info_t *)
{
	if (ack) esp_ieee802154_receive_handle_done(ack);
	sent.store(static_cast<int>(ack ? Sent::Acknowledged : Sent::Done), std::memory_order_release);
}

void IRAM_ATTR onFailed(const std::uint8_t *, esp_ieee802154_tx_error_t error)
{
	const Sent result = error == ESP_IEEE802154_TX_ERR_CCA_BUSY || error == ESP_IEEE802154_TX_ERR_COEXIST ? Sent::ChannelBusy
		: error == ESP_IEEE802154_TX_ERR_NO_ACK || error == ESP_IEEE802154_TX_ERR_INVALID_ACK ? Sent::NoAcknowledgement
		: Sent::Failed;
	sent.store(static_cast<int>(result), std::memory_order_release);
}

void IRAM_ATTR onMeasured(std::int8_t power)
{
	energy.store(power, std::memory_order_relaxed);
	measuring.store(false, std::memory_order_release);
}

Sent sendResult()
{
	int pending = static_cast<int>(Sent::Pending);
	if (esp_timer_get_time() > sendEnds) sent.compare_exchange_strong(pending, static_cast<int>(Sent::Failed));
	return static_cast<Sent>(sent.load(std::memory_order_acquire));
}

bool startMeasurement()
{
	measurementEnds = esp_timer_get_time() + measurementMs * 1000 + kMeasurementGraceUs;
	return esp_ieee802154_energy_detect(measurementMs * 1000 / kMicrosecondsPerSymbol) == ESP_OK;
}

bool busy() { return measuring.load(std::memory_order_acquire) || sendResult() == Sent::Pending; }

bool bringUp(const Options &options)
{
	esp_ieee802154_event_cb_list_t callbacks = {};
	callbacks.rx_done_cb = onReceived;
	callbacks.tx_done_cb = onSent;
	callbacks.tx_failed_cb = onFailed;
	callbacks.ed_done_cb = onMeasured;
	esp_err_t err = esp_ieee802154_event_callback_list_register(callbacks);
	if (err == ESP_OK) err = esp_ieee802154_enable();
	if (err != ESP_OK) {
		ESP_LOGE(kTag, "radio not started: %s", esp_err_to_name(err));
		esp_ieee802154_event_callback_list_unregister();
		return false;
	}
#if CONFIG_ESP_WIFI_ENABLED && CONFIG_ESP_COEX_SW_COEXIST_ENABLE
	esp_coex_wifi_i154_enable();
#endif
	// The radio takes its address in the order it goes on the air, last byte first.
	std::uint8_t mac[8] = {}, address[8];
	esp_read_mac(mac, ESP_MAC_IEEE802154);
	for (int i = 0; i < 8; ++i) address[i] = mac[7 - i];
	const bool ready = esp_ieee802154_set_channel(options.channel) == ESP_OK &&
		esp_ieee802154_set_txpower(options.transmitPower) == ESP_OK &&
		esp_ieee802154_set_panid(options.panId) == ESP_OK &&
		esp_ieee802154_set_short_address(options.shortAddress) == ESP_OK &&
		esp_ieee802154_set_extended_address(address) == ESP_OK &&
		esp_ieee802154_set_coordinator(false) == ESP_OK &&
		esp_ieee802154_set_promiscuous(options.promiscuous) == ESP_OK &&
		esp_ieee802154_set_rx_when_idle(true) == ESP_OK &&
		esp_ieee802154_receive() == ESP_OK;
	if (!ready) {
		ESP_LOGE(kTag, "radio refused its settings");
		esp_ieee802154_disable();
		esp_ieee802154_event_callback_list_unregister();
	}
	return ready;
}

bool validChannel(int channel) { return channel >= 11 && channel <= 26; }
}  // namespace

extern "C" void gea_ieee802154_close()
{
	if (!opened) return;
	opened = false;
	esp_ieee802154_disable();
	esp_ieee802154_event_callback_list_unregister();
}

extern "C" bool gea_ieee802154_open(const Options *options)
{
	if (!validChannel(options->channel) || options->panId < 0 || options->panId > 0xffff || options->shortAddress < 0 ||
		options->shortAddress > 0xffff || options->transmitPower < -24 || options->transmitPower > 20)
		return false;
	gea_ieee802154_close();
	taken.store(filled.load());
	received = dropped = 0;
	sent = static_cast<int>(Sent::None);
	energy = kNoReading;
	measuring = false;
	// The radio's calibration comes from flash, out of reach of a PSRAM stack.
	try {
		gea::platform::onInternalStack([&] { opened = bringUp(*options); });
	} catch (const std::exception &error) {
		ESP_LOGE(kTag, "%s", error.what());
	}
	return opened;
}

extern "C" bool gea_ieee802154_is_open() { return opened; }

extern "C" bool gea_ieee802154_set_channel(int channel)
{
	if (!opened || !validChannel(channel) || busy()) return false;
	return esp_ieee802154_set_channel(channel) == ESP_OK && esp_ieee802154_receive() == ESP_OK;
}

extern "C" void gea_ieee802154_extended_address(std::uint8_t *address) { esp_ieee802154_get_extended_address(address); }

extern "C" int gea_ieee802154_send(const std::uint8_t *bytes, std::size_t size)
{
	if (!opened || !bytes || !size || size > kMaximumFrame) return -1;
	if (busy()) return 0;
	outgoing[0] = size + kChecksum;
	std::memcpy(outgoing + 1, bytes, size);
	sendEnds = esp_timer_get_time() + kSendUs;
	sent.store(static_cast<int>(Sent::Pending), std::memory_order_release);
	if (esp_ieee802154_transmit(outgoing, true) != ESP_OK) {
		sent.store(static_cast<int>(Sent::Failed), std::memory_order_release);
		return -1;
	}
	return size;
}

extern "C" int gea_ieee802154_sent() { return static_cast<int>(sendResult()); }

extern "C" bool gea_ieee802154_receive(Frame *frame)
{
	const unsigned r = taken.load(std::memory_order_relaxed);
	if (r == filled.load(std::memory_order_acquire)) return false;
	*frame = queue[r % kQueue];
	taken.store(r + 1, std::memory_order_release);
	return true;
}

extern "C" bool gea_ieee802154_measure(int milliseconds)
{
	if (!opened || milliseconds < 1 || milliseconds > 1000 || busy()) return false;
	energy.store(kNoReading, std::memory_order_relaxed);
	measuring.store(true, std::memory_order_release);
	measurementMs = milliseconds;
	if (startMeasurement()) return true;
	measuring.store(false, std::memory_order_release);
	return false;
}

extern "C" int gea_ieee802154_energy()
{
	if (!measuring.load(std::memory_order_acquire)) return energy.load(std::memory_order_relaxed);
	if (opened && esp_timer_get_time() > measurementEnds) startMeasurement();
	return kNoReading;
}

extern "C" void gea_ieee802154_statistics(Statistics *statistics)
{
	statistics->received = received.load(std::memory_order_relaxed);
	statistics->dropped = dropped.load(std::memory_order_relaxed);
}
