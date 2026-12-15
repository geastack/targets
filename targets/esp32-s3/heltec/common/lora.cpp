#include "vision_master.h"
#include "driver/gpio.h"

// Older host packages can still use the native RadioLib API.
#if __has_include("host/lora.h")
#include "host/lora.h"
#include "secure_lora.h"
#ifdef GEA_RADIO_CHECK
#include "secure-loopback.h"
#endif
#include <mutex>
#include <optional>
#include <cstring>
#include "nvs.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace gea::platform::heltec {
namespace {
std::mutex lock;
enum class Op { Idle, Open, Tx, SecureTx, Close, Join, Uplink, Leave };
enum class Mode { Off, Raw, Secure, Fault, Network };
SecureLoRa secure;
uint8_t pendingKey[32];
char address[17], destination[17], sender[17], lastSender[17];
constexpr int securityFailure = -20003;
Op operation = Op::Idle;
Mode mode = Mode::Off;
TaskHandle_t worker;
bool completed;
unsigned received, accepted, delivered, transmitted;
int rxStatus;
unsigned lastIrq, hwStatus, hwErrors, txMs, txIrq;
int lastRssi;
unsigned rxIrq, crcErrors, headerErrors;
int peak = -150, noise;
unsigned rfWord, syncWord;
int listen(VisionRadio &chip)
{
	return chip.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF,
	                         RADIOLIB_IRQ_RX_DEFAULT_FLAGS | (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED) |
	                         (1UL << RADIOLIB_IRQ_SYNC_WORD_VALID), RADIOLIB_IRQ_RX_DEFAULT_MASK);
}
bool sampleRadio;
size_t wireSize;
int result;
gea::host::LoRaConfig settings;
#ifdef GEA_JOIN_CHECK
// Single-channel lab receiver. Only constrain the first join in the
// explicitly instrumented build, never an active or restored session.
struct CheckNode : LoRaWANNode {
	using LoRaWANNode::LoRaWANNode;
	void prepareCheck() {
		createSession();
		useLocalChannel();
	}
	void useLocalChannel() {
		std::memset(channelFlags, 0, sizeof(channelFlags));
		channelFlags[0] = 1;
	}
};
std::optional<CheckNode> network;
#else
std::optional<LoRaWANNode> network;
#endif
uint8_t up[255], down[255];
size_t upSize, downSize;
int port;
float strength, quality, lastStrength, lastQuality;

void IRAM_ATTR interrupt()
{
	BaseType_t wake = pdFALSE;
	vTaskNotifyGiveFromISR(worker, &wake);
	if (wake) portYIELD_FROM_ISR();
}

int transmit()
{
	auto &chip = *radio();
	int status = chip.standby();
	const TickType_t limit = pdMS_TO_TICKS(5 + chip.getTimeOnAir(upSize) * 5 / 1000) + 1;
	if (!status) status = chip.startTransmit(up, upSize);
	if (status) return status;
	// Match RadioLib's SX126x timeout while sleeping through the airtime.
	const auto start = xTaskGetTickCount();
	while (!gpio_get_level(GPIO_NUM_14)) {
		const auto elapsed = xTaskGetTickCount() - start;
		if (elapsed >= limit) {
			chip.finishTransmit();
			return RADIOLIB_ERR_TX_TIMEOUT;
		}
		ulTaskNotifyTake(pdTRUE, limit - elapsed);
	}
	const unsigned irq = chip.getIrqFlags();
	{
		std::lock_guard guard(lock);
		txIrq = irq;
		txMs = pdTICKS_TO_MS(xTaskGetTickCount() - start);
	}
	const int done = chip.finishTransmit();
	return (irq & RADIOLIB_SX126X_IRQ_TX_DONE) ? done : RADIOLIB_ERR_TX_TIMEOUT;
}

#ifdef GEA_LOCAL_SERVER
#include "../vision-master-t190/test/local-otaa.h"
#endif

namespace wan {
uint64_t joinId, deviceId;
uint8_t appKey[16], networkKey[16];
bool version11;
uint8_t upPort = 0;
bool confirm = false;
unsigned joins, sends;
int joinStatus, sendStatus;
bool acknowledged;
int64_t nextTxUs;
unsigned missedJoins;

void waitForAirtime()
{
	// A failed OTAA attempt destroys the node. Carry its cooldown across
	// retries without holding the driver mutex or blocking the UI thread.
	for (;;) {
		const int64_t remaining = nextTxUs - esp_timer_get_time();
		if (remaining <= 0) break;
		vTaskDelay(pdMS_TO_TICKS(remaining / 1000) + 1);
	}
}
nvs_handle_t store;
bool storageError = false;
constexpr int storageFailure = -20001;

uint64_t eui(const uint8_t *bytes)
{
	uint64_t value = 0;
	for (int i = 0; i < 8; ++i) value = (value << 8) | bytes[i];
	return value;
}

void save(const char *key, uint8_t *value, size_t size)
{
	if (storageError || nvs_set_blob(store, key, value, size) != ESP_OK || nvs_commit(store) != ESP_OK)
		storageError = true;
}

void restore(const char *key, uint8_t *value, size_t size)
{
	std::memset(value, 0, size);
	size_t actual = size;
	if (nvs_get_blob(store, key, value, &actual) != ESP_OK || actual != size) storageError = true;
}

int configure()
{
	network.emplace(radio(), &EU868);
	const int status = network->beginOTAA(joinId, deviceId, version11 ? networkKey : nullptr, appKey);
	if (status) return status;
	network->setDutyCycle(true);
	network->setCallbackStorePersistence([](uint8_t *p, size_t n) { save("nonces", p, n); });
#ifndef GEA_LOCAL_NODE
	network->setCallbackStoreSession([](uint8_t *p, size_t n) { save("session", p, n); });
#endif
	storageError = false;
	return 0;
}

// RadioLib validates the credentials checksum, band and nonce signature.
// Missing storage is valid only on the first join. A damaged record must
// never silently reset a device's nonce or uplink counter.
int activate()
{
	size_t size = 0;
	const auto nonces = nvs_get_blob(store, "nonces", nullptr, &size);
	const auto session = nvs_get_blob(store, "session", nullptr, &size);
	if (nonces == ESP_OK) {
		network->setCallbackRestorePersistence([](uint8_t *p, size_t n) { restore("nonces", p, n); });
		if (session == ESP_OK)
			network->setCallbackRestoreSession([](uint8_t *p, size_t n) { restore("session", p, n); });
		else if (session != ESP_ERR_NVS_NOT_FOUND) return storageFailure;
		const int status = network->loadBuffers();
		if (storageError) return storageFailure;
		if (status) return status;
	} else if (nonces != ESP_ERR_NVS_NOT_FOUND || session != ESP_ERR_NVS_NOT_FOUND) {
		return storageFailure;
	}
	// RadioLib starts EU868 at DR3 on every new node. Try SF11 and
	// finally SF12 on repeated misses, leaving a restored session alone.
	if (session == ESP_ERR_NVS_NOT_FOUND && missedJoins) {
		const int rate = network->setDatarate(missedJoins == 1 ? 1 : 0);
		if (rate) return rate;
	}
#ifdef GEA_JOIN_CHECK
	if (session == ESP_ERR_NVS_NOT_FOUND && !missedJoins) network->prepareCheck();
#endif
	const int status = network->activateOTAA();
	if (status == RADIOLIB_ERR_NO_JOIN_ACCEPT) ++missedJoins;
	else missedJoins = 0;
	{
		std::lock_guard guard(lock);
		++joins;
		joinStatus = status;
		sends = 0;
		sendStatus = 0;
		acknowledged = false;
	}
	return status == RADIOLIB_LORAWAN_NEW_SESSION || status == RADIOLIB_LORAWAN_SESSION_RESTORED ? 0 : status;
}

int exchange()
{
	int status = storageFailure;
	size_t length = 0;
	LoRaWANEvent_t event{};
	waitForAirtime();
#ifdef GEA_LOCAL_NODE
	// New session on each boot. Persist the DevNonce, never a lab session.
	const char *storage = "local_node";
	if (upPort) network->useLocalChannel();
#else
	const char *storage = "gea_lorawan";
#endif
#ifdef GEA_GARDEN_OTAA_PROFILES
	// Separate TTN registrations must never reset each other's DevNonce.
	if (!version11) storage = "garden_v104";
#endif
	if (nvs_open(storage, NVS_READWRITE, &store) == ESP_OK) {
		if (!upPort) {
			status = activate();
		} else {
			// Invalidate the previous session before transmitting. On power
			// loss, rejoin with retained nonces instead of reusing a frame count.
			const auto erased = nvs_erase_key(store, "session");
			if ((erased == ESP_OK || erased == ESP_ERR_NVS_NOT_FOUND) && nvs_commit(store) == ESP_OK)
				status = network->sendReceive(up, upSize, upPort, down, &length, confirm, nullptr, &event);
		}
		if (upPort) {
			std::lock_guard guard(lock);
			++sends;
			sendStatus = status;
			acknowledged = status > 0 && event.confirming;
		}
		nextTxUs = esp_timer_get_time() + 1000LL * network->timeUntilUplink();
		nvs_close(store);
	}
	if (storageError || status == storageFailure) return storageFailure;
	if (status > 0 && length && length <= 242) {
		port = event.fPort;
		downSize = length;
	}
	return status < 0 ? status : 0;
}
}

// A command queued while RX is rearming must retain its security policy.
constexpr bool mayTransmit(Op op, Mode current)
{
	return (op == Op::SecureTx && current == Mode::Secure) || (op == Op::Tx && current == Mode::Raw);
}
static_assert(!mayTransmit(Op::SecureTx, Mode::Fault) && !mayTransmit(Op::SecureTx, Mode::Off));
static_assert(!mayTransmit(Op::SecureTx, Mode::Raw) && !mayTransmit(Op::Tx, Mode::Secure));

// Worker owns SPI, RadioLib and NVS. A non-idle operation reserves the
// mailbox through completion, including the interval before the next frame.
int execute(Op op, Mode &next)
{
	auto &chip = *radio();
	switch (op) {
	case Op::Open: {
		if (address[0]) {
			const bool ready = secure.open(address, pendingKey);
			SecureLoRa::wipe(pendingKey, sizeof(pendingKey));
			if (!ready) return securityFailure;
#ifdef GEA_RADIO_CHECK
			if (!secureLoopback()) {
				secure.close();
				return securityFailure;
			}
#endif
		}
		ConfigLoRa_t config{};
		config.frequency = settings.frequency;
		config.spreadingFactor = settings.spreadingFactor;
		config.bandwidth = settings.bandwidth;
		config.codingRate = settings.codingRate;
		config.power = settings.power;
		config.preambleLength = settings.preambleLength;
		config.syncWord = settings.syncWord;
		int status = chip.begin(config);
		// begin resets the radio, but RadioLib retains the frequency cached by CAD.
		// Restore image calibration even when we reopen the same channel.
		if (!status) status = chip.calibrateImage(config.frequency);
		if (!status) status = chip.setCRC(settings.crc ? 2 : 0);
		if (!status) status = chip.setRxBoostedGainMode(true);
		if (!status) status = chip.setCurrentLimit(140.0f);
		if (!status) status = chip.setOutputPower(config.power, false);
		if (!status) {
			chip.setDio1Action(interrupt);
			status = listen(chip);
			if (status) chip.clearDio1Action();
		}
		if (!status) next = address[0] ? Mode::Secure : Mode::Raw;
		else secure.close();
		return status;
	}
	case Op::Tx:
	case Op::SecureTx: {
		if (!mayTransmit(op, next)) {
			SecureLoRa::wipe(up, upSize);
			return securityFailure;
		}
		if (op == Op::SecureTx) {
			uint8_t frame[255];
			const size_t size = secure.seal(destination, up, upSize, frame);
			SecureLoRa::wipe(up, upSize);
			if (!size) return securityFailure;
			std::memcpy(up, frame, size);
			upSize = size;
		}
		const int status = transmit();
		// An RX restart failure must not invite retransmission of a sent packet.
		if (listen(chip)) {
			chip.clearDio1Action();
			secure.close();
			next = Mode::Fault;
			downSize = 0;
		}
		return status;
	}
	case Op::Join:
	case Op::Uplink: {
		int status = op == Op::Join ? wan::configure() : 0;
		if (!status) status = wan::exchange();
		if (status != wan::storageFailure && network->isActivated()) {
			next = Mode::Network;
		} else {
			network.reset();
			chip.standby();
			next = Mode::Off;
			if (!status) status = -1;
		}
		return status;
	}
	case Op::Close:
	case Op::Leave:
		secure.close();
		chip.clearDio1Action();
		network.reset();
		next = Mode::Off;
		downSize = 0;
		return chip.standby();
	default: return -1;
	}
}

void run(void *)
{
	auto &chip = *radio();
	// Only sample RSSI after BOARDINFO. Allow one 30 s garden update,
	// then return to interrupt-only reception.
	TickType_t started = 0;
	bool measuring = false;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, measuring ? pdMS_TO_TICKS(24) + 1 : portMAX_DELAY);
		std::unique_lock guard(lock);
		if (operation != Op::Idle && !completed) {
			const auto op = operation;
			auto next = mode;
			guard.unlock();
			const int status = execute(op, next);
			guard.lock();
			mode = next;
			result = status;
			if (!status && (op == Op::Tx || op == Op::SecureTx)) ++transmitted;
			completed = true;
		}
		if (mode != Mode::Raw && mode != Mode::Secure) {
			measuring = false;
			continue;
		}
		if (measuring && xTaskGetTickCount() - started >= pdMS_TO_TICKS(35000)) measuring = false;
		if (sampleRadio) {
			if (!measuring) peak = -150;
			started = xTaskGetTickCount();
			measuring = true;
			sampleRadio = false;
			guard.unlock();
			const auto status = chip.getStatus();
			const auto errors = chip.getDeviceErrors();
			const auto flags = chip.getIrqFlags();
			uint8_t rf[4]{}, sync[2]{};
			chip.readRegister(RADIOLIB_SX126X_REG_RF_FREQUENCY_0, rf, 4);
			chip.readRegister(RADIOLIB_SX126X_REG_LORA_SYNC_WORD_MSB, sync, 2);
			guard.lock();
			hwStatus = status;
			hwErrors = errors;
			lastIrq = flags;
			rfWord = (unsigned(rf[0]) << 24) | (rf[1] << 16) | (rf[2] << 8) | rf[3];
			syncWord = (sync[0] << 8) | sync[1];
		}
		if (!gpio_get_level(GPIO_NUM_14)) {
			if (measuring) {
				guard.unlock();
				const int level = int(chip.getRSSI(false));
				guard.lock();
				noise = level;
				if (level > peak) peak = level;
			}
			continue;
		}
		guard.unlock();
		uint8_t packet[255];
#ifdef GEA_LOCAL_SERVER
		const auto endUs = esp_timer_get_time();
#endif
		size_t length = chip.getPacketLength();
		const size_t wire = length;
		// readData clears the IRQ flags and maps header and payload errors to one code.
		const auto flags = chip.getIrqFlags();
		const int status = chip.readData(packet, length);
		const float rssi = chip.getRSSI(), snr = chip.getSNR();
#ifdef GEA_LOCAL_SERVER
		const int restore = status ? 0 : local::respond(chip, packet, length, endUs);
		const int restart = restore ? restore : listen(chip);
#else
		const int restart = listen(chip);
#endif
		char source[17]{};
		if (restart) {
			chip.clearDio1Action();
			secure.close();
		} else if (!status && mode == Mode::Secure) {
			uint8_t plaintext[194];
			length = secure.unseal(packet, length, plaintext, source);
			if (length) std::memcpy(packet, plaintext, length);
			SecureLoRa::wipe(plaintext, sizeof(plaintext));
		}
		guard.lock();
		++received;
		rxIrq = flags;
		if (flags & RADIOLIB_SX126X_IRQ_CRC_ERR) ++crcErrors;
		if ((flags & RADIOLIB_SX126X_IRQ_HEADER_ERR) && !(flags & RADIOLIB_SX126X_IRQ_HEADER_VALID)) ++headerErrors;
		lastRssi = int(rssi);
		rxStatus = status ? status : restart;
		wireSize = wire;
		if (restart) {
			mode = Mode::Fault;
			downSize = 0;
			continue;
		}
		if (!status && length && !downSize && operation != Op::Close) {
			++accepted;
			std::memcpy(sender, source, sizeof(sender));
			std::memcpy(down, packet, length);
			downSize = length;
			strength = rssi;
			quality = snr;
		}
	}
}

bool launch(Op op)
{
	if (!worker) {
		TaskHandle_t task = nullptr;
		if (xTaskCreate(run, "gea-radio", 8192, nullptr, 5, &task) != pdPASS) return false;
		worker = task;
	}
	operation = op;
	xTaskNotifyGive(worker);
	return true;
}

bool takeResult(int &status)
{
	std::lock_guard guard(lock);
	if (!completed) return false;
	status = result;
	completed = false;
	operation = Op::Idle;
	return true;
}

template <Mode owner> bool owns()
{
	return mode == owner || (owner == Mode::Raw && (mode == Mode::Secure || mode == Mode::Fault));
}

template <Mode owner> bool pending()
{
	std::lock_guard guard(lock);
	return operation == Op::Idle && owns<owner>() && downSize;
}

int receive(uint8_t *bytes)
{
	std::lock_guard guard(lock);
	if (operation != Op::Idle || !downSize) return 0;
	if (bytes) {
		++delivered;
		std::memcpy(bytes, down, downSize);
	}
	std::memcpy(lastSender, sender, sizeof(sender));
	lastStrength = strength;
	lastQuality = quality;
	const int count = downSize;
	downSize = 0;
	return count;
}

bool start(const gea::host::LoRaConfig &config, const char *name, const uint8_t *key)
{
	std::lock_guard guard(lock);
	if (operation != Op::Idle || mode != Mode::Off || config.frequency < 863000000 || config.frequency > 928000000) return false;
	settings = config;
	std::strcpy(address, name);
	if (key) std::memcpy(pendingKey, key, sizeof(pendingKey));
	if (launch(Op::Open)) return true;
	SecureLoRa::wipe(pendingKey, sizeof(pendingKey));
	return false;
}

bool sendTo(const char *to, const uint8_t *bytes, size_t count)
{
	std::lock_guard guard(lock);
	if (operation != Op::Idle || mode != Mode::Secure || !std::strcmp(to, address)) return false;
	std::strcpy(destination, to);
	std::memcpy(up, bytes, count);
	upSize = count;
	return launch(Op::SecureTx);
}

bool send(const uint8_t *bytes, size_t count)
{
	std::lock_guard guard(lock);
	if (operation != Op::Idle || mode != Mode::Raw) return false;
	std::memcpy(up, bytes, count);
	upSize = count;
	return launch(Op::Tx);
}

bool join(const uint8_t *join, const uint8_t *dev, const uint8_t *app, const uint8_t *nwk)
{
	std::lock_guard guard(lock);
	if (operation != Op::Idle || mode != Mode::Off || !wan::eui(dev)) return false;
	wan::deviceId = wan::eui(dev);
	wan::joinId = wan::eui(join);
	wan::version11 = nwk != nullptr;
	if (nwk) std::memcpy(wan::networkKey, nwk, 16);
	std::memcpy(wan::appKey, app, 16);
	wan::upPort = 0;
	return launch(Op::Join);
}

bool uplink(uint8_t fport, const uint8_t *bytes, size_t count, bool confirmed)
{
	std::lock_guard guard(lock);
	if (operation != Op::Idle || mode != Mode::Network || downSize) return false;
	upSize = count;
	wan::upPort = fport;
	wan::confirm = confirmed;
	std::memcpy(up, bytes, count);
	return launch(Op::Uplink);
}

template <Mode owner> bool close()
{
	std::lock_guard guard(lock);
	return operation == Op::Idle && owns<owner>() && launch(owner == Mode::Raw ? Op::Close : Op::Leave);
}

constexpr gea::host::LoRaWANDriver wanDriver{
	join, takeResult, pending<Mode::Network>,
	[] { std::lock_guard guard(lock); return mode == Mode::Network; },
	uplink, receive, [] { return port; }, close<Mode::Network>};
constexpr gea::host::LoRaDriver driver{
	[](const gea::host::LoRaConfig &config) { return start(config, "", nullptr); }, send, receive, close<Mode::Raw>, takeResult, pending<Mode::Raw>,
	[] { return lastStrength; }, [] { return lastQuality; }, start, sendTo, []() -> const char * { return lastSender; }};
}

void printRadioStats()
{
	std::lock_guard guard(lock);
	if (worker && (mode == Mode::Raw || mode == Mode::Secure)) {
		sampleRadio = true;
		xTaskNotifyGive(worker);
	}
	std::printf(" dio1=%d mode=%d rx=%u accepted=%u delivered=%u wire=%u rx_status=%d tx=%u",
	            gpio_get_level(GPIO_NUM_14), int(mode), received, accepted, delivered,
	            unsigned(wireSize), rxStatus, transmitted);
	if (wan::joins) {
		std::printf(" joins=%u join_status=%d uplinks=%u uplink_status=%d ack=%d",
		            wan::joins, wan::joinStatus, wan::sends, wan::sendStatus, int(wan::acknowledged));
		if (mode == Mode::Network) return;
	}
	std::printf(" hw=%02x errors=%04x irq=%04x rx_dbm=%d tx_ms=%u tx_irq=%04x",
	            hwStatus, hwErrors, lastIrq, lastRssi, txMs, txIrq);
	std::printf(" rf=%08x sync=%04x noise=%d peak=%d rx_irq=%04x crc_errors=%u header_errors=%u",
	            rfWord, syncWord, noise, peak, rxIrq, crcErrors, headerErrors);
}

void registerLoRa()
{
	if (!radio()) return;
	gea::host::LoRa.driver = &driver;
	gea::host::LoRaWAN.driver = &wanDriver;
}
}
#else
namespace gea::platform::heltec {
void registerLoRa() {}
void printRadioStats() {}
}
#endif
