// ESP32 PhoneLinkDriver: iPhone notifications over ANCS, Android notifications
// over the Relay GATT service. See connectivity/phone_link.h for how this
// rides HidServer's NimBLE host, host/phone_link.h for the contract and
// examples/apps/notification-center/relay/PROTOCOL.md for the Relay service.
//
// Threading: the PhoneLinkDriver methods run on the app (frame) task; they
// only flip atomics, copy strings under infoLock_ and post a command event to
// the NimBLE default event queue. Everything that touches NimBLE runs on the
// NimBLE host task (GAP hooks, GATT callbacks, the command event, callouts).
// Host-task state below is therefore unsynchronised unless marked otherwise.

#include "connectivity/phone_link.h"

#include "host/phone_link.h"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <string>

#include <sys/time.h>

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nimble/nimble_port.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "host/ble_uuid.h"

#include "sdkconfig.h"

#if defined(CONFIG_BT_NIMBLE_ROLE_CENTRAL) && defined(CONFIG_BT_NIMBLE_GATT_CLIENT)
#define GEA_PHONE_LINK_ANCS 1
#else
#define GEA_PHONE_LINK_ANCS 0
#endif

namespace gea::targets::esp32::ble {

namespace {

using gea::host::phone_link::Event;
using gea::host::phone_link::EventKind;

constexpr char kTag[] = "phone_link";
constexpr uint16_t kNoConn = BLE_HS_CONN_HANDLE_NONE;

// ---- UUIDs (NimBLE stores 128-bit UUIDs little endian) ---------------------
const ble_uuid128_t kAncsSvc = BLE_UUID128_INIT(
    0xd0, 0x00, 0x2d, 0x12, 0x1e, 0x4b, 0x0f, 0xa4, 0x99, 0x4e, 0xce, 0xb5, 0x31, 0xf4, 0x05, 0x79);
const ble_uuid128_t kAncsNotificationSource = BLE_UUID128_INIT(
    0xbd, 0x1d, 0xa2, 0x99, 0xe6, 0x25, 0x58, 0x8c, 0xd9, 0x42, 0x01, 0x63, 0x0d, 0x12, 0xbf, 0x9f);
const ble_uuid128_t kAncsControlPoint = BLE_UUID128_INIT(
    0xd9, 0xd9, 0xaa, 0xfd, 0xbd, 0x9b, 0x21, 0x98, 0xa8, 0x49, 0xe1, 0x45, 0xf3, 0xd8, 0xd1, 0x69);
const ble_uuid128_t kAncsDataSource = BLE_UUID128_INIT(
    0xfb, 0x7b, 0x7c, 0xce, 0x6a, 0xb3, 0x44, 0xbe, 0xb5, 0x4b, 0xd6, 0x24, 0xe9, 0xc6, 0xea, 0x22);
const ble_uuid128_t kRelaySvc = BLE_UUID128_INIT(
    0x00, 0x61, 0x65, 0x47, 0x79, 0x66, 0x69, 0x74, 0x6f, 0x4e, 0x00, 0x59, 0x41, 0x4c, 0x45, 0x52);
const ble_uuid128_t kRelayInbox = BLE_UUID128_INIT(
    0x01, 0x61, 0x65, 0x47, 0x79, 0x66, 0x69, 0x74, 0x6f, 0x4e, 0x00, 0x59, 0x41, 0x4c, 0x45, 0x52);
const ble_uuid128_t kRelayActions = BLE_UUID128_INIT(
    0x02, 0x61, 0x65, 0x47, 0x79, 0x66, 0x69, 0x74, 0x6f, 0x4e, 0x00, 0x59, 0x41, 0x4c, 0x45, 0x52);
const ble_uuid128_t kRelayInfo = BLE_UUID128_INIT(
    0x04, 0x61, 0x65, 0x47, 0x79, 0x66, 0x69, 0x74, 0x6f, 0x4e, 0x00, 0x59, 0x41, 0x4c, 0x45, 0x52);
const ble_uuid16_t kCtsSvc = BLE_UUID16_INIT(0x1805);
const ble_uuid16_t kCtsCurrentTime = BLE_UUID16_INIT(0x2A2B);
const ble_uuid16_t kCtsLocalTimeInfo = BLE_UUID16_INIT(0x2A0F);
const ble_uuid16_t kGapDeviceName = BLE_UUID16_INIT(0x2A00);
const ble_uuid16_t kCccd = BLE_UUID16_INIT(0x2902);

// ---- limits ----------------------------------------------------------------
constexpr size_t kTitleMax = 64;
constexpr size_t kSubtitleMax = 64;
constexpr size_t kMessageMax = 512;
constexpr size_t kShortMax = 128;         // app id / name / labels / phone name
constexpr size_t kRelayMessageMax = 2048;  // PROTOCOL.md
constexpr size_t kDataSourceMax = 2048;
constexpr size_t kMaxCpQueue = 64;
constexpr size_t kMaxAwaitingName = 32;
constexpr size_t kMaxAppNames = 48;
constexpr size_t kMaxKnownUids = 256;
constexpr uint32_t kCpTimeoutMs = 4000;
constexpr uint32_t kAncsRetryMs = 2000;
constexpr int kAncsMaxRetries = 15;  // ~30 s for the user to allow notification sharing

// ANCS
constexpr uint8_t kCmdGetNotificationAttributes = 0;
constexpr uint8_t kCmdGetAppAttributes = 1;
constexpr uint8_t kCmdPerformNotificationAction = 2;
constexpr uint8_t kAttrAppIdentifier = 0;
constexpr uint8_t kAttrTitle = 1;
constexpr uint8_t kAttrSubtitle = 2;
constexpr uint8_t kAttrMessage = 3;
constexpr uint8_t kAttrDate = 5;
constexpr uint8_t kAttrPositiveLabel = 6;
constexpr uint8_t kAttrNegativeLabel = 7;
constexpr int kNotificationAttrCount = 7;
constexpr uint8_t kAppAttrDisplayName = 0;

// Relay
constexpr uint8_t kRelayAdded = 0x01;
constexpr uint8_t kRelayModified = 0x02;
constexpr uint8_t kRelayRemoved = 0x03;
constexpr uint8_t kRelayClearAll = 0x04;
constexpr uint8_t kRelayTimeSync = 0x05;
constexpr uint8_t kRelayHello = 0x06;
constexpr uint8_t kRelayPerformAction = 0x10;

// Truncate to at most `max` bytes on a UTF-8 code point boundary.
std::string clampUtf8(const uint8_t *data, size_t len, size_t max)
{
	if (len > max) {
		len = max;
		while (len > 0 && (data[len] & 0xC0) == 0x80) len--;
	}
	return std::string(reinterpret_cast<const char *>(data), len);
}

uint32_t readU32(const uint8_t *p)
{
	return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

uint64_t readU64(const uint8_t *p)
{
	return uint64_t(readU32(p)) | (uint64_t(readU32(p + 4)) << 32);
}

// Days since 1970-01-01 of a proleptic Gregorian date (Howard Hinnant).
int64_t daysFromCivil(int y, unsigned m, unsigned d)
{
	y -= m <= 2;
	const int64_t era = (y >= 0 ? y : y - 399) / 400;
	const unsigned yoe = static_cast<unsigned>(y - era * 400);
	const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
	const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

double civilToEpochMs(int y, int mo, int d, int h, int mi, int s)
{
	if (y < 1970 || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59 || s > 60) return 0;
	const int64_t secs = daysFromCivil(y, unsigned(mo), unsigned(d)) * 86400 + h * 3600 + mi * 60 + s;
	return static_cast<double>(secs) * 1000.0;
}

// ANCS Date: "yyyyMMdd'T'HHmmSS" in the phone's local time -> local epoch ms.
double parseAncsDate(const std::string &text)
{
	if (text.size() < 15 || text[8] != 'T') return 0;
	auto num = [&](size_t at, size_t n) {
		int v = 0;
		for (size_t i = at; i < at + n; i++) {
			if (text[i] < '0' || text[i] > '9') return -1;
			v = v * 10 + (text[i] - '0');
		}
		return v;
	};
	const int y = num(0, 4), mo = num(4, 2), d = num(6, 2);
	const int h = num(9, 2), mi = num(11, 2), s = num(13, 2);
	if (y < 0 || mo < 0 || d < 0 || h < 0 || mi < 0 || s < 0) return 0;
	return civilToEpochMs(y, mo, d, h, mi, s);
}

class PhoneLinkEsp32 final : public gea::host::PhoneLinkDriver, public PeripheralExtension {
public:
	static PhoneLinkEsp32 &instance()
	{
		static PhoneLinkEsp32 driver;
		return driver;
	}

	// ---- PhoneLinkDriver (app task) -----------------------------------------
	void start(const std::string &name) override;
	void stop() override;
	std::string state() override;
	std::string platform() override;
	std::string peerName() override;
	std::string passkey() override;
	void forget() override;
	double phoneTime() override;
	void performAction(std::uint32_t uid, bool positive) override;

	// ---- PeripheralExtension (host task) ------------------------------------
	bool active() const override { return owned_.load(); }
	const struct ble_gatt_svc_def *gattServices() override { return services_; }
	bool advertise(uint8_t own_addr_type, ble_gap_event_fn *cb) override;
	void onConnect(uint16_t conn) override;
	void onDisconnect(uint16_t conn, int reason) override;
	void onEncChange(uint16_t conn, int status) override;
	void onSubscribe(uint16_t conn, uint16_t attr, bool notify) override;
	void onMtu(uint16_t conn, uint16_t mtu) override;
	bool onNotifyRx(const struct ble_gap_event &event) override;
	int onPasskeyAction(const struct ble_gap_event &event) override;

private:
	enum class Platform : uint8_t { None, Ios, Android };

	// ANCS control point request.
	struct CpRequest {
		enum class Kind : uint8_t { NotificationAttributes, AppAttributes, Action } kind;
		uint32_t uid = 0;
		EventKind eventKind = EventKind::Added;
		uint8_t flags = 0;
		uint8_t category = 0;
		uint8_t actionId = 0;
		std::string appId;  // AppAttributes
	};

	// GATT client chain on an iPhone (one ATT request in flight at a time).
	enum class Step : uint8_t {
		Idle,
		DiscAncs,
		DiscAncsChrs,
		DiscDataSourceDsc,
		SubscribeDataSource,
		DiscNotificationSourceDsc,
		SubscribeNotificationSource,
		DiscCts,
		ReadCurrentTime,
		ReadLocalTimeInfo,
		ReadDeviceName,
		Done,
	};

	PhoneLinkEsp32();
	void configureServices();

	// Host-task command plumbing.
	enum : uint32_t {
		kCmdRestartAdv = 1u << 0,
		kCmdStop = 1u << 1,
		kCmdForget = 1u << 2,
		kCmdActions = 1u << 3,
	};
	void ensureNpl();
	bool bringUp();  // app task
	void postCommand(uint32_t bits);
	static void commandTrampoline(struct ble_npl_event *ev);
	void runCommands();

	void resetLink();
	void setPlatform(Platform p);
	void setPeerName(const std::string &name);
	void setPhoneTime(double localEpochMs, const char *source);
	void rememberUid(uint32_t uid);
	void forgetUid(uint32_t uid);
	void removeAllKnown();
	void postEvent(Event event);

	// Relay (Android).
	static int relayAccess(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg);
	int handleRelayAccess(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, int which);
	void handleRelayMessage(const std::string &msg);
	void sendRelayAction(uint32_t uid, bool positive);

#if GEA_PHONE_LINK_ANCS
	// ANCS (iPhone).
	void startDiscovery();
	void scheduleAncsRetry();
	void advance();
	void enqueueCp(CpRequest req, bool front);
	void pumpCp();
	void finishCp();
	bool writeCp(const uint8_t *data, uint16_t len);
	void handleNotificationSource(const uint8_t *p, uint16_t len);
	void handleDataSource(const uint8_t *p, uint16_t len);
	bool tryParseNotificationAttributes();
	bool tryParseAppAttributes();
	void deliverWithAppName(Event event);
	void flushAwaitingName();
	bool appNameKnown(const std::string &appId, std::string &out) const;
	void cacheAppName(const std::string &appId, const std::string &name);

	static int onSvcDisc(uint16_t conn, const struct ble_gatt_error *error, const struct ble_gatt_svc *svc, void *arg);
	static int onChrDisc(uint16_t conn, const struct ble_gatt_error *error, const struct ble_gatt_chr *chr, void *arg);
	static int onDscDisc(uint16_t conn, const struct ble_gatt_error *error, uint16_t chr_val, const struct ble_gatt_dsc *dsc, void *arg);
	static int onAttr(uint16_t conn, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg);
	static int onCpWrite(uint16_t conn, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg);
	static void cpTimeoutTrampoline(struct ble_npl_event *ev);
	static void ancsRetryTrampoline(struct ble_npl_event *ev);
#endif

	// ---- app-task visible state ----
	std::atomic<bool> owned_{false};    // set at the first start(); the GATT table and adv are ours
	std::atomic<bool> started_{false};  // between start() and stop()
	std::atomic<uint16_t> phoneConn_{kNoConn};
	std::atomic<bool> securing_{false};
	std::atomic<bool> ready_{false};
	std::atomic<uint32_t> pendingCmds_{0};
	std::atomic<bool> hostUp_{false};
	int64_t nextBringUpUs_ = 0;  // app task only

	mutable std::mutex infoLock_;  // guards the fields below
	std::string name_;
	Platform platform_ = Platform::None;
	std::string peerName_;
	std::string passkey_;
	double phoneTimeBase_ = 0;     // local epoch ms at phoneTimeSyncUs_
	int64_t phoneTimeSyncUs_ = 0;
	std::deque<std::pair<uint32_t, bool>> actionQueue_;

	// ---- host-task state ----
	bool nplReady_ = false;
	struct ble_npl_event cmdEvent_ = {};
	bool encrypted_ = false;
	uint16_t mtu_ = 23;

	// Relay service.
	struct ble_gatt_chr_def relayChrs_[4] = {};
	struct ble_gatt_svc_def services_[2] = {};
	uint16_t inboxHandle_ = 0;
	uint16_t actionsHandle_ = 0;
	uint16_t infoHandle_ = 0;
	uint16_t actionsSubscriber_ = kNoConn;
	std::string inbox_;
	bool inboxActive_ = false;
	std::set<uint32_t> knownUids_;

#if GEA_PHONE_LINK_ANCS
	Step step_ = Step::Idle;
	bool attBusy_ = false;
	int ancsRetries_ = 0;
	uint16_t ancsStart_ = 0, ancsEnd_ = 0;
	struct ChrInfo {
		uint16_t def = 0, val = 0;
	};
	ChrInfo ns_, ds_, cp_;
	uint16_t lastChrDef_ = 0;  // walking chrs: end of the previous one
	uint16_t *pendingEnd_ = nullptr;
	uint16_t nsEnd_ = 0, dsEnd_ = 0;
	uint16_t nsCccd_ = 0, dsCccd_ = 0;
	uint16_t ctsStart_ = 0, ctsEnd_ = 0;

	std::deque<CpRequest> cpQueue_;
	bool cpBusy_ = false;
	bool cpDiscard_ = false;  // in-flight request's notification was removed
	CpRequest cpCurrent_{CpRequest::Kind::Action};
	std::string ds_buf_;
	struct ble_npl_callout cpTimeout_ = {};
	struct ble_npl_callout ancsRetry_ = {};

	std::deque<Event> awaitingName_;
	std::map<std::string, std::string> appNames_;
#endif
};

PhoneLinkEsp32::PhoneLinkEsp32()
{
	configureServices();
}

void PhoneLinkEsp32::configureServices()
{
	// Inbox: encrypted write (with response; PROTOCOL.md relies on ordering).
	relayChrs_[0].uuid = &kRelayInbox.u;
	relayChrs_[0].access_cb = relayAccess;
	relayChrs_[0].arg = reinterpret_cast<void *>(intptr_t(0));
	relayChrs_[0].flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC;
	relayChrs_[0].val_handle = &inboxHandle_;
	// Actions: notify, CCCD write needs encryption.
	relayChrs_[1].uuid = &kRelayActions.u;
	relayChrs_[1].access_cb = relayAccess;
	relayChrs_[1].arg = reinterpret_cast<void *>(intptr_t(1));
	relayChrs_[1].flags = BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC;
	relayChrs_[1].val_handle = &actionsHandle_;
	// Info: plain read.
	relayChrs_[2].uuid = &kRelayInfo.u;
	relayChrs_[2].access_cb = relayAccess;
	relayChrs_[2].arg = reinterpret_cast<void *>(intptr_t(2));
	relayChrs_[2].flags = BLE_GATT_CHR_F_READ;
	relayChrs_[2].val_handle = &infoHandle_;

	services_[0].type = BLE_GATT_SVC_TYPE_PRIMARY;
	services_[0].uuid = &kRelaySvc.u;
	services_[0].characteristics = relayChrs_;
}

// ---- app task ------------------------------------------------------------------

void PhoneLinkEsp32::start(const std::string &name)
{
	{
		std::lock_guard<std::mutex> g(infoLock_);
		name_ = name.empty() ? std::string("Relay") : name.substr(0, 29);
	}
	owned_ = true;
	started_ = true;
	nextBringUpUs_ = 0;
	bringUp();
}

bool PhoneLinkEsp32::bringUp()
{
	if (hostUp_) {
		// Already up: a later start() may carry a new name.
		std::string n;
		{
			std::lock_guard<std::mutex> g(infoLock_);
			n = name_;
		}
		serverInitForExtension(n.c_str());
		postCommand(kCmdRestartAdv);
		return true;
	}
	const int64_t now = esp_timer_get_time();
	if (now < nextBringUpUs_) return false;
	nextBringUpUs_ = now + 2000000;
	std::string n;
	{
		std::lock_guard<std::mutex> g(infoLock_);
		n = name_;
	}
	ESP_LOGI(kTag, "start: name=\"%s\"", n.c_str());
	if (!serverInitForExtension(n.c_str())) {
		// Usually internal RAM is short during app bring-up; state() polling
		// retries every 2 s until the host comes up.
		ESP_LOGW(kTag, "BLE host not up yet; retrying while state() is polled");
		return false;
	}
	hostUp_ = true;
	if (!serverExtensionServicesRegistered()) {
		ESP_LOGW(kTag, "Relay GATT service not registered (BLE host was already up without it); "
		               "Android companion unavailable, ANCS still works");
	}
	ensureNpl();
	postCommand(kCmdRestartAdv);
	return true;
}

void PhoneLinkEsp32::stop()
{
	if (!started_) return;
	ESP_LOGI(kTag, "stop");
	started_ = false;
	postCommand(kCmdStop);
}

std::string PhoneLinkEsp32::state()
{
	if (!started_) return "off";
	if (!hostUp_ && !bringUp()) return "off";
	if (phoneConn_ == kNoConn) return "advertising";
	if (ready_) return "ready";
	if (securing_) return "pairing";
	return "connected";
}

std::string PhoneLinkEsp32::platform()
{
	std::lock_guard<std::mutex> g(infoLock_);
	switch (platform_) {
		case Platform::Ios: return "ios";
		case Platform::Android: return "android";
		default: return "";
	}
}

std::string PhoneLinkEsp32::peerName()
{
	std::lock_guard<std::mutex> g(infoLock_);
	return peerName_;
}

std::string PhoneLinkEsp32::passkey()
{
	std::lock_guard<std::mutex> g(infoLock_);
	return passkey_;
}

void PhoneLinkEsp32::forget()
{
	ESP_LOGI(kTag, "forget: deleting all bonds");
	postCommand(kCmdForget);
}

double PhoneLinkEsp32::phoneTime()
{
	std::lock_guard<std::mutex> g(infoLock_);
	if (phoneTimeBase_ == 0) return 0;
	return phoneTimeBase_ + static_cast<double>(esp_timer_get_time() - phoneTimeSyncUs_) / 1000.0;
}

void PhoneLinkEsp32::performAction(std::uint32_t uid, bool positive)
{
	{
		std::lock_guard<std::mutex> g(infoLock_);
		if (actionQueue_.size() >= 16) actionQueue_.pop_front();
		actionQueue_.emplace_back(uid, positive);
	}
	postCommand(kCmdActions);
}

void PhoneLinkEsp32::ensureNpl()
{
	// The NimBLE port (and its default event queue) exists once the host is
	// initialised, which start() has just ensured.
	if (nplReady_) return;
	ble_npl_event_init(&cmdEvent_, commandTrampoline, this);
#if GEA_PHONE_LINK_ANCS
	ble_npl_callout_init(&cpTimeout_, nimble_port_get_dflt_eventq(), cpTimeoutTrampoline, this);
	ble_npl_callout_init(&ancsRetry_, nimble_port_get_dflt_eventq(), ancsRetryTrampoline, this);
#endif
	nplReady_ = true;
}

void PhoneLinkEsp32::postCommand(uint32_t bits)
{
	pendingCmds_.fetch_or(bits);
	if (!nplReady_) return;  // start() runs the queued bits once the host is up
	ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &cmdEvent_);
}

// ---- host task: commands ---------------------------------------------------------

void PhoneLinkEsp32::commandTrampoline(struct ble_npl_event *ev)
{
	static_cast<PhoneLinkEsp32 *>(ble_npl_event_get_arg(ev))->runCommands();
}

void PhoneLinkEsp32::runCommands()
{
	const uint32_t bits = pendingCmds_.exchange(0);
	const uint16_t conn = phoneConn_;

	if (bits & kCmdRestartAdv) {
		// The server may be advertising its HID payload from an earlier BLE.init.
		serverStopAdvertising();
		if (started_) serverStartAdvertising();
	}
	if (bits & (kCmdStop | kCmdForget)) {
		serverStopAdvertising();
		if (conn != kNoConn) ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
	}
	if (bits & kCmdForget) {
		const int rc = ble_store_clear();
		ESP_LOGI(kTag, "bonds cleared (rc=%d)", rc);
		knownUids_.clear();
#if GEA_PHONE_LINK_ANCS
		appNames_.clear();
#endif
		// Advertising resumes from the disconnect; with no link, restart now.
		if (started_ && conn == kNoConn) serverStartAdvertising();
	}
	if (bits & kCmdActions) {
		std::deque<std::pair<uint32_t, bool>> actions;
		Platform p;
		{
			std::lock_guard<std::mutex> g(infoLock_);
			actions.swap(actionQueue_);
			p = platform_;
		}
		for (const auto &a : actions) {
			if (p == Platform::Android) {
				sendRelayAction(a.first, a.second);
			}
#if GEA_PHONE_LINK_ANCS
			else if (p == Platform::Ios && cp_.val != 0) {
				CpRequest req{CpRequest::Kind::Action};
				req.uid = a.first;
				req.actionId = a.second ? 0 : 1;
				ESP_LOGI(kTag, "ANCS perform action uid=%u %s", unsigned(a.first), a.second ? "positive" : "negative");
				enqueueCp(std::move(req), true);
			}
#endif
			else {
				ESP_LOGW(kTag, "performAction uid=%u dropped: no ready phone", unsigned(a.first));
			}
		}
#if GEA_PHONE_LINK_ANCS
		pumpCp();
#endif
	}
}

// ---- host task: shared helpers ------------------------------------------------------

void PhoneLinkEsp32::setPlatform(Platform p)
{
	std::lock_guard<std::mutex> g(infoLock_);
	platform_ = p;
}

void PhoneLinkEsp32::setPeerName(const std::string &name)
{
	std::lock_guard<std::mutex> g(infoLock_);
	peerName_ = name;
}

void PhoneLinkEsp32::setPhoneTime(double localEpochMs, const char *source)
{
	if (localEpochMs <= 0) return;
	{
		std::lock_guard<std::mutex> g(infoLock_);
		phoneTimeBase_ = localEpochMs;
		phoneTimeSyncUs_ = esp_timer_get_time();
	}
	// The device clock runs on phone local time (the device has no time zone of
	// its own), matching the local epoch ms carried by every notification.
	struct timeval tv = {};
	tv.tv_sec = static_cast<time_t>(localEpochMs / 1000.0);
	tv.tv_usec = static_cast<suseconds_t>((static_cast<int64_t>(localEpochMs) % 1000) * 1000);
	settimeofday(&tv, nullptr);
	const time_t t = tv.tv_sec;
	struct tm tmv;
	gmtime_r(&t, &tmv);
	ESP_LOGI(kTag, "phone time (%s): %04d-%02d-%02d %02d:%02d:%02d local; system clock set", source,
	         tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

void PhoneLinkEsp32::rememberUid(uint32_t uid)
{
	if (knownUids_.size() >= kMaxKnownUids && !knownUids_.count(uid)) knownUids_.erase(knownUids_.begin());
	knownUids_.insert(uid);
}

void PhoneLinkEsp32::forgetUid(uint32_t uid)
{
	knownUids_.erase(uid);
}

void PhoneLinkEsp32::removeAllKnown()
{
	for (uint32_t uid : knownUids_) {
		Event e;
		e.kind = EventKind::Removed;
		e.uid = uid;
		gea::host::phone_link::post(std::move(e));
	}
	if (!knownUids_.empty()) ESP_LOGI(kTag, "cleared %u known notifications", unsigned(knownUids_.size()));
	knownUids_.clear();
}

void PhoneLinkEsp32::postEvent(Event event)
{
	if (event.kind == EventKind::Removed) {
		forgetUid(event.uid);
	} else {
		rememberUid(event.uid);
	}
	ESP_LOGI(kTag, "event %s uid=%u app=%s \"%s\"",
	         event.kind == EventKind::Added ? "added" : event.kind == EventKind::Modified ? "modified" : "removed",
	         unsigned(event.uid), event.appId.c_str(), event.title.c_str());
	gea::host::phone_link::post(std::move(event));
}

void PhoneLinkEsp32::resetLink()
{
	phoneConn_ = kNoConn;
	securing_ = false;
	ready_ = false;
	encrypted_ = false;
	mtu_ = 23;
	actionsSubscriber_ = kNoConn;
	inbox_.clear();
	inboxActive_ = false;
	{
		std::lock_guard<std::mutex> g(infoLock_);
		platform_ = Platform::None;
		peerName_.clear();
		passkey_.clear();
	}
#if GEA_PHONE_LINK_ANCS
	if (nplReady_) {
		ble_npl_callout_stop(&cpTimeout_);
		ble_npl_callout_stop(&ancsRetry_);
	}
	step_ = Step::Idle;
	attBusy_ = false;
	ancsRetries_ = 0;
	ancsStart_ = ancsEnd_ = 0;
	ns_ = ds_ = cp_ = ChrInfo{};
	nsEnd_ = dsEnd_ = nsCccd_ = dsCccd_ = 0;
	ctsStart_ = ctsEnd_ = 0;
	pendingEnd_ = nullptr;
	cpQueue_.clear();
	cpBusy_ = false;
	cpDiscard_ = false;
	ds_buf_.clear();
	ds_buf_.shrink_to_fit();
	// Events still waiting for an app name go out without one.
	while (!awaitingName_.empty()) {
		Event e = std::move(awaitingName_.front());
		awaitingName_.pop_front();
		if (e.appName.empty()) e.appName = e.appId;
		postEvent(std::move(e));
	}
#endif
}

// ---- host task: GAP hooks ---------------------------------------------------------

bool PhoneLinkEsp32::advertise(uint8_t own_addr_type, ble_gap_event_fn *cb)
{
	if (!started_ || phoneConn_ != kNoConn) return false;

	std::string name;
	{
		std::lock_guard<std::mutex> g(infoLock_);
		name = name_;
	}
	// AD (31 bytes): flags (3) + ANCS solicitation (18) leaves 10 for the name.
	// Scan response: Relay service UUID (18) + name (up to 11 chars).
	const size_t adNameMax = 8;
	const size_t rspNameMax = 11;

	struct ble_hs_adv_fields adv = {};
	adv.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
	adv.sol_uuids128 = &kAncsSvc;
	adv.sol_num_uuids128 = 1;
	adv.name = reinterpret_cast<const uint8_t *>(name.data());
	adv.name_len = static_cast<uint8_t>(name.size() > adNameMax ? adNameMax : name.size());
	adv.name_is_complete = name.size() <= adNameMax;
	int rc = ble_gap_adv_set_fields(&adv);
	if (rc != 0) {
		ESP_LOGE(kTag, "adv_set_fields failed: %d", rc);
		return false;
	}

	struct ble_hs_adv_fields rsp = {};
	rsp.uuids128 = &kRelaySvc;
	rsp.num_uuids128 = 1;
	rsp.uuids128_is_complete = 1;
	rsp.name = reinterpret_cast<const uint8_t *>(name.data());
	rsp.name_len = static_cast<uint8_t>(name.size() > rspNameMax ? rspNameMax : name.size());
	rsp.name_is_complete = name.size() <= rspNameMax;
	rc = ble_gap_adv_rsp_set_fields(&rsp);
	if (rc != 0) {
		ESP_LOGE(kTag, "adv_rsp_set_fields failed: %d", rc);
		return false;
	}

	struct ble_gap_adv_params params = {};
	params.conn_mode = BLE_GAP_CONN_MODE_UND;
	params.disc_mode = BLE_GAP_DISC_MODE_GEN;
	rc = ble_gap_adv_start(own_addr_type, nullptr, BLE_HS_FOREVER, &params, cb, nullptr);
	if (rc == BLE_HS_EALREADY) return true;
	if (rc != 0) {
		ESP_LOGW(kTag, "adv_start failed: %d", rc);
		return false;
	}
	ESP_LOGI(kTag, "advertising as \"%s\" (ANCS solicitation + Relay service)", name.c_str());
	return true;
}

void PhoneLinkEsp32::onConnect(uint16_t conn)
{
	if (!started_) {
		ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
		return;
	}
	if (phoneConn_ != kNoConn) {
		ESP_LOGW(kTag, "second link %d while phone %d is linked; ignoring it", conn, phoneConn_.load());
		return;
	}
	resetLink();
	phoneConn_ = conn;
	struct ble_gap_conn_desc desc;
	if (ble_gap_conn_find(conn, &desc) == 0) {
		const uint8_t *v = desc.peer_id_addr.val;
		ESP_LOGI(kTag, "phone connected: conn=%d peer=%02X:%02X:%02X:%02X:%02X:%02X bonded=%d", conn, v[5], v[4],
		         v[3], v[2], v[1], v[0], desc.sec_state.bonded);
	}
	// Peripheral-initiated security: an iPhone only exposes ANCS on an
	// encrypted, bonded link, and a bonded phone re-encrypts with its LTK.
	const int rc = ble_gap_security_initiate(conn);
	if (rc == 0 || rc == BLE_HS_EALREADY) {
		securing_ = true;
		ESP_LOGI(kTag, "security initiated (pairing)");
	} else {
		ESP_LOGW(kTag, "security_initiate failed: %d", rc);
	}
}

void PhoneLinkEsp32::onDisconnect(uint16_t conn, int reason)
{
	if (conn != phoneConn_) {
		if (conn == actionsSubscriber_) actionsSubscriber_ = kNoConn;
		return;
	}
	ESP_LOGI(kTag, "phone disconnected: conn=%d reason=0x%x", conn, reason);
	resetLink();
	// HidServer restarts advertising right after this hook.
}

void PhoneLinkEsp32::onEncChange(uint16_t conn, int status)
{
	if (conn != phoneConn_) return;
	securing_ = false;
	{
		std::lock_guard<std::mutex> g(infoLock_);
		passkey_.clear();
	}
	if (status != 0) {
		// Typical after forget() on one side only: the phone still holds a bond
		// whose keys this device dropped (or vice versa). The user has to forget
		// the device in the phone's Bluetooth settings and pair again.
		ESP_LOGW(kTag, "encryption failed: status=%d (stale bond? forget the device on the phone)", status);
		return;
	}
	encrypted_ = true;
	struct ble_gap_conn_desc desc;
	if (ble_gap_conn_find(conn, &desc) == 0) {
		ESP_LOGI(kTag, "link encrypted: bonded=%d", desc.sec_state.bonded);
	}
#if GEA_PHONE_LINK_ANCS
	startDiscovery();
#endif
}

void PhoneLinkEsp32::onSubscribe(uint16_t conn, uint16_t attr, bool notify)
{
	if (attr != actionsHandle_ || actionsHandle_ == 0) return;
	if (notify) {
		actionsSubscriber_ = conn;
	} else if (actionsSubscriber_ == conn) {
		actionsSubscriber_ = kNoConn;
	}
	ESP_LOGI(kTag, "Relay Actions %s by conn=%d", notify ? "subscribed" : "unsubscribed", conn);
}

void PhoneLinkEsp32::onMtu(uint16_t conn, uint16_t mtu)
{
	if (conn == phoneConn_) mtu_ = mtu;
}

int PhoneLinkEsp32::onPasskeyAction(const struct ble_gap_event &event)
{
	// The SM runs Just Works (NoInputNoOutput), so this normally never fires;
	// wired for a future display-capable IO setting.
	struct ble_sm_io io = {};
	io.action = event.passkey.params.action;
	char text[8] = {};
	if (io.action == BLE_SM_IOACT_DISP) {
		io.passkey = esp_random() % 1000000;
		std::snprintf(text, sizeof(text), "%06u", unsigned(io.passkey));
	} else if (io.action == BLE_SM_IOACT_NUMCMP) {
		io.numcmp_accept = 1;
		std::snprintf(text, sizeof(text), "%06u", unsigned(event.passkey.params.numcmp));
	} else {
		ESP_LOGW(kTag, "passkey action %d not supported", io.action);
		return 0;
	}
	{
		std::lock_guard<std::mutex> g(infoLock_);
		passkey_ = text;
	}
	securing_ = true;
	ESP_LOGI(kTag, "pairing passkey %s", text);
	ble_sm_inject_io(event.passkey.conn_handle, &io);
	return 0;
}

bool PhoneLinkEsp32::onNotifyRx(const struct ble_gap_event &event)
{
#if GEA_PHONE_LINK_ANCS
	const uint16_t conn = event.notify_rx.conn_handle;
	const uint16_t attr = event.notify_rx.attr_handle;
	if (conn != phoneConn_ || (attr != ns_.val && attr != ds_.val) || attr == 0) return false;
	const uint16_t len = OS_MBUF_PKTLEN(event.notify_rx.om);
	if (len == 0) return true;
	// Small notifications (Notification Source: 8 bytes) stay on the stack; Data
	// Source chunks go straight into the heap reassembly buffer.
	if (attr == ns_.val) {
		uint8_t buf[16];
		const uint16_t n = len > sizeof(buf) ? sizeof(buf) : len;
		os_mbuf_copydata(event.notify_rx.om, 0, n, buf);
		handleNotificationSource(buf, n);
	} else {
		if (!cpBusy_) return true;  // stray data with no request in flight
		if (ds_buf_.size() + len > kDataSourceMax) {
			ESP_LOGW(kTag, "Data Source response over %u bytes; dropping it", unsigned(kDataSourceMax));
			finishCp();
			return true;
		}
		const size_t at = ds_buf_.size();
		ds_buf_.resize(at + len);
		os_mbuf_copydata(event.notify_rx.om, 0, len, &ds_buf_[at]);
		handleDataSource(nullptr, 0);
	}
	return true;
#else
	(void)event;
	return false;
#endif
}

// ---- Relay GATT service (Android) -----------------------------------------------------

int PhoneLinkEsp32::relayAccess(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
	return instance().handleRelayAccess(conn, attr, ctxt, int(reinterpret_cast<intptr_t>(arg)));
}

int PhoneLinkEsp32::handleRelayAccess(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, int which)
{
	(void)attr;
	if (which == 2) {  // Info
		if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_UNLIKELY;
		char info[64];
		const esp_app_desc_t *app = esp_app_get_description();
		std::snprintf(info, sizeof(info), "relay/1;fw=%s", app ? app->version : "0");
		return os_mbuf_append(ctxt->om, info, std::strlen(info)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
	}
	if (which == 1) return BLE_ATT_ERR_READ_NOT_PERMITTED;  // Actions is notify-only
	if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_UNLIKELY;

	// Inbox: [flags][slice]. bit 0 first, bit 1 last.
	const uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
	if (len < 1) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
	uint8_t flags = 0;
	os_mbuf_copydata(ctxt->om, 0, 1, &flags);
	if (phoneConn_ == kNoConn) phoneConn_ = conn;
	if (flags & 0x01) {
		inbox_.clear();
		inboxActive_ = true;
	}
	if (!inboxActive_) return 0;  // continuation of a dropped message
	const uint16_t slice = len - 1;
	if (inbox_.size() + slice > kRelayMessageMax) {
		ESP_LOGW(kTag, "Relay message over %u bytes; dropped", unsigned(kRelayMessageMax));
		inbox_.clear();
		inbox_.shrink_to_fit();
		inboxActive_ = false;
		return 0;
	}
	const size_t at = inbox_.size();
	inbox_.resize(at + slice);
	if (slice) os_mbuf_copydata(ctxt->om, 1, slice, &inbox_[at]);
	if (flags & 0x02) {
		std::string msg;
		msg.swap(inbox_);
		inboxActive_ = false;
		handleRelayMessage(msg);
	}
	return 0;
}

void PhoneLinkEsp32::handleRelayMessage(const std::string &msg)
{
	if (msg.empty()) return;
	const auto *p = reinterpret_cast<const uint8_t *>(msg.data());
	const size_t n = msg.size();
	const uint8_t type = p[0];

	Event e;
	bool hasUid = false;
	uint8_t protocolVersion = 0;
	std::string phoneName;
	uint64_t epochMs = 0;
	bool hasEpoch = false;
	int16_t tzMinutes = 0;

	size_t i = 1;
	while (i + 3 <= n) {
		const uint8_t tag = p[i];
		const uint16_t len = uint16_t(p[i + 1]) | (uint16_t(p[i + 2]) << 8);
		i += 3;
		if (i + len > n) {
			ESP_LOGW(kTag, "Relay TLV tag 0x%02x overruns the message", tag);
			break;
		}
		const uint8_t *v = p + i;
		switch (tag) {
			case 0x01: if (len >= 4) { e.uid = readU32(v); hasUid = true; } break;
			case 0x02: e.appId = clampUtf8(v, len, kShortMax); break;
			case 0x03: e.appName = clampUtf8(v, len, kShortMax); break;
			case 0x04: e.title = clampUtf8(v, len, kTitleMax); break;
			case 0x05: e.subtitle = clampUtf8(v, len, kSubtitleMax); break;
			case 0x06: e.message = clampUtf8(v, len, kMessageMax); break;
			case 0x07: if (len >= 8) e.time = static_cast<double>(readU64(v)); break;
			case 0x08: if (len >= 1) e.category = v[0]; break;
			case 0x09: if (len >= 1) e.flags = v[0]; break;
			case 0x0a: e.positiveLabel = clampUtf8(v, len, kShortMax); break;
			case 0x0b: e.negativeLabel = clampUtf8(v, len, kShortMax); break;
			case 0x0c: if (len >= 2) tzMinutes = static_cast<int16_t>(uint16_t(v[0]) | (uint16_t(v[1]) << 8)); break;
			case 0x0d: if (len >= 8) { epochMs = readU64(v); hasEpoch = true; } break;
			case 0x0e: if (len >= 1) protocolVersion = v[0]; break;
			case 0x0f: phoneName = clampUtf8(v, len, kShortMax); break;
			default: break;  // unknown tags are skipped
		}
		i += len;
	}

	switch (type) {
		case kRelayHello:
			setPlatform(Platform::Android);
			setPeerName(phoneName);
			ready_ = true;
			ESP_LOGI(kTag, "Relay Hello: protocol=%u phone=\"%s\" -> ready (android)", protocolVersion, phoneName.c_str());
			break;
		case kRelayTimeSync:
			if (hasEpoch) {
				ESP_LOGI(kTag, "Relay TimeSync: epochMs=%llu tz=%d min", static_cast<unsigned long long>(epochMs), tzMinutes);
				setPhoneTime(static_cast<double>(epochMs) + double(tzMinutes) * 60000.0, "relay");
			}
			break;
		case kRelayClearAll:
			ESP_LOGI(kTag, "Relay ClearAll");
			removeAllKnown();
			break;
		case kRelayAdded:
		case kRelayModified:
			if (!hasUid) break;
			e.kind = type == kRelayAdded ? EventKind::Added : EventKind::Modified;
			postEvent(std::move(e));
			break;
		case kRelayRemoved:
			if (!hasUid) break;
			e.kind = EventKind::Removed;
			postEvent(std::move(e));
			break;
		default:
			ESP_LOGW(kTag, "Relay message type 0x%02x ignored", type);
			break;
	}
}

void PhoneLinkEsp32::sendRelayAction(uint32_t uid, bool positive)
{
	const uint16_t conn = actionsSubscriber_;
	if (conn == kNoConn || actionsHandle_ == 0) {
		ESP_LOGW(kTag, "Relay action uid=%u dropped: Actions not subscribed", unsigned(uid));
		return;
	}
	const uint8_t pkt[6] = {kRelayPerformAction, uint8_t(uid), uint8_t(uid >> 8), uint8_t(uid >> 16),
	                        uint8_t(uid >> 24), uint8_t(positive ? 0 : 1)};
	struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, sizeof(pkt));
	if (!om) return;
	const int rc = ble_gatts_notify_custom(conn, actionsHandle_, om);
	ESP_LOGI(kTag, "Relay action uid=%u %s notified (rc=%d)", unsigned(uid), positive ? "positive" : "negative", rc);
}

// ---- ANCS client (iPhone) ---------------------------------------------------------------

#if GEA_PHONE_LINK_ANCS

void PhoneLinkEsp32::startDiscovery()
{
	if (phoneConn_ == kNoConn || !encrypted_) return;
	{
		std::lock_guard<std::mutex> g(infoLock_);
		if (platform_ == Platform::Android) return;
	}
	if (attBusy_) return;  // the step in flight continues the chain
	ESP_LOGI(kTag, "ANCS: discovering on conn=%d (attempt %d)", phoneConn_.load(), ancsRetries_ + 1);
	step_ = Step::DiscAncs;
	attBusy_ = true;
	const int rc = ble_gattc_disc_svc_by_uuid(phoneConn_, &kAncsSvc.u, onSvcDisc, this);
	if (rc != 0) {
		attBusy_ = false;
		ESP_LOGW(kTag, "ANCS: disc_svc_by_uuid failed: %d", rc);
		scheduleAncsRetry();
	}
}

void PhoneLinkEsp32::scheduleAncsRetry()
{
	step_ = Step::Idle;
	{
		std::lock_guard<std::mutex> g(infoLock_);
		if (platform_ == Platform::Android) return;
	}
	if (++ancsRetries_ > kAncsMaxRetries) {
		ESP_LOGI(kTag, "ANCS: not offered by this peer; waiting for a Relay Hello");
		return;
	}
	ble_npl_callout_reset(&ancsRetry_, ble_npl_time_ms_to_ticks32(kAncsRetryMs));
}

void PhoneLinkEsp32::ancsRetryTrampoline(struct ble_npl_event *ev)
{
	auto *self = static_cast<PhoneLinkEsp32 *>(ble_npl_event_get_arg(ev));
	if (self->step_ == Step::Idle) self->startDiscovery();
}

int PhoneLinkEsp32::onSvcDisc(uint16_t conn, const struct ble_gatt_error *error, const struct ble_gatt_svc *svc, void *arg)
{
	auto *self = static_cast<PhoneLinkEsp32 *>(arg);
	if (conn != self->phoneConn_) return 0;
	if (error->status == 0 && svc) {
		if (self->step_ == Step::DiscAncs) {
			self->ancsStart_ = svc->start_handle;
			self->ancsEnd_ = svc->end_handle;
		} else if (self->step_ == Step::DiscCts) {
			self->ctsStart_ = svc->start_handle;
			self->ctsEnd_ = svc->end_handle;
		}
		return 0;
	}
	// BLE_HS_EDONE (or an error, e.g. ATT "attribute not found"): the walk ended.
	self->attBusy_ = false;
	if (self->step_ == Step::DiscAncs) {
		if (self->ancsStart_ == 0) {
			ESP_LOGI(kTag, "ANCS: service not found (status=%d)", error->status);
			self->scheduleAncsRetry();
			return 0;
		}
		ESP_LOGI(kTag, "ANCS: service found, handles %u-%u", self->ancsStart_, self->ancsEnd_);
		self->setPlatform(Platform::Ios);
		self->step_ = Step::DiscAncsChrs;
	} else if (self->step_ == Step::DiscCts) {
		self->step_ = self->ctsStart_ ? Step::ReadCurrentTime : Step::ReadDeviceName;
		if (!self->ctsStart_) ESP_LOGI(kTag, "CTS: not offered");
	}
	self->advance();
	return 0;
}

int PhoneLinkEsp32::onChrDisc(uint16_t conn, const struct ble_gatt_error *error, const struct ble_gatt_chr *chr, void *arg)
{
	auto *self = static_cast<PhoneLinkEsp32 *>(arg);
	if (conn != self->phoneConn_) return 0;
	if (error->status == 0 && chr) {
		// A characteristic ends right before the next declaration.
		if (self->pendingEnd_) {
			*self->pendingEnd_ = chr->def_handle - 1;
			self->pendingEnd_ = nullptr;
		}
		if (ble_uuid_cmp(&chr->uuid.u, &kAncsNotificationSource.u) == 0) {
			self->ns_ = {chr->def_handle, chr->val_handle};
			self->pendingEnd_ = &self->nsEnd_;
		} else if (ble_uuid_cmp(&chr->uuid.u, &kAncsDataSource.u) == 0) {
			self->ds_ = {chr->def_handle, chr->val_handle};
			self->pendingEnd_ = &self->dsEnd_;
		} else if (ble_uuid_cmp(&chr->uuid.u, &kAncsControlPoint.u) == 0) {
			self->cp_ = {chr->def_handle, chr->val_handle};
		}
		return 0;
	}
	self->attBusy_ = false;
	if (self->pendingEnd_) {
		*self->pendingEnd_ = self->ancsEnd_;
		self->pendingEnd_ = nullptr;
	}
	if (!self->ns_.val || !self->ds_.val || !self->cp_.val) {
		ESP_LOGW(kTag, "ANCS: characteristics incomplete (ns=%u ds=%u cp=%u)", self->ns_.val, self->ds_.val, self->cp_.val);
		self->scheduleAncsRetry();
		return 0;
	}
	ESP_LOGI(kTag, "ANCS: ns=%u ds=%u cp=%u", self->ns_.val, self->ds_.val, self->cp_.val);
	// Data Source first: subscribing to the Notification Source replays every
	// existing notification, and their attribute responses arrive on DS.
	self->step_ = Step::DiscDataSourceDsc;
	self->advance();
	return 0;
}

int PhoneLinkEsp32::onDscDisc(uint16_t conn, const struct ble_gatt_error *error, uint16_t chr_val,
                              const struct ble_gatt_dsc *dsc, void *arg)
{
	(void)chr_val;
	auto *self = static_cast<PhoneLinkEsp32 *>(arg);
	if (conn != self->phoneConn_) return 0;
	if (error->status == 0 && dsc) {
		if (ble_uuid_cmp(&dsc->uuid.u, &kCccd.u) == 0) {
			if (self->step_ == Step::DiscDataSourceDsc) self->dsCccd_ = dsc->handle;
			if (self->step_ == Step::DiscNotificationSourceDsc) self->nsCccd_ = dsc->handle;
		}
		return 0;
	}
	self->attBusy_ = false;
	if (self->step_ == Step::DiscDataSourceDsc) {
		if (!self->dsCccd_) self->dsCccd_ = self->ds_.val + 1;
		self->step_ = Step::SubscribeDataSource;
	} else if (self->step_ == Step::DiscNotificationSourceDsc) {
		if (!self->nsCccd_) self->nsCccd_ = self->ns_.val + 1;
		self->step_ = Step::SubscribeNotificationSource;
	}
	self->advance();
	return 0;
}

int PhoneLinkEsp32::onAttr(uint16_t conn, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg)
{
	auto *self = static_cast<PhoneLinkEsp32 *>(arg);
	if (conn != self->phoneConn_) return 0;
	const Step step = self->step_;

	if (step == Step::SubscribeDataSource || step == Step::SubscribeNotificationSource) {
		self->attBusy_ = false;
		if (error->status != 0) {
			ESP_LOGW(kTag, "ANCS: CCCD write failed (step=%d status=%d)", int(step), error->status);
			self->scheduleAncsRetry();
			return 0;
		}
		if (step == Step::SubscribeDataSource) {
			ESP_LOGI(kTag, "ANCS: Data Source subscribed");
			self->step_ = Step::DiscNotificationSourceDsc;
		} else {
			ESP_LOGI(kTag, "ANCS: Notification Source subscribed -> ready (ios)");
			// Notification UIDs belong to the previous session; the phone replays
			// what is still active right after this subscription.
			self->removeAllKnown();
			self->ready_ = true;
			ESP_LOGI(kTag, "host task stack high water: %u bytes", unsigned(uxTaskGetStackHighWaterMark(nullptr)));
			self->step_ = Step::DiscCts;
		}
		self->advance();
		return 0;
	}

	// Reads (by UUID): one callback per attribute, then BLE_HS_EDONE / error.
	if (error->status == 0 && attr && attr->om) {
		uint8_t buf[kShortMax];
		uint16_t n = OS_MBUF_PKTLEN(attr->om);
		if (n > sizeof(buf)) n = sizeof(buf);
		os_mbuf_copydata(attr->om, 0, n, buf);
		if (step == Step::ReadCurrentTime && n >= 7) {
			const int year = buf[0] | (buf[1] << 8);
			const double fraction = n >= 9 ? double(buf[8]) * 1000.0 / 256.0 : 0;
			const double t = civilToEpochMs(year, buf[2], buf[3], buf[4], buf[5], buf[6]);
			if (t > 0) self->setPhoneTime(t + fraction, "cts");
		} else if (step == Step::ReadLocalTimeInfo && n >= 2) {
			const int tzQuarters = static_cast<int8_t>(buf[0]);
			ESP_LOGI(kTag, "CTS local time info: tz=%d min dst=%d min", tzQuarters * 15, buf[1] == 255 ? -1 : buf[1] * 15);
		} else if (step == Step::ReadDeviceName) {
			std::string name = clampUtf8(buf, n, kShortMax);
			ESP_LOGI(kTag, "peer name \"%s\"", name.c_str());
			self->setPeerName(name);
		}
		return 0;
	}
	self->attBusy_ = false;
	switch (step) {
		case Step::ReadCurrentTime: self->step_ = Step::ReadLocalTimeInfo; break;
		case Step::ReadLocalTimeInfo: self->step_ = Step::ReadDeviceName; break;
		case Step::ReadDeviceName: self->step_ = Step::Done; break;
		default: break;
	}
	self->advance();
	return 0;
}

void PhoneLinkEsp32::advance()
{
	if (phoneConn_ == kNoConn || attBusy_) return;
	const uint16_t conn = phoneConn_;
	int rc = 0;
	attBusy_ = true;
	switch (step_) {
		case Step::DiscAncsChrs:
			rc = ble_gattc_disc_all_chrs(conn, ancsStart_, ancsEnd_, onChrDisc, this);
			break;
		case Step::DiscDataSourceDsc:
			rc = dsEnd_ > ds_.val ? ble_gattc_disc_all_dscs(conn, ds_.val, dsEnd_, onDscDisc, this) : BLE_HS_ENOENT;
			if (rc == BLE_HS_ENOENT) {
				attBusy_ = false;
				dsCccd_ = ds_.val + 1;
				step_ = Step::SubscribeDataSource;
				advance();
				return;
			}
			break;
		case Step::DiscNotificationSourceDsc:
			rc = nsEnd_ > ns_.val ? ble_gattc_disc_all_dscs(conn, ns_.val, nsEnd_, onDscDisc, this) : BLE_HS_ENOENT;
			if (rc == BLE_HS_ENOENT) {
				attBusy_ = false;
				nsCccd_ = ns_.val + 1;
				step_ = Step::SubscribeNotificationSource;
				advance();
				return;
			}
			break;
		case Step::SubscribeDataSource:
		case Step::SubscribeNotificationSource: {
			static const uint8_t enable[2] = {0x01, 0x00};
			const uint16_t h = step_ == Step::SubscribeDataSource ? dsCccd_ : nsCccd_;
			rc = ble_gattc_write_flat(conn, h, enable, sizeof(enable), onAttr, this);
			break;
		}
		case Step::DiscCts:
			rc = ble_gattc_disc_svc_by_uuid(conn, &kCtsSvc.u, onSvcDisc, this);
			break;
		case Step::ReadCurrentTime:
			rc = ble_gattc_read_by_uuid(conn, ctsStart_, ctsEnd_, &kCtsCurrentTime.u, onAttr, this);
			break;
		case Step::ReadLocalTimeInfo:
			rc = ble_gattc_read_by_uuid(conn, ctsStart_, ctsEnd_, &kCtsLocalTimeInfo.u, onAttr, this);
			break;
		case Step::ReadDeviceName:
			rc = ble_gattc_read_by_uuid(conn, 1, 0xFFFF, &kGapDeviceName.u, onAttr, this);
			break;
		case Step::Done:
		case Step::Idle:
		default:
			attBusy_ = false;
			pumpCp();
			return;
	}
	if (rc != 0) {
		attBusy_ = false;
		ESP_LOGW(kTag, "ANCS: step %d failed to start: %d", int(step_), rc);
		if (step_ >= Step::DiscCts) {
			// Time and name are best-effort.
			step_ = Step::Done;
			pumpCp();
		} else {
			scheduleAncsRetry();
		}
	}
}

void PhoneLinkEsp32::handleNotificationSource(const uint8_t *p, uint16_t len)
{
	if (len < 8) return;
	const uint8_t eventId = p[0];
	const uint8_t flags = p[1];
	const uint8_t category = p[2];
	const uint32_t uid = readU32(p + 4);
	if (eventId == 2) {  // Removed: post now, and drop anything pending for it
		for (auto it = cpQueue_.begin(); it != cpQueue_.end();) {
			if (it->kind == CpRequest::Kind::NotificationAttributes && it->uid == uid) it = cpQueue_.erase(it);
			else ++it;
		}
		for (auto it = awaitingName_.begin(); it != awaitingName_.end();) {
			if (it->uid == uid) it = awaitingName_.erase(it);
			else ++it;
		}
		if (cpBusy_ && cpCurrent_.kind == CpRequest::Kind::NotificationAttributes && cpCurrent_.uid == uid) {
			cpDiscard_ = true;
		}
		Event e;
		e.kind = EventKind::Removed;
		e.uid = uid;
		e.category = category;
		e.flags = flags;
		postEvent(std::move(e));
		return;
	}
	if (eventId > 2) return;
	// A Modified while the Added is still queued just refreshes that request.
	for (auto &q : cpQueue_) {
		if (q.kind == CpRequest::Kind::NotificationAttributes && q.uid == uid) {
			q.flags = flags;
			q.category = category;
			return;
		}
	}
	CpRequest req{CpRequest::Kind::NotificationAttributes};
	req.uid = uid;
	req.eventKind = eventId == 0 ? EventKind::Added : EventKind::Modified;
	req.flags = flags;
	req.category = category;
	enqueueCp(std::move(req), false);
	pumpCp();
}

void PhoneLinkEsp32::enqueueCp(CpRequest req, bool front)
{
	if (cpQueue_.size() >= kMaxCpQueue) {
		ESP_LOGW(kTag, "ANCS request queue full; dropping the oldest");
		cpQueue_.pop_front();
	}
	if (front) cpQueue_.push_front(std::move(req));
	else cpQueue_.push_back(std::move(req));
}

bool PhoneLinkEsp32::writeCp(const uint8_t *data, uint16_t len)
{
	const uint16_t conn = phoneConn_;
	int rc;
	if (len + 3 <= ble_att_mtu(conn)) {
		rc = ble_gattc_write_flat(conn, cp_.val, data, len, onCpWrite, this);
	} else {
		struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
		rc = om ? ble_gattc_write_long(conn, cp_.val, 0, om, onCpWrite, this) : BLE_HS_ENOMEM;
	}
	if (rc != 0) ESP_LOGW(kTag, "ANCS: control point write failed to start: %d", rc);
	return rc == 0;
}

void PhoneLinkEsp32::pumpCp()
{
	// The control point shares the one ATT bearer with the discovery chain, so
	// it waits for any request in flight; it also waits for the previous
	// request's Data Source response (one request in flight, as ANCS expects).
	while (!cpBusy_ && !attBusy_ && !cpQueue_.empty() && cp_.val && ready_ && phoneConn_ != kNoConn) {
		CpRequest req = std::move(cpQueue_.front());
		cpQueue_.pop_front();
		uint8_t cmd[160];
		uint16_t n = 0;
		switch (req.kind) {
			case CpRequest::Kind::NotificationAttributes: {
				cmd[n++] = kCmdGetNotificationAttributes;
				for (int i = 0; i < 4; i++) cmd[n++] = uint8_t(req.uid >> (8 * i));
				auto withLen = [&](uint8_t id, uint16_t max) {
					cmd[n++] = id;
					cmd[n++] = uint8_t(max);
					cmd[n++] = uint8_t(max >> 8);
				};
				cmd[n++] = kAttrAppIdentifier;
				withLen(kAttrTitle, kTitleMax);
				withLen(kAttrSubtitle, kSubtitleMax);
				withLen(kAttrMessage, kMessageMax);
				cmd[n++] = kAttrDate;
				cmd[n++] = kAttrPositiveLabel;
				cmd[n++] = kAttrNegativeLabel;
				break;
			}
			case CpRequest::Kind::AppAttributes: {
				cmd[n++] = kCmdGetAppAttributes;
				const size_t idLen = req.appId.size() > 120 ? 120 : req.appId.size();
				std::memcpy(cmd + n, req.appId.data(), idLen);
				n += idLen;
				cmd[n++] = 0;
				cmd[n++] = kAppAttrDisplayName;
				break;
			}
			case CpRequest::Kind::Action:
				cmd[n++] = kCmdPerformNotificationAction;
				for (int i = 0; i < 4; i++) cmd[n++] = uint8_t(req.uid >> (8 * i));
				cmd[n++] = req.actionId;
				break;
		}
		cpCurrent_ = std::move(req);
		cpDiscard_ = false;
		ds_buf_.clear();
		if (!writeCp(cmd, n)) {
			if (cpCurrent_.kind == CpRequest::Kind::AppAttributes) {
				cacheAppName(cpCurrent_.appId, cpCurrent_.appId);
				flushAwaitingName();
			}
			continue;
		}
		attBusy_ = true;
		cpBusy_ = true;
		ble_npl_callout_reset(&cpTimeout_, ble_npl_time_ms_to_ticks32(kCpTimeoutMs));
	}
}

int PhoneLinkEsp32::onCpWrite(uint16_t conn, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg)
{
	(void)attr;
	auto *self = static_cast<PhoneLinkEsp32 *>(arg);
	if (conn != self->phoneConn_) return 0;
	self->attBusy_ = false;
	if (error->status != 0) {
		// 0xA1 unknown command, 0xA2 invalid command, 0xA3 invalid parameter
		// (the notification is gone), 0xA4 action failed.
		ESP_LOGW(kTag, "ANCS: control point error 0x%x (cmd kind=%d uid=%u)", error->status - BLE_HS_ERR_ATT_BASE,
		         int(self->cpCurrent_.kind), unsigned(self->cpCurrent_.uid));
		if (self->cpCurrent_.kind == CpRequest::Kind::AppAttributes) {
			self->cacheAppName(self->cpCurrent_.appId, self->cpCurrent_.appId);
		}
		self->finishCp();
		return 0;
	}
	if (self->cpCurrent_.kind == CpRequest::Kind::Action) {
		self->finishCp();  // no Data Source response
		return 0;
	}
	// Data may already be complete (notifications can precede the write response).
	self->handleDataSource(nullptr, 0);
	if (self->cpBusy_) return 0;
	self->pumpCp();
	return 0;
}

void PhoneLinkEsp32::cpTimeoutTrampoline(struct ble_npl_event *ev)
{
	auto *self = static_cast<PhoneLinkEsp32 *>(ble_npl_event_get_arg(ev));
	if (!self->cpBusy_) return;
	ESP_LOGW(kTag, "ANCS: request timed out (kind=%d uid=%u, %u bytes)", int(self->cpCurrent_.kind),
	         unsigned(self->cpCurrent_.uid), unsigned(self->ds_buf_.size()));
	if (self->cpCurrent_.kind == CpRequest::Kind::AppAttributes) {
		self->cacheAppName(self->cpCurrent_.appId, self->cpCurrent_.appId);
	}
	self->attBusy_ = false;
	self->finishCp();
}

void PhoneLinkEsp32::finishCp()
{
	ble_npl_callout_stop(&cpTimeout_);
	const bool wasApp = cpCurrent_.kind == CpRequest::Kind::AppAttributes;
	cpBusy_ = false;
	cpDiscard_ = false;
	ds_buf_.clear();
	if (ds_buf_.capacity() > 1024) ds_buf_.shrink_to_fit();
	if (wasApp) flushAwaitingName();
	if (!attBusy_) pumpCp();
}

void PhoneLinkEsp32::handleDataSource(const uint8_t *p, uint16_t len)
{
	(void)p;
	(void)len;
	if (!cpBusy_ || ds_buf_.empty()) return;
	bool complete = false;
	if (cpCurrent_.kind == CpRequest::Kind::NotificationAttributes) complete = tryParseNotificationAttributes();
	else if (cpCurrent_.kind == CpRequest::Kind::AppAttributes) complete = tryParseAppAttributes();
	if (complete) finishCp();
}

bool PhoneLinkEsp32::tryParseNotificationAttributes()
{
	const auto *b = reinterpret_cast<const uint8_t *>(ds_buf_.data());
	const size_t n = ds_buf_.size();
	if (n < 5) return false;
	if (b[0] != kCmdGetNotificationAttributes || readU32(b + 1) != cpCurrent_.uid) {
		ESP_LOGW(kTag, "ANCS: unexpected Data Source header (cmd=%u)", b[0]);
		cpDiscard_ = true;
		return true;
	}
	// Walk the tuples; incomplete until all requested attributes are present.
	struct Span { size_t at = 0; uint16_t len = 0; bool seen = false; } attrs[8];
	size_t i = 5;
	int count = 0;
	while (count < kNotificationAttrCount) {
		if (i + 3 > n) return false;
		const uint8_t id = b[i];
		const uint16_t len = uint16_t(b[i + 1]) | (uint16_t(b[i + 2]) << 8);
		if (i + 3 + len > n) return false;
		if (id < 8) attrs[id] = {i + 3, len, true};
		i += 3 + len;
		count++;
	}
	if (cpDiscard_) return true;

	auto str = [&](uint8_t id, size_t max) {
		return attrs[id].seen ? clampUtf8(b + attrs[id].at, attrs[id].len, max) : std::string();
	};
	Event e;
	e.kind = cpCurrent_.eventKind;
	e.uid = cpCurrent_.uid;
	e.category = cpCurrent_.category;
	e.flags = cpCurrent_.flags;
	e.appId = str(kAttrAppIdentifier, kShortMax);
	e.title = str(kAttrTitle, kTitleMax);
	e.subtitle = str(kAttrSubtitle, kSubtitleMax);
	e.message = str(kAttrMessage, kMessageMax);
	e.time = parseAncsDate(str(kAttrDate, 32));
	e.positiveLabel = str(kAttrPositiveLabel, kShortMax);
	e.negativeLabel = str(kAttrNegativeLabel, kShortMax);
	deliverWithAppName(std::move(e));
	return true;
}

bool PhoneLinkEsp32::tryParseAppAttributes()
{
	const auto *b = reinterpret_cast<const uint8_t *>(ds_buf_.data());
	const size_t n = ds_buf_.size();
	if (n < 2) return false;
	if (b[0] != kCmdGetAppAttributes) {
		cacheAppName(cpCurrent_.appId, cpCurrent_.appId);
		return true;
	}
	size_t i = 1;
	while (i < n && b[i] != 0) i++;
	if (i >= n) return false;
	i++;  // NUL
	if (i + 3 > n) return false;
	const uint16_t len = uint16_t(b[i + 1]) | (uint16_t(b[i + 2]) << 8);
	if (i + 3 + len > n) return false;
	std::string name = clampUtf8(b + i + 3, len, kShortMax);
	ESP_LOGI(kTag, "ANCS: app %s is \"%s\"", cpCurrent_.appId.c_str(), name.c_str());
	cacheAppName(cpCurrent_.appId, name.empty() ? cpCurrent_.appId : name);
	return true;
}

bool PhoneLinkEsp32::appNameKnown(const std::string &appId, std::string &out) const
{
	auto it = appNames_.find(appId);
	if (it == appNames_.end()) return false;
	out = it->second;
	return true;
}

void PhoneLinkEsp32::cacheAppName(const std::string &appId, const std::string &name)
{
	if (appNames_.size() >= kMaxAppNames && !appNames_.count(appId)) appNames_.erase(appNames_.begin());
	appNames_[appId] = name;
}

void PhoneLinkEsp32::deliverWithAppName(Event event)
{
	std::string name;
	if (event.appId.empty()) {
		postEvent(std::move(event));
		return;
	}
	const bool known = appNameKnown(event.appId, name);
	if (known && awaitingName_.empty()) {
		event.appName = name;
		postEvent(std::move(event));
		return;
	}
	const std::string appId = event.appId;
	if (awaitingName_.size() >= kMaxAwaitingName) {
		Event old = std::move(awaitingName_.front());
		awaitingName_.pop_front();
		if (old.appName.empty()) old.appName = old.appId;
		postEvent(std::move(old));
	}
	awaitingName_.push_back(std::move(event));
	if (known) {
		flushAwaitingName();
		return;
	}
	bool requested = cpBusy_ && cpCurrent_.kind == CpRequest::Kind::AppAttributes && cpCurrent_.appId == appId;
	for (const auto &q : cpQueue_) {
		if (q.kind == CpRequest::Kind::AppAttributes && q.appId == appId) requested = true;
	}
	if (!requested) {
		CpRequest req{CpRequest::Kind::AppAttributes};
		req.appId = appId;
		enqueueCp(std::move(req), true);
	}
}

void PhoneLinkEsp32::flushAwaitingName()
{
	// Keep arrival order: post from the front while names are known.
	std::string name;
	while (!awaitingName_.empty() && appNameKnown(awaitingName_.front().appId, name)) {
		Event e = std::move(awaitingName_.front());
		awaitingName_.pop_front();
		e.appName = name;
		postEvent(std::move(e));
	}
}

#endif  // GEA_PHONE_LINK_ANCS

}  // namespace

void registerPhoneLinkDriver()
{
	auto &driver = PhoneLinkEsp32::instance();
	setPeripheralExtension(&driver);
	gea::host::setPhoneLinkDriver(&driver);
}

}  // namespace gea::targets::esp32::ble
