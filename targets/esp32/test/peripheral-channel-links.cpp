// Switching between two apps that open the same peripheral data channel (same
// UUIDs, same security): no subscription made under one app, or while the
// channel was closed, may reach the next. The link rules
// (peripheral_channel_links.h), the stored-subscription cleanup loop and the
// decisions around it (stored_subscriptions.h) are the driver's own code;
// around them, Driver repeats what ble_hid.cpp does with them, one method per
// driver path, and Nimble models what NimBLE does with CCCDs: a subscribe
// event only when the flags change, a bonded link's CCCD stored by value
// handle after that event and when it bonds, and restored (with an event)
// when a bond reconnects. Its store can be made to fail deletions.
#include "../connectivity/peripheral_channel_links.h"
#include "../connectivity/stored_subscriptions.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <vector>

namespace {

using gea::targets::esp32::ble::cleanupFrom;
using gea::targets::esp32::ble::forgetStoredSubscriptions;
using gea::targets::esp32::ble::layoutCleanupFrom;
using gea::targets::esp32::ble::recordedChannelStart;
using gea::targets::esp32::ble::restoredTrusted;
using gea::targets::esp32::ble::StoredBatch;
using gea::targets::esp32::ble::StoredDelete;
using Links = gea::targets::esp32::ble::PeripheralChannelLinks<4>;

// The table: HID (a lower characteristic, not the channel's), then the
// channel's service, last.
constexpr uint16_t kHidReport = 20;
constexpr uint16_t kChannelStart = 38;
constexpr uint16_t kNotify = 40;

struct Driver;

struct Nimble {
	struct Link {
		int peer;
		bool bonded;
		bool cccd;  // on the channel's notify characteristic
	};
	struct Stored {
		int peer;
		uint16_t handle;
	};
	Driver *driver = nullptr;
	uint16_t nextConn = 1;
	std::map<uint16_t, Link> links;
	std::vector<Stored> stored;
	std::deque<uint16_t> terminating;  // DISCONNECTs to come
	std::map<uint16_t, int> received;  // notifications per link
	bool deletionsFail = false;
	uint16_t notify = kNotify;  // where the channel's notify characteristic is

	uint16_t connect(int peer, bool bonded);
	void writeCccd(uint16_t conn, bool on);
	void bond(uint16_t conn);
	void disconnect(uint16_t conn);
	// The link is gone without a DISCONNECT event.
	void lose(uint16_t conn) { links.erase(conn); }
	bool terminate(uint16_t conn)  // false: BLE_HS_ENOTCONN
	{
		if (!links.count(conn)) return false;
		terminating.push_back(conn);
		return true;
	}
	bool up(uint16_t conn) const { return links.count(conn) != 0; }

	bool isStored(int peer, uint16_t handle) const
	{
		for (const Stored &s : stored) {
			if (s.peer == peer && s.handle == handle) return true;
		}
		return false;
	}
	void store(int peer, uint16_t handle)
	{
		if (!isStored(peer, handle)) stored.push_back({peer, handle});
	}
	StoredDelete unstore(int peer, uint16_t handle)
	{
		for (auto it = stored.begin(); it != stored.end(); ++it) {
			if (it->peer != peer || it->handle != handle) continue;
			if (deletionsFail) return StoredDelete::Failed;
			stored.erase(it);
			return StoredDelete::Removed;
		}
		return StoredDelete::Absent;
	}
};

// ble_hid.cpp around the channel.
struct Driver {
	Nimble &ble;
	Links links;
	bool open = false;
	bool forgetStored = false;    // peripheralForgetStored_
	uint16_t staleFrom = 0;       // storedStaleFrom_
	bool layoutChecked = false;   // storedChannelSubscriptionsChecked_
	uint16_t &nvsChannelStart;    // NVS gatt_chan_start, across boots
	std::deque<std::function<void()>> hostQueue;  // NimBLE's default event queue

	Driver(Nimble &b, uint16_t &nvs) : ble(b), nvsChannelStart(nvs) { b.driver = this; }

	// forgetStoredSubscriptions(from, 0xFFFF).
	bool forgetStoredFrom(uint16_t from)
	{
		using Key = Nimble::Stored;
		int forgotten = 0;
		return forgetStoredSubscriptions<Key>(
		    from, 0xFFFF,
		    [this](StoredBatch<Key> &batch) {
			    for (const Key &s : ble.stored) {
				    if (batch.offer(s.handle, s)) break;
			    }
			    return 0;
		    },
		    [this](const Key &key) { return ble.unstore(key.peer, key.handle); }, forgotten);
	}

	// cleanStoredSubscriptions().
	bool cleanStored(uint16_t from)
	{
		from = cleanupFrom(from, staleFrom);
		if (from == 0) return true;
		if (forgetStoredFrom(from)) {
			staleFrom = 0;
			if (links.dropRefused()) post();
			return true;
		}
		staleFrom = from;
		return false;
	}

	// noteGattLayout(), with the channel's service registered at
	// `channelStart` (0: none).
	void noteGattLayout(bool tableChanged, uint16_t channelStart)
	{
		const bool boot = !layoutChecked;
		layoutChecked = true;
		const bool clean = cleanStored(layoutCleanupFrom(boot, tableChanged, nvsChannelStart, channelStart));
		nvsChannelStart = recordedChannelStart(clean, channelStart, staleFrom);
	}

	void boot() { noteGattLayout(false, kChannelStart); }

	void post() { hostQueue.push_back([this] { runPeripheralEvent(); }); }

	// peripheralChannelOpen() when the table already holds this service.
	void openChannel()
	{
		open = true;
		links.opened();
		post();
	}

	// peripheralChannelClose().
	void closeChannel()
	{
		const bool wasOpen = open;
		open = false;
		const bool drop = links.close();
		if (wasOpen) forgetStored = true;
		if (wasOpen || drop) post();
	}

	// runPeripheralEvent().
	void runPeripheralEvent()
	{
		const bool fs = forgetStored;
		if (fs || staleFrom != 0) cleanStored(fs ? ble.notify : 0);
		if (fs) forgetStored = false;
		uint16_t drop[4];
		const int n = links.dropList(drop);
		for (int i = 0; i < n; i++) {
			if (!ble.terminate(drop[i])) forgetLink(drop[i]);  // BLE_HS_ENOTCONN
		}
	}

	// BLE_GAP_EVENT_SUBSCRIBE -> peripheralSubscribe().
	void onSubscribe(uint16_t conn, bool on, bool restored)
	{
		const bool trusted = !restored || restoredTrusted(staleFrom, ble.notify);
		const bool openNow = open && !(restored && forgetStored);
		if (links.subscribe(conn, on, openNow, trusted) == Links::Subscription::Drop) post();
	}

	// BLE_GAP_EVENT_DISCONNECT -> peripheralLinkDisconnected(), then
	// forgetLinkState() -> peripheralForgetLink().
	void onDisconnect(uint16_t conn, int peer)
	{
		if (links.dropping(conn)) {
			if (ble.unstore(peer, ble.notify) == StoredDelete::Failed) staleFrom = cleanupFrom(ble.notify, staleFrom);
			links.forget(conn);
		}
		forgetLink(conn);
	}

	// peripheralForgetLink().
	void forgetLink(uint16_t conn)
	{
		if (links.forget(conn)) cleanStored(ble.notify);
	}

	// handlePeripheralAccess() for the write characteristic.
	bool write(uint16_t conn) { return links.write(conn, open); }

	bool bound() const { return open && links.anySubscriber(); }

	// peripheralChannelSend().
	bool send()
	{
		if (!open) return false;
		uint16_t conns[4];
		const int n = links.subscriberList(conns);
		bool sent = false;
		for (int i = 0; i < n; i++) {
			if (!ble.up(conns[i])) continue;
			ble.received[conns[i]]++;
			sent = true;
		}
		return sent;
	}

	// The host task runs what was posted, and the links it terminated go.
	void pump()
	{
		while (!hostQueue.empty() || !ble.terminating.empty()) {
			while (!hostQueue.empty()) {
				auto event = hostQueue.front();
				hostQueue.pop_front();
				event();
			}
			while (!ble.terminating.empty()) {
				const uint16_t conn = ble.terminating.front();
				ble.terminating.pop_front();
				ble.disconnect(conn);
			}
		}
	}
};

uint16_t Nimble::connect(int peer, bool bonded)
{
	const uint16_t conn = nextConn++;
	driver->forgetLink(conn);  // forgetLinkState() at CONNECT: the handle is new
	links[conn] = {peer, bonded, false};
	// ble_gatts_bonding_restored(), once the bonded link is encrypted.
	if (bonded && isStored(peer, notify)) {
		links[conn].cccd = true;
		driver->onSubscribe(conn, true, true);
	}
	return conn;
}

void Nimble::writeCccd(uint16_t conn, bool on)
{
	Link &link = links.at(conn);
	const bool changed = link.cccd != on;
	link.cccd = on;
	// ble_gatts_clt_cfg_access(): the event first, and only on a change...
	if (changed) driver->onSubscribe(conn, on, false);
	// ...then the store.
	if (link.bonded) {
		if (on) store(link.peer, notify);
		else unstore(link.peer, notify);
	}
}

void Nimble::bond(uint16_t conn)
{
	Link &link = links.at(conn);
	link.bonded = true;
	if (link.cccd) store(link.peer, notify);  // ble_gatts_bonding_established()
}

void Nimble::disconnect(uint16_t conn)
{
	auto it = links.find(conn);
	if (it == links.end()) return;
	const int peer = it->second.peer;
	links.erase(it);
	driver->onDisconnect(conn, peer);
}

// App A's peer stays subscribed to nothing once app B opens the same channel.
void liveSubscriberDoesNotCarryOver()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	const uint16_t phone = ble.connect(1, false);
	ble.writeCccd(phone, true);
	assert(d.bound());
	assert(d.send() && ble.received[phone] == 1);

	d.closeChannel();
	d.openChannel();  // app B, before the host task ran
	assert(!d.bound());
	assert(!d.send());
	assert(!d.write(phone));
	d.pump();
	assert(!ble.up(phone));  // dropped

	const uint16_t again = ble.connect(1, false);
	assert(!d.bound() && !d.send());
	ble.writeCccd(again, true);  // a fresh subscription
	assert(d.bound() && d.send() && ble.received[again] == 1);
}

// A central that subscribes while the channel is closed gets nothing of the
// next app's, whether or not its drop has finished when that app opens.
void closedIntervalSubscriptionIsNotAdopted(bool openBeforeDrop)
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	const uint16_t bystander = ble.connect(2, false);  // connected, never used the channel

	d.closeChannel();
	d.pump();
	assert(ble.up(bystander));  // not a peer: closing left it alone
	ble.writeCccd(bystander, true);  // subscribes to the closed channel
	if (!openBeforeDrop) d.pump();
	d.openChannel();
	assert(!d.bound());
	assert(!d.send() && ble.received[bystander] == 0);
	assert(ble.up(bystander) == openBeforeDrop);
	if (openBeforeDrop) assert(!d.write(bystander));  // still leaving
	// Its CCCD is still set: the same write again changes nothing, so NimBLE
	// reports nothing; it could never subscribe afresh on this link.
	if (ble.up(bystander)) ble.writeCccd(bystander, true);
	assert(!d.bound());
	d.pump();
	assert(!ble.up(bystander));  // dropped instead

	const uint16_t again = ble.connect(2, false);
	assert(!d.bound() && !d.send());
	ble.writeCccd(again, true);
	assert(d.bound() && d.send() && ble.received[again] == 1);
}

// A bonded phone subscribed under app A is not restored under app B; under
// app B, its own bonded subscription is restored as usual.
void bondedReconnectIsNotRestoredAcrossApps()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(3, false);
	ble.bond(phone);
	ble.writeCccd(phone, true);
	assert(ble.isStored(3, kNotify));

	// Within app A, a bonded reconnect keeps its subscription.
	ble.disconnect(phone);
	phone = ble.connect(3, true);
	assert(d.bound() && d.send() && ble.received[phone] == 1);

	d.closeChannel();
	d.openChannel();  // app B
	d.pump();
	assert(!ble.up(phone));
	assert(!ble.isStored(3, kNotify));

	phone = ble.connect(3, true);  // bonded reconnect
	assert(!d.bound());
	assert(!d.send() && ble.received[phone] == 0);
	ble.writeCccd(phone, true);  // fresh, under app B
	assert(d.bound() && d.send() && ble.received[phone] == 1);

	// App B's bonded subscription is restored within app B...
	ble.disconnect(phone);
	phone = ble.connect(3, true);
	assert(d.bound());
	// ...and not under app C.
	d.closeChannel();
	d.pump();
	d.openChannel();
	d.pump();
	phone = ble.connect(3, true);
	assert(!d.bound() && !d.send());
}

// A bonded central that subscribes while the channel is closed: NimBLE stores
// that CCCD after the event. It is forgotten when the link drops.
void bondedClosedIntervalSubscriptionIsForgotten()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	d.closeChannel();
	d.pump();
	uint16_t phone = ble.connect(4, true);
	ble.writeCccd(phone, true);
	assert(ble.isStored(4, kNotify));
	d.openChannel();
	assert(!d.bound());
	d.pump();
	assert(!ble.up(phone));
	assert(!ble.isStored(4, kNotify));

	phone = ble.connect(4, true);  // bonded reconnect under the new app
	assert(!d.bound() && !d.send() && ble.received[phone] == 0);
	ble.writeCccd(phone, true);
	assert(d.bound() && d.send());
}

// A peer that bonds after the close forgot the stored subscriptions, before
// its DISCONNECT: NimBLE stores its CCCD then. That one goes too.
void peerBondingAfterCloseIsForgotten()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(5, false);
	ble.writeCccd(phone, true);
	d.closeChannel();
	d.runPeripheralEvent();  // stored subscriptions forgotten, terminate sent
	ble.bond(phone);         // pairing finishes before the DISCONNECT
	assert(ble.isStored(5, kNotify));
	d.openChannel();
	d.pump();
	assert(!ble.isStored(5, kNotify));
	phone = ble.connect(5, true);
	assert(!d.bound() && !d.send());
}

// After a reboot (the last app may have had no chance to close), no stored
// subscription is restored under whichever app opens the channel; stored
// subscriptions below the channel (a HID host's) stay.
void rebootForgetsStoredSubscriptions(bool channelAtBoot)
{
	uint16_t nvs = 0;
	Nimble ble;
	{
		Driver a(ble, nvs);
		a.boot();
		a.openChannel();
		a.pump();
		const uint16_t phone = ble.connect(6, true);
		ble.writeCccd(phone, true);
		ble.store(7, kHidReport);  // a bonded HID host's subscription
		assert(ble.isStored(6, kNotify));
		ble.links.clear();  // power lost, no close()
	}
	assert(nvs == kChannelStart);
	Driver b(ble, nvs);
	if (channelAtBoot) {
		b.boot();
	} else {
		// No channel at host start: the last boot's start, from NVS, says where.
		b.noteGattLayout(false, 0);
		assert(!ble.isStored(6, kNotify));
		b.noteGattLayout(true, kChannelStart);  // an app opens it: a rebuild
	}
	assert(!ble.isStored(6, kNotify) && ble.isStored(7, kHidReport));
	b.openChannel();
	b.pump();
	const uint16_t phone = ble.connect(6, true);
	assert(!b.bound() && !b.send() && ble.received[phone] == 0);
}

// The cleanup at a close fails: the bonded phone's subscription from app A is
// still stored, and restored when it reconnects under app B. It is refused
// until the phone subscribes again; once the store works, the next cleanup
// succeeds and restored subscriptions count again.
void failedCloseCleanupRefusesRestored()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(8, true);
	ble.writeCccd(phone, true);

	ble.deletionsFail = true;
	d.closeChannel();
	d.openChannel();  // app B
	d.pump();
	assert(d.staleFrom != 0 && ble.isStored(8, kNotify));

	phone = ble.connect(8, true);  // restored from app A's record
	assert(!d.bound());
	assert(!d.send() && ble.received[phone] == 0);
	// Its CCCD is set: a fresh subscription is an unsubscribe, then a subscribe.
	ble.writeCccd(phone, false);
	ble.writeCccd(phone, true);
	assert(d.bound() && d.send() && ble.received[phone] == 1);

	// The store recovers: the next event cleans up, and a bond's restored
	// subscription counts again within the app.
	ble.deletionsFail = false;
	d.closeChannel();
	d.pump();
	assert(d.staleFrom == 0 && !ble.isStored(8, kNotify));
	d.openChannel();
	d.pump();
	phone = ble.connect(8, true);
	ble.writeCccd(phone, true);
	ble.disconnect(phone);
	phone = ble.connect(8, true);
	assert(d.bound());
}

// The boot cleanup fails: nothing stored is restored into the channel, and
// the next boot still starts where it has to.
void failedBootCleanupRefusesRestored()
{
	uint16_t nvs = kChannelStart;
	Nimble ble;
	ble.store(9, kNotify);  // from the last boot's app
	ble.deletionsFail = true;
	Driver d(ble, nvs);
	d.boot();
	assert(d.staleFrom == kChannelStart && nvs == kChannelStart);
	d.openChannel();
	d.pump();
	const uint16_t phone = ble.connect(9, true);
	assert(!d.bound() && !d.send() && ble.received[phone] == 0);
	assert(d.staleFrom != 0);  // the open's event tried again, and failed again
}

// A dropped link's stored subscription cannot be deleted at its DISCONNECT.
void failedDisconnectCleanupRefusesRestored()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	d.closeChannel();
	d.pump();
	uint16_t phone = ble.connect(10, true);
	ble.writeCccd(phone, true);  // while closed: stored, then dropped
	ble.deletionsFail = true;
	d.openChannel();
	d.pump();
	assert(!ble.up(phone) && d.staleFrom != 0 && ble.isStored(10, kNotify));
	phone = ble.connect(10, true);
	assert(!d.bound() && !d.send());
}

// App B opens the same channel before the host task has run app A's close:
// a bonded phone of app A's whose reconnect completes meanwhile has its
// subscription restored. It counts as made while closed.
void restoreBeforeCloseCleanupIsDropped()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(11, true);
	ble.writeCccd(phone, true);
	ble.disconnect(phone);  // drops on its own: no longer a peer

	d.closeChannel();
	d.openChannel();                // app B, same channel, at once
	phone = ble.connect(11, true);  // restored before the close's cleanup
	assert(!d.bound() && !d.send() && ble.received[phone] == 0);
	d.pump();
	assert(!ble.up(phone) && !ble.isStored(11, kNotify));
	phone = ble.connect(11, true);
	assert(!d.bound());
	ble.writeCccd(phone, true);
	assert(d.bound());
}

// A link being dropped that leaves without a DISCONNECT (NimBLE no longer has
// it): its address is gone, so every stored subscription to the channel goes.
void dropWithoutDisconnectForgetsStored()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	d.closeChannel();
	d.pump();
	uint16_t phone = ble.connect(12, true);
	ble.writeCccd(phone, true);  // while closed: stored, to be dropped
	ble.lose(phone);
	d.openChannel();
	d.pump();  // the terminate finds no link
	assert(!ble.isStored(12, kNotify) && !d.links.dropping(phone));
	phone = ble.connect(12, true);
	assert(!d.bound() && !d.send());
}

// A link whose restored subscription was refused keeps its CCCD set; if it
// bonds again, NimBLE stores it again. Once a cleanup succeeds, the link is
// dropped and the record goes.
void refusedLinkIsDroppedAfterCleanup()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(13, true);
	ble.writeCccd(phone, true);
	ble.deletionsFail = true;
	d.closeChannel();
	d.openChannel();
	d.pump();
	phone = ble.connect(13, true);  // restored, refused
	assert(!d.bound() && ble.up(phone));
	ble.bond(phone);  // pairs again: NimBLE stores the CCCD it holds
	ble.deletionsFail = false;
	d.post();  // any later event
	d.pump();
	assert(d.staleFrom == 0);
	assert(!ble.up(phone) && !ble.isStored(13, kNotify));
	phone = ble.connect(13, true);
	assert(!d.bound() && !d.send());
}

// Within one app, a rebuild that adds HID moves the channel: its stored
// subscriptions would be restored onto other characteristics. They go.
void tableChangeForgetsMovedSubscriptions()
{
	uint16_t nvs = 0;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	const uint16_t phone = ble.connect(14, true);
	ble.writeCccd(phone, true);
	ble.store(15, kHidReport - 2);  // below the channel: stays
	ble.links.clear();              // the rebuild drops every link
	d.links.forget(phone);
	ble.notify = kNotify + 10;
	d.noteGattLayout(true, kChannelStart + 10);
	assert(!ble.isStored(14, kNotify) && ble.isStored(15, kHidReport - 2));
	assert(nvs == kChannelStart + 10);
}

// A link handle reused after a dropped link is not barred.
void reusedHandleIsNotBarred()
{
	Links links;
	assert(links.subscribe(7, true, true) == Links::Subscription::Recorded);
	assert(links.close());
	assert(links.dropping(7));
	assert(links.subscribe(7, true, true) == Links::Subscription::Ignored);
	assert(links.forget(7));
	links.opened();
	assert(!links.dropping(7));
	assert(links.subscribe(7, true, true) == Links::Subscription::Recorded);
	assert(links.anySubscriber());
	assert(links.subscribe(7, false, true) == Links::Subscription::Ignored);
	assert(!links.anySubscriber());
	assert(links.subscribe(7, true, true, false) == Links::Subscription::Refused);
	assert(links.subscribe(7, true, false, false) == Links::Subscription::Refused);
	assert(!links.anySubscriber() && !links.dropping(7));
	// An unsubscribe clears the refusal; a later cleanup drops nothing.
	assert(links.subscribe(7, false, true) == Links::Subscription::Ignored);
	assert(!links.dropRefused());
	assert(links.subscribe(7, true, true, false) == Links::Subscription::Refused);
	assert(links.dropRefused() && links.dropping(7));
}

}  // namespace

int main()
{
	liveSubscriberDoesNotCarryOver();
	closedIntervalSubscriptionIsNotAdopted(false);
	closedIntervalSubscriptionIsNotAdopted(true);
	bondedReconnectIsNotRestoredAcrossApps();
	bondedClosedIntervalSubscriptionIsForgotten();
	peerBondingAfterCloseIsForgotten();
	rebootForgetsStoredSubscriptions(true);
	rebootForgetsStoredSubscriptions(false);
	failedCloseCleanupRefusesRestored();
	failedBootCleanupRefusesRestored();
	failedDisconnectCleanupRefusesRestored();
	restoreBeforeCloseCleanupIsDropped();
	dropWithoutDisconnectForgetsStored();
	refusedLinkIsDroppedAfterCleanup();
	tableChangeForgetsMovedSubscriptions();
	reusedHandleIsNotBarred();
	std::puts("peripheral channel app switch: ok");
	return 0;
}
