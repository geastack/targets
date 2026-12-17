// Switching between two apps that open the same peripheral data channel (same
// UUIDs, same security): no subscription made under one app, or while the
// channel was closed, may reach the next. PeripheralChannelState
// (peripheral_channel.h) is the driver's own code for the channel's links and
// the bonds' stored subscriptions; Driver calls it where ble_hid.cpp does,
// and its port stands in for NimBLE and the state lock, checking that the
// lock is held only where it has to be. Nimble models what NimBLE does with
// CCCDs: a subscribe event only when the flags change, a bonded link's CCCD
// stored by value handle after that event and when it bonds, and restored
// (with an event) when a bond reconnects. Its store can be made to fail
// deletions.
#include "../connectivity/peripheral_channel.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <vector>

namespace {

using gea::targets::esp32::ble::forgetStoredSubscriptions;
using gea::targets::esp32::ble::GattLayoutRecord;
using gea::targets::esp32::ble::PeripheralChannelNote;
using gea::targets::esp32::ble::PeripheralChannelState;
using gea::targets::esp32::ble::StoredBatch;
using gea::targets::esp32::ble::StoredDelete;
using Links = gea::targets::esp32::ble::PeripheralChannelLinks<4>;

// The table: HID (a lower characteristic, not the channel's), then the
// channel's service, last.
constexpr uint16_t kHidReport = 20;
constexpr uint16_t kChannelStart = 38;
constexpr uint16_t kNotify = 40;
// What noteGattLayout() hashes: the layout without HID, with it, and the
// channel's service.
constexpr uint8_t kLayoutPlain = 2;
constexpr uint8_t kLayoutHid = 1;
constexpr uint32_t kChannel = 0x5eed0001;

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

	// `handle`: reuse a handle NimBLE no longer has (0: a new one).
	uint16_t connect(int peer, bool bonded, uint16_t handle = 0);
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

// HidServer::PeripheralPort.
struct Port {
	Driver *driver;
	void lock();
	void unlock();
	bool openLocked() const;
	void post();
	bool terminate(uint16_t conn);
	bool forgetStored(uint16_t from);
	StoredDelete forgetPeerStored(int peer, uint16_t handle);
	void note(PeripheralChannelNote, unsigned) {}
};

using Channel = PeripheralChannelState<4, Port>;

// ble_hid.cpp around the channel: what it does, and where it calls the
// channel's state.
struct Driver {
	Nimble &ble;
	Channel channel{Port{this}};
	bool open = false;      // peripheralOpen_
	bool locked = false;    // stateMux_
	GattLayoutRecord &nvs;  // NVS, across boots
	bool nvsOpens = true;
	std::deque<std::function<void()>> hostQueue;  // NimBLE's default event queue

	Driver(Nimble &b, GattLayoutRecord &n) : ble(b), nvs(n) { b.driver = this; }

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

	// noteGattLayout(): the table holds `layout` and `channelHash`, the
	// channel's service at `channelStart` (0: none).
	// Returns whether bonded hosts are told the table changed.
	bool noteGattLayout(uint8_t layout, uint32_t channelHash, uint16_t channelStart)
	{
		if (!nvsOpens) return channel.checkLayout(nullptr, layout, channelHash, channelStart).tableChanged;
		const GattLayoutRecord last = nvs;
		const auto check = channel.checkLayout(&last, layout, channelHash, channelStart);
		nvs = check.record;
		return check.tableChanged;
	}

	// The host starts with the channel's service in the table.
	void boot() { noteGattLayout(kLayoutPlain, kChannel, kChannelStart); }

	// postPeripheralEvent().
	void post() { hostQueue.push_back([this] { runPeripheralEvent(); }); }

	// peripheralChannelOpen() when the table already holds this service.
	void openChannel()
	{
		lock();
		open = true;
		channel.openedLocked();
		unlock();
		post();
	}

	// peripheralChannelClose().
	void closeChannel()
	{
		lock();
		const bool wasOpen = open;
		open = false;
		const bool postIt = channel.closeLocked(wasOpen);
		unlock();
		if (postIt) post();
	}

	// runPeripheralEvent().
	void runPeripheralEvent() { channel.runEvent(ble.notify); }

	// BLE_GAP_EVENT_SUBSCRIBE on the notify characteristic.
	void onSubscribe(uint16_t conn, bool on, bool restored) { channel.subscribe(conn, on, restored, ble.notify); }

	// BLE_GAP_EVENT_DISCONNECT, then forgetLinkState().
	void onDisconnect(uint16_t conn, int peer)
	{
		channel.linkDisconnected(conn, peer, ble.notify);
		forgetLink(conn);
	}

	// forgetLinkState(), at a DISCONNECT or a CONNECT.
	void forgetLink(uint16_t conn) { channel.forgetLink(conn, ble.notify); }

	// handlePeripheralAccess() for the write characteristic.
	bool write(uint16_t conn)
	{
		lock();
		const bool taken = channel.writeLocked(conn, open);
		unlock();
		return taken;
	}

	// peripheralChannelBound().
	bool bound()
	{
		lock();
		const bool any = open && channel.anySubscriberLocked();
		unlock();
		return any;
	}

	bool dropping(uint16_t conn)
	{
		lock();
		const bool d = channel.droppingLocked(conn);
		unlock();
		return d;
	}

	// peripheralChannelSend().
	uint32_t audience()
	{
		lock();
		const auto id = channel.audienceLocked();
		unlock();
		return id;
	}

	bool send() { return sendOnHost(audience()); }

	bool sendOnHost(uint32_t audience)
	{
		uint16_t conns[4];
		int n = 0;
		lock();
		if (open) n = channel.subscriberListLocked(audience, conns);
		unlock();
		bool sent = false;
		for (int i = 0; i < n; i++) {
			if (!ble.up(conns[i])) continue;
			ble.received[conns[i]]++;
			sent = true;
		}
		return sent;
	}

	void lock()
	{
		assert(!locked);  // a spinlock: never taken twice
		locked = true;
	}
	void unlock()
	{
		assert(locked);
		locked = false;
	}

	// The host task runs the first event posted.
	void runNext()
	{
		assert(!hostQueue.empty());
		auto event = hostQueue.front();
		hostQueue.pop_front();
		event();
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

void Port::lock() { driver->lock(); }
void Port::unlock() { driver->unlock(); }
bool Port::openLocked() const
{
	assert(driver->locked);
	return driver->open;
}
// NimBLE and the event queue are never called with the state lock held.
void Port::post()
{
	assert(!driver->locked);
	driver->post();
}
bool Port::terminate(uint16_t conn)
{
	assert(!driver->locked);
	return driver->ble.terminate(conn);
}
bool Port::forgetStored(uint16_t from)
{
	assert(!driver->locked);
	return driver->forgetStoredFrom(from);
}
StoredDelete Port::forgetPeerStored(int peer, uint16_t handle)
{
	assert(!driver->locked);
	return driver->ble.unstore(peer, handle);
}

uint16_t Nimble::connect(int peer, bool bonded, uint16_t handle)
{
	assert(!handle || !links.count(handle));
	const uint16_t conn = handle ? handle : nextConn++;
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

// A send waits behind a disconnect and a new connection on the host queue.
void queuedSendCannotFollowReusedHandle()
{
	GattLayoutRecord nvs;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	const uint16_t phone = ble.connect(1, false);
	ble.writeCccd(phone, true);
	const auto audience = d.audience();
	d.hostQueue.push_back([&] {
		ble.disconnect(phone);
		ble.connect(2, false, phone);
		ble.writeCccd(phone, true);
	});
	d.hostQueue.push_back([&] { assert(!d.sendOnHost(audience)); });
	d.pump();
	assert(ble.received[phone] == 0);
	assert(d.send() && ble.received[phone] == 1);
}

// App A's peer stays subscribed to nothing once app B opens the same channel.
void liveSubscriberDoesNotCarryOver()
{
	GattLayoutRecord nvs;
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
	GattLayoutRecord nvs;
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
	GattLayoutRecord nvs;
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
	GattLayoutRecord nvs;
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
	GattLayoutRecord nvs;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(5, false);
	ble.writeCccd(phone, true);
	d.closeChannel();
	d.runNext();  // the close's event: stored subscriptions forgotten, terminate sent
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
	GattLayoutRecord nvs;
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
	assert(nvs.channelStart == kChannelStart);
	Driver b(ble, nvs);
	if (channelAtBoot) {
		b.boot();
	} else {
		// No channel at host start: the last boot's start, from NVS, says where.
		b.noteGattLayout(kLayoutPlain, 0, 0);
		assert(!ble.isStored(6, kNotify));
		b.noteGattLayout(kLayoutPlain, kChannel, kChannelStart);  // an app opens it: a rebuild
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
	GattLayoutRecord nvs;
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
	assert(d.channel.staleFrom() != 0 && ble.isStored(8, kNotify));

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
	assert(d.channel.staleFrom() == 0 && !ble.isStored(8, kNotify));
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
	GattLayoutRecord nvs{true, kLayoutPlain, kChannel, kChannelStart};
	Nimble ble;
	ble.store(9, kNotify);  // from the last boot's app
	ble.deletionsFail = true;
	Driver d(ble, nvs);
	d.boot();
	assert(d.channel.staleFrom() == kChannelStart && nvs.channelStart == kChannelStart);
	d.openChannel();
	d.pump();
	const uint16_t phone = ble.connect(9, true);
	assert(!d.bound() && !d.send() && ble.received[phone] == 0);
	assert(d.channel.staleFrom() != 0);  // the open's event tried again, and failed again
}

// A dropped link's stored subscription cannot be deleted at its DISCONNECT.
void failedDisconnectCleanupRefusesRestored()
{
	GattLayoutRecord nvs;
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
	assert(!ble.up(phone) && d.channel.staleFrom() != 0 && ble.isStored(10, kNotify));
	phone = ble.connect(10, true);
	assert(!d.bound() && !d.send());
}

// App B opens the same channel before the host task has run app A's close:
// a bonded phone of app A's whose reconnect completes meanwhile has its
// subscription restored. It counts as made while closed.
void restoreBeforeCloseCleanupIsDropped()
{
	GattLayoutRecord nvs;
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
	GattLayoutRecord nvs;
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
	assert(!ble.isStored(12, kNotify) && !d.dropping(phone));
	phone = ble.connect(12, true);
	assert(!d.bound() && !d.send());
}

// A link whose restored subscription was refused keeps its CCCD set; if it
// bonds again, NimBLE stores it again. Once a cleanup succeeds, the link is
// dropped and the record goes.
void refusedLinkIsDroppedAfterCleanup()
{
	GattLayoutRecord nvs;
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
	assert(d.channel.staleFrom() == 0);
	assert(!ble.up(phone) && !ble.isStored(13, kNotify));
	phone = ble.connect(13, true);
	assert(!d.bound() && !d.send());
}

// Within one app, a rebuild that adds HID moves the channel: its stored
// subscriptions would be restored onto other characteristics. They go.
void tableChangeForgetsMovedSubscriptions()
{
	GattLayoutRecord nvs;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	const uint16_t phone = ble.connect(14, true);
	ble.writeCccd(phone, true);
	ble.store(15, kHidReport - 2);  // below the channel: stays
	ble.disconnect(phone);  // the rebuild drops every link
	ble.notify = kNotify + 10;
	d.noteGattLayout(kLayoutHid, kChannel, kChannelStart + 10);
	assert(!ble.isStored(14, kNotify) && ble.isStored(15, kHidReport - 2));
	assert(nvs.layout == kLayoutHid && nvs.channelStart == kChannelStart + 10);
}

// Another app's channel replaces this one, and the cleanup fails: the new
// channel is not recorded, so the next layout check sees the change again;
// the start still to clean is kept for the next boot. Once the store works,
// the next check cleans up and records the channel.
void failedLayoutCleanupKeepsTheOldChannel()
{
	constexpr uint32_t kOtherChannel = 0x5eed0003;
	GattLayoutRecord nvs;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	assert(nvs.known && nvs.channel == kChannel && nvs.channelStart == kChannelStart);
	ble.store(16, kNotify);  // a bond's, from a crash this boot cannot see
	ble.deletionsFail = true;
	assert(d.noteGattLayout(kLayoutPlain, kOtherChannel, kChannelStart));
	assert(nvs.channel == kChannel && nvs.channelStart == kChannelStart);
	assert(d.channel.staleFrom() == kChannelStart && ble.isStored(16, kNotify));
	ble.deletionsFail = false;
	assert(d.noteGattLayout(kLayoutPlain, kOtherChannel, kChannelStart));  // seen again
	assert(nvs.channel == kOtherChannel && d.channel.staleFrom() == 0 && !ble.isStored(16, kNotify));
	assert(!d.noteGattLayout(kLayoutPlain, kOtherChannel, kChannelStart));  // now recorded
}

// NVS cannot be opened: neither the last channel nor where it started is
// known, so every layout check cleans from the channel's start, not only the
// boot's.
void noNvsCleansAtEveryCheck()
{
	GattLayoutRecord nvs;
	Nimble ble;
	Driver d(ble, nvs);
	d.nvsOpens = false;
	ble.store(17, kNotify);
	ble.store(18, kHidReport);
	d.boot();
	assert(!ble.isStored(17, kNotify) && ble.isStored(18, kHidReport));
	ble.store(17, kNotify);
	d.boot();  // a rebuild: another check
	assert(!ble.isStored(17, kNotify) && !nvs.known);
}

// A bonded phone that subscribed under app A and left before A closed is no
// peer to drop: only the close's cleanup keeps its stored subscription from
// being restored under app B.
void absentBondedSubscriberIsNotRestoredUnderTheNextApp()
{
	GattLayoutRecord nvs;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(19, true);
	ble.writeCccd(phone, true);
	ble.disconnect(phone);
	d.closeChannel();
	d.pump();
	assert(!ble.isStored(19, kNotify));
	d.openChannel();
	d.pump();
	phone = ble.connect(19, true);
	assert(!d.bound() && !d.send() && ble.received[phone] == 0);
}

// A link whose restored subscription was refused is dropped once a cleanup
// succeeds, also one that runs outside the peripheral event: here, at the
// CONNECT that reuses the handle of a link that left without a DISCONNECT.
void refusedLinkIsDroppedAfterAnyCleanup()
{
	GattLayoutRecord nvs;
	Nimble ble;
	Driver d(ble, nvs);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(20, true);
	ble.writeCccd(phone, true);
	ble.deletionsFail = true;
	d.closeChannel();
	d.openChannel();  // app B
	d.pump();
	phone = ble.connect(20, true);  // restored, refused
	assert(!d.bound() && ble.up(phone));
	const uint16_t other = ble.connect(21, false);
	ble.writeCccd(other, true);  // app B's subscriber
	d.closeChannel();
	d.runNext();  // the close's event: the cleanup fails again; `other` is terminated
	assert(d.hostQueue.empty());
	ble.lose(other);         // ...and gone with no DISCONNECT
	ble.terminating.clear();
	ble.deletionsFail = false;
	ble.connect(22, false, other);  // its handle comes back: a cleanup, which succeeds
	assert(d.channel.staleFrom() == 0);
	d.pump();
	assert(!ble.up(phone) && !ble.isStored(20, kNotify));
}

// HID joins the table and moves the channel up; the cleanup from the old
// start fails. The next boot starts from the old start, where the old
// channel's stored subscriptions are, not from the new one.
void failedMoveCleanupResumesAtTheOldStart()
{
	constexpr uint16_t kMoved = kChannelStart + 10;
	GattLayoutRecord nvs;
	Nimble ble;
	{
		Driver a(ble, nvs);
		a.boot();
		a.openChannel();
		a.pump();
		const uint16_t phone = ble.connect(23, true);
		ble.writeCccd(phone, true);
		ble.disconnect(phone);  // the rebuild drops every link
		ble.deletionsFail = true;
		ble.notify = kNotify + 10;
		a.noteGattLayout(kLayoutHid, kChannel, kMoved);
		assert(a.channel.staleFrom() == kChannelStart && nvs.layout == kLayoutHid);
		assert(nvs.channelStart == kChannelStart);
	}
	ble.deletionsFail = false;
	Driver b(ble, nvs);
	b.noteGattLayout(kLayoutHid, kChannel, kMoved);  // the next boot
	assert(!ble.isStored(23, kNotify) && nvs.channelStart == kMoved);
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
	queuedSendCannotFollowReusedHandle();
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
	failedLayoutCleanupKeepsTheOldChannel();
	noNvsCleansAtEveryCheck();
	absentBondedSubscriberIsNotRestoredUnderTheNextApp();
	refusedLinkIsDroppedAfterAnyCleanup();
	failedMoveCleanupResumesAtTheOldStart();
	reusedHandleIsNotBarred();
	std::puts("peripheral channel app switch: ok");
	return 0;
}
