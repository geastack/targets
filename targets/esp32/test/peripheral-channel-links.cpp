// Switching between two apps that open the same peripheral data channel (same
// UUIDs, same security): no subscription made under one app, or while the
// channel was closed, may reach the next. The channel's link rules are the
// driver's own (peripheral_channel_links.h); around them, Driver repeats what
// ble_hid.cpp does with them, and Nimble models what NimBLE does with CCCDs:
// a subscribe event only when the flags change, a bonded link's CCCD stored
// after that event and when it bonds, and restored (with an event) when a
// bond reconnects.
#include "../connectivity/peripheral_channel_links.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <set>
#include <vector>

namespace {

using Links = gea::targets::esp32::ble::PeripheralChannelLinks<4>;

struct Driver;

struct Nimble {
	struct Link {
		int peer;
		bool bonded;
		bool cccd;
	};
	Driver *driver = nullptr;
	uint16_t nextConn = 1;
	std::map<uint16_t, Link> links;
	std::set<int> stored;               // peers with a stored CCCD on the notify handle
	std::deque<uint16_t> terminating;   // DISCONNECTs to come
	std::map<uint16_t, int> received;   // notifications per link

	uint16_t connect(int peer, bool bonded);
	void writeCccd(uint16_t conn, bool on);
	void bond(uint16_t conn);
	void disconnect(uint16_t conn);
	void terminate(uint16_t conn)
	{
		if (links.count(conn)) terminating.push_back(conn);
	}
	bool up(uint16_t conn) const { return links.count(conn) != 0; }
};

// ble_hid.cpp's use of PeripheralChannelLinks, one method per driver path.
struct Driver {
	Nimble &ble;
	Links links;
	bool open = false;
	bool forgetStored = false;
	std::deque<std::function<void()>> hostQueue;  // NimBLE's default event queue

	explicit Driver(Nimble &b) : ble(b) { b.driver = this; }

	// noteGattLayout() at boot: every stored subscription to the channel goes.
	void boot() { ble.stored.clear(); }

	// peripheralChannelOpen() when the table already holds this service.
	void openChannel()
	{
		open = true;
		links.opened();
		hostQueue.push_back([this] { runPeripheralEvent(); });
	}

	// peripheralChannelClose().
	void closeChannel()
	{
		const bool wasOpen = open;
		open = false;
		const bool drop = links.close();
		if (wasOpen) forgetStored = true;
		if (wasOpen || drop) hostQueue.push_back([this] { runPeripheralEvent(); });
	}

	// runPeripheralEvent().
	void runPeripheralEvent()
	{
		uint16_t drop[4];
		const int n = links.dropList(drop);
		if (forgetStored) ble.stored.clear();  // forgetStoredSubscriptions(notify, notify)
		forgetStored = false;
		for (int i = 0; i < n; i++) ble.terminate(drop[i]);
	}

	// BLE_GAP_EVENT_SUBSCRIBE -> peripheralSubscribe().
	void onSubscribe(uint16_t conn, bool on)
	{
		if (links.subscribe(conn, on, open) == Links::Subscription::Drop) {
			hostQueue.push_back([this] { runPeripheralEvent(); });
		}
	}

	// BLE_GAP_EVENT_DISCONNECT -> peripheralLinkDisconnected(), then
	// forgetLinkState() -> peripheralForgetLink().
	void onDisconnect(uint16_t conn, int peer)
	{
		if (links.dropping(conn)) ble.stored.erase(peer);
		links.forget(conn);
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
	links[conn] = {peer, bonded, false};
	// ble_gatts_bonding_restored(), once the bonded link is encrypted.
	if (bonded && stored.count(peer)) {
		links[conn].cccd = true;
		driver->onSubscribe(conn, true);
	}
	return conn;
}

void Nimble::writeCccd(uint16_t conn, bool on)
{
	Link &link = links.at(conn);
	const bool changed = link.cccd != on;
	link.cccd = on;
	// ble_gatts_clt_cfg_access(): the event first, and only on a change...
	if (changed) driver->onSubscribe(conn, on);
	// ...then the store.
	if (link.bonded) {
		if (on) stored.insert(link.peer);
		else stored.erase(link.peer);
	}
}

void Nimble::bond(uint16_t conn)
{
	Link &link = links.at(conn);
	link.bonded = true;
	if (link.cccd) stored.insert(link.peer);  // ble_gatts_bonding_established()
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
	Nimble ble;
	Driver d(ble);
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
	Nimble ble;
	Driver d(ble);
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
	Nimble ble;
	Driver d(ble);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(3, false);
	ble.bond(phone);
	ble.writeCccd(phone, true);
	assert(ble.stored.count(3));

	// Within app A, a bonded reconnect keeps its subscription.
	ble.disconnect(phone);
	phone = ble.connect(3, true);
	assert(d.bound() && d.send() && ble.received[phone] == 1);

	d.closeChannel();
	d.openChannel();  // app B
	d.pump();
	assert(!ble.up(phone));
	assert(!ble.stored.count(3));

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
	Nimble ble;
	Driver d(ble);
	d.boot();
	d.openChannel();
	d.pump();
	d.closeChannel();
	d.pump();
	uint16_t phone = ble.connect(4, true);
	ble.writeCccd(phone, true);
	assert(ble.stored.count(4));
	d.openChannel();
	assert(!d.bound());
	d.pump();
	assert(!ble.up(phone));
	assert(!ble.stored.count(4));

	phone = ble.connect(4, true);  // bonded reconnect under the new app
	assert(!d.bound() && !d.send() && ble.received[phone] == 0);
	ble.writeCccd(phone, true);
	assert(d.bound() && d.send());
}

// A peer that bonds after the close forgot the stored subscriptions, before
// its DISCONNECT: NimBLE stores its CCCD then. That one goes too.
void peerBondingAfterCloseIsForgotten()
{
	Nimble ble;
	Driver d(ble);
	d.boot();
	d.openChannel();
	d.pump();
	uint16_t phone = ble.connect(5, false);
	ble.writeCccd(phone, true);
	d.closeChannel();
	d.runPeripheralEvent();  // stored subscriptions forgotten, terminate sent
	ble.bond(phone);         // pairing finishes before the DISCONNECT
	assert(ble.stored.count(5));
	d.openChannel();
	d.pump();
	assert(!ble.stored.count(5));
	phone = ble.connect(5, true);
	assert(!d.bound() && !d.send());
}

// After a reboot (the last app may have had no chance to close), no stored
// subscription is restored under whichever app opens the channel.
void rebootForgetsStoredSubscriptions()
{
	Nimble ble;
	{
		Driver a(ble);
		a.boot();
		a.openChannel();
		a.pump();
		const uint16_t phone = ble.connect(6, true);
		ble.writeCccd(phone, true);
		assert(ble.stored.count(6));
		ble.links.clear();  // power lost, no close()
	}
	Driver b(ble);
	b.boot();
	b.openChannel();
	b.pump();
	const uint16_t phone = ble.connect(6, true);
	assert(!b.bound() && !b.send() && ble.received[phone] == 0);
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
	rebootForgetsStoredSubscriptions();
	reusedHandleIsNotBarred();
	std::puts("peripheral channel app switch: ok");
	return 0;
}
