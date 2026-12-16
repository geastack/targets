#pragma once

#include <cstdint>

namespace gea::targets::esp32::ble {

// Which links the peripheral data channel serves, kept apart from NimBLE so a
// host test can switch apps on it. Not thread-safe: the driver holds its
// state lock around every call.
//
// A subscription belongs to the open() it was made under. close() ends every
// subscription and drops the links that used the channel (its peers). A
// central that subscribes while the channel is closed -- by writing its CCCD,
// or by NimBLE restoring a bonded one -- is never recorded: it is dropped
// too. NimBLE reports a subscription only when the CCCD changes, so a link
// whose CCCD stayed set could not subscribe afresh to the next app; after the
// drop it reconnects with the CCCD clear.
//
// The driver also deletes the bonds' stored subscriptions (CCCDs) to the
// channel when it closes, and a dropped link's when it disconnects (it may
// have bonded, or subscribed, after that), so no stored subscription outlives
// the open() it was made under. At boot it deletes them all: the app that
// made them is unknown. When a deletion fails, a subscription NimBLE restores
// to the channel is refused (untrusted) until a cleanup succeeds; then the
// links it was refused to are dropped, since NimBLE still holds their CCCD
// and would store it again if they bonded.
template <int N>
class PeripheralChannelLinks {
public:
	static_assert(N > 0, "a slot per link");
	static constexpr uint16_t kNone = 0xFFFF;  // BLE_HS_CONN_HANDLE_NONE

	PeripheralChannelLinks()
	{
		clear(subscribers_);
		clear(peers_);
		clear(drop_);
		clear(refused_);
	}

	enum class Subscription {
		Ignored,   // an unsubscribe, or a link already leaving
		Recorded,  // a subscriber of the open channel
		Drop,      // made while closed: drop the link
		Refused,   // restored from a store whose cleanup failed
	};

	// A central (un)subscribed to the notify characteristic. Untrusted: NimBLE
	// restored it from a stored subscription that a failed cleanup may have
	// left from an earlier app. It is not recorded, and the link is not
	// dropped yet: it would reconnect and be restored again. It is dropped
	// once a cleanup succeeds (dropRefused()).
	Subscription subscribe(uint16_t conn, bool on, bool open, bool trusted = true)
	{
		if (!on) {
			remove(subscribers_, conn);
			remove(refused_, conn);  // its CCCD is clear now
			return Subscription::Ignored;
		}
		if (dropping(conn)) return Subscription::Ignored;
		if (!trusted) {
			add(refused_, conn);
			return Subscription::Refused;
		}
		if (!open) {
			add(drop_, conn);
			return Subscription::Drop;
		}
		add(subscribers_, conn);
		add(peers_, conn);
		return Subscription::Recorded;
	}

	// A central wrote to the write characteristic: whether to take the write.
	bool write(uint16_t conn, bool open)
	{
		if (!open || dropping(conn)) return false;
		add(peers_, conn);
		return true;
	}

	// The channel opened: it starts with no subscriber.
	void opened()
	{
		clear(subscribers_);
		clear(peers_);
	}

	// The channel closed: every subscription ends, and its peers are to be
	// dropped. Returns whether there are peers to drop.
	bool close()
	{
		clear(subscribers_);
		bool any = false;
		for (uint16_t &peer : peers_) {
			if (peer == kNone) continue;
			// Added to the links still leaving, never over one: a close soon
			// after the last would otherwise let that one back in.
			add(drop_, peer);
			peer = kNone;
			any = true;
		}
		return any;
	}

	// A cleanup succeeded: drop the links whose restored subscriptions were
	// refused. Returns whether there are any.
	bool dropRefused()
	{
		bool any = false;
		for (uint16_t &conn : refused_) {
			if (conn == kNone) continue;
			add(drop_, conn);
			conn = kNone;
			any = true;
		}
		return any;
	}

	// A link went away. Returns whether it was being dropped (its stored
	// subscription is to go).
	bool forget(uint16_t conn)
	{
		const bool wasDropping = dropping(conn);
		remove(subscribers_, conn);
		remove(peers_, conn);
		remove(drop_, conn);
		remove(refused_, conn);
		return wasDropping;
	}

	// A closed channel's peer, or a link that subscribed while closed, until
	// its DISCONNECT: a terminate takes a connection interval or more.
	bool dropping(uint16_t conn) const { return contains(drop_, conn); }

	// The links being dropped; returns how many.
	int dropList(uint16_t (&out)[N]) const { return collect(drop_, out); }

	// The subscribed links; returns how many.
	int subscriberList(uint16_t (&out)[N]) const { return collect(subscribers_, out); }

	bool anySubscriber() const
	{
		for (uint16_t conn : subscribers_) {
			if (conn != kNone) return true;
		}
		return false;
	}

private:
	static bool contains(const uint16_t (&slots)[N], uint16_t conn)
	{
		for (uint16_t slot : slots) {
			if (slot == conn) return true;
		}
		return false;
	}
	static void add(uint16_t (&slots)[N], uint16_t conn)
	{
		if (contains(slots, conn)) return;
		for (uint16_t &slot : slots) {
			if (slot == kNone) {
				slot = conn;
				return;
			}
		}
	}
	static void remove(uint16_t (&slots)[N], uint16_t conn)
	{
		for (uint16_t &slot : slots) {
			if (slot == conn) slot = kNone;
		}
	}
	static void clear(uint16_t (&slots)[N])
	{
		for (uint16_t &slot : slots) slot = kNone;
	}
	static int collect(const uint16_t (&slots)[N], uint16_t (&out)[N])
	{
		int n = 0;
		for (uint16_t slot : slots) {
			if (slot != kNone) out[n++] = slot;
		}
		return n;
	}

	uint16_t subscribers_[N];
	// Links that subscribed or wrote while the channel was open: dropped when
	// it closes.
	uint16_t peers_[N];
	uint16_t drop_[N];
	// Links whose restored subscription was refused: dropped after a cleanup.
	uint16_t refused_[N];
};

}  // namespace gea::targets::esp32::ble
