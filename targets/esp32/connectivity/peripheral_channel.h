#pragma once

#include "peripheral_channel_links.h"
#include "stored_subscriptions.h"

#include <cstdint>

namespace gea::targets::esp32::ble {

// The peripheral data channel's subscriptions across app switches: which
// links it serves (peripheral_channel_links.h), and the bonds' stored
// subscriptions (CCCDs) to it, which NimBLE restores by value handle when a
// bond reconnects. The driver's code for both, kept apart from NimBLE so a
// host test can switch apps on it.
//
// No stored subscription outlives the open() it was made under. A close
// deletes the bonds' stored subscriptions to the channel (on the host task,
// at the event it posts); a dropped link's goes at its DISCONNECT, since it
// may have subscribed, or bonded, after the close; at boot, and whenever the
// table changes, they all go. While a deletion has failed, a subscription
// NimBLE restores to the channel is refused, and every later event and layout
// check tries the cleanup again.
//
// Port is what the driver provides:
//   void lock(), void unlock()  the state lock (stateMux_), not recursive
//   bool openLocked()           whether the channel is open, lock held
//   void post()                 queue runEvent() on the host task
//   bool terminate(conn)        disconnect a link; false: NimBLE has no such
//                               link, so no DISCONNECT will come
//   bool forgetStored(from)     delete every stored subscription from value
//                               handle `from` up (forgetStoredSubscriptions());
//                               whether none is left
//   StoredDelete forgetPeerStored(peer, handle)  delete one bond's
//   void note(PeripheralChannelNote, unsigned)   log
// The lock guards the links and forgetStored_: the app task closes and opens
// the channel, the host task does the rest. Nothing else here is called with
// the lock held.

enum class PeripheralChannelNote {
	SubscribedWhileClosed,  // value: the link, being dropped
	RestoredRefused,        // value: the link
	LeftWithoutDisconnect,  // value: the link
	Dropping,               // value: how many links
	CleanedUp,              // stored subscriptions were stale, and are no more
	Stale,                  // value: the handle from which they may be stale
};

// What the driver keeps in NVS about the GATT table, across boots.
struct GattLayoutRecord {
	bool known = false;         // a layout is recorded
	uint8_t layout = 0;         // which services the table has
	uint32_t channel = 0;       // the channel's service (0: none)
	uint16_t channelStart = 0;  // the lowest start still to clean (0: none)
};

template <int N, typename Port>
class PeripheralChannelState {
public:
	using Links = PeripheralChannelLinks<N>;
	using Subscription = typename Links::Subscription;

	explicit PeripheralChannelState(Port port) : port_(port) {}

	// ---- app task or host task, the lock held ----

	// The channel opened: it starts with no subscriber.
	void openedLocked() { links_.opened(); }

	// The channel closed (`wasOpen`: it was open, or about to open). Every
	// subscription ends, its peers are to be dropped, and the bonds' stored
	// subscriptions are to go. Returns whether to post().
	bool closeLocked(bool wasOpen)
	{
		++audience_;
		const bool drop = links_.close();
		if (wasOpen) forgetStored_ = true;
		return wasOpen || drop;
	}

	bool writeLocked(uint16_t conn, bool open) { return links_.write(conn, open); }
	bool anySubscriberLocked() const { return links_.anySubscriber(); }
	// A send queued by the app belongs to the subscribers at submission.
	// Even a newly subscribed link with the same handle is a different recipient.
	uint32_t audienceLocked() const { return audience_; }
	int subscriberListLocked(uint32_t audience, uint16_t (&out)[N]) const
	{
		return audience == audience_ ? links_.subscriberList(out) : 0;
	}
	bool droppingLocked(uint16_t conn) const { return links_.dropping(conn); }

	// ---- host task ----

	// A central (un)subscribed to the notify characteristic, at value handle
	// `notify`, by writing its CCCD or by NimBLE restoring a bond's
	// (`restored`). Only a subscription made while the channel is open counts;
	// one made while it is closed drops the link, and a restored one is
	// refused while the stored subscriptions may be stale.
	Subscription subscribe(uint16_t conn, bool on, bool restored, uint16_t notify)
	{
		const bool trusted = !restored || restoredTrusted(staleFrom_, notify);
		port_.lock();
		// A close whose cleanup has not run yet (the next app may have opened
		// the same channel already): a restored subscription may be the closed
		// app's, so it counts as made while closed.
		const bool open = port_.openLocked() && !(restored && forgetStored_);
		++audience_;
		const Subscription result = links_.subscribe(conn, on, open, trusted);
		port_.unlock();
		if (result == Subscription::Drop) {
			port_.note(PeripheralChannelNote::SubscribedWhileClosed, conn);
			port_.post();
		} else if (result == Subscription::Refused) {
			port_.note(PeripheralChannelNote::RestoredRefused, conn);
		}
		return result;
	}

	// A link's DISCONNECT, before forgetLink(): a link being dropped may have
	// subscribed while the channel was closed, or bonded after the close
	// deleted the stored subscriptions; NimBLE stored its subscription then.
	// Delete it by the peer's identity address, or it would be restored under
	// the next app.
	template <typename Peer>
	void linkDisconnected(uint16_t conn, const Peer &peer, uint16_t notify)
	{
		port_.lock();
		const bool dropping = links_.dropping(conn);
		port_.unlock();
		if (!dropping || notify == 0) return;
		if (port_.forgetPeerStored(peer, notify) == StoredDelete::Failed) staleFrom_ = cleanupFrom(notify, staleFrom_);
		// Its stored subscription is handled: forgetLink() is not to clean up
		// for it again.
		port_.lock();
		++audience_;
		links_.forget(conn);
		port_.unlock();
	}

	// A link went away (its DISCONNECT, or its handle came back in a CONNECT).
	// One being dropped with no DISCONNECT (linkDisconnected()) -- NimBLE no
	// longer had it, or its handle was reused -- may have left a stored
	// subscription, and its address is gone: every stored subscription to the
	// channel goes instead.
	void forgetLink(uint16_t conn, uint16_t notify)
	{
		port_.lock();
		++audience_;
		const bool wasDropping = links_.forget(conn);
		port_.unlock();
		if (wasDropping && notify != 0) {
			port_.note(PeripheralChannelNote::LeftWithoutDisconnect, conn);
			cleanStored(notify);
		}
	}

	// The event an open, a close or a link to drop posted. The closed
	// channel's stored subscriptions go first, and a cleanup that failed before
	// is tried again, so the links it drops go now; then the links being
	// dropped are disconnected.
	void runEvent(uint16_t notify)
	{
		port_.lock();
		const bool forgetStored = forgetStored_;
		port_.unlock();
		if (forgetStored || staleFrom_ != 0) cleanStored(forgetStored ? notify : 0);
		uint16_t drop[N];
		port_.lock();
		// Restored subscriptions count again only now (subscribe()).
		if (forgetStored) forgetStored_ = false;
		// They stay in the links until their DISCONNECT (forgetLink()).
		const int n = links_.dropList(drop);
		port_.unlock();
		if (n > 0) port_.note(PeripheralChannelNote::Dropping, static_cast<unsigned>(n));
		for (int i = 0; i < n; i++) {
			// Gone already, with no DISCONNECT to come: forget it now, or the
			// next link that reuses its handle would stay barred.
			if (!port_.terminate(drop[i])) forgetLink(drop[i], notify);
		}
	}

	// Deletes the stored subscriptions from `from` up (the channel's service
	// is last in the table), and from where an earlier cleanup failed; 0: only
	// the latter, if any. Returns whether none is left. Once one succeeds, the
	// links whose restored subscriptions were refused meanwhile are dropped:
	// they still have their CCCDs set, which a bonding would store again.
	bool cleanStored(uint16_t from)
	{
		from = cleanupFrom(from, staleFrom_);
		if (from == 0) return true;
		if (port_.forgetStored(from)) {
			if (staleFrom_ != 0) port_.note(PeripheralChannelNote::CleanedUp, 0);
			staleFrom_ = 0;
			port_.lock();
			const bool drop = links_.dropRefused();
			port_.unlock();
			if (drop) port_.post();
			return true;
		}
		staleFrom_ = from;
		port_.note(PeripheralChannelNote::Stale, from);
		return false;
	}

	struct LayoutCheck {
		bool tableChanged = false;  // tell bonded hosts (Service Changed)
		GattLayoutRecord record;    // to keep in NVS
	};

	// The host registered a table: `layout` and `channel` say what it holds,
	// `channelStart` where the channel's service starts (0: none). `last` is
	// what NVS keeps, or null when NVS cannot be opened.
	//
	// Stored subscriptions to the channel: at boot, made under an app this
	// boot cannot name (power may have gone before it closed the channel);
	// after any change, restored by handle onto whatever characteristic now
	// has it -- likely the new channel's, so the new app's data would reach
	// the old app's companion; another layout moves the channel too (a HID
	// app's table has two more services). The channel's service is last in
	// the table: every stored subscription from where the old or the new one
	// starts goes (layoutCleanupFrom()). A close forgot the open channel's
	// already. If that fails, the new channel is not recorded: the next check
	// in this boot sees the change again, and the next boot cleans from the
	// lowest start still to be cleaned. Without NVS, neither the last channel
	// nor where it started is known: every check cleans from this channel's
	// start, the only handles a stored subscription could be restored onto it
	// by.
	LayoutCheck checkLayout(const GattLayoutRecord *last, uint8_t layout, uint32_t channel, uint16_t channelStart)
	{
		LayoutCheck check;
		const bool boot = !layoutChecked_;
		layoutChecked_ = true;
		if (!last) {
			cleanStored(channelStart);
			return check;
		}
		check.record = *last;
		const bool differs = !last->known || last->layout != layout || last->channel != channel;
		check.tableChanged = last->known && differs;
		const bool clean =
		    cleanStored(layoutCleanupFrom(boot, check.tableChanged, last->channelStart, channelStart));
		if (differs) {
			check.record.known = true;
			check.record.layout = layout;
			if (clean) check.record.channel = channel;
		}
		check.record.channelStart = recordedChannelStart(clean, channelStart, staleFrom_);
		return check;
	}

	// The lowest value handle from which stored subscriptions may have
	// outlived a failed cleanup; 0: none. Host task.
	uint16_t staleFrom() const { return staleFrom_; }

private:
	uint32_t audience_ = 0;
	Port port_;
	Links links_;
	// Set by a close: the host task deletes the bonds' stored subscriptions to
	// the channel, so none is restored under the next app.
	bool forgetStored_ = false;
	// Host task: see staleFrom().
	uint16_t staleFrom_ = 0;
	// The first layout check of the boot forgets every stored subscription to
	// the channel. Host task.
	bool layoutChecked_ = false;
};

}  // namespace gea::targets::esp32::ble
