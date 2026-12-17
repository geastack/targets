#pragma once

#include <cstdint>

namespace gea::targets::esp32::ble {

// Deleting the bonds' stored subscriptions (CCCDs) in a range of value
// handles, kept apart from NimBLE so a host test can make the store fail.
// The store may not change while it is iterated, so the records are collected
// a batch at a time and deleted after each pass.

enum class StoredDelete {
	Removed,
	Absent,  // gone already
	Failed,  // still stored, or stored again at the next boot
};

template <typename Key, int N = 8>
struct StoredBatch {
	static_assert(N > 0, "a batch holds a record");
	uint16_t from;
	uint16_t to;
	Key keys[N];
	int count = 0;

	StoredBatch(uint16_t f, uint16_t t) : from(f), to(t) {}

	// A stored record, from the iteration. Returns true to stop: the batch is
	// full.
	bool offer(uint16_t handle, const Key &key)
	{
		if (handle < from || handle > to) return false;
		keys[count++] = key;
		return full();
	}
	bool full() const { return count == N; }
};

// Deletes every stored record with a value handle from `from` to `to`.
// iterate(batch) offers each stored record to batch.offer() until it returns
// true, and returns 0, or nonzero if the store could not be read. remove(key)
// deletes one. Returns true only when no record in the range is left; false
// at the first iteration or deletion failure, or when a full batch removes
// nothing (the next pass would read the same records). `forgotten` counts the
// records removed either way.
template <typename Key, int N = 8, typename Iterate, typename Remove>
bool forgetStoredSubscriptions(uint16_t from, uint16_t to, Iterate &&iterate, Remove &&remove, int &forgotten)
{
	// Each pass removes a record or returns, so the store's size bounds the
	// passes; this bounds them should a store report removals that it does
	// not make.
	constexpr int kMaxPasses = 64;
	for (int pass = 0; pass < kMaxPasses; pass++) {
		StoredBatch<Key, N> batch(from, to);
		if (iterate(batch) != 0) return false;
		int removed = 0;
		bool failed = false;
		for (int i = 0; i < batch.count; i++) {
			switch (remove(batch.keys[i])) {
			case StoredDelete::Removed:
				removed++;
				break;
			case StoredDelete::Absent:
				break;
			case StoredDelete::Failed:
				failed = true;
				break;
			}
		}
		forgotten += removed;
		if (failed) return false;
		if (!batch.full()) return true;
		if (removed == 0) return false;
	}
	return false;
}

// The driver's decisions around a cleanup. Handles are the bonds' stored
// value handles; 0 means none. The channel's service is last in the table,
// so its stored subscriptions are those from where it starts up.

// The lower of two starts, either of which may be 0 (none).
inline uint16_t lowerStart(uint16_t a, uint16_t b)
{
	if (a == 0) return b;
	if (b == 0) return a;
	return a < b ? a : b;
}

// After the table changes, or at boot, whatever the table: where to delete
// the stored subscriptions from. At boot they were made under an app this
// boot cannot name; after a change, NimBLE would restore them by handle onto
// whatever characteristic now has it. Both the old channel's start and the
// new one's are covered. 0: nothing to delete.
inline uint16_t layoutCleanupFrom(bool boot, bool tableChanged, uint16_t lastChannelStart, uint16_t channelStart)
{
	if (!boot && !tableChanged) return 0;
	return lowerStart(lastChannelStart, channelStart);
}

// A cleanup from `from` also covers where an earlier one failed.
inline uint16_t cleanupFrom(uint16_t from, uint16_t staleFrom) { return lowerStart(from, staleFrom); }

// The channel start to keep for the next boot's cleanup: the lowest one
// still to be cleaned.
inline uint16_t recordedChannelStart(bool clean, uint16_t channelStart, uint16_t staleFrom)
{
	return clean ? channelStart : lowerStart(channelStart, staleFrom);
}

// Whether a subscription NimBLE restored to the notify characteristic may be
// trusted: not while stored subscriptions to it may have outlived a failed
// cleanup.
inline bool restoredTrusted(uint16_t staleFrom, uint16_t notifyHandle)
{
	return staleFrom == 0 || staleFrom > notifyHandle;
}

}  // namespace gea::targets::esp32::ble
