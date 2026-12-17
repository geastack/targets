// Deleting stored subscriptions when the store fails: the cleanup always ends,
// and reports false whenever a record in the range may be left.
#include "../connectivity/stored_subscriptions.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

using gea::targets::esp32::ble::cleanupFrom;
using gea::targets::esp32::ble::forgetStoredSubscriptions;
using gea::targets::esp32::ble::layoutCleanupFrom;
using gea::targets::esp32::ble::recordedChannelStart;
using gea::targets::esp32::ble::restoredTrusted;
using gea::targets::esp32::ble::StoredBatch;
using gea::targets::esp32::ble::StoredDelete;

enum class Fault {
	None,
	Fails,      // deletion fails and the record stays
	Unpersisted,// deletion fails after the record left RAM (back at next boot)
	Ghost,      // deletion says it is absent, iteration still lists it
};

struct Record {
	int key;
	uint16_t handle;
	Fault fault;
};

struct Store {
	std::vector<Record> records;
	int passes = 0;
	int failIterationAtPass = -1;  // that pass reads nothing and fails

	int iterate(StoredBatch<int> &batch)
	{
		const int pass = passes++;
		if (pass == failIterationAtPass) return 1;
		for (const Record &record : records) {
			if (batch.offer(record.handle, record.key)) return 0;
		}
		return 0;
	}

	StoredDelete remove(int key)
	{
		for (auto it = records.begin(); it != records.end(); ++it) {
			if (it->key != key) continue;
			switch (it->fault) {
			case Fault::None:
				records.erase(it);
				return StoredDelete::Removed;
			case Fault::Fails:
				return StoredDelete::Failed;
			case Fault::Unpersisted:
				records.erase(it);
				return StoredDelete::Failed;
			case Fault::Ghost:
				return StoredDelete::Absent;
			}
		}
		return StoredDelete::Absent;
	}

	bool forget(uint16_t from, uint16_t to, int &forgotten)
	{
		return forgetStoredSubscriptions<int>(
		    from, to, [this](StoredBatch<int> &batch) { return iterate(batch); },
		    [this](int key) { return remove(key); }, forgotten);
	}

	int inRange(uint16_t from, uint16_t to) const
	{
		int n = 0;
		for (const Record &record : records) n += record.handle >= from && record.handle <= to;
		return n;
	}
};

Store store(int count, uint16_t handle, Fault fault = Fault::None)
{
	Store s;
	for (int i = 0; i < count; i++) s.records.push_back({i, handle, fault});
	return s;
}

void removesEveryRecordInRange()
{
	Store s = store(20, 40);
	for (int i = 0; i < 5; i++) s.records.push_back({100 + i, 10, Fault::None});  // below the range
	int forgotten = 0;
	assert(s.forget(40, 0xFFFF, forgotten));
	assert(forgotten == 20);
	assert(s.inRange(40, 0xFFFF) == 0 && s.records.size() == 5);
	assert(s.passes == 3);  // 8, 8, 4
}

void exactlyOneFullBatch()
{
	Store s = store(8, 40);
	int forgotten = 0;
	assert(s.forget(40, 40, forgotten));
	assert(forgotten == 8 && s.records.empty());
	assert(s.passes == 2);  // the second finds none
}

// A full batch whose deletions all keep failing: the next pass would read the
// same eight records.
void fullBatchOfPersistentFailures()
{
	Store s = store(12, 40, Fault::Fails);
	int forgotten = 0;
	assert(!s.forget(40, 0xFFFF, forgotten));
	assert(forgotten == 0);
	assert(s.passes == 1);
	assert(s.inRange(40, 0xFFFF) == 12);
}

// A full batch with one persistent failure among removals that work.
void fullBatchWithOnePersistentFailure()
{
	Store s = store(12, 40);
	s.records[3].fault = Fault::Fails;
	int forgotten = 0;
	assert(!s.forget(40, 0xFFFF, forgotten));
	assert(forgotten == 7);
	assert(s.passes == 1);
}

// A short batch with a persistent failure: the pass is the last one, and the
// record it left is reported.
void shortBatchWithPersistentFailure()
{
	Store s = store(3, 40);
	s.records[1].fault = Fault::Fails;
	int forgotten = 0;
	assert(!s.forget(40, 0xFFFF, forgotten));
	assert(forgotten == 2);
	assert(s.inRange(40, 0xFFFF) == 1);
	assert(s.passes == 1);
}

// A short batch of persistent failures only.
void shortBatchOfPersistentFailures()
{
	Store s = store(5, 40, Fault::Fails);
	int forgotten = 0;
	assert(!s.forget(40, 0xFFFF, forgotten));
	assert(forgotten == 0 && s.passes == 1);
}

// A deletion that took the record out of RAM but could not persist that: the
// iteration no longer lists it, yet it is back at the next boot.
void unpersistedDeletionIsAFailure()
{
	Store s = store(3, 40);
	s.records[0].fault = Fault::Unpersisted;
	int forgotten = 0;
	assert(!s.forget(40, 0xFFFF, forgotten));
	assert(s.inRange(40, 0xFFFF) == 0);

	Store full = store(10, 40, Fault::Unpersisted);
	forgotten = 0;
	assert(!full.forget(40, 0xFFFF, forgotten));
	assert(full.passes == 1);
}

// Records the store lists but says are absent: no progress, so it stops.
void fullBatchWithoutProgressStops()
{
	Store s = store(9, 40, Fault::Ghost);
	int forgotten = 0;
	assert(!s.forget(40, 0xFFFF, forgotten));
	assert(s.passes == 1);
}

// Absent records in a short batch are gone already.
void absentRecordsInAShortBatchAreGone()
{
	Store s = store(2, 40, Fault::Ghost);
	int forgotten = 0;
	assert(s.forget(40, 0xFFFF, forgotten));
	assert(forgotten == 0);
}

void iterationFailure()
{
	Store first = store(3, 40);
	first.failIterationAtPass = 0;
	int forgotten = 0;
	assert(!first.forget(40, 0xFFFF, forgotten));
	assert(forgotten == 0 && first.records.size() == 3);

	Store second = store(12, 40);
	second.failIterationAtPass = 1;
	forgotten = 0;
	assert(!second.forget(40, 0xFFFF, forgotten));
	assert(forgotten == 8 && second.passes == 2);
}

// The driver's decisions around a cleanup.
void decisions()
{
	// At boot, or after the table changed, from the lower of the two starts.
	assert(layoutCleanupFrom(true, false, 38, 48) == 38);
	assert(layoutCleanupFrom(false, true, 48, 38) == 38);
	assert(layoutCleanupFrom(true, false, 0, 48) == 48);
	assert(layoutCleanupFrom(true, false, 38, 0) == 38);
	assert(layoutCleanupFrom(true, false, 0, 0) == 0);
	assert(layoutCleanupFrom(false, false, 38, 48) == 0);  // nothing changed

	// A cleanup covers an earlier failure's range too.
	assert(cleanupFrom(48, 0) == 48);
	assert(cleanupFrom(48, 38) == 38);
	assert(cleanupFrom(38, 48) == 38);
	assert(cleanupFrom(0, 38) == 38);
	assert(cleanupFrom(0, 0) == 0);

	// Kept for the next boot: the channel's start, or after a failure the
	// lowest start still to be cleaned.
	assert(recordedChannelStart(true, 48, 38) == 48);
	assert(recordedChannelStart(true, 0, 38) == 0);
	assert(recordedChannelStart(false, 48, 38) == 38);
	assert(recordedChannelStart(false, 0, 38) == 38);
	assert(recordedChannelStart(false, 38, 48) == 38);

	// Restored subscriptions to the notify handle: not while stored ones at or
	// below it may be stale.
	assert(restoredTrusted(0, 40));
	assert(!restoredTrusted(38, 40));
	assert(!restoredTrusted(40, 40));
	assert(restoredTrusted(41, 40));
}

}  // namespace

int main()
{
	removesEveryRecordInRange();
	exactlyOneFullBatch();
	fullBatchOfPersistentFailures();
	fullBatchWithOnePersistentFailure();
	shortBatchWithPersistentFailure();
	shortBatchOfPersistentFailures();
	unpersistedDeletionIsAFailure();
	fullBatchWithoutProgressStops();
	absentRecordsInAShortBatchAreGone();
	iterationFailure();
	decisions();
	std::puts("stored subscription cleanup: ok");
	return 0;
}
