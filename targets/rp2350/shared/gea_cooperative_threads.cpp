// Cooperative threads on core 0: what host/cooperative_threads.h asks of a
// target without gthreads, and what host/worker.cpp runs dedicated workers on.
//
// Core 1 renders pixels and never touches a runtime object, so workers cannot
// go there; they share core 0 with the program instead. Each thread has its
// own stack and its own copy of the TLS segment, so the runtime's realm, pool
// and collector state stay per thread exactly as under real threads. A thread
// runs until it waits or yields and then always returns to the main thread,
// which runs the others in the frame loop's idle time (runThreadsUntil).

#include "host/cooperative_threads.h"

#include <rp2350_gea_platform.h>

#include "pico/stdlib.h"

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

extern "C" {
extern void *gea_tls_current;
extern volatile bool gea_worker_tick;
extern char __gea_tls_thread_pointer[];
extern char __gea_tdata_start[];
extern char __tdata_end[];
extern char __tls_end[];
extern char __gea_tdata_load[];
extern char __arm32_tls_tcb_offset[];
void gea_cooperative_switch(void **saveSp, void *nextSp, std::uint32_t nextStackLimit);
}

namespace {

struct Thread {
	void *sp = nullptr;
	// MSPLIM while it runs: a worker overflowing its stack faults instead of
	// writing over the heap below it.
	std::uint32_t stackLimit = 0;
	void *threadPointer = nullptr;
	void *memory = nullptr;
	std::function<void()> body;
	bool finished = false;
	bool waiting = false;
	bool hasDeadline = false;
	const volatile std::uint32_t *waitGeneration = nullptr;
	std::uint32_t waitSeen = 0;
	std::uint64_t wakeAtUs = 0;
};

Thread gMain;
Thread *gCurrent = &gMain;
std::vector<Thread *> gThreads;
std::uint64_t gSliceEndUs = 0;
std::size_t gNextThread = 0;

std::uint32_t readStackLimit()
{
	std::uint32_t value;
	__asm volatile("mrs %0, msplim" : "=r"(value));
	return value;
}

void switchTo(Thread &next)
{
	Thread &previous = *gCurrent;
	gCurrent = &next;
	gea_tls_current = next.threadPointer;
	gea_cooperative_switch(&previous.sp, next.sp, next.stackLimit);
}

bool ready(const Thread &thread, std::uint64_t nowUs)
{
	if (thread.finished) return false;
	if (!thread.waiting) return true;
	if (*thread.waitGeneration != thread.waitSeen) return true;
	return thread.hasDeadline && nowUs >= thread.wakeAtUs;
}

void reapFinished()
{
	for (std::size_t i = 0; i < gThreads.size();) {
		Thread *thread = gThreads[i];
		if (!thread->finished) {
			++i;
			continue;
		}
		std::free(thread->memory);
		delete thread;
		gThreads.erase(gThreads.begin() + static_cast<std::ptrdiff_t>(i));
	}
}

// Keep the next worker first in line if this pass exhausts a frame.
// An over-budget frame still gives one ready worker a bounded turn.
bool runReadyThreads(std::uint64_t deadlineUs = 0)
{
	bool ran = false;
	for (std::size_t left = gThreads.size(); left; --left) {
		const auto now = time_us_64();
		if (ran && deadlineUs && now >= deadlineUs) break;
		if (gNextThread >= gThreads.size()) gNextThread = 0;
		Thread &thread = *gThreads[gNextThread++];
		if (!ready(thread, now)) continue;
		thread.waiting = false;
		gSliceEndUs = now + 4000;
		if (deadlineUs && deadlineUs < gSliceEndUs) gSliceEndUs = deadlineUs;
		gea_worker_tick = now >= gSliceEndUs;
		switchTo(thread);
		gSliceEndUs = 0;
		ran = true;
	}
	reapFinished();
	return ran;
}

// Nothing is ready: only a deadline can make a thread ready before the main
// thread runs again, since every notify comes from a thread on this core.
void sleepUntilNextWake(std::uint64_t limitUs)
{
	std::uint64_t wakeUs = limitUs;
	for (const Thread *thread : gThreads)
		if (thread->waiting && thread->hasDeadline && thread->wakeAtUs < wakeUs) wakeUs = thread->wakeAtUs;
	const std::uint64_t nowUs = time_us_64();
	if (wakeUs > nowUs) sleep_us(wakeUs - nowUs);
}

[[noreturn]] void threadEntry()
{
	Thread &self = *gCurrent;
	try {
		self.body();
	} catch (...) {
		// host/worker.cpp reports a worker's errors through its context; this
		// only keeps an escaped one from unwinding past the stack's first frame.
	}
	self.body = nullptr;
	self.finished = true;
	switchTo(gMain);
	__builtin_unreachable();
}

}  // namespace

// Saves the callee-saved registers on the current stack and restores the
// next thread's. A new thread's stack is laid out to "return" into threadEntry.
extern "C" __attribute__((naked)) void gea_cooperative_switch(void **, void *, std::uint32_t)
{
	__asm volatile(
	    "push {r4-r11, lr}\n"
#if defined(__ARM_FP)
	    "vpush {s16-s31}\n"
#endif
	    "mov r3, sp\n"
	    "str r3, [r0]\n"
	    // The next stack may lie below this one's limit: lift it while moving.
	    "movs r3, #0\n"
	    "msr msplim, r3\n"
	    "mov sp, r1\n"
	    "msr msplim, r2\n"
#if defined(__ARM_FP)
	    "vpop {s16-s31}\n"
#endif
	    "pop {r4-r11, pc}\n");
}

// Called only by generated worker code, never by the render core. The
// stack switch preserves the active callback, its TLS and its local state.
extern "C" void gea_worker_checkpoint()
{
	if (gCurrent == &gMain) return;
	if (time_us_64() < gSliceEndUs) {
		gea_worker_tick = false;
		return;
	}
	if (!gea_worker_holds_mutex()) switchTo(gMain);
}

namespace gea::host::cooperative {

bool start(std::function<void()> body, std::size_t stackBytes)
{
	if (gThreads.empty() && gMain.threadPointer == nullptr) {
		gMain.threadPointer = __gea_tls_thread_pointer;
		gMain.stackLimit = readStackLimit();
	}
	const auto tcbBytes = reinterpret_cast<std::uintptr_t>(__arm32_tls_tcb_offset);
	const std::size_t dataBytes = static_cast<std::size_t>(__tdata_end - __gea_tdata_start);
	const std::size_t segmentBytes = static_cast<std::size_t>(__tls_end - __gea_tdata_start);
	stackBytes = (stackBytes + 7u) & ~std::size_t{7};
	const std::size_t tlsBytes = (tcbBytes + segmentBytes + 7u) & ~std::size_t{7};
	// The EABI wants an 8-byte aligned stack; the heap guarantees only 4.
	void *allocation = std::malloc(stackBytes + tlsBytes + 7u);
	if (!allocation) return false;
	auto *memory = reinterpret_cast<std::uint8_t *>((reinterpret_cast<std::uintptr_t>(allocation) + 7u) & ~std::uintptr_t{7});

	auto *thread = new Thread;
	thread->memory = allocation;
	thread->body = std::move(body);
	thread->stackLimit = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(memory));

	std::uint8_t *threadPointer = memory + stackBytes;
	std::memset(threadPointer, 0, tlsBytes);
	std::memcpy(threadPointer + tcbBytes, __gea_tdata_load, dataBytes);
	thread->threadPointer = threadPointer;

	// The frame gea_cooperative_switch pops: s16-s31, r4-r11, then pc.
#if defined(__ARM_FP)
	constexpr std::size_t kFloatWords = 16;
#else
	constexpr std::size_t kFloatWords = 0;
#endif
	constexpr std::size_t kFrameWords = kFloatWords + 8 + 1;
	auto *frame = reinterpret_cast<std::uint32_t *>(threadPointer) - kFrameWords;
	std::memset(frame, 0, kFrameWords * sizeof(std::uint32_t));
	frame[kFrameWords - 1] = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&threadEntry));
	thread->sp = frame;

	gThreads.push_back(thread);
	return true;
}

void yield()
{
	if (gCurrent != &gMain) {
		switchTo(gMain);
		return;
	}
	runReadyThreads();
}

void ConditionVariable::waitFor(std::unique_lock<std::mutex> &lock, std::int64_t timeoutUs)
{
	const std::uint64_t nowUs = time_us_64();
	if (gCurrent != &gMain) {
		Thread &self = *gCurrent;
		self.waiting = true;
		self.waitGeneration = &generation_;
		self.waitSeen = generation_;
		self.hasDeadline = timeoutUs >= 0;
		self.wakeAtUs = nowUs + static_cast<std::uint64_t>(timeoutUs > 0 ? timeoutUs : 0);
		lock.unlock();
		switchTo(gMain);
		lock.lock();
		return;
	}
	// The main thread waits by running the others; callers re-check.
	lock.unlock();
	if (!runReadyThreads()) {
		const std::uint64_t limitUs = nowUs + (timeoutUs >= 0 && timeoutUs < 1000 ? static_cast<std::uint64_t>(timeoutUs) : 1000u);
		sleepUntilNextWake(limitUs);
	}
	lock.lock();
}

}  // namespace gea::host::cooperative

namespace gea::rp2350 {

void runThreadsUntil(std::uint64_t deadlineUs)
{
	if (gThreads.empty()) {
		sleepUntilNextWake(deadlineUs);
		return;
	}
	// One pass even past the deadline: a frame loop that never has time left
	// must not starve its workers. Each turn ends at the worker's next wait or
	// its loop's yield, after at most one bounded dispatch turn.
	do {
		if (!runReadyThreads(deadlineUs)) sleepUntilNextWake(deadlineUs);
	} while (time_us_64() < deadlineUs);
}

}  // namespace gea::rp2350
