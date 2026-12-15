#pragma once

#include <atomic>
#include <cstdint>
#include <cstdlib>

namespace gea::platform::esp32::display::detail {

// A submitted raster job borrows its caller's stack and framebuffer. A slow
// worker cannot be abandoned: returning would release both while it still draws.
template <typename Park, typename Clock, typename Report>
void joinRenderWorker(const std::atomic<bool> &done, Park park, Clock now, Report report) {
  const std::int64_t started = now();
  bool reportedSlow = false;
  while (!done.load(std::memory_order_acquire)) {
    park();
    const std::int64_t elapsed = now() - started;
    if (done.load(std::memory_order_acquire))
      break;
    if (elapsed >= 5000000) {
      report(elapsed, true);
      // A genuinely stuck worker must stop the app, never return a live job.
      std::abort();
    }
    if (!reportedSlow && elapsed >= 100000) {
      report(elapsed, false);
      reportedSlow = true;
    }
  }
}

// A compute task can outrank the renderer on the other CPU. Keep the
// normal priority (including the idle spin) except during a blocked join.
// Short, uncontended bands avoid touching the scheduler entirely.
template <typename Priority, typename SetPriority, typename Clock, typename Report>
void joinRowWorker(const std::atomic<bool> &done, Priority normal, Priority urgent,
                   SetPriority setPriority, Clock now, Report report) {
  if (done.load(std::memory_order_acquire)) return;
  const auto start = now();
  bool raised = false;
  joinRenderWorker(done, [&] {
    if (!raised && normal < urgent && now() - start >= 100) {
      setPriority(urgent);
      raised = true;
    }
  }, now, report);
  if (raised) setPriority(normal);
}

} // namespace gea::platform::esp32::display::detail
