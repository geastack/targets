// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <mutex>

namespace gea::platform::esp32::services {

// Some memory can only change hands on the frame task, because the display's
// buffers move for it. This is how every other task gets at it: it asks and
// waits, and the frame task sees to it at the start of a frame.
template <std::size_t Blocks>
class FrameTaskLoans {
public:
  // Null when no frame has come by for as long as `patience`.
  void *ask(std::size_t bytes, std::chrono::milliseconds patience) {
    const std::lock_guard<std::mutex> turn(turn_);
    std::unique_lock<std::mutex> lock(mutex_);
    wanted_ = bytes;
    lent_ = nullptr;
    pending_ = true;
    answered_.wait_for(lock, patience, [this] { return wanted_ == 0; });
    // It must not be answered once nobody waits for it.
    wanted_ = 0;
    return lent_;
  }

  // Every block that can be out has a place here. False for one too many.
  bool giveBack(void *block) {
    const std::lock_guard<std::mutex> lock(mutex_);
    for (void *&place : returned_) {
      if (place) continue;
      place = block;
      pending_ = true;
      return true;
    }
    return false;
  }

  // On the frame task, once a frame. What was given back is there to be lent.
  template <typename Lend, typename TakeBack>
  void serve(Lend lend, TakeBack takeBack) {
    if (!pending_.load(std::memory_order_acquire)) return;
    const std::lock_guard<std::mutex> lock(mutex_);
    pending_ = false;
    for (void *&place : returned_) {
      if (place) takeBack(place);
      place = nullptr;
    }
    if (wanted_ == 0) return;
    lent_ = lend(wanted_);
    wanted_ = 0;
    answered_.notify_one();
  }

private:
  std::mutex turn_;
  std::mutex mutex_;
  std::condition_variable answered_;
  std::atomic<bool> pending_{false};
  std::size_t wanted_ = 0;
  void *lent_ = nullptr;
  std::array<void *, Blocks> returned_{};
};

} // namespace gea::platform::esp32::services
