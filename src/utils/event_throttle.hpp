// Copyright 2025 Polymath Robotics, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <chrono>
#include <cstddef>
#include <mutex>

namespace livekit_ros2_bridge
{

// Rate limits a repeated log event; record() returns how many occurrences were folded when one may
// be logged. Thread-safe, on the steady clock so stalled ROS sim time is harmless. Folded counts
// surface only on a later call (never flushed on their own); reset() clears them.
class EventThrottle
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit EventThrottle(std::chrono::steady_clock::duration interval)
  : interval_(interval)
  {}

  EventThrottle(const EventThrottle &) = delete;
  EventThrottle & operator=(const EventThrottle &) = delete;
  EventThrottle(EventThrottle &&) = delete;
  EventThrottle & operator=(EventThrottle &&) = delete;

  // Returns the pending count on the first call and after each interval; otherwise returns 0.
  std::size_t record()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return recordLocked(std::chrono::steady_clock::now());
  }

  // Same as record(), with the current time supplied by the caller.
  std::size_t record(TimePoint now)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return recordLocked(now);
  }

  // Forgets pending occurrences and the interval, so the next record() emits immediately.
  void reset()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    pending_ = 0U;
    next_allowed_at_ = TimePoint::min();
  }

private:
  std::size_t recordLocked(TimePoint now)
  {
    ++pending_;
    if (now >= next_allowed_at_) {
      const std::size_t pending = pending_;
      pending_ = 0U;
      next_allowed_at_ = now + interval_;
      return pending;
    }
    return 0U;
  }

  const std::chrono::steady_clock::duration interval_;
  std::mutex mutex_;
  std::size_t pending_ = 0U;
  TimePoint next_allowed_at_ = TimePoint::min();
};

}  // namespace livekit_ros2_bridge
