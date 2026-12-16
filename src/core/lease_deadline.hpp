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

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <utility>

namespace livekit_ros2_bridge
{

// The lease manager updates the last live expiry. Input callbacks can stop delivery
// at that instant even when housekeeping cannot tear down the publisher yet.
class LeaseDeadline final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  using NowProvider = std::function<TimePoint()>;

  explicit LeaseDeadline(TimePoint expires_at, NowProvider now = Clock::now)
  : expires_at_(expires_at)
  , now_(std::move(now))
  {}

  // The manager serializes renewals. Older packets must never shorten a live lease.
  void extend(TimePoint expires_at)
  {
    if (expires_at > expires_at_.load()) {
      expires_at_.store(expires_at);
    }
  }

  bool active(TimePoint now) const
  {
    return now < expires_at_.load();
  }

  bool active() const
  {
    return active(now_());
  }

private:
  std::atomic<TimePoint> expires_at_;
  NowProvider now_;
};

// Standalone publishers have no lease.
inline bool leaseExpired(const std::shared_ptr<const LeaseDeadline> & deadline)
{
  return deadline != nullptr && !deadline->active();
}

}  // namespace livekit_ros2_bridge
