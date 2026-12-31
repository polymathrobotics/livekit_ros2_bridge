// Copyright 2026 Polymath Robotics, Inc.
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
#include <memory>

namespace livekit_ros2_bridge
{

// Copies share the target's deadline so forwarding can stop even when teardown is blocked.
// Copy-only so moving a lease never leaves a moved-from instance with a null handle.
class ForwardingLease final
{
public:
  using Clock = std::chrono::steady_clock;

  ForwardingLease() = default;
  ForwardingLease(const ForwardingLease &) = default;
  ForwardingLease & operator=(const ForwardingLease &) = default;

  void setExpiry(Clock::time_point expiry)
  {
    expiry_->store(expiry);
  }

  bool expired() const
  {
    return Clock::now() >= expiry_->load();
  }

private:
  std::shared_ptr<std::atomic<Clock::time_point>> expiry_ =
    std::make_shared<std::atomic<Clock::time_point>>(Clock::time_point::max());
};

}  // namespace livekit_ros2_bridge
