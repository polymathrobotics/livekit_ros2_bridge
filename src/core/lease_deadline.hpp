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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace livekit_ros2_bridge
{

// A continuous lease shared by queued demands and their publisher. Admission
// updates delivery immediately, even while the worker is publishing another track.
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

  // Use a separate id because two admissions can have the same receipt time.
  std::uint64_t renew(const std::string & requester, TimePoint expiry, int interval_ms)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = leases_.find(requester);
    if (it != leases_.end() && it->second.expiry > expiry) {
      return 0;
    }
    const auto id = ++last_id_;
    leases_.insert_or_assign(requester, Lease{expiry, interval_ms, id});
    fastest_.reset();
    extend(expiry);
    return id;
  }

  void withdraw(const std::string & requester, std::uint64_t id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = leases_.find(requester);
    if (it == leases_.end() || it->second.id != id) {
      return;
    }
    leases_.erase(it);
    fastest_.reset();
    auto expiry = TimePoint::min();
    for (const auto & entry : leases_) {
      expiry = std::max(expiry, entry.second.expiry);
    }
    expires_at_.store(expiry);
  }

  void prune(TimePoint now)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fastest_ && fastest_->expiry <= now) {
      fastest_.reset();
    }
    for (auto it = leases_.begin(); it != leases_.end();) {
      if (it->second.expiry <= now) {
        it = leases_.erase(it);
      } else {
        ++it;
      }
    }
  }

  TimePoint now() const
  {
    return now_();
  }

  // Renewal and withdrawal clear the cache. Expiry is checked as frames arrive.
  // Standalone deadlines without requesters use the publisher's own interval.
  int intervalMs(TimePoint now, int fallback) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!fastest_ || fastest_->expiry <= now) {
      fastest_.reset();
      for (const auto & entry : leases_) {
        const auto & lease = entry.second;
        if (lease.expiry > now && (!fastest_ || lease.interval_ms < fastest_->interval_ms)) {
          fastest_ = lease;
        }
      }
    }
    return fastest_ ? fastest_->interval_ms : fallback;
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
  struct Lease
  {
    TimePoint expiry;
    int interval_ms;
    std::uint64_t id;
  };

  std::atomic<TimePoint> expires_at_;
  NowProvider now_;
  mutable std::mutex mutex_;
  std::uint64_t last_id_ = 0;
  std::map<std::string, Lease> leases_;
  mutable std::optional<Lease> fastest_;
};

// Standalone publishers have no lease.
inline bool leaseExpired(const std::shared_ptr<const LeaseDeadline> & deadline)
{
  return deadline != nullptr && !deadline->active();
}

}  // namespace livekit_ros2_bridge
