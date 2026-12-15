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

#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

#include "utils/blocking_call_runner.hpp"

namespace livekit_ros2_bridge
{

// A spawn seam that queues jobs instead of running them; create it with std::make_shared.
class ManualSpawnQueue : public std::enable_shared_from_this<ManualSpawnQueue>
{
public:
  utils::BlockingCallRunner::Spawn spawn()
  {
    // Weak, because queued jobs hold the runner's state, which holds this seam.
    return [weak_queue = weak_from_this()](std::function<void()> job) {
      const auto queue = weak_queue.lock();
      if (queue == nullptr) {
        throw std::runtime_error("manual spawn queue is gone");
      }
      const std::lock_guard<std::mutex> lock(queue->mutex_);
      queue->jobs_.push_back(std::move(job));
    };
  }

  // Runs the oldest queued job on the calling thread; false when none was queued.
  bool runNext()
  {
    std::function<void()> job;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (jobs_.empty()) {
        return false;
      }
      job = std::move(jobs_.front());
      jobs_.pop_front();
    }
    job();
    return true;
  }

  // Runs queued jobs, including ones they queue, until none is left; returns how many ran.
  std::size_t runAll()
  {
    std::size_t ran = 0U;
    while (runNext()) {
      ++ran;
    }
    return ran;
  }

  std::size_t pendingCount() const
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return jobs_.size();
  }

  // Drops the queued jobs unrun, as a runner that is torn down would.
  void discardPending()
  {
    std::deque<std::function<void()>> discarded;
    const std::lock_guard<std::mutex> lock(mutex_);
    discarded.swap(jobs_);
  }

private:
  mutable std::mutex mutex_;
  std::deque<std::function<void()>> jobs_;
};

}  // namespace livekit_ros2_bridge
