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
#include <exception>
#include <future>
#include <optional>
#include <thread>
#include <utility>

namespace livekit_ros2_bridge::test_support
{

// Runs `task` on a detached thread that is abandoned on timeout, so a deadlock fails the
// test instead of hanging the binary. The task must own (shared_ptr) everything it touches;
// `get()` rethrows its exception.
class DetachedTask
{
public:
  template <typename Task>
  explicit DetachedTask(Task task)
  {
    std::promise<void> started;
    std::promise<void> finished;
    started_ = started.get_future();
    finished_ = finished.get_future().share();
    std::thread([task = std::make_optional(std::move(task)),
                 started = std::move(started),
                 finished = std::move(finished)]() mutable {
      started.set_value();
      std::exception_ptr failure;
      try {
        (*task)();
      } catch (...) {
        failure = std::current_exception();
      }
      // Moving a closure can copy its const captures. Destroy it before signaling completion.
      task.reset();
      if (failure) {
        finished.set_exception(failure);
      } else {
        finished.set_value();
      }
    }).detach();
  }

  template <typename Duration>
  bool waitForStart(Duration timeout) const
  {
    return started_.wait_for(timeout) == std::future_status::ready;
  }

  template <typename Duration>
  bool waitFor(Duration timeout) const
  {
    return finished_.wait_for(timeout) == std::future_status::ready;
  }

  bool ready() const
  {
    return waitFor(std::chrono::milliseconds(0));
  }

  void get() const
  {
    finished_.get();
  }

private:
  std::future<void> started_;
  std::shared_future<void> finished_;
};

// Runs `task` like DetachedTask and reports whether it finished within `timeout`.
template <typename Task>
bool finishesWithin(std::chrono::milliseconds timeout, Task task)
{
  const DetachedTask detached(std::move(task));
  if (!detached.waitFor(timeout)) {
    return false;
  }
  detached.get();
  return true;
}

}  // namespace livekit_ros2_bridge::test_support
