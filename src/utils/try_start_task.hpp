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

#include <array>
#include <chrono>
#include <cstddef>
#include <future>
#include <optional>
#include <type_traits>
#include <utility>

#include "utils/scope_exit.hpp"

namespace livekit_ros2_bridge
{

// The caller serializes admission and releases the futures before tearing down
// resources used by a task. Returns false without queueing when all slots are
// busy. Uncaught exceptions from `run` are not observed; tasks must handle and
// log their own errors.
template <std::size_t Size, typename Task>
[[nodiscard]] bool tryStartTask(std::array<std::future<void>, Size> & tasks, Task && run)
{
  for (auto & task : tasks) {
    if (!task.valid() || task.wait_for(std::chrono::seconds::zero()) == std::future_status::ready) {
      // Join any completed worker before spawning its replacement, and leave the slot empty if constructing
      // the task or launching the thread throws.
      task = {};
      // Destroy the task inside std::async's stored state before the future becomes ready, even if it
      // has const captures or a deleted/suppressed move constructor. Take the optional by rvalue
      // reference so reset() clears the stored optional directly (moving a std::optional leaves its
      // source engaged).
      task = std::async(
        std::launch::async,
        [](std::optional<std::decay_t<Task>> && job) {
          const ScopeExit release([&job]() { job.reset(); });
          (*job)();
        },
        std::optional<std::decay_t<Task>>(std::in_place, std::forward<Task>(run)));
      return true;
    }
  }
  return false;
}

}  // namespace livekit_ros2_bridge
