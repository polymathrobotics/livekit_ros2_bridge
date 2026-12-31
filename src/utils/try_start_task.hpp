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
#include <utility>

namespace livekit_ros2_bridge
{

// The caller serializes admission and releases the futures before tearing down
// resources used by a task. A busy slot never holds pending work.
template <std::size_t Size, typename Task>
bool tryStartTask(std::array<std::future<void>, Size> & tasks, Task && run)
{
  for (auto & task : tasks) {
    if (!task.valid() || task.wait_for(std::chrono::seconds::zero()) == std::future_status::ready) {
      // Join any completed worker before spawning its replacement, and leave the slot empty if async throws.
      task = {};
      // A ready future can retain its callable. Move the job into the worker so its captures are released on return.
      task = std::async(std::launch::async, [](auto job) { job(); }, std::forward<Task>(run));
      return true;
    }
  }
  return false;
}

}  // namespace livekit_ros2_bridge
