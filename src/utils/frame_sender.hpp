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

#include <chrono>
#include <future>
#include <mutex>
#include <utility>

#include "utils/pipeline_failure_handler.hpp"

namespace livekit_ros2_bridge::utils
{

// A single frame can be in flight, including while the worker is waking up. Keep
// the GStreamer callback free to return even if the SDK never returns.
class FrameSender final
{
public:
  template <typename Send>
  bool trySend(Send && send)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (result_.valid()) {
      if (result_.wait_for(std::chrono::seconds::zero()) != std::future_status::ready) {
        return false;
      }
      // Report the previous send's exception through the pipeline's normal failure path.
      result_.get();
    }
    task_ = std::packaged_task<void()>(std::forward<Send>(send));
    auto result = task_.get_future();
    // If starting the worker throws, keep admission open for the next attempt.
    if (!worker_.requestRun()) {
      return false;
    }
    result_ = std::move(result);
    return true;
  }

  // Stop the pipeline first. The publisher and connection must outlive an active send.
  void close()
  {
    worker_.close();
  }

private:
  std::mutex mutex_;
  std::packaged_task<void()> task_;
  std::future<void> result_;
  // requestRun() hands off task_ to the worker. Move it out before running
  // it, since the producer can replace it as soon as the future is ready.
  PipelineFailureHandler worker_{std::chrono::milliseconds::zero(), [this]() {
                                   auto task = std::move(task_);
                                   task();
                                 }};
};

}  // namespace livekit_ros2_bridge::utils
