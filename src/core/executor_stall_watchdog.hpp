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
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

#include "core/ros_executor_queue.hpp"
#include "rclcpp/logger.hpp"
#include "utils/event_throttle.hpp"

namespace livekit_ros2_bridge
{

// Warns from its own thread (a stuck executor cannot report itself) when queued or running queue
// work takes too long. Work outside the queue is not seen.
class ExecutorStallWatchdog final
{
public:
  struct Limits
  {
    std::chrono::milliseconds warn_after = std::chrono::seconds(5);
    std::chrono::milliseconds warn_interval = std::chrono::seconds(30);
    std::chrono::milliseconds poll_interval = std::chrono::seconds(1);
  };

  struct Hooks
  {
    std::function<RosExecutorQueue::WorkSnapshot()> snapshot;
  };

  ExecutorStallWatchdog(Limits limits, Hooks hooks, rclcpp::Logger logger);
  ~ExecutorStallWatchdog();

  ExecutorStallWatchdog(const ExecutorStallWatchdog &) = delete;
  ExecutorStallWatchdog & operator=(const ExecutorStallWatchdog &) = delete;
  ExecutorStallWatchdog(ExecutorStallWatchdog &&) = delete;
  ExecutorStallWatchdog & operator=(ExecutorStallWatchdog &&) = delete;

  void stop();

private:
  void run();
  void check();

  Limits limits_;
  Hooks hooks_;
  rclcpp::Logger logger_;
  EventThrottle warn_throttle_;

  std::mutex mutex_;
  std::condition_variable wake_;
  bool stop_requested_ = false;
  std::thread thread_;
};

}  // namespace livekit_ros2_bridge
