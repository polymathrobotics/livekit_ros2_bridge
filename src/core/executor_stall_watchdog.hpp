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
#include <cstdlib>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

#include "core/ros_executor_queue.hpp"
#include "rclcpp/logger.hpp"
#include "utils/event_throttle.hpp"

namespace livekit_ros2_bridge
{

// Watches the ROS executor queue from its own thread, since a stuck executor cannot report itself.
// Warns on slow queue work, and exits the process (like ConnectionWatchdog) when work is stuck for
// good or a requested shutdown never completes. Work outside the queue is not seen.
class ExecutorStallWatchdog final
{
public:
  struct Limits
  {
    std::chrono::milliseconds warn_after = std::chrono::seconds(5);
    std::chrono::milliseconds warn_interval = std::chrono::seconds(30);
    std::chrono::milliseconds exit_after = std::chrono::seconds(120);
    std::chrono::milliseconds shutdown_grace = std::chrono::seconds(10);
    std::chrono::milliseconds poll_interval = std::chrono::seconds(1);
  };

  struct Hooks
  {
    std::function<RosExecutorQueue::WorkSnapshot()> snapshot;
    std::function<bool()> shutdown_requested;
    std::function<void()> exit_process = []() { std::_Exit(EXIT_FAILURE); };
  };

  ExecutorStallWatchdog(Limits limits, Hooks hooks, rclcpp::Logger logger);
  ~ExecutorStallWatchdog();

  ExecutorStallWatchdog(const ExecutorStallWatchdog &) = delete;
  ExecutorStallWatchdog & operator=(const ExecutorStallWatchdog &) = delete;
  ExecutorStallWatchdog(ExecutorStallWatchdog &&) = delete;
  ExecutorStallWatchdog & operator=(ExecutorStallWatchdog &&) = delete;

  void stop();

private:
  using SteadyClock = std::chrono::steady_clock;

  void run();
  // Returns true once the exit hook ran, which ends the thread.
  bool check();
  bool exitIfStuck(const RosExecutorQueue::WorkSnapshot & snapshot);
  bool exitIfShutdownStalled(const RosExecutorQueue::WorkSnapshot & snapshot);

  Limits limits_;
  Hooks hooks_;
  rclcpp::Logger logger_;
  EventThrottle warn_throttle_;
  // Only touched by the watchdog thread.
  std::optional<SteadyClock::time_point> shutdown_seen_at_;

  std::mutex mutex_;
  std::condition_variable wake_;
  bool stop_requested_ = false;
  std::thread thread_;
};

}  // namespace livekit_ros2_bridge
