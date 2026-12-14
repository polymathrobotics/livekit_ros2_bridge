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

#include "core/executor_stall_watchdog.hpp"

#include <chrono>
#include <optional>
#include <thread>
#include <utility>

#include "utils/log_event.hpp"

namespace livekit_ros2_bridge
{

namespace
{

constexpr auto kExitDelay = std::chrono::milliseconds(100);

// Adds the duration and label of each kind of work that has reached the threshold, and returns
// whether it added any.
bool addWorkFields(
  LogEvent & event, const RosExecutorQueue::WorkSnapshot & snapshot, std::chrono::milliseconds threshold)
{
  bool added = false;
  if (snapshot.oldest_queued.has_value() && snapshot.oldest_queued->age >= threshold) {
    event.field("queued_wait_ms", snapshot.oldest_queued->age.count())
      .field("queued_label", snapshot.oldest_queued->label);
    added = true;
  }
  if (snapshot.running.has_value() && snapshot.running->age >= threshold) {
    event.field("running_ms", snapshot.running->age.count()).field("running_label", snapshot.running->label);
    added = true;
  }
  return added;
}

}  // namespace

ExecutorStallWatchdog::ExecutorStallWatchdog(Limits limits, Hooks hooks, rclcpp::Logger logger)
: limits_(limits)
, hooks_(std::move(hooks))
, logger_(std::move(logger))
, warn_throttle_(limits.warn_interval)
{
  thread_ = std::thread([this]() { run(); });
}

ExecutorStallWatchdog::~ExecutorStallWatchdog()
{
  stop();
}

void ExecutorStallWatchdog::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_requested_ = true;
  }
  wake_.notify_all();

  if (thread_.joinable()) {
    thread_.join();
  }
}

void ExecutorStallWatchdog::run()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (!stop_requested_) {
    // The lock is released while checking so neither logging nor the queue snapshot blocks stop().
    lock.unlock();
    const bool exit_requested = check();
    lock.lock();

    if (exit_requested) {
      return;
    }

    wake_.wait_for(lock, limits_.poll_interval, [this]() { return stop_requested_; });
  }
}

bool ExecutorStallWatchdog::check()
{
  const auto snapshot = hooks_.snapshot();
  if (exitIfStuck(snapshot) || exitIfShutdownStalled(snapshot)) {
    return true;
  }

  LogEvent event(logger_, "executor_work_stalled");
  if (addWorkFields(event, snapshot, limits_.warn_after) && warn_throttle_.record() > 0U) {
    event.warn();
  }
  return false;
}

bool ExecutorStallWatchdog::exitIfStuck(const RosExecutorQueue::WorkSnapshot & snapshot)
{
  LogEvent event(logger_, "executor_watchdog_shutdown");
  event.field("shutdown_reason", "stuck_work").field("exit_after_ms", limits_.exit_after.count());
  if (!addWorkFields(event, snapshot, limits_.exit_after)) {
    return false;
  }

  event.error();
  std::this_thread::sleep_for(kExitDelay);
  hooks_.exit_process();
  return true;
}

bool ExecutorStallWatchdog::exitIfShutdownStalled(const RosExecutorQueue::WorkSnapshot & snapshot)
{
  if (!hooks_.shutdown_requested()) {
    return false;
  }

  const auto now = SteadyClock::now();
  if (!shutdown_seen_at_.has_value()) {
    shutdown_seen_at_ = now;
  }
  if (now - *shutdown_seen_at_ < limits_.shutdown_grace) {
    return false;
  }

  LogEvent event(logger_, "executor_watchdog_shutdown");
  event.field("shutdown_reason", "shutdown_timeout").field("shutdown_grace_ms", limits_.shutdown_grace.count());
  addWorkFields(event, snapshot, std::chrono::milliseconds::zero());
  event.error();
  std::this_thread::sleep_for(kExitDelay);
  hooks_.exit_process();
  return true;
}

}  // namespace livekit_ros2_bridge
