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
#include <cstddef>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>

#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/node_interfaces/node_waitables_interface.hpp"
#include "rclcpp/waitable.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"

namespace livekit_ros2_bridge
{

// Runs submitted work from the node's ROS executor via a default-group waitable.
// Pending futures fail on shutdown; the node must outlive the queue.
class RosExecutorQueue final
{
public:
  using NodeInterfaces = rclcpp::node_interfaces::
    NodeInterfaces<rclcpp::node_interfaces::NodeBaseInterface, rclcpp::node_interfaces::NodeWaitablesInterface>;

  using SteadyClock = std::chrono::steady_clock;

  struct WorkAge
  {
    std::chrono::milliseconds age;
    std::string label;
  };

  // How long the oldest queued task has waited and how long the running task has run.
  struct WorkSnapshot
  {
    std::optional<WorkAge> oldest_queued;
    std::optional<WorkAge> running;
  };

  explicit RosExecutorQueue(NodeInterfaces interfaces);
  ~RosExecutorQueue();

  // Enqueues work in FIFO order. If shutdown() wins before drain() claims the
  // task, the returned future completes with the queue's shutdown error. The
  // optional label names the kind of work in stall reports.
  template <typename Fn>
  auto submit(Fn && fn, std::string_view label = {}) -> std::future<std::invoke_result_t<Fn>>
  {
    using Result = std::invoke_result_t<Fn>;

    auto promise = std::make_shared<std::promise<Result>>();
    auto future = promise->get_future();

    Task task;
    task.label = std::string(label);
    task.run = [promise, fn = std::forward<Fn>(fn)]() mutable {
      try {
        if constexpr (std::is_void_v<Result>) {
          fn();
          promise->set_value();
        } else {
          promise->set_value(fn());
        }
      } catch (...) {
        promise->set_exception(std::current_exception());
      }
    };
    task.cancel = [promise]() {
      try {
        throw std::runtime_error("ROS executor queue is shut down.");
      } catch (...) {
        promise->set_exception(std::current_exception());
      }
    };

    auto state = state_;
    std::unique_lock<std::mutex> lock(state->mutex);
    if (state->shutdown) {
      lock.unlock();
      // submit() runs on any caller thread (SDK callbacks, RPC handlers), so this throttle is shared
      // across threads.
      if (const std::size_t pending = state->rejected_log_throttle.record(); pending > 0U) {
        LogEvent(logger_, "executor_task_rejected").field("reason", "shutdown").field("count", pending).warn();
      }
      task.cancel();
      return future;
    }

    task.enqueued_at = SteadyClock::now();
    state->tasks.push(std::move(task));
    lock.unlock();

    wake();

    return future;
  }

  // Cancels queued work and waits for any active drain from another thread.
  void shutdown();

  // Safe from any thread, including while the executor is stuck in a task.
  WorkSnapshot snapshot(SteadyClock::time_point now = SteadyClock::now()) const;

private:
  class DrainWaitable;

  struct Task
  {
    std::function<void()> run;
    std::function<void()> cancel;
    std::string label;
    SteadyClock::time_point enqueued_at;
  };

  struct RunningTask
  {
    std::string label;
    SteadyClock::time_point started_at;
  };

  static constexpr auto kLogThrottle = std::chrono::seconds(5);

  struct State
  {
    std::mutex mutex;
    std::queue<Task> tasks;
    std::optional<RunningTask> running;
    EventThrottle rejected_log_throttle{kLogThrottle};

    bool shutdown = false;

    // Identifies the active drain so shutdown() can wait without deadlocking when
    // called by the drain owner.
    std::condition_variable idle;
    bool draining = false;
    std::thread::id drain_owner{};
  };

  inline static const auto logger_ = rclcpp::get_logger("livekit_ros2_bridge.ros_executor_queue");

  std::shared_ptr<State> state_;
  // The node may keep the waitable while its executor is still spinning. The
  // waitable only keeps weak queue state, so late executor callbacks are no-ops.
  std::shared_ptr<DrainWaitable> waitable_;
  rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr waitables_;

  static void drain(const std::shared_ptr<State> & state);
  static void awaitIdle(const std::shared_ptr<State> & state);
  void wake();
};

}  // namespace livekit_ros2_bridge
