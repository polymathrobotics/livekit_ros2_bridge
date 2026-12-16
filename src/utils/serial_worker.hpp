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
#include <chrono>
#include <cstddef>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/logging.hpp"
#include "utils/blocking_call_runner.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"

namespace livekit_ros2_bridge::utils
{

// Runs posted tasks one at a time, in order, on a BlockingCallRunner thread; post() never waits for a
// running task (unless the spawn seam runs the drain inline). Over capacity the oldest Droppable task
// is dropped, a Required one only when none is Droppable. A drain job holds shared state, not the
// worker.
class SerialWorker
{
public:
  using Task = std::function<void()>;

  SerialWorker(
    std::shared_ptr<BlockingCallRunner> runner,
    std::string label,
    std::size_t capacity,
    BlockingCallRunner::Priority priority = BlockingCallRunner::Priority::Droppable)
  : runner_(std::move(runner))
  , state_(std::make_shared<State>(std::move(label), std::max<std::size_t>(capacity, 1U), priority))
  {}

  SerialWorker(const SerialWorker &) = delete;
  SerialWorker & operator=(const SerialWorker &) = delete;

  ~SerialWorker()
  {
    close();
  }

  // Same as post(task, priority) with the priority the worker was built with.
  bool post(Task task)
  {
    return post(std::move(task), state_->priority);
  }

  // True means accepted, not that it will run: it is dropped (and counted) on overflow, close or a
  // refused concurrent drain start. False destroys the task unrun: closed, or this post's own drain
  // start was refused. A drain job this post starts uses `priority`; post() blocks only if the spawn runs inline.
  bool post(Task task, BlockingCallRunner::Priority priority)
  {
    std::vector<Task> discarded;
    bool required_dropped = false;
    bool start_drain = false;
    {
      const std::lock_guard<std::mutex> lock(state_->mutex);
      if (state_->closed) {
        return false;
      }
      state_->queue.push_back(Entry{std::move(task), priority});
      if (state_->queue.size() > state_->capacity) {
        required_dropped = dropOneLocked(*state_, discarded);
      }
      start_drain = !state_->draining;
      state_->draining = true;
    }
    state_->logRequiredOverflow(required_dropped);
    if (!start_drain) {
      return true;
    }

    const std::shared_ptr<State> state = state_;
    bool started = false;
    try {
      started =
        runner_->run(state->label, [state](BlockingCallRunner::Lease & lease) { drain(*state, lease); }, priority);
    } catch (...) {
      // The runner is not supposed to throw, but the worker must not be left without a drain job.
      started = false;
    }
    if (started) {
      return true;
    }

    // The tasks that queued behind this one while the runner refused are lost with it.
    bool required_dropped_on_refusal = false;
    {
      const std::lock_guard<std::mutex> lock(state->mutex);
      state->draining = false;
      while (!state->queue.empty()) {
        if (dropOneLocked(*state, discarded, true)) {
          required_dropped_on_refusal = true;
        }
      }
    }
    state->logRequiredOverflow(required_dropped_on_refusal);
    return false;
  }

  // A task must not hold its owner strongly while the owner holds the worker. This holds it weakly,
  // runs the task only if the owner is alive, and keeps the owner alive while the task runs.
  template <typename Owner, typename Callable>
  bool postTo(std::weak_ptr<Owner> owner, Callable callable)
  {
    return post([owner = std::move(owner), callable = std::move(callable)]() mutable {
      const std::shared_ptr<Owner> strong_owner = owner.lock();
      if (strong_owner == nullptr) {
        return;
      }
      callable(*strong_owner);
    });
  }

  // Drops everything queued and makes later posts fail, for good: there is no reopening. Never
  // waits: a running task keeps running and the drain job exits when it returns.
  void close()
  {
    std::vector<Task> discarded;
    bool required_dropped = false;
    {
      const std::lock_guard<std::mutex> lock(state_->mutex);
      state_->closed = true;
      while (!state_->queue.empty()) {
        if (dropOneLocked(*state_, discarded, true)) {
          required_dropped = true;
        }
      }
    }
    state_->logRequiredOverflow(required_dropped);
  }

  // Tasks dropped unrun: queue overflow, a refused drain start (the post that returned false plus
  // tasks accepted behind it) or close(). A post to a closed worker returns false uncounted.
  std::size_t droppedCount() const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->dropped;
  }

  // How many of the droppedCount() tasks were Required ones.
  std::size_t requiredDroppedCount() const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->required_dropped;
  }

  std::size_t queuedCount() const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->queue.size();
  }

  // True while a drain job is queued or running, so a task may be in flight.
  bool busy() const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->draining;
  }

private:
  static constexpr std::chrono::seconds kOverflowLogInterval{5};

  struct Entry
  {
    Task task;
    BlockingCallRunner::Priority priority;
  };

  struct State
  {
    State(std::string label_in, std::size_t capacity_in, BlockingCallRunner::Priority priority_in)
    : label(std::move(label_in))
    , capacity(capacity_in)
    , priority(priority_in)
    , overflow_throttle(kOverflowLogInterval)
    {}

    // Required tasks are dropped rarely and mean lost work, so they are logged, throttled.
    // Logging must never escape post() or close() or leave draining set.
    void logRequiredOverflow(bool required_dropped) noexcept
    {
      try {
        if (!required_dropped) {
          return;
        }
        const std::size_t folded = overflow_throttle.record();
        if (folded == 0U) {
          return;
        }
        LogEvent(rclcpp::get_logger("livekit_ros2_bridge.serial_worker"), "blocking_call_dropped")
          .fieldOr("label", label)
          .field("reason", "queue_overflow")
          .field("count", folded)
          .warn();
      } catch (...) {
      }
    }

    const std::string label;
    const std::size_t capacity;
    const BlockingCallRunner::Priority priority;

    // One mutex covers these, so queue and draining change together: one consumer at a time.
    mutable std::mutex mutex;
    std::deque<Entry> queue;
    bool draining = false;
    bool closed = false;
    std::size_t dropped = 0U;
    std::size_t required_dropped = 0U;

    EventThrottle overflow_throttle;
  };

  // The caller holds the state mutex. Moves one queued task into `discarded` and counts it: the
  // oldest Droppable one, or the oldest of all when `oldest_first` or none is Droppable. Returns
  // whether the dropped task was Required.
  static bool dropOneLocked(State & state, std::vector<Task> & discarded, bool oldest_first = false)
  {
    auto victim = state.queue.begin();
    if (!oldest_first) {
      const auto droppable = std::find_if(state.queue.begin(), state.queue.end(), [](const Entry & entry) {
        return entry.priority == BlockingCallRunner::Priority::Droppable;
      });
      if (droppable != state.queue.end()) {
        victim = droppable;
      }
    }
    const bool was_required = victim->priority == BlockingCallRunner::Priority::Required;
    discarded.push_back(std::move(victim->task));
    state.queue.erase(victim);
    ++state.dropped;
    if (was_required) {
      ++state.required_dropped;
    }
    return was_required;
  }

  static void drain(State & state, BlockingCallRunner::Lease & lease)
  {
    while (true) {
      Task task;
      {
        const std::lock_guard<std::mutex> lock(state.mutex);
        if (state.queue.empty() || state.closed) {
          state.draining = false;
          return;
        }
        task = std::move(state.queue.front().task);
        state.queue.pop_front();
      }
      try {
        task();
      } catch (...) {
        // A throwing task must not end the drain with the draining flag still set.
        lease.logFailure(std::current_exception());
      }
      task = nullptr;
      lease.touch();
    }
  }

  std::shared_ptr<BlockingCallRunner> runner_;
  std::shared_ptr<State> state_;
};

}  // namespace livekit_ros2_bridge::utils
