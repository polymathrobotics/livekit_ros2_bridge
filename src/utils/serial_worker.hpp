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
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "utils/blocking_call_runner.hpp"

namespace livekit_ros2_bridge::utils
{

// Runs posted tasks one at a time, in order, on a BlockingCallRunner thread; post() never waits.
// Over capacity the oldest queued task is dropped and counted. A drain job lives only while tasks
// are queued. The drain job holds the shared queue state, never the worker object.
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

  // Queues the task and returns true, or returns false (the task is destroyed unrun) when the worker
  // is closed or the runner refuses to start a drain job. Never blocks on a running task.
  bool post(Task task)
  {
    std::vector<Task> discarded;
    bool start_drain = false;
    {
      const std::lock_guard<std::mutex> lock(state_->mutex);
      if (state_->closed || runner_ == nullptr) {
        discarded.push_back(std::move(task));
        return false;
      }
      state_->queue.push_back(std::move(task));
      while (state_->queue.size() > state_->capacity) {
        discarded.push_back(std::move(state_->queue.front()));
        state_->queue.pop_front();
        ++state_->dropped;
      }
      start_drain = !state_->draining;
      state_->draining = true;
    }
    if (!start_drain) {
      return true;
    }

    const std::shared_ptr<State> state = state_;
    const bool started =
      runner_->run(state->label, [state](BlockingCallRunner::Lease & lease) { drain(*state, lease); }, state->priority);
    if (started) {
      return true;
    }

    // The tasks that queued behind this one while the runner refused are lost with it.
    {
      const std::lock_guard<std::mutex> lock(state->mutex);
      state->dropped += state->queue.size();
      state->draining = false;
      while (!state->queue.empty()) {
        discarded.push_back(std::move(state->queue.front()));
        state->queue.pop_front();
      }
    }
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

  // Drops everything queued and makes later posts fail. Never waits: a running task keeps running
  // and the drain job exits when it returns.
  void close()
  {
    std::deque<Task> discarded;
    {
      const std::lock_guard<std::mutex> lock(state_->mutex);
      state_->closed = true;
      state_->dropped += state_->queue.size();
      discarded.swap(state_->queue);
    }
  }

  // Tasks dropped because the queue was full, the runner refused, or the worker was closed.
  std::size_t droppedCount() const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->dropped;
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
  struct State
  {
    State(std::string label_in, std::size_t capacity_in, BlockingCallRunner::Priority priority_in)
    : label(std::move(label_in))
    , capacity(capacity_in)
    , priority(priority_in)
    {}

    const std::string label;
    const std::size_t capacity;
    const BlockingCallRunner::Priority priority;

    // One mutex covers these, so queue and draining change together: one consumer at a time.
    mutable std::mutex mutex;
    std::deque<Task> queue;
    bool draining = false;
    bool closed = false;
    std::size_t dropped = 0U;
  };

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
        task = std::move(state.queue.front());
        state.queue.pop_front();
      }
      try {
        task();
      } catch (...) {
        // A throwing task must not end the drain with the draining flag still set.
      }
      task = nullptr;
      lease.touch();
    }
  }

  std::shared_ptr<BlockingCallRunner> runner_;
  std::shared_ptr<State> state_;
};

}  // namespace livekit_ros2_bridge::utils
