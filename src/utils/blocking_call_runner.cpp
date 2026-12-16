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

#include "utils/blocking_call_runner.hpp"

#include <condition_variable>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/logging.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"

namespace livekit_ros2_bridge::utils
{

namespace
{

// Fetched at each log site: a namespace-scope Logger would be destroyed at exit under a zombie.
rclcpp::Logger logger()
{
  return rclcpp::get_logger("livekit_ros2_bridge.blocking_call_runner");
}

}  // namespace

struct BlockingCallRunner::State
{
  struct Entry
  {
    std::string label;
    Clock::time_point touched_at;
    Priority priority = Priority::Droppable;
  };

  // What a warning reports about the ledger at one instant.
  struct Summary
  {
    std::size_t alive = 0;
    std::size_t stuck = 0;
    std::string oldest_label;
    std::chrono::milliseconds oldest_age{0};
  };

  State(Options options_in, Spawn spawn_in, Now now_in)
  : options(options_in)
  , spawn(std::move(spawn_in))
  , now(std::move(now_in))
  , outstanding_throttle(options_in.warn_interval)
  , dropped_throttle(options_in.warn_interval)
  , required_dropped_throttle(options_in.warn_interval)
  , failed_throttle(options_in.warn_interval)
  , required_failed_throttle(options_in.warn_interval)
  {}

  // The caller holds mutex.
  Summary summarizeLocked(Clock::time_point current) const
  {
    Summary summary;
    summary.alive = entries.size();
    bool found_oldest = false;
    for (const auto & [id, entry] : entries) {
      const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(current - entry.touched_at);
      if (age > options.stuck_after) {
        ++summary.stuck;
      }
      if (!found_oldest || age > summary.oldest_age) {
        found_oldest = true;
        summary.oldest_label = entry.label;
        summary.oldest_age = age;
      }
    }
    return summary;
  }

  void removeEntry(std::uint64_t id)
  {
    const std::lock_guard<std::mutex> lock(mutex);
    entries.erase(id);
    if (entries.empty()) {
      idle.notify_all();
    }
  }

  bool callsForWarning(const Summary & summary) const
  {
    return summary.alive > 0U && (summary.alive >= options.warn_alive || summary.stuck > 0U);
  }

  void warnOutstanding(const Summary & summary, Clock::time_point current)
  {
    const std::size_t folded = outstanding_throttle.record(current);
    if (folded == 0U) {
      return;
    }
    LogEvent(logger(), "blocking_calls_outstanding")
      .field("alive", summary.alive)
      .field("stuck", summary.stuck)
      .fieldOr("oldest_label", summary.oldest_label)
      .field("oldest_age_ms", summary.oldest_age.count())
      .field("count", folded)
      .warn();
  }

  // Required calls have their own windows, so a noisy Droppable label cannot hide a Required one.
  void warnDropped(
    const std::string & label,
    std::string_view reason,
    Priority priority,
    const Summary & summary,
    Clock::time_point current)
  {
    const std::size_t folded =
      (priority == Priority::Required ? required_dropped_throttle : dropped_throttle).record(current);
    if (folded == 0U) {
      return;
    }
    LogEvent(logger(), "blocking_call_dropped")
      .fieldOr("label", label)
      .field("reason", reason)
      .field("alive", summary.alive)
      .fieldOr("oldest_label", summary.oldest_label)
      .field("oldest_age_ms", summary.oldest_age.count())
      .field("count", folded)
      .warn();
  }

  // Logs the refusal and returns false, so run() can end with it; logging problems are swallowed.
  bool refuse(const std::string & label, std::string_view reason, Priority priority, Clock::time_point current)
  {
    try {
      Summary summary;
      {
        const std::lock_guard<std::mutex> lock(mutex);
        summary = summarizeLocked(current);
      }
      warnDropped(label, reason, priority, summary, current);
    } catch (...) {
      // The refusal stands whether or not it could be logged.
    }
    return false;
  }

  // Called from a job thread's catch and from Lease::logFailure; logging failures must not escape.
  void warnFailed(const std::string & label, Priority priority, std::exception_ptr error) noexcept
  {
    try {
      const std::size_t folded =
        (priority == Priority::Required ? required_failed_throttle : failed_throttle).record(now());
      if (folded == 0U) {
        return;
      }
      LogEvent(logger(), "blocking_call_failed")
        .fieldOr("label", label)
        .fieldException("error", error)
        .field("count", folded)
        .warn();
    } catch (...) {
    }
  }

  const Options options;
  const Spawn spawn;
  const Now now;

  std::mutex mutex;
  std::condition_variable idle;
  std::map<std::uint64_t, Entry> entries;
  std::uint64_t next_id = 1U;
  bool closed = false;

  EventThrottle outstanding_throttle;
  EventThrottle dropped_throttle;
  EventThrottle required_dropped_throttle;
  EventThrottle failed_throttle;
  EventThrottle required_failed_throttle;
};

BlockingCallRunner::Lease::Lease(std::shared_ptr<State> state, std::uint64_t id)
: state_(std::move(state))
, id_(id)
{}

BlockingCallRunner::Lease::~Lease()
{
  release();
}

void BlockingCallRunner::Lease::release()
{
  if (state_ == nullptr) {
    return;
  }
  state_->removeEntry(id_);
  state_.reset();
  id_ = 0U;
}

void BlockingCallRunner::Lease::touch()
{
  if (state_ == nullptr) {
    return;
  }
  const std::lock_guard<std::mutex> lock(state_->mutex);
  const auto entry = state_->entries.find(id_);
  if (entry == state_->entries.end()) {
    return;
  }
  entry->second.touched_at = state_->now();
}

void BlockingCallRunner::Lease::logFailure(std::exception_ptr error)
{
  try {
    if (state_ == nullptr) {
      return;
    }
    std::string label;
    Priority priority = Priority::Droppable;
    {
      const std::lock_guard<std::mutex> lock(state_->mutex);
      const auto entry = state_->entries.find(id_);
      if (entry != state_->entries.end()) {
        label = entry->second.label;
        priority = entry->second.priority;
      }
    }
    state_->warnFailed(label, priority, error);
  } catch (...) {
    // Logging a task failure must not escape the drain or skip its cleanup.
  }
}

BlockingCallRunner::BlockingCallRunner()
: BlockingCallRunner(Options{})
{}

BlockingCallRunner::BlockingCallRunner(Options options, Spawn spawn, Now now)
: state_(
    std::make_shared<State>(options, spawn ? std::move(spawn) : detachedThread(), now ? std::move(now) : steadyNow()))
{}

bool BlockingCallRunner::run(std::string label, std::function<void(Lease &)> job, Priority priority)
{
  const std::shared_ptr<State> state = state_;
  Clock::time_point current;
  std::uint64_t id = 0U;
  bool at_cap = false;
  try {
    const std::lock_guard<std::mutex> lock(state->mutex);
    if (state->closed) {
      return false;
    }
    current = state->now();
    const std::size_t limit = priority == Priority::Required
                                ? state->options.max_alive + state->options.required_headroom
                                : state->options.max_alive;
    at_cap = state->entries.size() >= limit;
    if (!at_cap) {
      id = state->next_id++;
      state->entries.emplace(id, State::Entry{label, current, priority});
    }
  } catch (...) {
    // A failing clock or ledger allocation refuses the job; no inserted entry may stay behind.
    try {
      if (id != 0U) {
        state->removeEntry(id);
      }
    } catch (...) {
    }
    return false;
  }

  if (at_cap) {
    return state->refuse(label, "cap", priority, current);
  }

  // The lease owns the ledger slot from here on, so anything thrown below frees it.
  std::shared_ptr<Lease> lease;
  try {
    lease.reset(new Lease(state, id));
    State::Summary summary;
    {
      const std::lock_guard<std::mutex> lock(state->mutex);
      summary = state->summarizeLocked(current);
    }
    if (state->callsForWarning(summary)) {
      state->warnOutstanding(summary, current);
    }
    state->spawn([state, lease, label, priority, job = std::move(job)]() mutable {
      try {
        job(*lease);
      } catch (...) {
        state->warnFailed(label, priority, std::current_exception());
      }
      // The job's captures go first, so the slot is not freed while they are still alive.
      job = nullptr;
      lease.reset();
    });
    return true;
  } catch (...) {
    // Fall through to the refusal below.
  }

  try {
    lease.reset();
    state->removeEntry(id);
  } catch (...) {
  }
  return state->refuse(label, "spawn_failed", priority, current);
}

std::size_t BlockingCallRunner::aliveCount() const
{
  const std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->entries.size();
}

bool BlockingCallRunner::waitIdle(std::chrono::milliseconds grace)
{
  std::unique_lock<std::mutex> lock(state_->mutex);
  return state_->idle.wait_for(lock, grace, [this]() { return state_->entries.empty(); });
}

void BlockingCallRunner::close()
{
  const std::lock_guard<std::mutex> lock(state_->mutex);
  state_->closed = true;
}

void BlockingCallRunner::reportStuck()
{
  State::Summary summary;
  Clock::time_point current;
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    current = state_->now();
    summary = state_->summarizeLocked(current);
  }
  if (!state_->callsForWarning(summary)) {
    return;
  }
  state_->warnOutstanding(summary, current);
}

void BlockingCallRunner::retire(std::shared_ptr<void> owner)
{
  if (owner == nullptr) {
    return;
  }
  // Leaked on purpose, so nothing is destroyed at process exit while a zombie may still use it.
  static std::mutex * const graveyard_mutex = new std::mutex;
  static std::vector<std::shared_ptr<void>> * const graveyard = new std::vector<std::shared_ptr<void>>;
  const std::lock_guard<std::mutex> lock(*graveyard_mutex);
  graveyard->push_back(std::move(owner));
}

void BlockingCallRunner::logAbandoned(std::size_t abandoned)
{
  LogEvent(logger(), "blocking_calls_abandoned").field("abandoned", abandoned).warn();
}

BlockingCallRunner::Spawn BlockingCallRunner::detachedThread()
{
  return [](std::function<void()> function) { std::thread(std::move(function)).detach(); };
}

BlockingCallRunner::Now BlockingCallRunner::steadyNow()
{
  return []() { return Clock::now(); };
}

}  // namespace livekit_ros2_bridge::utils
