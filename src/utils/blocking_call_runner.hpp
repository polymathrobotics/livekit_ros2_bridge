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
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <string>

namespace livekit_ros2_bridge::utils
{

// Runs calls that may block for a long time, or forever, on detached threads so the caller never waits.
// Nothing joins: a call that never returns leaves a zombie, visible in the alive count and warnings.
// Jobs should capture only shared state; an object they borrow must outlive them (see retire()).
class BlockingCallRunner
{
  struct State;

public:
  using Clock = std::chrono::steady_clock;

  struct Options
  {
    // Droppable jobs are refused at this many live jobs.
    std::size_t max_alive = 48;
    // Extra room above max_alive that only Required jobs may use.
    std::size_t required_headroom = 16;
    // The outstanding-calls warning starts here, or earlier once any job is stuck.
    std::size_t warn_alive = 16;
    // A job whose lease was not touched for this long counts as stuck.
    std::chrono::milliseconds stuck_after{5000};
    // Minimum time between warnings of the same kind (Required calls are throttled apart).
    std::chrono::seconds warn_interval{5};
  };

  // Starts the function on a new thread (or anywhere else); throwing anything means refusal.
  using Spawn = std::function<void(std::function<void()>)>;
  using Now = std::function<Clock::time_point()>;

  // Droppable jobs yield to the cap; Required ones (unpublish, teardown) get the headroom above it.
  enum class Priority
  {
    Droppable,
    Required
  };

  // One slot in the alive ledger, held by a job for as long as it runs. Neither copyable nor movable.
  class Lease
  {
  public:
    Lease(const Lease &) = delete;
    Lease & operator=(const Lease &) = delete;
    ~Lease();

    // Marks progress, so a job that is slow but moving on is not reported as stuck.
    void touch();

    // Logs the throttled blocking_call_failed event for an error the job caught itself; never throws.
    void logFailure(std::exception_ptr error);

  private:
    friend class BlockingCallRunner;
    Lease(std::shared_ptr<State> state, std::uint64_t id);
    void release();

    std::shared_ptr<State> state_;
    std::uint64_t id_ = 0;
  };

  // Detached thread spawn and steady clock, unless a seam is given.
  BlockingCallRunner();
  explicit BlockingCallRunner(Options options, Spawn spawn = {}, Now now = {});

  // Neither joins nor waits; running jobs keep the shared state alive.
  ~BlockingCallRunner() = default;

  BlockingCallRunner(const BlockingCallRunner &) = delete;
  BlockingCallRunner & operator=(const BlockingCallRunner &) = delete;

  // Returns false, after destroying the job unrun, when closed, at the cap or the spawn failed;
  // it never throws. The job never runs on the calling thread (unless the spawn seam does that).
  bool run(std::string label, std::function<void(Lease &)> job, Priority priority = Priority::Droppable);

  std::size_t aliveCount() const;

  // Waits until no job is alive or `grace` passes; returns whether it went idle. Never joins.
  bool waitIdle(std::chrono::milliseconds grace);

  // Makes every later run() return false, for good: there is no reopening. Running jobs are not
  // interrupted.
  void close();

  // Logs the throttled outstanding-calls warning if the alive count or a stuck job calls for it.
  void reportStuck();

  // Keeps `owner` alive for the rest of the process, for objects that zombie jobs still borrow.
  static void retire(std::shared_ptr<void> owner);

  // Logs blocking_calls_abandoned for `abandoned` jobs left behind at shutdown.
  static void logAbandoned(std::size_t abandoned);

  static Spawn detachedThread();
  static Now steadyNow();

private:
  std::shared_ptr<State> state_;
};

}  // namespace livekit_ros2_bridge::utils
