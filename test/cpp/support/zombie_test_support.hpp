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
#include <condition_variable>
#include <cstddef>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "support/fake_room_connection.hpp"
#include "utils/blocking_call_runner.hpp"

namespace livekit_ros2_bridge::test_support
{

// Holds the code under test until the test opens it, and tells the test when code has arrived. Copies
// share one state, so a hook or job can own a copy and outlive the test body. Every wait is bounded.
class Gate
{
public:
  // Only for positive waits, which return as soon as the event happens: a failure costs the full time.
  static constexpr std::chrono::milliseconds kDefaultWait{10000};
  // Longest a held call waits on its own, so a test that forgets to open cannot hang the binary.
  static constexpr std::chrono::seconds kSafetyWait{20};

  Gate()
  : Gate(kSafetyWait)
  {}

  // A shorter safety wait lets a test provoke the timeout without waiting 20 s.
  explicit Gate(std::chrono::milliseconds safety_wait)
  : state_(std::make_shared<State>())
  , safety_wait_(safety_wait)
  {}

  // Called by the held code: records the arrival, then waits for open() or the safety timeout.
  void pass() const
  {
    std::unique_lock<std::mutex> lock(state_->mutex);
    ++state_->entered;
    state_->changed.notify_all();
    const bool opened = state_->changed.wait_for(lock, safety_wait_, [this]() { return state_->open; });
    if (!opened) {
      state_->timed_out = true;
    }
  }

  // True once a call gave up waiting for open(), which means the test held it far too long.
  bool timedOut() const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->timed_out;
  }

  // Waits until `count` calls have arrived; false on timeout.
  bool waitEntered(std::size_t count = 1U, std::chrono::milliseconds timeout = kDefaultWait) const
  {
    std::unique_lock<std::mutex> lock(state_->mutex);
    return state_->changed.wait_for(lock, timeout, [this, count]() { return state_->entered >= count; });
  }

  // Lets every held and later call through. Safe to repeat.
  void open() const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    state_->open = true;
    state_->changed.notify_all();
  }

  std::size_t enteredCount() const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->entered;
  }

private:
  struct State
  {
    std::mutex mutex;
    std::condition_variable changed;
    std::size_t entered = 0U;
    bool open = false;
    bool timed_out = false;
  };

  std::shared_ptr<State> state_;
  std::chrono::milliseconds safety_wait_;
};

// A test clock the code under test reads through a Now seam, advanced only by the test.
class TestClock
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  utils::BlockingCallRunner::Now now() const
  {
    return [state = state_]() {
      const std::lock_guard<std::mutex> lock(state->mutex);
      return state->current;
    };
  }

  void advance(std::chrono::milliseconds amount) const
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    state_->current += amount;
  }

private:
  struct State
  {
    std::mutex mutex;
    TimePoint current{};
  };

  std::shared_ptr<State> state_ = std::make_shared<State>();
};

// Waits for the runner to go idle and parks the owner in the graveyard if a job is still alive, so an
// abandoned thread can never touch an object that the test has destroyed. The wait ends as soon as it is idle.
inline void retireUnlessIdle(
  const std::shared_ptr<utils::BlockingCallRunner> & runner,
  std::shared_ptr<void> owner,
  std::chrono::milliseconds grace = std::chrono::seconds(5))
{
  // Closed first, as ~Runtime does, so a job cannot start another one while the count is read.
  runner->close();
  runner->waitIdle(grace);
  if (runner->aliveCount() == 0U) {
    return;
  }
  utils::BlockingCallRunner::retire(std::move(owner));
}

// Owns the gates a test makes and opens all of them in TearDown, whatever the test did.
class GateFixture : public ::testing::Test
{
protected:
  Gate makeGate()
  {
    gates_.emplace_back();
    return gates_.back();
  }

  // A gate with a short safety wait, for testing the timeout report itself.
  Gate makeGate(std::chrono::milliseconds safety_wait)
  {
    gates_.emplace_back(safety_wait);
    return gates_.back();
  }

  void TearDown() override
  {
    const bool any_timed_out =
      std::any_of(gates_.begin(), gates_.end(), [](const Gate & gate) { return gate.timedOut(); });
    if (any_timed_out) {
      ADD_FAILURE() << "a gate held a call until its safety timeout";
    }
    for (const auto & gate : gates_) {
      gate.open();
    }
  }

private:
  std::vector<Gate> gates_;
};

// Also owns the fake connection by shared_ptr. TearDown opens the gates, then retires the connection
// if a job outlived them, so a zombie job never touches a destroyed connection.
class ZombieSafeFixture : public GateFixture
{
protected:
  std::shared_ptr<FakeRoomConnection> makeConnection(
    FakeSpawnMode mode = FakeSpawnMode::Thread,
    utils::BlockingCallRunner::Options options = {},
    utils::BlockingCallRunner::Now now = {})
  {
    connection_ = std::make_shared<FakeRoomConnection>(mode, options, std::move(now));
    return connection_;
  }

  void TearDown() override
  {
    GateFixture::TearDown();
    if (connection_ == nullptr) {
      return;
    }
    connection_->discardPendingJobs();
    retireUnlessIdle(connection_->blockingCalls(), connection_);
    connection_.reset();
  }

private:
  std::shared_ptr<FakeRoomConnection> connection_;
};

}  // namespace livekit_ros2_bridge::test_support
