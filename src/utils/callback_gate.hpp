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

#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <utility>

namespace livekit_ros2_bridge
{

class CallbackGate final
{
public:
  enum class Concurrency
  {
    Concurrent,
    Exclusive,
  };

  explicit CallbackGate(Concurrency concurrency = Concurrency::Concurrent)
  : concurrency_(concurrency)
  {}

  CallbackGate(const CallbackGate &) = delete;
  CallbackGate & operator=(const CallbackGate &) = delete;
  CallbackGate(CallbackGate &&) = delete;
  CallbackGate & operator=(CallbackGate &&) = delete;

  // Runs fn only while the gate is open. Returns false when close has started
  // or when exclusive mode already has active work.
  template <typename Fn>
  bool run(Fn && fn)
  {
    if (!tryEnter()) {
      return false;
    }

    struct Active
    {
      CallbackGate & gate;

      ~Active()
      {
        gate.leave();
      }
    } active{*this};

    std::forward<Fn>(fn)();
    return true;
  }

  // Closes admission without waiting. Returns true only for the first close.
  bool close()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool first_close = !closed_;
    closed_ = true;
    return first_close;
  }

  // Waits for active callbacks without closing admission.
  void waitForIdle()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    idle_.wait(lock, [this]() { return active_ == 0U; });
  }

  // Closes admission and waits for active callbacks. Returns true only for the
  // first close.
  bool closeAndWait()
  {
    const bool first_close = close();
    waitForIdle();
    return first_close;
  }

  bool isClosed() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return closed_;
  }

private:
  bool tryEnter()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return false;
    }
    if (concurrency_ == Concurrency::Exclusive && active_ != 0U) {
      return false;
    }

    ++active_;
    return true;
  }

  void leave()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      --active_;
    }

    idle_.notify_all();
  }

  const Concurrency concurrency_;
  mutable std::mutex mutex_;
  std::condition_variable idle_;
  bool closed_ = false;
  std::size_t active_ = 0U;
};

}  // namespace livekit_ros2_bridge
