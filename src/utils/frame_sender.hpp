// Copyright 2026 Polymath Robotics, Inc.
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
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "utils/callback_gate.hpp"
#include "utils/log_event.hpp"
#include "utils/pipeline_failure_handler.hpp"

namespace livekit_ros2_bridge::utils
{

// A single frame can be in flight, including while the worker is waking up. Keep
// the GStreamer callback free to return even if the SDK never returns.
class FrameSender final
{
public:
  bool busy() const
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return sending_;
  }

  // Each publisher has one appsink. Its sample callbacks serialize trySend()
  // calls, and the pipeline drains them before calling endRun().
  template <typename Send>
  bool trySend(
    Send && send,
    const std::function<void(const std::string &)> & on_failed,
    const std::function<void()> & on_restart_drop = {})
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (sending_) {
      // A previous run still owns the sender. Keep one notification for the new
      // run's first dropped frame, without retaining the frame itself.
      if (!notifications_ && on_restart_drop) {
        notifications_ = std::make_shared<CallbackGate>();
        on_idle_ =
          std::packaged_task<void()>([gate = notifications_, on_restart_drop]() { gate->run(on_restart_drop); });
      }
      return false;
    }
    if (!notifications_) {
      notifications_ = std::make_shared<CallbackGate>();
    } else if (notifications_->isClosed()) {
      // A send failed. Drop samples until the pipeline restarts.
      return false;
    }
    task_ = std::packaged_task<void()>([send = std::forward<Send>(send), on_failed, gate = notifications_]() mutable {
      const auto fail = [&](const std::string & error) {
        gate->run([&]() {
          gate->close();
          on_failed(error);
        });
      };
      try {
        send(*gate);
      } catch (const std::exception & exc) {
        fail(exc.what());
      } catch (...) {
        fail(std::string(kUnknownExceptionValue));
      }
    });
    // If starting the worker throws, keep admission open for the next attempt.
    sending_ = worker_.requestRun();
    return sending_;
  }

  // Called after the pipeline has drained sample callbacks. Wait only for
  // notifications to this run, never for a blocked SDK call.
  void endRun()
  {
    if (notifications_) {
      notifications_->closeAndWait();
      notifications_.reset();
    }
  }

  // Stop the pipeline first. The publisher and connection must outlive an active send.
  void close()
  {
    worker_.close();
  }

private:
  std::shared_ptr<CallbackGate> notifications_;
  std::packaged_task<void()> task_;
  mutable std::mutex mutex_;
  bool sending_ = false;
  std::packaged_task<void()> on_idle_;
  PipelineFailureHandler worker_{std::chrono::milliseconds::zero(), [this]() {
                                   auto task = std::move(task_);
                                   task();
                                   // Admit the response before asking the source for it.
                                   std::unique_lock<std::mutex> lock(mutex_);
                                   sending_ = false;
                                   auto notify = std::move(on_idle_);
                                   lock.unlock();
                                   if (notify.valid()) {
                                     notify();
                                   }
                                 }};
};

}  // namespace livekit_ros2_bridge::utils
