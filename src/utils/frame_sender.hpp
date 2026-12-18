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
  // Producer only. Do not race trySend(), which replaces the future.
  bool busy() const
  {
    return result_.valid() && result_.wait_for(std::chrono::seconds::zero()) != std::future_status::ready;
  }

  // Each publisher has one appsink. Its sample callbacks serialize trySend()
  // calls, and the pipeline drains them before calling endRun().
  template <typename Send>
  bool trySend(Send && send, const std::function<void(const std::string &)> & on_failed)
  {
    if (busy()) {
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
    auto result = task_.get_future();
    // If starting the worker throws, keep admission open for the next attempt.
    if (!worker_.requestRun()) {
      return false;
    }
    result_ = std::move(result);
    return true;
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
  std::future<void> result_;
  // requestRun() hands off task_ to the worker. Move it out before running
  // it, since the producer can replace it as soon as the future is ready.
  PipelineFailureHandler worker_{std::chrono::milliseconds::zero(), [this]() {
                                   auto task = std::move(task_);
                                   task();
                                 }};
};

}  // namespace livekit_ros2_bridge::utils
