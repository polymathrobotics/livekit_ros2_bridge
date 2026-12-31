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

#include <condition_variable>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "utils/callback_gate.hpp"
#include "utils/log_event.hpp"

namespace livekit_ros2_bridge::utils
{

// A single frame can be in flight, including while the worker is waking up. Keep
// the GStreamer callback free to return even if the SDK never returns.
class FrameSender final
{
public:
  FrameSender() = default;

  ~FrameSender()
  {
    close();
  }

  FrameSender(const FrameSender &) = delete;
  FrameSender & operator=(const FrameSender &) = delete;
  FrameSender(FrameSender &&) = delete;
  FrameSender & operator=(FrameSender &&) = delete;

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
    if (closed_) {
      return false;
    }
    if (sending_) {
      // A previous run still owns the sender. Keep one notification for the new
      // run's first dropped frame, without retaining the frame itself.
      if (!notifications_ && on_restart_drop) {
        notifications_ = std::make_shared<CallbackGate>();
        on_idle_ = [gate = notifications_, on_restart_drop]() { gate->run(on_restart_drop); };
      }
      return false;
    }
    if (!notifications_) {
      notifications_ = std::make_shared<CallbackGate>();
    } else if (notifications_->isClosed()) {
      // A send failed. Drop samples until the pipeline restarts.
      return false;
    }
    std::packaged_task<void()> task([send = std::forward<Send>(send), on_failed, gate = notifications_]() mutable {
      const auto fail = [&](const std::string & error) {
        gate->run([&]() {
          gate->close();
          if (on_failed) {
            on_failed(error);
          }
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
    // Lazily start the worker; if starting the thread throws, keep admission open.
    if (!worker_.joinable()) {
      worker_ = std::thread([this]() { run(); });
    }
    task_ = std::move(task);
    sending_ = true;
    condition_.notify_one();
    return true;
  }

  // Called after the pipeline has drained sample callbacks. Wait only for
  // notifications to this run, never for a blocked SDK call.
  void endRun()
  {
    std::shared_ptr<CallbackGate> notifications;
    std::function<void()> on_idle;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      notifications = std::move(notifications_);
      on_idle = std::exchange(on_idle_, {});
    }
    if (notifications) {
      notifications->closeAndWait();
    }
  }

  // Stop the pipeline first. The publisher and connection must outlive an active send.
  void close()
  {
    std::thread worker;
    std::shared_ptr<CallbackGate> notifications;
    std::packaged_task<void()> dropped_task;
    std::function<void()> dropped_on_idle;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) {
        return;
      }
      closed_ = true;
      dropped_task = std::move(task_);
      if (dropped_task.valid()) {
        sending_ = false;
      }
      dropped_on_idle = std::exchange(on_idle_, {});
      // Keep notifications_ intact so a concurrent endRun() can still closeAndWait().
      notifications = notifications_;
      condition_.notify_all();
      worker = std::move(worker_);
    }
    if (notifications) {
      notifications->close();
    }
    dropped_task = {};
    dropped_on_idle = {};
    if (worker.joinable()) {
      worker.join();
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    sending_ = false;
  }

private:
  void run()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
      condition_.wait(lock, [this]() { return closed_ || task_.valid(); });
      if (closed_) {
        return;
      }
      auto task = std::move(task_);
      lock.unlock();
      task();
      task = {};
      // Admit the response before asking the source for it.
      lock.lock();
      sending_ = false;
      auto notify = std::exchange(on_idle_, {});
      lock.unlock();
      if (notify) {
        try {
          notify();
        } catch (...) {
        }
        notify = {};
      }
      lock.lock();
    }
  }

  mutable std::mutex mutex_;
  std::condition_variable condition_;
  bool closed_ = false;
  bool sending_ = false;
  std::shared_ptr<CallbackGate> notifications_;
  // std::packaged_task supports move-only callables (livekit::VideoFrame is move-only).
  std::packaged_task<void()> task_;
  std::function<void()> on_idle_;
  std::thread worker_;
};

}  // namespace livekit_ros2_bridge::utils
