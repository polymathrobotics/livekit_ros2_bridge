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

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "support/detached_task.hpp"
#include "support/ros_test_support.hpp"
#include "utils/frame_sender.hpp"
#include "utils/log_event.hpp"
#include "utils/scope_exit.hpp"

namespace livekit_ros2_bridge::utils
{
namespace
{

constexpr auto kHangTimeout = std::chrono::seconds(5);

struct TrackedPayload
{
  std::function<void()> on_destroy;

  explicit TrackedPayload(std::function<void()> callback)
  : on_destroy(std::move(callback))
  {}

  TrackedPayload(const TrackedPayload &) = delete;
  TrackedPayload & operator=(const TrackedPayload &) = delete;

  TrackedPayload(TrackedPayload && other) noexcept
  : on_destroy(std::exchange(other.on_destroy, nullptr))
  {}

  TrackedPayload & operator=(TrackedPayload && other) noexcept
  {
    if (this != &other) {
      if (on_destroy) {
        on_destroy();
      }
      on_destroy = std::exchange(other.on_destroy, nullptr);
    }
    return *this;
  }

  ~TrackedPayload()
  {
    if (on_destroy) {
      on_destroy();
    }
  }
};

TEST(FrameSenderTest, CloseIsIdempotentAndPreventsNewSendsWithoutSending)
{
  bool ran = false;
  FrameSender sender;
  EXPECT_FALSE(sender.busy());

  sender.close();
  sender.close();
  EXPECT_FALSE(sender.busy());

  EXPECT_FALSE(sender.trySend([&](CallbackGate &) { ran = true; }, [](const std::string &) {}));
  EXPECT_FALSE(ran);
  EXPECT_FALSE(sender.busy());

  FrameSender unused;
  unused.endRun();
  EXPECT_FALSE(unused.busy());
}

TEST(FrameSenderTest, FailedSendDropsSamplesUntilEndRunAndHandlesUnknownExceptionAndNullCallback)
{
  std::mutex errors_mutex;
  std::vector<std::string> errors;
  const auto record_error = [&](const std::string & error) {
    const std::lock_guard<std::mutex> lock(errors_mutex);
    errors.push_back(error);
  };
  bool dropped_ran = false;
  std::atomic<bool> recovered{false};
  FrameSender sender;

  ASSERT_TRUE(sender.trySend([](CallbackGate &) { throw 42; }, record_error));
  ASSERT_TRUE(test_support::waitUntil([&]() { return !sender.busy(); }, kHangTimeout));

  // Subsequent sends in the same run are dropped until endRun().
  EXPECT_FALSE(sender.trySend([&](CallbackGate &) { dropped_ran = true; }, record_error));
  EXPECT_FALSE(dropped_ran);

  {
    const std::lock_guard<std::mutex> lock(errors_mutex);
    ASSERT_EQ(errors.size(), 1U);
    EXPECT_EQ(errors.front(), std::string(kUnknownExceptionValue));
  }

  // Starting a new run admits sends again, and a null on_failed must not crash.
  sender.endRun();
  ASSERT_TRUE(sender.trySend([](CallbackGate &) { throw std::runtime_error("boom"); }, nullptr));
  ASSERT_TRUE(test_support::waitUntil([&]() { return !sender.busy(); }, kHangTimeout));

  // Failure still closes the run even when on_failed is null.
  EXPECT_FALSE(sender.trySend([](CallbackGate &) {}, nullptr));

  sender.endRun();
  ASSERT_TRUE(sender.trySend([&](CallbackGate &) { recovered = true; }, record_error));
  ASSERT_TRUE(test_support::waitUntil([&]() { return recovered.load() && !sender.busy(); }, kHangTimeout));
}

TEST(FrameSenderTest, MoveOnlyPayloadsDestroyImmediatelyOnDropAndOutsideMutexBeforeNotify)
{
  struct State
  {
    std::promise<void> entered;
    std::promise<void> release;
    std::shared_future<void> released = release.get_future().share();
    std::atomic<bool> release_once{false};

    std::mutex events_mutex;
    std::vector<std::string> events;
    std::atomic<bool> completed_destroyed_unlocked{false};
    std::atomic<bool> dropped_destroyed{false};
    std::atomic<bool> active_accepted{false};
    std::atomic<bool> entered_ok{false};
    std::atomic<bool> released_ok{false};
    std::atomic<bool> dropped_rejected{false};
    std::atomic<bool> wait_ok{false};

    void recordEvent(const std::string & event)
    {
      const std::lock_guard<std::mutex> lock(events_mutex);
      events.push_back(event);
    }

    void unblock()
    {
      if (!release_once.exchange(true)) {
        release.set_value();
      }
    }
  };

  auto state = std::make_shared<State>();
  auto sender = std::make_shared<FrameSender>();
  std::weak_ptr<FrameSender> weak_sender = sender;

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, [sender, state, weak_sender]() {
    const ScopeExit close_sender([sender]() { sender->close(); });
    auto entered_future = state->entered.get_future();
    {
      const ScopeExit unblock([state]() { state->unblock(); });
      TrackedPayload active([state, weak_sender]() {
        // Calling busy() acquires mutex_; it would deadlock if destroyed under lock.
        if (const auto locked = weak_sender.lock()) {
          state->completed_destroyed_unlocked = locked->busy();
        }
        state->recordEvent("payload_destroyed");
      });

      state->active_accepted = sender->trySend(
        [state, payload = std::move(active)](CallbackGate &) mutable {
          state->entered.set_value();
          state->released_ok = state->released.wait_for(kHangTimeout) == std::future_status::ready;
          (void)payload;
        },
        [](const std::string &) {});
      if (!state->active_accepted.load()) {
        return;
      }
      state->entered_ok = entered_future.wait_for(kHangTimeout) == std::future_status::ready;
      if (!state->entered_ok.load()) {
        return;
      }

      // Move to a new run so the rejected send registers on_restart_drop.
      sender->endRun();

      // Rejected move-only payload must be destroyed immediately on drop, not retained.
      {
        TrackedPayload dropped([state]() { state->dropped_destroyed = true; });
        state->dropped_rejected = !sender->trySend(
          [payload = std::move(dropped)](CallbackGate &) mutable { (void)payload; },
          [](const std::string &) {},
          [state]() { state->recordEvent("notify_called"); });
      }
    }

    state->wait_ok = test_support::waitUntil(
      [state, sender]() {
        const std::lock_guard<std::mutex> lock(state->events_mutex);
        return state->events.size() == 2U && !sender->busy();
      },
      kHangTimeout);
  }));

  EXPECT_TRUE(state->active_accepted.load());
  EXPECT_TRUE(state->entered_ok.load());
  EXPECT_TRUE(state->released_ok.load());
  EXPECT_TRUE(state->dropped_rejected.load());
  EXPECT_TRUE(state->dropped_destroyed.load());
  EXPECT_TRUE(state->wait_ok.load());
  EXPECT_TRUE(state->completed_destroyed_unlocked.load());
  const std::lock_guard<std::mutex> lock(state->events_mutex);
  EXPECT_EQ(state->events, (std::vector<std::string>{"payload_destroyed", "notify_called"}));
}

TEST(FrameSenderTest, EndRunWaitsForActiveFailureAndRestartDropWithoutBlockingOnStuckSend)
{
  {
    SCOPED_TRACE("stuck send");
    auto sender = std::make_shared<FrameSender>();
    auto entered = std::make_shared<std::promise<void>>();
    auto entered_future = entered->get_future();
    std::promise<void> release;
    auto released = release.get_future().share();
    const ScopeExit unblock([&]() { release.set_value(); });

    ASSERT_TRUE(sender->trySend(
      [entered, released](CallbackGate &) {
        entered->set_value();
        EXPECT_EQ(released.wait_for(kHangTimeout), std::future_status::ready);
      },
      [](const std::string &) {}));
    ASSERT_EQ(entered_future.wait_for(kHangTimeout), std::future_status::ready);

    ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(2), [sender]() { sender->endRun(); }));
  }

  {
    SCOPED_TRACE("active on_failed");
    auto sender = std::make_shared<FrameSender>();
    auto failed_entered = std::make_shared<std::promise<void>>();
    auto failed_entered_future = failed_entered->get_future();
    std::promise<void> release_failed;
    auto release_failed_future = release_failed.get_future().share();

    ASSERT_TRUE(sender->trySend(
      [](CallbackGate &) { throw std::runtime_error("send error"); },
      [failed_entered, release_failed_future](const std::string &) {
        failed_entered->set_value();
        EXPECT_EQ(release_failed_future.wait_for(kHangTimeout), std::future_status::ready);
      }));
    ASSERT_EQ(failed_entered_future.wait_for(kHangTimeout), std::future_status::ready);

    test_support::DetachedTask end_run([sender]() { sender->endRun(); });
    ASSERT_TRUE(end_run.waitForStart(kHangTimeout));
    EXPECT_FALSE(end_run.waitFor(std::chrono::milliseconds(50)));
    release_failed.set_value();
    ASSERT_TRUE(end_run.waitFor(kHangTimeout));
    end_run.get();
  }

  {
    SCOPED_TRACE("active on_restart_drop");
    auto sender = std::make_shared<FrameSender>();
    auto entered = std::make_shared<std::promise<void>>();
    auto entered_future = entered->get_future();
    std::promise<void> release_send;
    auto release_send_future = release_send.get_future().share();
    auto notify_entered = std::make_shared<std::promise<void>>();
    auto notify_entered_future = notify_entered->get_future();
    std::promise<void> release_notify;
    auto release_notify_future = release_notify.get_future().share();

    ASSERT_TRUE(sender->trySend(
      [entered, release_send_future](CallbackGate &) {
        entered->set_value();
        EXPECT_EQ(release_send_future.wait_for(kHangTimeout), std::future_status::ready);
      },
      [](const std::string &) {}));
    ASSERT_EQ(entered_future.wait_for(kHangTimeout), std::future_status::ready);

    sender->endRun();
    EXPECT_FALSE(sender->trySend(
      [](CallbackGate &) {},
      [](const std::string &) {},
      [notify_entered, release_notify_future]() {
        notify_entered->set_value();
        EXPECT_EQ(release_notify_future.wait_for(kHangTimeout), std::future_status::ready);
      }));
    release_send.set_value();
    ASSERT_EQ(notify_entered_future.wait_for(kHangTimeout), std::future_status::ready);

    test_support::DetachedTask end_run([sender]() { sender->endRun(); });
    ASSERT_TRUE(end_run.waitForStart(kHangTimeout));
    EXPECT_FALSE(end_run.waitFor(std::chrono::milliseconds(50)));
    release_notify.set_value();
    ASSERT_TRUE(end_run.waitFor(kHangTimeout));
    end_run.get();
  }
}

TEST(FrameSenderTest, ReentrantTrySendFromRestartDropIsAdmittedAndThrowingCallbackDoesNotTerminate)
{
  struct State
  {
    std::promise<void> entered;
    std::promise<void> release;
    std::shared_future<void> released = release.get_future().share();
    std::atomic<bool> release_once{false};

    std::atomic<bool> active_accepted{false};
    std::atomic<bool> entered_ok{false};
    std::atomic<bool> released_ok{false};
    std::atomic<bool> dropped_rejected{false};
    std::atomic<bool> reentrant_admitted{false};
    std::atomic<bool> reentrant_ran{false};
    std::atomic<bool> first_wait_ok{false};
    std::atomic<bool> subsequent_accepted{false};
    std::atomic<bool> subsequent_ran{false};
    std::atomic<bool> second_wait_ok{false};

    void unblock()
    {
      if (!release_once.exchange(true)) {
        release.set_value();
      }
    }
  };

  auto state = std::make_shared<State>();
  auto sender = std::make_shared<FrameSender>();
  std::weak_ptr<FrameSender> weak_sender = sender;

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, [sender, state, weak_sender]() {
    const ScopeExit close_sender([sender]() { sender->close(); });
    auto entered_future = state->entered.get_future();
    {
      const ScopeExit unblock([state]() { state->unblock(); });
      state->active_accepted = sender->trySend(
        [state](CallbackGate &) {
          state->entered.set_value();
          state->released_ok = state->released.wait_for(kHangTimeout) == std::future_status::ready;
        },
        [](const std::string &) {});
      if (!state->active_accepted.load()) {
        return;
      }
      state->entered_ok = entered_future.wait_for(kHangTimeout) == std::future_status::ready;
      if (!state->entered_ok.load()) {
        return;
      }

      sender->endRun();
      state->dropped_rejected = !sender->trySend(
        [](CallbackGate &) {},
        [](const std::string &) {},
        [state, weak_sender]() {
          if (const auto locked = weak_sender.lock()) {
            state->reentrant_admitted =
              locked->trySend([state](CallbackGate &) { state->reentrant_ran = true; }, [](const std::string &) {});
          }
          throw std::runtime_error("callback failure");
        });
    }

    state->first_wait_ok = test_support::waitUntil(
      [state, sender]() { return state->reentrant_ran.load() && !sender->busy(); }, kHangTimeout);
    state->subsequent_accepted =
      sender->trySend([state](CallbackGate &) { state->subsequent_ran = true; }, [](const std::string &) {});
    state->second_wait_ok = test_support::waitUntil(
      [state, sender]() { return state->subsequent_ran.load() && !sender->busy(); }, kHangTimeout);
  }));

  EXPECT_TRUE(state->active_accepted.load());
  EXPECT_TRUE(state->entered_ok.load());
  EXPECT_TRUE(state->released_ok.load());
  EXPECT_TRUE(state->dropped_rejected.load());
  EXPECT_TRUE(state->first_wait_ok.load());
  EXPECT_TRUE(state->reentrant_admitted.load());
  EXPECT_TRUE(state->subsequent_accepted.load());
  EXPECT_TRUE(state->second_wait_ok.load());
}

TEST(FrameSenderTest, MultipleRestartsWhileOldSendIsBlockedNotifyOnlyTheLatestRun)
{
  auto entered = std::make_shared<std::promise<void>>();
  auto entered_future = entered->get_future();
  std::promise<void> release;
  auto released = release.get_future().share();
  std::atomic<int> first_restart_drops{0};
  std::atomic<int> latest_restart_drops{0};
  FrameSender sender;

  {
    const ScopeExit unblock([&]() { release.set_value(); });
    ASSERT_TRUE(sender.trySend(
      [entered, released](CallbackGate &) {
        entered->set_value();
        EXPECT_EQ(released.wait_for(kHangTimeout), std::future_status::ready);
      },
      [](const std::string &) {}));
    ASSERT_EQ(entered_future.wait_for(kHangTimeout), std::future_status::ready);

    sender.endRun();
    EXPECT_FALSE(sender.trySend([](CallbackGate &) {}, [](const std::string &) {}, [&]() { ++first_restart_drops; }));

    sender.endRun();
    EXPECT_FALSE(sender.trySend([](CallbackGate &) {}, [](const std::string &) {}, [&]() { ++latest_restart_drops; }));
  }

  ASSERT_TRUE(
    test_support::waitUntil([&]() { return latest_restart_drops.load() == 1 && !sender.busy(); }, kHangTimeout));
  EXPECT_EQ(first_restart_drops.load(), 0);
}

TEST(FrameSenderTest, CloseWithoutEndRunInterruptsActiveSendAndSuppressesFailure)
{
  auto sender = std::make_shared<FrameSender>();
  auto entered = std::make_shared<std::promise<void>>();
  auto entered_future = entered->get_future();
  auto gate_closed_observed = std::make_shared<std::atomic<bool>>(false);
  auto on_failed_called = std::make_shared<std::atomic<bool>>(false);

  ASSERT_TRUE(sender->trySend(
    [entered, gate_closed_observed](CallbackGate & gate) {
      entered->set_value();
      while (!gate.isClosed()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      *gate_closed_observed = true;
      throw std::runtime_error("interrupted by close");
    },
    [on_failed_called](const std::string &) { *on_failed_called = true; }));
  ASSERT_EQ(entered_future.wait_for(kHangTimeout), std::future_status::ready);

  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(2), [sender]() { sender->close(); }));
  EXPECT_TRUE(gate_closed_observed->load());
  EXPECT_FALSE(on_failed_called->load());
  EXPECT_FALSE(sender->busy());
}

TEST(FrameSenderTest, CloseSuppressesPendingRestartDropAndClearsBusy)
{
  auto sender = std::make_shared<FrameSender>();
  auto entered = std::make_shared<std::promise<void>>();
  auto entered_future = entered->get_future();
  auto release = std::make_shared<std::promise<void>>();
  auto released = release->get_future().share();
  auto release_once = std::make_shared<std::atomic<bool>>(false);
  auto restart_drop_called = std::make_shared<std::atomic<bool>>(false);
  auto on_idle_dropped = std::make_shared<std::promise<void>>();
  auto on_idle_dropped_future = on_idle_dropped->get_future();
  const auto unblock_send = [release, release_once]() {
    if (!release_once->exchange(true)) {
      release->set_value();
    }
  };
  const ScopeExit unblock(unblock_send);

  ASSERT_TRUE(sender->trySend(
    [entered, released](CallbackGate &) {
      entered->set_value();
      EXPECT_EQ(released.wait_for(kHangTimeout), std::future_status::ready);
    },
    [](const std::string &) {}));
  ASSERT_EQ(entered_future.wait_for(kHangTimeout), std::future_status::ready);

  sender->endRun();
  EXPECT_FALSE(sender->trySend(
    [](CallbackGate &) {},
    [](const std::string &) {},
    [restart_drop_called,
     sentinel = std::shared_ptr<void>(nullptr, [on_idle_dropped](void *) { on_idle_dropped->set_value(); })]() {
      (void)sentinel;
      *restart_drop_called = true;
    }));
  EXPECT_EQ(on_idle_dropped_future.wait_for(std::chrono::milliseconds(0)), std::future_status::timeout);

  test_support::DetachedTask close_task([sender]() { sender->close(); });
  ASSERT_TRUE(close_task.waitForStart(kHangTimeout));
  ASSERT_EQ(on_idle_dropped_future.wait_for(kHangTimeout), std::future_status::ready);
  EXPECT_FALSE(close_task.ready());
  unblock_send();
  ASSERT_TRUE(close_task.waitFor(std::chrono::seconds(2)));
  close_task.get();

  EXPECT_FALSE(restart_drop_called->load());
  EXPECT_FALSE(sender->busy());
}

}  // namespace
}  // namespace livekit_ros2_bridge::utils
