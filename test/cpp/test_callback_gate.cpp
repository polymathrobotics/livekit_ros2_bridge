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

#include <chrono>
#include <future>
#include <memory>
#include <thread>

#include "gtest/gtest.h"
#include "support/detached_task.hpp"
#include "utils/callback_gate.hpp"

namespace livekit_ros2_bridge
{

namespace
{

struct BlockingCallbackHarness
{
  std::shared_ptr<CallbackGate> gate = std::make_shared<CallbackGate>();
  std::shared_ptr<std::promise<void>> entered = std::make_shared<std::promise<void>>();
  std::future<void> entered_future = entered->get_future();
  std::shared_ptr<std::promise<void>> release = std::make_shared<std::promise<void>>();
  std::shared_future<void> release_future = release->get_future().share();
  std::shared_ptr<std::promise<bool>> worker_result = std::make_shared<std::promise<bool>>();
  std::future<bool> worker_result_future = worker_result->get_future();
  bool released = false;

  ~BlockingCallbackHarness()
  {
    releaseCallback();
  }

  void startWorker()
  {
    auto shared_gate = gate;
    auto shared_entered = entered;
    auto shared_release_future = release_future;
    auto shared_result = worker_result;
    std::thread([shared_gate, shared_entered, shared_release_future, shared_result]() {
      const bool ran = shared_gate->run([shared_entered, shared_release_future]() {
        shared_entered->set_value();
        shared_release_future.wait();
      });
      shared_result->set_value(ran);
    }).detach();
  }

  bool waitForEntered()
  {
    return entered_future.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
  }

  void releaseCallback()
  {
    if (released) {
      return;
    }
    released = true;
    release->set_value();
  }
};

template <typename Predicate>
bool waitForCondition(Predicate predicate, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return predicate();
}

TEST(CallbackGateTest, CloseRejectsNewCallbacksAndReportsFirstClose)
{
  CallbackGate gate;

  bool ran = false;
  EXPECT_TRUE(gate.run([&ran]() { ran = true; }));
  EXPECT_TRUE(ran);

  EXPECT_TRUE(gate.closeAndWait());
  EXPECT_TRUE(gate.isClosed());

  ran = false;
  EXPECT_FALSE(gate.run([&ran]() { ran = true; }));
  EXPECT_FALSE(ran);
  EXPECT_FALSE(gate.closeAndWait());
}

TEST(CallbackGateTest, CloseDoesNotWaitAndWaitForIdleDrainsActiveCallbacks)
{
  BlockingCallbackHarness harness;
  harness.startWorker();
  ASSERT_TRUE(harness.waitForEntered()) << "Active callback did not start.";

  EXPECT_TRUE(harness.gate->close());
  EXPECT_TRUE(harness.gate->isClosed());
  EXPECT_FALSE(harness.gate->close());
  bool ran = false;
  EXPECT_FALSE(harness.gate->run([&ran]() { ran = true; }));
  EXPECT_FALSE(ran);

  auto idle_finished = std::make_shared<std::promise<void>>();
  auto idle_finished_future = idle_finished->get_future();
  const auto idle_gate = harness.gate;
  const bool idle_returned_early =
    test_support::finishesWithin(std::chrono::milliseconds(50), [idle_gate, idle_finished]() {
      idle_gate->waitForIdle();
      idle_finished->set_value();
    });
  EXPECT_FALSE(idle_returned_early) << "waitForIdle returned while an active callback was still running.";

  harness.releaseCallback();

  EXPECT_EQ(idle_finished_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_EQ(harness.worker_result_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(harness.worker_result_future.get());
}

TEST(CallbackGateTest, CloseAndWaitClosesAdmissionAndDrainsActiveCallbacks)
{
  BlockingCallbackHarness harness;
  harness.startWorker();
  ASSERT_TRUE(harness.waitForEntered()) << "Active callback did not start.";

  auto close_started = std::make_shared<std::promise<void>>();
  auto close_started_future = close_started->get_future();
  auto close_result = std::make_shared<std::promise<bool>>();
  auto close_result_future = close_result->get_future();
  const auto gate = harness.gate;
  std::thread([gate, close_started, close_result]() {
    close_started->set_value();
    close_result->set_value(gate->closeAndWait());
  }).detach();

  ASSERT_EQ(close_started_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_TRUE(waitForCondition([&gate]() { return gate->isClosed(); }, std::chrono::seconds(2)))
    << "closeAndWait did not close admission.";

  EXPECT_EQ(close_result_future.wait_for(std::chrono::milliseconds(50)), std::future_status::timeout)
    << "closeAndWait returned while an active callback was still running.";
  bool ran = false;
  EXPECT_FALSE(gate->run([&ran]() { ran = true; }));
  EXPECT_FALSE(ran);

  harness.releaseCallback();

  ASSERT_EQ(close_result_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(close_result_future.get());
  EXPECT_FALSE(gate->closeAndWait());

  ASSERT_EQ(harness.worker_result_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(harness.worker_result_future.get());
}

TEST(CallbackGateTest, ExclusiveModeRejectsOverlappingCallbacks)
{
  CallbackGate gate(CallbackGate::Concurrency::Exclusive);
  std::promise<void> entered;
  auto entered_future = entered.get_future();
  std::promise<void> release;
  auto release_future = release.get_future().share();

  std::thread worker([&gate, &entered, release_future]() {
    EXPECT_TRUE(gate.run([&entered, release_future]() {
      entered.set_value();
      release_future.wait();
    }));
  });

  const auto entered_status = entered_future.wait_for(std::chrono::seconds(2));
  EXPECT_EQ(entered_status, std::future_status::ready);
  if (entered_status != std::future_status::ready) {
    release.set_value();
    worker.join();
    return;
  }

  bool overlapped = false;
  EXPECT_FALSE(gate.run([&overlapped]() { overlapped = true; }));
  EXPECT_FALSE(overlapped);

  release.set_value();
  worker.join();

  bool ran_after_idle = false;
  EXPECT_TRUE(gate.run([&ran_after_idle]() { ran_after_idle = true; }));
  EXPECT_TRUE(ran_after_idle);
}

}  // namespace

}  // namespace livekit_ros2_bridge
