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

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <optional>
#include <thread>
#include <utility>

#include "core/executor_stall_watchdog.hpp"
#include "core/ros_executor_queue.hpp"
#include "gtest/gtest.h"
#include "rclcpp/logger.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"

namespace livekit_ros2_bridge
{
namespace
{

using std::chrono::milliseconds;

constexpr auto kWaitTimeout = std::chrono::seconds(5);

ExecutorStallWatchdog::Limits makeLimits()
{
  ExecutorStallWatchdog::Limits limits;
  limits.warn_after = milliseconds(100);
  limits.warn_interval = std::chrono::hours(1);
  limits.poll_interval = milliseconds(1);
  return limits;
}

RosExecutorQueue::WorkSnapshot makeSnapshot(
  std::optional<milliseconds> queued_age, std::optional<milliseconds> running_age)
{
  RosExecutorQueue::WorkSnapshot snapshot;
  if (queued_age.has_value()) {
    snapshot.oldest_queued = RosExecutorQueue::WorkAge{*queued_age, "queued_label"};
  }
  if (running_age.has_value()) {
    snapshot.running = RosExecutorQueue::WorkAge{*running_age, "running_label"};
  }
  return snapshot;
}

// Serves a fixed snapshot and counts how often the watchdog polled it.
class FakeSnapshotSource
{
public:
  explicit FakeSnapshotSource(RosExecutorQueue::WorkSnapshot snapshot)
  : snapshot_(std::move(snapshot))
  {}

  ExecutorStallWatchdog::Hooks hooks()
  {
    ExecutorStallWatchdog::Hooks hooks;
    hooks.snapshot = [this]() {
      poll_count_.fetch_add(1);
      return snapshot_;
    };
    return hooks;
  }

  int pollCount() const
  {
    return poll_count_.load();
  }

private:
  const RosExecutorQueue::WorkSnapshot snapshot_;
  std::atomic<int> poll_count_{0};
};

bool waitUntil(const std::function<bool()> & predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + kWaitTimeout;
  while (!predicate()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(milliseconds(1));
  }
  return true;
}

}  // namespace

TEST(ExecutorStallWatchdogTest, WarnsOnlyAboutQueuedWorkWhenRunningWorkIsBelowTheWarnLimit)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  // The age equals the warn limit, so the comparison must be inclusive.
  FakeSnapshotSource source(makeSnapshot(milliseconds(100), milliseconds(10)));
  ExecutorStallWatchdog watchdog(makeLimits(), source.hooks(), rclcpp::get_logger("test_stall_watchdog"));

  ASSERT_TRUE(waitUntil([&]() {
    return logs.countLines({"event=executor_work_stalled", "queued_wait_ms=100", "queued_label=queued_label"}) >= 1U;
  }));
  EXPECT_EQ(logs.countLines({"running_"}), 0U);
}

TEST(ExecutorStallWatchdogTest, WarnsOnlyAboutRunningWorkWhenQueuedWorkIsBelowTheWarnLimit)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  // The age equals the warn limit, so the comparison must be inclusive.
  FakeSnapshotSource source(makeSnapshot(milliseconds(10), milliseconds(100)));
  ExecutorStallWatchdog watchdog(makeLimits(), source.hooks(), rclcpp::get_logger("test_stall_watchdog"));

  ASSERT_TRUE(waitUntil([&]() {
    return logs.countLines({"event=executor_work_stalled", "running_ms=100", "running_label=running_label"}) >= 1U;
  }));
  EXPECT_EQ(logs.countLines({"queued_"}), 0U);
}

TEST(ExecutorStallWatchdogTest, StaysQuietForWorkBelowTheWarnLimit)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  FakeSnapshotSource source(makeSnapshot(milliseconds(10), milliseconds(99)));
  {
    ExecutorStallWatchdog watchdog(makeLimits(), source.hooks(), rclcpp::get_logger("test_stall_watchdog"));
    ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 20; }));
  }

  EXPECT_EQ(logs.countLines({"event=executor_work_stalled"}), 0U);
}

TEST(ExecutorStallWatchdogTest, ThrottlesRepeatedWarningsWithinTheWarnInterval)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  FakeSnapshotSource source(makeSnapshot(milliseconds(500), milliseconds(500)));
  {
    ExecutorStallWatchdog watchdog(makeLimits(), source.hooks(), rclcpp::get_logger("test_stall_watchdog"));
    ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 20; }));
  }

  EXPECT_EQ(logs.countLines({"event=executor_work_stalled"}), 1U);
}

TEST(ExecutorStallWatchdogTest, RepeatsWarningsOnceTheWarnIntervalHasElapsed)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  // The interval differs from the warn limit, so wiring it to another limit cannot reach three warnings in time.
  auto limits = makeLimits();
  limits.warn_after = std::chrono::seconds(10);
  limits.warn_interval = milliseconds(30);
  FakeSnapshotSource source(makeSnapshot(std::chrono::seconds(20), std::nullopt));
  ExecutorStallWatchdog watchdog(limits, source.hooks(), rclcpp::get_logger("test_stall_watchdog"));

  EXPECT_TRUE(
    waitUntil([&]() { return logs.countLines({"event=executor_work_stalled", "queued_wait_ms=20000"}) >= 3U; }));
}

TEST(ExecutorStallWatchdogTest, StopsPromptlyWithoutWaitingForTheNextPoll)
{
  // A poll interval longer than the wait, so a regression fails the expectation and the join still returns.
  auto limits = makeLimits();
  limits.poll_interval = 2 * kWaitTimeout;
  FakeSnapshotSource source(makeSnapshot(std::nullopt, std::nullopt));

  std::promise<void> destroyed;
  auto destroyed_future = destroyed.get_future();
  std::thread destroyer([&]() {
    {
      ExecutorStallWatchdog watchdog(limits, source.hooks(), rclcpp::get_logger("test_stall_watchdog"));
      ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 1; }));
    }
    destroyed.set_value();
  });

  EXPECT_EQ(destroyed_future.wait_for(kWaitTimeout), std::future_status::ready);
  destroyer.join();
}

}  // namespace livekit_ros2_bridge
