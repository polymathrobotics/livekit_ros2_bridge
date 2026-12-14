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
#include <cstdlib>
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
  limits.exit_after = std::chrono::hours(1);
  limits.shutdown_grace = std::chrono::hours(1);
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

// Serves a fixed snapshot and counts how often the watchdog polled it.
class FakeSnapshotSource
{
public:
  explicit FakeSnapshotSource(RosExecutorQueue::WorkSnapshot snapshot)
  : snapshot_(std::move(snapshot))
  {}

  std::function<RosExecutorQueue::WorkSnapshot()> snapshotHook()
  {
    return [this]() {
      poll_count_.fetch_add(1);
      return snapshot_;
    };
  }

  int pollCount() const
  {
    return poll_count_.load();
  }

private:
  const RosExecutorQueue::WorkSnapshot snapshot_;
  std::atomic<int> poll_count_{0};
};

// Records exit requests instead of terminating the test process.
struct FakeProcessExit
{
  std::atomic<int> exit_count{0};

  std::function<void()> hook()
  {
    return [this]() { exit_count.fetch_add(1); };
  }

  bool waitForExit() const
  {
    return waitUntil([this]() { return exit_count.load() > 0; });
  }
};

bool shutdownNeverRequested()
{
  return false;
}

// Routes the exit request to the fake, so a wrongly triggered exit fails a test instead of ending the binary.
ExecutorStallWatchdog::Hooks makeHooks(
  FakeSnapshotSource & source,
  FakeProcessExit & process_exit,
  std::function<bool()> shutdown_requested = shutdownNeverRequested)
{
  ExecutorStallWatchdog::Hooks hooks;
  hooks.snapshot = source.snapshotHook();
  hooks.shutdown_requested = std::move(shutdown_requested);
  hooks.exit_process = process_exit.hook();
  return hooks;
}

}  // namespace

TEST(ExecutorStallWatchdogTest, WarnsOnlyAboutQueuedWorkWhenRunningWorkIsBelowTheWarnLimit)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  // The age equals the warn limit, so the comparison must be inclusive.
  FakeSnapshotSource source(makeSnapshot(milliseconds(100), milliseconds(10)));
  FakeProcessExit process_exit;
  ExecutorStallWatchdog watchdog(
    makeLimits(), makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));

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
  FakeProcessExit process_exit;
  ExecutorStallWatchdog watchdog(
    makeLimits(), makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));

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
  FakeProcessExit process_exit;
  {
    ExecutorStallWatchdog watchdog(
      makeLimits(), makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));
    ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 20; }));
  }

  EXPECT_EQ(logs.countLines({"event=executor_work_stalled"}), 0U);
  EXPECT_EQ(process_exit.exit_count.load(), 0);
}

TEST(ExecutorStallWatchdogTest, ThrottlesRepeatedWarningsWithinTheWarnInterval)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  FakeSnapshotSource source(makeSnapshot(milliseconds(500), milliseconds(500)));
  FakeProcessExit process_exit;
  {
    ExecutorStallWatchdog watchdog(
      makeLimits(), makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));
    ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 20; }));
  }

  EXPECT_EQ(logs.countLines({"event=executor_work_stalled"}), 1U);
  EXPECT_EQ(process_exit.exit_count.load(), 0);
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
  FakeProcessExit process_exit;
  ExecutorStallWatchdog watchdog(limits, makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));

  EXPECT_TRUE(
    waitUntil([&]() { return logs.countLines({"event=executor_work_stalled", "queued_wait_ms=20000"}) >= 3U; }));
  EXPECT_EQ(process_exit.exit_count.load(), 0);
}

TEST(ExecutorStallWatchdogTest, StopsPromptlyWithoutWaitingForTheNextPoll)
{
  // A poll interval longer than the wait, so a regression fails the expectation and the join still returns.
  auto limits = makeLimits();
  limits.poll_interval = 2 * kWaitTimeout;
  FakeSnapshotSource source(makeSnapshot(std::nullopt, std::nullopt));
  FakeProcessExit process_exit;

  std::promise<void> destroyed;
  auto destroyed_future = destroyed.get_future();
  std::thread destroyer([&]() {
    {
      ExecutorStallWatchdog watchdog(
        limits, makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));
      ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 1; }));
    }
    destroyed.set_value();
  });

  EXPECT_EQ(destroyed_future.wait_for(kWaitTimeout), std::future_status::ready);
  destroyer.join();
  EXPECT_EQ(process_exit.exit_count.load(), 0);
}

TEST(ExecutorStallWatchdogTest, ExitsWhenQueuedWorkIsStuckForTheExitLimit)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  auto limits = makeLimits();
  limits.exit_after = milliseconds(200);
  // The queued age equals the exit limit and the running age is below it.
  FakeSnapshotSource source(makeSnapshot(milliseconds(200), milliseconds(100)));
  FakeProcessExit process_exit;
  ExecutorStallWatchdog watchdog(limits, makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));

  ASSERT_TRUE(process_exit.waitForExit());
  EXPECT_EQ(
    logs.countLines(
      {"event=executor_watchdog_shutdown",
       "shutdown_reason=stuck_work",
       "queued_wait_ms=200",
       "queued_label=queued_label"}),
    1U);
  EXPECT_EQ(logs.countLines({"event=executor_watchdog_shutdown", "running_"}), 0U);
}

TEST(ExecutorStallWatchdogTest, ExitsWhenRunningWorkIsStuckForTheExitLimit)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  auto limits = makeLimits();
  limits.exit_after = milliseconds(200);
  FakeSnapshotSource source(makeSnapshot(std::nullopt, milliseconds(250)));
  FakeProcessExit process_exit;
  ExecutorStallWatchdog watchdog(limits, makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));

  ASSERT_TRUE(process_exit.waitForExit());
  EXPECT_EQ(
    logs.countLines({"event=executor_watchdog_shutdown", "shutdown_reason=stuck_work", "running_label=running_label"}),
    1U);
}

TEST(ExecutorStallWatchdogTest, DoesNotExitForWorkBelowTheExitLimit)
{
  auto limits = makeLimits();
  limits.exit_after = milliseconds(200);
  FakeSnapshotSource source(makeSnapshot(milliseconds(199), milliseconds(199)));
  FakeProcessExit process_exit;
  {
    ExecutorStallWatchdog watchdog(limits, makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));
    ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 20; }));
  }

  EXPECT_EQ(process_exit.exit_count.load(), 0);
}

TEST(ExecutorStallWatchdogTest, RequestsExitOnlyOnceAndStopsPolling)
{
  auto limits = makeLimits();
  limits.exit_after = milliseconds(200);
  FakeSnapshotSource source(makeSnapshot(milliseconds(250), std::nullopt));
  FakeProcessExit process_exit;
  ExecutorStallWatchdog watchdog(limits, makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));
  ASSERT_TRUE(process_exit.waitForExit());

  // The snapshot is read before the exit is requested, so the count is final if polling stopped.
  const int polls_at_exit = source.pollCount();
  std::this_thread::sleep_for(milliseconds(100));

  EXPECT_EQ(source.pollCount(), polls_at_exit);
  EXPECT_EQ(process_exit.exit_count.load(), 1);
}

TEST(ExecutorStallWatchdogTest, ExitsWhenShutdownWasRequestedButNotFinishedWithinTheGracePeriod)
{
  test_support::ScopedRclcppInit init;
  test_support::ScopedLogCapture logs;
  auto limits = makeLimits();
  limits.shutdown_grace = milliseconds(50);
  // Running work is still reported, even though it is far below the exit limit.
  FakeSnapshotSource source(makeSnapshot(std::nullopt, milliseconds(10)));
  FakeProcessExit process_exit;
  ExecutorStallWatchdog watchdog(
    limits, makeHooks(source, process_exit, []() { return true; }), rclcpp::get_logger("test_stall_watchdog"));

  ASSERT_TRUE(process_exit.waitForExit());
  EXPECT_EQ(
    logs.countLines(
      {"event=executor_watchdog_shutdown",
       "shutdown_reason=shutdown_timeout",
       "shutdown_grace_ms=50",
       "running_label=running_label",
       "running_ms="}),
    1U);
}

TEST(ExecutorStallWatchdogTest, CountsTheShutdownGracePeriodFromWhenShutdownWasRequested)
{
  auto limits = makeLimits();
  limits.shutdown_grace = milliseconds(300);
  FakeSnapshotSource source(makeSnapshot(std::nullopt, std::nullopt));
  FakeProcessExit process_exit;
  std::atomic<bool> shutdown_requested{false};
  ExecutorStallWatchdog watchdog(
    limits,
    makeHooks(source, process_exit, [&shutdown_requested]() { return shutdown_requested.load(); }),
    rclcpp::get_logger("test_stall_watchdog"));

  // Wait out more than the grace period first, so counting from construction would exit at once.
  std::this_thread::sleep_for(limits.shutdown_grace + milliseconds(100));
  ASSERT_EQ(process_exit.exit_count.load(), 0);

  const auto requested_at = std::chrono::steady_clock::now();
  shutdown_requested.store(true);

  ASSERT_TRUE(process_exit.waitForExit());
  EXPECT_GE(std::chrono::steady_clock::now() - requested_at, limits.shutdown_grace);
}

TEST(ExecutorStallWatchdogTest, DefaultExitTerminatesTheProcessWithFailureStatus)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  // Deliberately keeps the real default exit hook, unlike every other test here.
  constexpr int kScenarioTimedOutWithoutExit = 42;

  EXPECT_EXIT(
    {
      auto limits = makeLimits();
      limits.exit_after = milliseconds(50);
      FakeSnapshotSource source(makeSnapshot(milliseconds(100), std::nullopt));
      ExecutorStallWatchdog::Hooks hooks;
      hooks.snapshot = source.snapshotHook();
      hooks.shutdown_requested = shutdownNeverRequested;
      ExecutorStallWatchdog watchdog(limits, hooks, rclcpp::get_logger("test_stall_watchdog"));

      std::this_thread::sleep_for(kWaitTimeout);
      std::_Exit(kScenarioTimedOutWithoutExit);
    },
    ::testing::ExitedWithCode(EXIT_FAILURE),
    ".*");
}

TEST(ExecutorStallWatchdogTest, DoesNotExitForShutdownGraceWhenShutdownWasNotRequested)
{
  auto limits = makeLimits();
  limits.shutdown_grace = milliseconds(1);
  FakeSnapshotSource source(makeSnapshot(std::nullopt, std::nullopt));
  FakeProcessExit process_exit;
  {
    ExecutorStallWatchdog watchdog(limits, makeHooks(source, process_exit), rclcpp::get_logger("test_stall_watchdog"));
    ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 20; }));
  }

  EXPECT_EQ(process_exit.exit_count.load(), 0);
}

TEST(ExecutorStallWatchdogTest, StopsWithoutExitingWhenShutdownFinishesWithinTheGracePeriod)
{
  FakeSnapshotSource source(makeSnapshot(std::nullopt, std::nullopt));
  FakeProcessExit process_exit;
  {
    // The grace period is an hour, so destroying the watchdog models a shutdown that finished in time.
    ExecutorStallWatchdog watchdog(
      makeLimits(), makeHooks(source, process_exit, []() { return true; }), rclcpp::get_logger("test_stall_watchdog"));
    ASSERT_TRUE(waitUntil([&]() { return source.pollCount() >= 5; }));
  }

  EXPECT_EQ(process_exit.exit_count.load(), 0);
}

}  // namespace livekit_ros2_bridge
