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
#include <cstddef>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "support/detached_task.hpp"
#include "support/manual_spawn_queue.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/zombie_test_support.hpp"
#include "utils/blocking_call_runner.hpp"

namespace livekit_ros2_bridge::utils
{
namespace
{

using std::chrono::milliseconds;
using Priority = BlockingCallRunner::Priority;
using test_support::Gate;
using test_support::TestClock;

BlockingCallRunner::Spawn inlineSpawn()
{
  return [](std::function<void()> job) { job(); };
}

// Logging needs rclcpp initialized; the gates are opened again in TearDown.
class BlockingCallRunnerTest : public test_support::GateFixture
{
protected:
  test_support::ScopedRclcppInit rclcpp_init_;
};

BlockingCallRunner::Options makeOptions(std::size_t max_alive, std::size_t required_headroom)
{
  BlockingCallRunner::Options options;
  options.max_alive = max_alive;
  options.required_headroom = required_headroom;
  return options;
}

TEST_F(BlockingCallRunnerTest, RunsTheJobOnAnotherThreadAndFreesItsSlot)
{
  BlockingCallRunner runner;
  const auto job_thread = std::make_shared<std::atomic<std::thread::id>>();
  const Gate ran = makeGate();
  ran.open();

  ASSERT_TRUE(runner.run("job", [job_thread, ran](BlockingCallRunner::Lease &) {
    job_thread->store(std::this_thread::get_id());
    ran.pass();
  }));

  ASSERT_TRUE(ran.waitEntered());
  EXPECT_NE(job_thread->load(), std::this_thread::get_id());
  EXPECT_TRUE(runner.waitIdle(milliseconds(2000)));
  EXPECT_EQ(runner.aliveCount(), 0U);
}

TEST_F(BlockingCallRunnerTest, RefusesDroppableJobsAtTheCapAndKeepsHeadroomForRequiredOnes)
{
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner runner(makeOptions(2U, 1U), queue->spawn());

  ASSERT_TRUE(runner.run("first", [](BlockingCallRunner::Lease &) {}));
  ASSERT_TRUE(runner.run("second", [](BlockingCallRunner::Lease &) {}));
  EXPECT_FALSE(runner.run("droppable", [](BlockingCallRunner::Lease &) {}));
  EXPECT_TRUE(runner.run("required", [](BlockingCallRunner::Lease &) {}, Priority::Required));
  EXPECT_FALSE(runner.run("required_over_headroom", [](BlockingCallRunner::Lease &) {}, Priority::Required));
  EXPECT_EQ(runner.aliveCount(), 3U);
  EXPECT_EQ(queue->pendingCount(), 3U);
}

TEST_F(BlockingCallRunnerTest, RefusedJobIsDestroyedWithoutRunningAnywhere)
{
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner runner(makeOptions(1U, 0U), queue->spawn());
  ASSERT_TRUE(runner.run("holder", [](BlockingCallRunner::Lease &) {}));

  auto ran = std::make_shared<std::atomic<bool>>(false);
  std::weak_ptr<std::atomic<bool>> weak_ran = ran;
  const bool accepted = runner.run("refused", [ran](BlockingCallRunner::Lease &) { ran->store(true); });
  ran.reset();

  EXPECT_FALSE(accepted);
  EXPECT_TRUE(weak_ran.expired());
  EXPECT_EQ(queue->pendingCount(), 1U);
}

TEST_F(BlockingCallRunnerTest, SlotsFreedByFinishedJobsAdmitNewOnes)
{
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner runner(makeOptions(1U, 0U), queue->spawn());
  ASSERT_TRUE(runner.run("first", [](BlockingCallRunner::Lease &) {}));
  ASSERT_FALSE(runner.run("second", [](BlockingCallRunner::Lease &) {}));

  EXPECT_EQ(queue->runAll(), 1U);

  EXPECT_EQ(runner.aliveCount(), 0U);
  EXPECT_TRUE(runner.run("third", [](BlockingCallRunner::Lease &) {}));
}

TEST_F(BlockingCallRunnerTest, CloseMakesLaterRunsRefuseButLeavesQueuedJobsAlone)
{
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner runner(BlockingCallRunner::Options{}, queue->spawn());
  auto ran = std::make_shared<std::atomic<bool>>(false);
  ASSERT_TRUE(runner.run("before_close", [ran](BlockingCallRunner::Lease &) { ran->store(true); }));

  runner.close();

  EXPECT_FALSE(runner.run("after_close", [](BlockingCallRunner::Lease &) {}));
  EXPECT_FALSE(runner.run("required_after_close", [](BlockingCallRunner::Lease &) {}, Priority::Required));
  EXPECT_EQ(runner.aliveCount(), 1U);
  queue->runAll();
  EXPECT_TRUE(ran->load());
  EXPECT_EQ(runner.aliveCount(), 0U);
}

TEST_F(BlockingCallRunnerTest, SwallowsEveryKindOfExceptionAndFreesTheSlot)
{
  const TestClock clock;
  BlockingCallRunner runner(BlockingCallRunner::Options{}, inlineSpawn(), clock.now());
  test_support::ScopedLogCapture logs;

  EXPECT_TRUE(runner.run("std_exception", [](BlockingCallRunner::Lease &) { throw std::runtime_error("boom"); }));
  clock.advance(std::chrono::seconds(6));
  EXPECT_TRUE(runner.run("unknown_exception", [](BlockingCallRunner::Lease &) { throw 42; }));

  EXPECT_EQ(runner.aliveCount(), 0U);
  EXPECT_EQ(logs.countLines({"event=blocking_call_failed", "label=std_exception", "boom"}), 1U);
  EXPECT_EQ(logs.countLines({"event=blocking_call_failed", "label=unknown_exception"}), 1U);
}

TEST_F(BlockingCallRunnerTest, FailureWarningIsThrottledAndReportsTheFoldedCount)
{
  const TestClock clock;
  BlockingCallRunner runner(BlockingCallRunner::Options{}, inlineSpawn(), clock.now());
  test_support::ScopedLogCapture logs;
  const auto failing = [](BlockingCallRunner::Lease &) { throw std::runtime_error("boom"); };

  runner.run("first_failure", failing);
  runner.run("second_failure", failing);
  runner.run("third_failure", failing);
  clock.advance(std::chrono::seconds(6));
  runner.run("fourth_failure", failing);

  EXPECT_EQ(
    logs.fieldValues({"event=blocking_call_failed"}, "label"),
    (std::vector<std::string>{"first_failure", "fourth_failure"}));
  EXPECT_EQ(logs.fieldValues({"event=blocking_call_failed"}, "count"), (std::vector<std::string>{"1", "3"}));
}

TEST_F(BlockingCallRunnerTest, SpawnFailureIsARefusalThatDestroysTheJobAndFreesTheSlot)
{
  const BlockingCallRunner::Spawn failing_spawn = [](std::function<void()>) {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
  };
  BlockingCallRunner runner(BlockingCallRunner::Options{}, failing_spawn);
  test_support::ScopedLogCapture logs;
  auto ran = std::make_shared<std::atomic<bool>>(false);
  std::weak_ptr<std::atomic<bool>> weak_ran = ran;

  const bool accepted = runner.run("no_thread", [ran](BlockingCallRunner::Lease &) { ran->store(true); });
  ran.reset();

  EXPECT_FALSE(accepted);
  EXPECT_TRUE(weak_ran.expired());
  EXPECT_EQ(runner.aliveCount(), 0U);
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=no_thread", "reason=spawn_failed"}), 1U);
}

TEST_F(BlockingCallRunnerTest, ASpawnThatThrowsAnythingIsARefusalThatLeavesNoSlotBehind)
{
  const BlockingCallRunner::Spawn failing_spawn = [](std::function<void()>) { throw 42; };
  BlockingCallRunner runner(BlockingCallRunner::Options{}, failing_spawn);
  test_support::ScopedLogCapture logs;
  auto ran = std::make_shared<std::atomic<bool>>(false);
  std::weak_ptr<std::atomic<bool>> weak_ran = ran;

  bool accepted = true;
  EXPECT_NO_THROW(accepted = runner.run("no_thread", [ran](BlockingCallRunner::Lease &) { ran->store(true); }));
  ran.reset();

  EXPECT_FALSE(accepted);
  EXPECT_TRUE(weak_ran.expired());
  EXPECT_EQ(runner.aliveCount(), 0U);
  EXPECT_TRUE(runner.waitIdle(milliseconds(0)));
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=no_thread", "reason=spawn_failed"}), 1U);
}

TEST_F(BlockingCallRunnerTest, WaitIdleIsBoundedAndNeverJoinsAStuckJob)
{
  auto runner = std::make_shared<BlockingCallRunner>();
  const Gate hold = makeGate();
  ASSERT_TRUE(runner->run("stuck", [hold](BlockingCallRunner::Lease &) { hold.pass(); }));
  ASSERT_TRUE(hold.waitEntered());
  const auto went_idle = std::make_shared<std::atomic<bool>>(true);

  const bool returned = test_support::finishesWithin(
    milliseconds(2000), [runner, went_idle]() { went_idle->store(runner->waitIdle(milliseconds(50))); });

  EXPECT_TRUE(returned);
  EXPECT_FALSE(went_idle->load());
  EXPECT_EQ(runner->aliveCount(), 1U);
  hold.open();
  EXPECT_TRUE(runner->waitIdle(milliseconds(2000)));
}

TEST_F(BlockingCallRunnerTest, RunnerCanBeDestroyedWhileAJobIsGated)
{
  auto runner = std::make_unique<BlockingCallRunner>();
  const Gate hold = makeGate();
  const Gate finished = makeGate();
  finished.open();
  ASSERT_TRUE(runner->run("stuck", [hold, finished](BlockingCallRunner::Lease & lease) {
    hold.pass();
    lease.touch();
    finished.pass();
  }));
  ASSERT_TRUE(hold.waitEntered());

  runner.reset();

  hold.open();
  EXPECT_TRUE(finished.waitEntered());
}

TEST_F(BlockingCallRunnerTest, OutstandingWarningIsThrottledAndReportsTheFoldedCount)
{
  const TestClock clock;
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner::Options options;
  options.warn_alive = 2U;
  options.stuck_after = milliseconds(5000);
  options.warn_interval = std::chrono::seconds(5);
  BlockingCallRunner runner(options, queue->spawn(), clock.now());
  test_support::ScopedLogCapture logs;
  const auto noop = [](BlockingCallRunner::Lease &) {};

  ASSERT_TRUE(runner.run("a", noop));
  EXPECT_EQ(logs.countLines({"event=blocking_calls_outstanding"}), 0U);
  ASSERT_TRUE(runner.run("b", noop));
  ASSERT_TRUE(runner.run("c", noop));
  EXPECT_EQ(logs.countLines({"event=blocking_calls_outstanding"}), 1U);

  clock.advance(milliseconds(6000));
  ASSERT_TRUE(runner.run("d", noop));

  EXPECT_EQ(logs.fieldValues({"event=blocking_calls_outstanding"}, "alive"), (std::vector<std::string>{"2", "4"}));
  EXPECT_EQ(logs.fieldValues({"event=blocking_calls_outstanding"}, "stuck"), (std::vector<std::string>{"0", "3"}));
  EXPECT_EQ(
    logs.fieldValues({"event=blocking_calls_outstanding"}, "oldest_label"), (std::vector<std::string>{"a", "a"}));
  EXPECT_EQ(
    logs.fieldValues({"event=blocking_calls_outstanding"}, "oldest_age_ms"), (std::vector<std::string>{"0", "6000"}));
  EXPECT_EQ(logs.fieldValues({"event=blocking_calls_outstanding"}, "count"), (std::vector<std::string>{"1", "2"}));
}

TEST_F(BlockingCallRunnerTest, TouchingTheLeaseResetsTheStuckAge)
{
  const TestClock clock;
  BlockingCallRunner::Options options;
  options.warn_alive = 1U;
  options.stuck_after = milliseconds(5000);
  options.warn_interval = std::chrono::seconds(0);
  BlockingCallRunner runner(options, {}, clock.now());
  test_support::ScopedLogCapture logs;
  const Gate hold = makeGate();
  const Gate touched = makeGate();
  ASSERT_TRUE(runner.run("slow", [hold, touched](BlockingCallRunner::Lease & lease) {
    hold.pass();
    lease.touch();
    touched.pass();
  }));
  ASSERT_TRUE(hold.waitEntered());
  clock.advance(milliseconds(6000));
  runner.reportStuck();

  hold.open();
  ASSERT_TRUE(touched.waitEntered());
  clock.advance(milliseconds(1000));
  runner.reportStuck();

  const std::vector<std::string> expected_stuck{"0", "1", "0"};
  EXPECT_EQ(
    logs.fieldValues({"event=blocking_calls_outstanding", "oldest_label=slow"}, "oldest_age_ms"),
    (std::vector<std::string>{"0", "6000", "1000"}));
  EXPECT_EQ(logs.fieldValues({"event=blocking_calls_outstanding", "oldest_label=slow"}, "stuck"), expected_stuck);
}

TEST_F(BlockingCallRunnerTest, CapDropWarningCarriesTheFoldedCountAndOldestAge)
{
  const TestClock clock;
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner::Options options = makeOptions(1U, 0U);
  options.warn_interval = std::chrono::seconds(5);
  BlockingCallRunner runner(options, queue->spawn(), clock.now());
  const auto noop = [](BlockingCallRunner::Lease &) {};
  ASSERT_TRUE(runner.run("holder", noop));
  clock.advance(milliseconds(7000));
  test_support::ScopedLogCapture logs;

  EXPECT_FALSE(runner.run("first_refused", noop));
  EXPECT_FALSE(runner.run("second_refused", noop));
  clock.advance(milliseconds(6000));
  EXPECT_FALSE(runner.run("third_refused", noop));

  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped"}), 2U);
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "reason=cap", "alive=1", "oldest_label=holder"}), 2U);
  EXPECT_EQ(
    logs.fieldValues({"event=blocking_call_dropped"}, "label"),
    (std::vector<std::string>{"first_refused", "third_refused"}));
  EXPECT_EQ(
    logs.fieldValues({"event=blocking_call_dropped"}, "oldest_age_ms"), (std::vector<std::string>{"7000", "13000"}));
  EXPECT_EQ(logs.fieldValues({"event=blocking_call_dropped"}, "count"), (std::vector<std::string>{"1", "2"}));
}

TEST_F(BlockingCallRunnerTest, ATiedOldestJobWithAnEmptyLabelStaysTheOldest)
{
  const TestClock clock;
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner::Options options;
  options.warn_alive = 2U;
  BlockingCallRunner runner(options, queue->spawn(), clock.now());
  test_support::ScopedLogCapture logs;
  const auto noop = [](BlockingCallRunner::Lease &) {};

  ASSERT_TRUE(runner.run("", noop));
  ASSERT_TRUE(runner.run("later", noop));

  EXPECT_EQ(
    logs.fieldValues({"event=blocking_calls_outstanding"}, "oldest_label"), std::vector<std::string>{"<unknown>"});
}

TEST_F(BlockingCallRunnerTest, ReportStuckStaysQuietWhileNothingIsOutstanding)
{
  const TestClock clock;
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner runner(BlockingCallRunner::Options{}, queue->spawn(), clock.now());
  test_support::ScopedLogCapture logs;

  runner.reportStuck();
  ASSERT_TRUE(runner.run("young", [](BlockingCallRunner::Lease &) {}));
  clock.advance(milliseconds(1000));
  runner.reportStuck();

  EXPECT_EQ(logs.countLines({"event=blocking_calls_outstanding"}), 0U);
}

TEST_F(BlockingCallRunnerTest, RetireKeepsTheOwnerAliveForTheRestOfTheProcess)
{
  auto owner = std::make_shared<int>(7);
  std::weak_ptr<int> weak_owner = owner;

  BlockingCallRunner::retire(std::move(owner));

  EXPECT_FALSE(weak_owner.expired());
}

TEST_F(BlockingCallRunnerTest, AbandonedEventCarriesTheCount)
{
  test_support::ScopedLogCapture logs;

  BlockingCallRunner::logAbandoned(3U);

  EXPECT_EQ(logs.fieldValues({"event=blocking_calls_abandoned"}, "abandoned"), std::vector<std::string>{"3"});
  EXPECT_EQ(logs.countLines({"event=blocking_calls_abandoned", " count="}), 0U);
}

TEST_F(BlockingCallRunnerTest, OutstandingWarningCountIsOnlyTheThrottleFold)
{
  const TestClock clock;
  auto queue = std::make_shared<ManualSpawnQueue>();
  BlockingCallRunner::Options options;
  options.warn_alive = 1U;
  BlockingCallRunner runner(options, queue->spawn(), clock.now());
  test_support::ScopedLogCapture logs;
  const auto noop = [](BlockingCallRunner::Lease &) {};

  ASSERT_TRUE(runner.run("a", noop));
  ASSERT_TRUE(runner.run("b", noop));
  ASSERT_TRUE(runner.run("c", noop));
  clock.advance(std::chrono::seconds(6));
  runner.reportStuck();

  EXPECT_EQ(logs.fieldValues({"event=blocking_calls_outstanding"}, "alive"), (std::vector<std::string>{"1", "3"}));
  EXPECT_EQ(logs.fieldValues({"event=blocking_calls_outstanding"}, "count"), (std::vector<std::string>{"1", "3"}));
}

TEST_F(BlockingCallRunnerTest, ClosingIsPermanentAndVisible)
{
  BlockingCallRunner runner;
  EXPECT_FALSE(runner.isClosed());

  runner.close();
  runner.close();

  EXPECT_TRUE(runner.isClosed());
  EXPECT_FALSE(runner.run("after_close", [](BlockingCallRunner::Lease &) {}));
  EXPECT_TRUE(runner.isClosed());
}

TEST_F(BlockingCallRunnerTest, RetireUnlessIdleClosesTheRunnerAndOnlyRetiresTheOwnerWhileJobsAreAlive)
{
  auto queue = std::make_shared<ManualSpawnQueue>();
  auto runner = std::make_shared<BlockingCallRunner>(BlockingCallRunner::Options{}, queue->spawn());
  auto idle_owner = std::make_shared<int>(1);
  std::weak_ptr<int> weak_idle_owner = idle_owner;

  test_support::retireUnlessIdle(runner, std::move(idle_owner), milliseconds(0));

  EXPECT_TRUE(weak_idle_owner.expired());
  EXPECT_TRUE(runner->isClosed());

  auto busy_runner = std::make_shared<BlockingCallRunner>(BlockingCallRunner::Options{}, queue->spawn());
  ASSERT_TRUE(busy_runner->run("held", [](BlockingCallRunner::Lease &) {}));
  auto busy_owner = std::make_shared<int>(2);
  std::weak_ptr<int> weak_busy_owner = busy_owner;

  test_support::retireUnlessIdle(busy_runner, std::move(busy_owner), milliseconds(0));

  EXPECT_FALSE(weak_busy_owner.expired());
  EXPECT_TRUE(busy_runner->isClosed());
  EXPECT_FALSE(busy_runner->run("late", [](BlockingCallRunner::Lease &) {}));
  queue->runAll();
}

}  // namespace
}  // namespace livekit_ros2_bridge::utils
