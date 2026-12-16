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
#include <mutex>
#include <stdexcept>
#include <string>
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
#include "utils/serial_worker.hpp"

namespace livekit_ros2_bridge::utils
{
namespace
{

using std::chrono::milliseconds;
using Priority = BlockingCallRunner::Priority;
using test_support::Gate;
using test_support::TestClock;

// Values that tasks on worker threads append, read back by the test thread.
class Recorder
{
public:
  void add(int value)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    values_.push_back(value);
  }

  std::vector<int> values() const
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return values_;
  }

private:
  mutable std::mutex mutex_;
  std::vector<int> values_;
};

// Logging needs rclcpp initialized; the gates are opened again in TearDown.
class SerialWorkerTest : public test_support::GateFixture
{
protected:
  std::shared_ptr<BlockingCallRunner> makeManualRunner()
  {
    queue_ = std::make_shared<ManualSpawnQueue>();
    return std::make_shared<BlockingCallRunner>(BlockingCallRunner::Options{}, queue_->spawn());
  }

  std::shared_ptr<BlockingCallRunner> makeManualRunner(
    BlockingCallRunner::Options options, BlockingCallRunner::Now now = {})
  {
    queue_ = std::make_shared<ManualSpawnQueue>();
    return std::make_shared<BlockingCallRunner>(options, queue_->spawn(), std::move(now));
  }

  std::shared_ptr<ManualSpawnQueue> queue_;
  test_support::ScopedRclcppInit rclcpp_init_;
};

TEST_F(SerialWorkerTest, RunsTasksInTheOrderTheyWerePosted)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 8U);
  auto recorder = std::make_shared<Recorder>();

  for (int value = 1; value <= 3; ++value) {
    ASSERT_TRUE(worker.post([recorder, value]() { recorder->add(value); }));
  }
  queue_->runAll();

  EXPECT_EQ(recorder->values(), (std::vector<int>{1, 2, 3}));
}

TEST_F(SerialWorkerTest, StartsOneDrainJobPerBurstAndExitsWhenTheQueueIsEmpty)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 8U);

  ASSERT_TRUE(worker.post([]() {}));
  ASSERT_TRUE(worker.post([]() {}));
  EXPECT_EQ(queue_->pendingCount(), 1U);
  EXPECT_TRUE(worker.busy());

  queue_->runAll();

  EXPECT_EQ(runner->aliveCount(), 0U);
  EXPECT_FALSE(worker.busy());
  ASSERT_TRUE(worker.post([]() {}));
  EXPECT_EQ(queue_->pendingCount(), 1U);
}

TEST_F(SerialWorkerTest, KeepsOrderAcrossSuccessiveDrainSpawnsWithOneConsumerAtATime)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 8U);
  auto recorder = std::make_shared<Recorder>();
  int next_value = 0;

  for (int burst = 0; burst < 3; ++burst) {
    for (int post_index = 0; post_index < 3; ++post_index) {
      const int value = next_value++;
      ASSERT_TRUE(worker.post([recorder, value]() { recorder->add(value); }));
    }
    EXPECT_EQ(queue_->pendingCount(), 1U);
    EXPECT_EQ(queue_->runAll(), 1U);
    EXPECT_FALSE(worker.busy());
  }

  EXPECT_EQ(recorder->values(), (std::vector<int>{0, 1, 2, 3, 4, 5, 6, 7, 8}));
}

TEST_F(SerialWorkerTest, KeepsOrderAndASingleConsumerWhileAThreadKeepsPosting)
{
  constexpr int kTaskCount = 400;
  auto runner = std::make_shared<BlockingCallRunner>();
  SerialWorker worker(runner, "worker", kTaskCount);
  auto recorder = std::make_shared<Recorder>();
  auto in_flight = std::make_shared<std::atomic<int>>(0);
  auto max_in_flight = std::make_shared<std::atomic<int>>(0);
  const Gate all_ran = makeGate();
  all_ran.open();

  for (int value = 0; value < kTaskCount; ++value) {
    ASSERT_TRUE(worker.post([recorder, in_flight, max_in_flight, all_ran, value]() {
      const int concurrent = in_flight->fetch_add(1) + 1;
      int seen_max = max_in_flight->load();
      while (concurrent > seen_max && !max_in_flight->compare_exchange_weak(seen_max, concurrent)) {
      }
      recorder->add(value);
      in_flight->fetch_sub(1);
      if (value == kTaskCount - 1) {
        all_ran.pass();
      }
    }));
  }

  ASSERT_TRUE(all_ran.waitEntered());
  std::vector<int> expected;
  for (int value = 0; value < kTaskCount; ++value) {
    expected.push_back(value);
  }
  EXPECT_EQ(recorder->values(), expected);
  EXPECT_EQ(max_in_flight->load(), 1);
}

TEST_F(SerialWorkerTest, DropsTheOldestTaskOverCapacityAndCountsTheDrops)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 2U);
  auto recorder = std::make_shared<Recorder>();

  for (int value = 1; value <= 4; ++value) {
    ASSERT_TRUE(worker.post([recorder, value]() { recorder->add(value); }));
  }

  EXPECT_EQ(worker.queuedCount(), 2U);
  EXPECT_EQ(worker.droppedCount(), 2U);
  queue_->runAll();
  EXPECT_EQ(recorder->values(), (std::vector<int>{3, 4}));
}

TEST_F(SerialWorkerTest, PostNeverBlocksWhileATaskIsGated)
{
  auto runner = std::make_shared<BlockingCallRunner>();
  auto worker = std::make_shared<SerialWorker>(runner, "worker", 1U);
  auto recorder = std::make_shared<Recorder>();
  const Gate hold = makeGate();
  ASSERT_TRUE(worker->post([recorder, hold]() {
    hold.pass();
    recorder->add(0);
  }));
  ASSERT_TRUE(hold.waitEntered());

  const bool returned = test_support::finishesWithin(Gate::kDefaultWait, [worker, recorder]() {
    for (int value = 1; value <= 10; ++value) {
      worker->post([recorder, value]() { recorder->add(value); });
    }
  });

  EXPECT_TRUE(returned);
  EXPECT_EQ(worker->droppedCount(), 9U);
  hold.open();
  EXPECT_TRUE(runner->waitIdle(Gate::kDefaultWait));
  EXPECT_EQ(recorder->values(), (std::vector<int>{0, 10}));
}

TEST_F(SerialWorkerTest, CloseReturnsWhileATaskRunsAndDropsWhatIsQueued)
{
  auto runner = std::make_shared<BlockingCallRunner>();
  auto worker = std::make_shared<SerialWorker>(runner, "worker", 4U);
  auto recorder = std::make_shared<Recorder>();
  const Gate hold = makeGate();
  ASSERT_TRUE(worker->post([hold]() { hold.pass(); }));
  ASSERT_TRUE(hold.waitEntered());
  ASSERT_TRUE(worker->post([recorder]() { recorder->add(1); }, Priority::Required));
  test_support::ScopedLogCapture logs;

  const bool returned = test_support::finishesWithin(Gate::kDefaultWait, [worker]() { worker->close(); });

  EXPECT_TRUE(returned);
  EXPECT_EQ(worker->queuedCount(), 0U);
  EXPECT_EQ(worker->droppedCount(), 1U);
  EXPECT_EQ(worker->requiredDroppedCount(), 1U);
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=worker", "reason=closed"}), 1U);
  auto late_token = std::make_shared<int>(0);
  std::weak_ptr<int> weak_late_token = late_token;
  EXPECT_FALSE(worker->post([recorder, late_token]() { recorder->add(2); }));
  late_token.reset();
  EXPECT_TRUE(weak_late_token.expired());
  hold.open();
  EXPECT_TRUE(runner->waitIdle(Gate::kDefaultWait));
  EXPECT_TRUE(recorder->values().empty());
}

TEST_F(SerialWorkerTest, PostReturnsFalseAndDestroysTheTaskWhenTheRunnerRefuses)
{
  auto runner = makeManualRunner();
  runner->close();
  SerialWorker worker(runner, "worker", 4U);
  auto token = std::make_shared<int>(0);
  std::weak_ptr<int> weak_token = token;

  const bool accepted = worker.post([token]() {});
  token.reset();

  EXPECT_FALSE(accepted);
  EXPECT_TRUE(weak_token.expired());
  EXPECT_EQ(worker.queuedCount(), 0U);
  EXPECT_FALSE(worker.busy());
  EXPECT_EQ(worker.droppedCount(), 1U);
}

TEST_F(SerialWorkerTest, ARefusedDrainStartLeavesTheWorkerUsableForLaterPosts)
{
  // The runner never throws: its spawn does, and the runner turns that into a refused run().
  auto spawn_works = std::make_shared<std::atomic<bool>>(false);
  auto queue = std::make_shared<ManualSpawnQueue>();
  const BlockingCallRunner::Spawn spawn = [spawn_works, manual = queue->spawn()](std::function<void()> job) {
    if (!spawn_works->load()) {
      throw 42;
    }
    manual(std::move(job));
  };
  auto runner = std::make_shared<BlockingCallRunner>(BlockingCallRunner::Options{}, spawn);
  SerialWorker worker(runner, "worker", 4U);
  auto recorder = std::make_shared<Recorder>();

  EXPECT_FALSE(worker.post([recorder]() { recorder->add(1); }));
  EXPECT_FALSE(worker.busy());
  EXPECT_EQ(worker.queuedCount(), 0U);
  EXPECT_EQ(worker.droppedCount(), 1U);

  spawn_works->store(true);
  EXPECT_TRUE(worker.post([recorder]() { recorder->add(2); }));
  queue->runAll();

  EXPECT_EQ(recorder->values(), std::vector<int>{2});
  EXPECT_FALSE(worker.busy());
}

TEST_F(SerialWorkerTest, TaskExceptionsAreLoggedThrottledWithAFoldedCountAndDoNotEndTheDrain)
{
  const TestClock clock;
  auto runner = makeManualRunner(BlockingCallRunner::Options{}, clock.now());
  SerialWorker worker(runner, "worker", 8U);
  auto recorder = std::make_shared<Recorder>();
  test_support::ScopedLogCapture logs;
  const auto failing = []() { throw std::runtime_error("task failed"); };

  ASSERT_TRUE(worker.post(failing));
  ASSERT_TRUE(worker.post(failing));
  ASSERT_TRUE(worker.post(failing));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(1); }));
  queue_->runAll();
  EXPECT_EQ(recorder->values(), std::vector<int>{1});
  clock.advance(std::chrono::seconds(6));
  ASSERT_TRUE(worker.post(failing));
  queue_->runAll();

  EXPECT_EQ(
    logs.fieldValues({"event=blocking_call_failed", "label=worker"}, "count"), (std::vector<std::string>{"1", "3"}));
  EXPECT_EQ(logs.countLines({"event=blocking_call_failed", "task failed"}), 2U);
  EXPECT_FALSE(worker.busy());
  EXPECT_EQ(runner->aliveCount(), 0U);
}

TEST_F(SerialWorkerTest, EachPostStartsItsDrainJobAtThatPostsPriority)
{
  BlockingCallRunner::Options options;
  options.max_alive = 2U;
  options.required_headroom = 1U;
  auto runner = makeManualRunner(options);
  ASSERT_TRUE(runner->run("first_occupier", [](BlockingCallRunner::Lease &) {}));
  ASSERT_TRUE(runner->run("second_occupier", [](BlockingCallRunner::Lease &) {}));
  SerialWorker worker(runner, "worker", 4U, Priority::Droppable);
  auto recorder = std::make_shared<Recorder>();

  EXPECT_FALSE(worker.post([recorder]() { recorder->add(1); }));
  EXPECT_FALSE(worker.post([recorder]() { recorder->add(2); }, Priority::Droppable));
  EXPECT_TRUE(worker.post([recorder]() { recorder->add(3); }, Priority::Required));
  queue_->runAll();

  EXPECT_EQ(recorder->values(), std::vector<int>{3});
  EXPECT_EQ(worker.droppedCount(), 2U);
  EXPECT_EQ(worker.requiredDroppedCount(), 0U);
}

TEST_F(SerialWorkerTest, ARequiredWorkerRefusesADroppablePostOverrideAtTheCapButAdmitsItsDefaultPost)
{
  BlockingCallRunner::Options options;
  options.max_alive = 1U;
  options.required_headroom = 1U;
  auto runner = makeManualRunner(options);
  ASSERT_TRUE(runner->run("occupier", [](BlockingCallRunner::Lease &) {}));
  SerialWorker worker(runner, "worker", 4U, Priority::Required);

  EXPECT_FALSE(worker.post([]() {}, Priority::Droppable));
  EXPECT_TRUE(worker.post([]() {}));
}

TEST_F(SerialWorkerTest, OverflowKeepsQueuedRequiredTasksAndDropsDroppableOnesFirst)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 2U);
  auto recorder = std::make_shared<Recorder>();
  test_support::ScopedLogCapture logs;

  ASSERT_TRUE(worker.post([recorder]() { recorder->add(1); }, Priority::Required));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(2); }, Priority::Droppable));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(3); }, Priority::Droppable));
  EXPECT_EQ(worker.droppedCount(), 1U);
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(4); }, Priority::Required));

  EXPECT_EQ(worker.droppedCount(), 2U);
  EXPECT_EQ(worker.requiredDroppedCount(), 0U);
  queue_->runAll();
  EXPECT_EQ(recorder->values(), (std::vector<int>{1, 4}));
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped"}), 0U);
}

TEST_F(SerialWorkerTest, OverflowDropsTheOldestRequiredTaskOnlyWhenNoDroppableOneRemains)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 2U);
  auto recorder = std::make_shared<Recorder>();
  test_support::ScopedLogCapture logs;

  ASSERT_TRUE(worker.post([recorder]() { recorder->add(1); }, Priority::Required));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(2); }, Priority::Required));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(3); }, Priority::Required));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(4); }, Priority::Required));

  EXPECT_EQ(worker.droppedCount(), 2U);
  EXPECT_EQ(worker.requiredDroppedCount(), 2U);
  queue_->runAll();
  EXPECT_EQ(recorder->values(), (std::vector<int>{3, 4}));
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=worker", "reason=queue_overflow"}), 1U);
  EXPECT_EQ(
    logs.fieldValues({"event=blocking_call_dropped", "reason=queue_overflow"}, "count"), std::vector<std::string>{"1"});
}

TEST_F(SerialWorkerTest, ARequiredTaskRefusedByTheRunnerIsCountedAndLoggedAsDropped)
{
  auto runner = makeManualRunner();
  runner->close();
  SerialWorker worker(runner, "worker", 4U);
  test_support::ScopedLogCapture logs;

  EXPECT_FALSE(worker.post([]() {}, Priority::Required));

  EXPECT_EQ(worker.droppedCount(), 1U);
  EXPECT_EQ(worker.requiredDroppedCount(), 1U);
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=worker", "reason=drain_refused"}), 1U);
}

TEST_F(SerialWorkerTest, ARefusedDrainStartLogsARequiredTaskAcceptedBehindIt)
{
  const Gate spawn_refused = makeGate();
  const BlockingCallRunner::Spawn spawn = [spawn_refused](std::function<void()>) {
    spawn_refused.pass();
    throw std::runtime_error("spawn refused");
  };
  auto runner = std::make_shared<BlockingCallRunner>(BlockingCallRunner::Options{}, spawn);
  SerialWorker worker(runner, "worker", 4U);
  auto first_accepted = std::make_shared<std::atomic<bool>>(true);
  std::thread first_post(
    [&worker, first_accepted]() { first_accepted->store(worker.post([]() {}, Priority::Droppable)); });
  const bool spawn_started = spawn_refused.waitEntered();
  EXPECT_TRUE(spawn_started);
  if (!spawn_started) {
    spawn_refused.open();
    first_post.join();
    return;
  }

  auto behind_token = std::make_shared<int>(0);
  std::weak_ptr<int> weak_behind = behind_token;
  test_support::ScopedLogCapture logs;
  EXPECT_TRUE(worker.post([behind_token]() {}, Priority::Required));
  behind_token.reset();
  spawn_refused.open();
  first_post.join();

  EXPECT_FALSE(first_accepted->load());
  EXPECT_TRUE(weak_behind.expired());
  EXPECT_EQ(worker.droppedCount(), 2U);
  EXPECT_EQ(worker.requiredDroppedCount(), 1U);
  EXPECT_FALSE(worker.busy());
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=worker", "reason=drain_refused"}), 1U);
  EXPECT_EQ(
    logs.fieldValues({"event=blocking_call_dropped", "reason=drain_refused"}, "count"), std::vector<std::string>{"1"});
}

TEST_F(SerialWorkerTest, AThrowingFailureLogDoesNotEscapeTheDrainOrWedgeTheWorker)
{
  auto now_calls = std::make_shared<std::atomic<int>>(0);
  const BlockingCallRunner::Now now = [now_calls]() -> BlockingCallRunner::Clock::time_point {
    if (now_calls->fetch_add(1) == 1) {
      throw std::runtime_error("clock failed");
    }
    return BlockingCallRunner::Clock::now();
  };
  auto runner = makeManualRunner(BlockingCallRunner::Options{}, now);
  SerialWorker worker(runner, "worker", 4U);
  auto recorder = std::make_shared<Recorder>();

  ASSERT_TRUE(worker.post([]() { throw std::runtime_error("task failed"); }));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(1); }));
  EXPECT_NO_THROW(queue_->runAll());

  EXPECT_EQ(recorder->values(), std::vector<int>{1});
  EXPECT_FALSE(worker.busy());
  EXPECT_EQ(runner->aliveCount(), 0U);
}

TEST_F(SerialWorkerTest, ATaskMayPostAFollowUpTaskToItsOwnWorker)
{
  auto runner =
    std::make_shared<BlockingCallRunner>(BlockingCallRunner::Options{}, [](std::function<void()> job) { job(); });
  SerialWorker worker(runner, "worker", 4U);
  auto recorder = std::make_shared<Recorder>();

  ASSERT_TRUE(worker.post([&worker, recorder]() {
    recorder->add(1);
    worker.post([recorder]() { recorder->add(2); });
    recorder->add(3);
  }));

  EXPECT_EQ(recorder->values(), (std::vector<int>{1, 3, 2}));
}

struct WorkerOwner
{
  int runs = 0;
};

TEST_F(SerialWorkerTest, PostToSkipsAnOwnerThatIsGone)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 4U);
  auto owner = std::make_shared<WorkerOwner>();
  const auto counter = std::make_shared<std::atomic<int>>(0);
  ASSERT_TRUE(worker.postTo(std::weak_ptr<WorkerOwner>(owner), [counter](WorkerOwner &) { counter->fetch_add(1); }));
  std::weak_ptr<WorkerOwner> weak_owner = owner;

  owner.reset();

  EXPECT_TRUE(weak_owner.expired());
  queue_->runAll();
  EXPECT_EQ(counter->load(), 0);
}

TEST_F(SerialWorkerTest, ARunningTaskKeepsItsOwnerAliveUntilItReturns)
{
  auto runner = std::make_shared<BlockingCallRunner>();
  SerialWorker worker(runner, "worker", 4U);
  auto owner = std::make_shared<WorkerOwner>();
  std::weak_ptr<WorkerOwner> weak_owner = owner;
  const Gate hold = makeGate();
  ASSERT_TRUE(worker.postTo(std::weak_ptr<WorkerOwner>(owner), [hold](WorkerOwner &) { hold.pass(); }));
  ASSERT_TRUE(hold.waitEntered());

  owner.reset();

  EXPECT_FALSE(weak_owner.expired());
  hold.open();
  EXPECT_TRUE(runner->waitIdle(Gate::kDefaultWait));
  EXPECT_TRUE(weak_owner.expired());
}

TEST_F(SerialWorkerTest, ARequiredTaskQueuedBehindARefusedDroppableDrainStartGetsTheHeadroom)
{
  BlockingCallRunner::Options options;
  options.max_alive = 1U;
  options.required_headroom = 1U;
  const Gate clock_reached = makeGate();
  auto hold_next_clock_read = std::make_shared<std::atomic<bool>>(false);
  const BlockingCallRunner::Now now = [clock_reached, hold_next_clock_read]() {
    if (hold_next_clock_read->exchange(false)) {
      clock_reached.pass();
    }
    return BlockingCallRunner::Clock::now();
  };
  auto runner = makeManualRunner(options, now);
  ASSERT_TRUE(runner->run("occupier", [](BlockingCallRunner::Lease &) {}));
  SerialWorker worker(runner, "worker", 4U);
  auto recorder = std::make_shared<Recorder>();
  test_support::ScopedLogCapture logs;
  auto droppable_accepted = std::make_shared<std::atomic<bool>>(false);

  hold_next_clock_read->store(true);
  std::thread droppable_post([&worker, recorder, droppable_accepted]() {
    droppable_accepted->store(worker.post([recorder]() { recorder->add(1); }, Priority::Droppable));
  });
  const bool run_started = clock_reached.waitEntered();
  EXPECT_TRUE(run_started);
  if (!run_started) {
    clock_reached.open();
    droppable_post.join();
    return;
  }
  EXPECT_TRUE(worker.post([recorder]() { recorder->add(2); }, Priority::Required));
  clock_reached.open();
  droppable_post.join();
  queue_->runAll();

  EXPECT_TRUE(droppable_accepted->load());
  EXPECT_EQ(recorder->values(), std::vector<int>{2});
  EXPECT_EQ(worker.requiredDroppedCount(), 0U);
  EXPECT_EQ(
    logs.fieldValues({"event=blocking_call_dropped", "label=worker"}, "reason"), std::vector<std::string>{"cap"});
}

TEST_F(SerialWorkerTest, ARequiredDrainNeverRunsADroppableTaskSoAHungOneCannotHoldTheReservedSlot)
{
  BlockingCallRunner::Options options;
  options.max_alive = 1U;
  options.required_headroom = 1U;
  auto runner = std::make_shared<BlockingCallRunner>(options);
  const Gate occupier_hold = makeGate();
  ASSERT_TRUE(runner->run("occupier", [occupier_hold](BlockingCallRunner::Lease &) { occupier_hold.pass(); }));
  SerialWorker worker(runner, "worker", 4U);
  const Gate required_hold = makeGate();
  const Gate droppable_hold = makeGate();
  ASSERT_TRUE(worker.post([required_hold]() { required_hold.pass(); }, Priority::Required));
  ASSERT_TRUE(required_hold.waitEntered());
  ASSERT_TRUE(worker.post([droppable_hold]() { droppable_hold.pass(); }, Priority::Droppable));

  required_hold.open();
  const bool drain_ended = test_support::waitUntil([&worker]() { return !worker.busy(); }, Gate::kDefaultWait);

  EXPECT_TRUE(drain_ended);
  EXPECT_TRUE(test_support::waitUntil([&runner]() { return runner->aliveCount() == 1U; }, Gate::kDefaultWait));
  EXPECT_EQ(droppable_hold.enteredCount(), 0U);
  EXPECT_EQ(worker.droppedCount(), 1U);
  EXPECT_EQ(worker.requiredDroppedCount(), 0U);
  const Gate other_lane_ran = makeGate();
  other_lane_ran.open();
  SerialWorker other_lane(runner, "other_lane", 4U);
  EXPECT_TRUE(other_lane.post([other_lane_ran]() { other_lane_ran.pass(); }, Priority::Required));
  EXPECT_TRUE(other_lane_ran.waitEntered());
  occupier_hold.open();
}

TEST_F(SerialWorkerTest, ARequiredDrainHandsTheQueueToADroppableDrainAndKeepsTheOrder)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 8U);
  auto recorder = std::make_shared<Recorder>();

  ASSERT_TRUE(worker.post([recorder]() { recorder->add(1); }, Priority::Required));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(2); }, Priority::Droppable));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(3); }, Priority::Required));

  EXPECT_TRUE(queue_->runNext());
  EXPECT_EQ(recorder->values(), std::vector<int>{1});
  EXPECT_EQ(queue_->pendingCount(), 1U);
  EXPECT_TRUE(worker.busy());
  queue_->runAll();

  EXPECT_EQ(recorder->values(), (std::vector<int>{1, 2, 3}));
  EXPECT_FALSE(worker.busy());
  EXPECT_EQ(worker.droppedCount(), 0U);
}

TEST_F(SerialWorkerTest, EachDropReasonIsLoggedInItsOwnWindow)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 1U);
  test_support::ScopedLogCapture logs;

  ASSERT_TRUE(worker.post([]() {}, Priority::Required));
  ASSERT_TRUE(worker.post([]() {}, Priority::Required));
  ASSERT_TRUE(worker.post([]() {}, Priority::Required));
  worker.close();

  EXPECT_EQ(
    logs.fieldValues({"event=blocking_call_dropped", "label=worker"}, "reason"),
    (std::vector<std::string>{"queue_overflow", "closed"}));
}

}  // namespace
}  // namespace livekit_ros2_bridge::utils
