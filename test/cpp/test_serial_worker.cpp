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
#include <memory>
#include <mutex>
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"
#include "support/detached_task.hpp"
#include "support/manual_spawn_queue.hpp"
#include "support/ros_test_support.hpp"
#include "support/zombie_test_support.hpp"
#include "utils/blocking_call_runner.hpp"
#include "utils/serial_worker.hpp"

namespace livekit_ros2_bridge::utils
{
namespace
{

using std::chrono::milliseconds;
using test_support::Gate;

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

TEST_F(SerialWorkerTest, KeepsOrderAndASingleConsumerAcrossSuccessiveSpawns)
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

  const bool returned = test_support::finishesWithin(milliseconds(2000), [worker, recorder]() {
    for (int value = 1; value <= 10; ++value) {
      worker->post([recorder, value]() { recorder->add(value); });
    }
  });

  EXPECT_TRUE(returned);
  EXPECT_EQ(worker->droppedCount(), 9U);
  hold.open();
  EXPECT_TRUE(runner->waitIdle(milliseconds(2000)));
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
  ASSERT_TRUE(worker->post([recorder]() { recorder->add(1); }));

  const bool returned = test_support::finishesWithin(milliseconds(2000), [worker]() { worker->close(); });

  EXPECT_TRUE(returned);
  EXPECT_EQ(worker->queuedCount(), 0U);
  EXPECT_EQ(worker->droppedCount(), 1U);
  EXPECT_FALSE(worker->post([recorder]() { recorder->add(2); }));
  hold.open();
  EXPECT_TRUE(runner->waitIdle(milliseconds(2000)));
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
}

TEST_F(SerialWorkerTest, AThrowingTaskDoesNotEndTheDrain)
{
  auto runner = makeManualRunner();
  SerialWorker worker(runner, "worker", 4U);
  auto recorder = std::make_shared<Recorder>();

  ASSERT_TRUE(worker.post([]() { throw std::runtime_error("task failed"); }));
  ASSERT_TRUE(worker.post([recorder]() { recorder->add(1); }));
  queue_->runAll();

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

TEST_F(SerialWorkerTest, QueuedTasksDoNotKeepTheirOwnerAlive)
{
  auto runner = makeManualRunner();
  auto owner = std::make_shared<WorkerOwner>();
  auto worker = std::make_shared<SerialWorker>(runner, "worker", 4U);
  ASSERT_TRUE(worker->postTo(std::weak_ptr<WorkerOwner>(owner), [](WorkerOwner & target) { ++target.runs; }));
  std::weak_ptr<WorkerOwner> weak_owner = owner;

  owner.reset();

  EXPECT_TRUE(weak_owner.expired());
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
  EXPECT_TRUE(runner->waitIdle(milliseconds(2000)));
  EXPECT_TRUE(weak_owner.expired());
}

}  // namespace
}  // namespace livekit_ros2_bridge::utils
