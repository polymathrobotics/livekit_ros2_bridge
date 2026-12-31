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

#include <array>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <utility>

#include "gtest/gtest.h"
#include "utils/try_start_task.hpp"

namespace livekit_ros2_bridge
{
namespace
{

struct ConstCaptureTask
{
  const std::shared_ptr<int> payload;
  bool should_throw = false;

  void operator()() const
  {
    EXPECT_EQ(*payload, 42);
    if (should_throw) {
      throw std::runtime_error("task failed");
    }
  }
};

TEST(TryStartTaskTest, ReleasesCapturedPayloadBeforeSlotReuse)
{
  std::array<std::future<void>, 1> tasks;

  auto movable_payload = std::make_shared<int>(42);
  const std::weak_ptr<int> movable_retained = movable_payload;
  ASSERT_TRUE(tryStartTask(tasks, [payload = std::move(movable_payload)]() { EXPECT_EQ(*payload, 42); }));
  ASSERT_EQ(tasks.front().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(movable_retained.expired());

  // A const member cannot be moved from, so expiration proves the functor itself was destroyed
  // before the future became ready.
  auto const_payload = std::make_shared<int>(42);
  const std::weak_ptr<int> const_retained = const_payload;
  ASSERT_TRUE(tryStartTask(tasks, ConstCaptureTask{std::move(const_payload), false}));
  ASSERT_EQ(tasks.front().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(const_retained.expired());
}

TEST(TryStartTaskTest, ScansMultipleSlotsRejectsWhenFullAndReusesCompletedSlot)
{
  std::promise<void> started_0;
  auto started_0_future = started_0.get_future();
  std::promise<void> release_0;
  auto release_0_future = release_0.get_future();

  std::promise<void> started_1;
  auto started_1_future = started_1.get_future();
  std::promise<void> release_1;
  auto release_1_future = release_1.get_future();

  std::array<std::future<void>, 2> tasks;
  ASSERT_TRUE(tryStartTask(tasks, [started = std::move(started_0), release = std::move(release_0_future)]() mutable {
    started.set_value();
    EXPECT_EQ(release.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  }));
  ASSERT_EQ(started_0_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  ASSERT_TRUE(tryStartTask(tasks, [started = std::move(started_1), release = std::move(release_1_future)]() mutable {
    started.set_value();
    EXPECT_EQ(release.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  }));
  ASSERT_EQ(started_1_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  EXPECT_FALSE(tryStartTask(tasks, []() { ADD_FAILURE() << "Excess work was queued"; }));

  // Complete slot 1 while slot 0 remains blocked, then verify slot 1 is reused.
  release_1.set_value();
  ASSERT_EQ(tasks[1].wait_for(std::chrono::seconds(2)), std::future_status::ready);

  std::promise<void> reused;
  auto reused_future = reused.get_future();
  ASSERT_TRUE(tryStartTask(tasks, [reused = std::move(reused)]() mutable { reused.set_value(); }));
  ASSERT_EQ(reused_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  // Slot 0 is still occupied; wait until slot 1 finishes if needed, then verify it can be reused again.
  ASSERT_EQ(tasks[1].wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_EQ(tasks[0].wait_for(std::chrono::seconds(0)), std::future_status::timeout);

  release_0.set_value();
  tasks = {};
}

TEST(TryStartTaskTest, ClearsReadySlotEvenIfReplacementThrows)
{
  struct ThrowingTask
  {
    ThrowingTask() = default;
    ThrowingTask(const ThrowingTask &) = delete;

    ThrowingTask(ThrowingTask &&)
    {
      throw std::runtime_error("task move failed");
    }

    void operator()() const
    {}
  };

  std::array<std::future<void>, 1> tasks;
  ASSERT_TRUE(tryStartTask(tasks, []() {}));
  ASSERT_EQ(tasks.front().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_THROW((void)tryStartTask(tasks, ThrowingTask{}), std::runtime_error);
  EXPECT_FALSE(tasks.front().valid());

  std::promise<void> ran;
  auto ran_future = ran.get_future();
  ASSERT_TRUE(tryStartTask(tasks, [ran = std::move(ran)]() mutable { ran.set_value(); }));
  tasks = {};
  EXPECT_EQ(ran_future.wait_for(std::chrono::seconds(0)), std::future_status::ready);
}

TEST(TryStartTaskTest, ThrowingTaskReleasesCapturesAndAllowsSlotReuse)
{
  std::array<std::future<void>, 1> tasks;
  auto payload = std::make_shared<int>(42);
  const std::weak_ptr<int> retained = payload;

  ASSERT_TRUE(tryStartTask(tasks, ConstCaptureTask{std::move(payload), true}));
  ASSERT_EQ(tasks.front().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(retained.expired());

  std::promise<void> ran;
  auto ran_future = ran.get_future();
  ASSERT_TRUE(tryStartTask(tasks, [ran = std::move(ran)]() mutable { ran.set_value(); }));
  tasks = {};
  EXPECT_EQ(ran_future.wait_for(std::chrono::seconds(0)), std::future_status::ready);
}

}  // namespace
}  // namespace livekit_ros2_bridge
