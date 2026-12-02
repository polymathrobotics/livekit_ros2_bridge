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
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "utils/event_throttle.hpp"

namespace livekit_ros2_bridge
{

constexpr auto kThrottleInterval = std::chrono::milliseconds(20);

TEST(EventThrottleTest, FirstEventFiresImmediately)
{
  EventThrottle throttle(kThrottleInterval);

  EXPECT_EQ(throttle.record(), 1U);
}

TEST(EventThrottleTest, SuppressesEventsBeforeIntervalBoundary)
{
  EventThrottle throttle(std::chrono::hours(1));

  ASSERT_EQ(throttle.record(), 1U);
  EXPECT_EQ(throttle.record(), 0U);
}

TEST(EventThrottleTest, ZeroIntervalFiresOnEveryCall)
{
  EventThrottle throttle(std::chrono::milliseconds(0));

  EXPECT_EQ(throttle.record(), 1U);
  EXPECT_EQ(throttle.record(), 1U);
}

TEST(EventThrottleTest, ReportsFoldedCountOnceIntervalElapses)
{
  EventThrottle throttle(kThrottleInterval);

  ASSERT_EQ(throttle.record(), 1U);
  ASSERT_EQ(throttle.record(), 0U);
  ASSERT_EQ(throttle.record(), 0U);

  std::this_thread::sleep_for(kThrottleInterval * 2);

  EXPECT_EQ(throttle.record(), 3U);
}

TEST(EventThrottleTest, ResetMakesNextEventFireImmediately)
{
  EventThrottle throttle(std::chrono::hours(1));
  ASSERT_EQ(throttle.record(), 1U);
  ASSERT_EQ(throttle.record(), 0U);

  throttle.reset();

  EXPECT_EQ(throttle.record(), 1U);
}

// Sites such as SDK callbacks and executor-queue submitters share one throttle across threads.
TEST(EventThrottleTest, ConcurrentCallersEmitOnlyOncePerInterval)
{
  constexpr std::size_t kRounds = 200U;
  constexpr std::size_t kThreadCount = 8U;
  constexpr std::size_t kCallsPerThread = 50U;

  for (std::size_t round = 0; round < kRounds; ++round) {
    EventThrottle throttle(std::chrono::hours(1));
    std::atomic<std::size_t> emission_count{0U};
    std::atomic<bool> start{false};

    std::vector<std::thread> threads;
    for (std::size_t thread_index = 0; thread_index < kThreadCount; ++thread_index) {
      threads.emplace_back([&]() {
        while (!start.load()) {
          std::this_thread::yield();
        }
        for (std::size_t call = 0; call < kCallsPerThread; ++call) {
          if (throttle.record() > 0U) {
            ++emission_count;
          }
        }
      });
    }
    start.store(true);
    for (auto & thread : threads) {
      thread.join();
    }

    ASSERT_EQ(emission_count.load(), 1U) << "round " << round;
  }
}

TEST(EventThrottleTest, ConcurrentCallersLoseNoCounts)
{
  constexpr std::size_t kThreadCount = 8U;
  constexpr std::size_t kCallsPerThread = 2000U;

  EventThrottle throttle(std::chrono::milliseconds(0));
  std::atomic<std::size_t> reported_total{0U};

  std::vector<std::thread> threads;
  for (std::size_t thread_index = 0; thread_index < kThreadCount; ++thread_index) {
    threads.emplace_back([&]() {
      for (std::size_t call = 0; call < kCallsPerThread; ++call) {
        reported_total += throttle.record();
      }
    });
  }
  for (auto & thread : threads) {
    thread.join();
  }

  EXPECT_EQ(reported_total.load(), kThreadCount * kCallsPerThread);
}

}  // namespace livekit_ros2_bridge
