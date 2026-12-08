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

TEST(EventThrottleTest, ReportsFoldedCountExactlyAtIntervalBoundary)
{
  EventThrottle throttle(kThrottleInterval);
  const auto start = EventThrottle::TimePoint{};

  ASSERT_EQ(throttle.record(start), 1U);
  ASSERT_EQ(throttle.record(start + std::chrono::milliseconds(1)), 0U);
  ASSERT_EQ(throttle.record(start + kThrottleInterval - std::chrono::nanoseconds(1)), 0U);

  EXPECT_EQ(throttle.record(start + kThrottleInterval), 3U);
}

TEST(EventThrottleTest, ReportsFoldedCountForCallsLongAfterTheBoundary)
{
  EventThrottle throttle(kThrottleInterval);
  const auto start = EventThrottle::TimePoint{};

  ASSERT_EQ(throttle.record(start), 1U);
  ASSERT_EQ(throttle.record(start), 0U);

  EXPECT_EQ(throttle.record(start + std::chrono::hours(1)), 2U);
}

TEST(EventThrottleTest, NextIntervalIsMeasuredFromTheEmission)
{
  EventThrottle throttle(kThrottleInterval);
  const auto start = EventThrottle::TimePoint{};
  const auto second_emission = start + kThrottleInterval + std::chrono::milliseconds(5);

  ASSERT_EQ(throttle.record(start), 1U);
  ASSERT_EQ(throttle.record(second_emission), 1U);
  ASSERT_EQ(throttle.record(second_emission + kThrottleInterval - std::chrono::nanoseconds(1)), 0U);

  EXPECT_EQ(throttle.record(second_emission + kThrottleInterval), 2U);
}

TEST(EventThrottleTest, FirstEventFiresBeforeTheClockEpochAndTheIntervalStillApplies)
{
  EventThrottle throttle(kThrottleInterval);
  const auto start = EventThrottle::TimePoint{} - kThrottleInterval;

  ASSERT_EQ(throttle.record(start), 1U);

  EXPECT_EQ(throttle.record(start + std::chrono::milliseconds(1)), 0U);
}

TEST(EventThrottleTest, FirstEventFiresAtTheEarliestRepresentableTime)
{
  EventThrottle throttle(kThrottleInterval);

  EXPECT_EQ(throttle.record(EventThrottle::TimePoint::min()), 1U);
}

TEST(EventThrottleTest, ResetMakesNextEventFireImmediately)
{
  EventThrottle throttle(std::chrono::hours(1));
  ASSERT_EQ(throttle.record(), 1U);
  ASSERT_EQ(throttle.record(), 0U);

  throttle.reset();

  EXPECT_EQ(throttle.record(), 1U);
}

namespace
{

// Runs the work on several threads that all begin together, and joins them before returning.
template <typename Work>
void runOnThreads(std::size_t thread_count, Work work)
{
  std::atomic<bool> start{false};
  std::vector<std::thread> threads;
  for (std::size_t spawned_count = 0; spawned_count < thread_count; ++spawned_count) {
    threads.emplace_back([&]() {
      while (!start.load()) {
        std::this_thread::yield();
      }
      work();
    });
  }
  start.store(true);
  for (auto & thread : threads) {
    thread.join();
  }
}

}  // namespace

// Sites such as SDK callbacks and executor-queue submitters share one throttle across threads.
TEST(EventThrottleTest, ConcurrentCallersEmitOnlyOncePerInterval)
{
  constexpr std::size_t kRounds = 200U;
  constexpr std::size_t kThreadCount = 8U;
  constexpr std::size_t kCallsPerThread = 50U;

  for (std::size_t round = 0; round < kRounds; ++round) {
    EventThrottle throttle(std::chrono::hours(1));
    std::atomic<std::size_t> emission_count{0U};

    runOnThreads(kThreadCount, [&]() {
      for (std::size_t call = 0; call < kCallsPerThread; ++call) {
        if (throttle.record() > 0U) {
          ++emission_count;
        }
      }
    });

    ASSERT_EQ(emission_count.load(), 1U) << "round " << round;
  }
}

TEST(EventThrottleTest, ConcurrentCallersLoseNoCounts)
{
  constexpr std::size_t kThreadCount = 8U;
  constexpr std::size_t kCallsPerThread = 2000U;

  EventThrottle throttle(std::chrono::microseconds(50));
  std::atomic<std::size_t> reported_total{0U};

  runOnThreads(kThreadCount, [&]() {
    for (std::size_t call = 0; call < kCallsPerThread; ++call) {
      reported_total += throttle.record();
    }
  });

  // Folded counts are only reported by a later call, so drain with one call far in the future.
  // The drain call is itself one more occurrence.
  reported_total += throttle.record(std::chrono::steady_clock::now() + std::chrono::hours(1));

  EXPECT_EQ(reported_total.load(), kThreadCount * kCallsPerThread + 1U);
}

}  // namespace livekit_ros2_bridge
