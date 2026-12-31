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
#include <future>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "core/publisher_transport_monitor.hpp"
#include "gtest/gtest.h"
#include "rclcpp/logger.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"

namespace livekit_ros2_bridge
{

namespace
{

livekit::SessionStats makeTransportStats(
  std::optional<livekit::IceTransportState> ice_state, std::optional<livekit::DtlsTransportState> dtls_state)
{
  livekit::SessionStats stats;
  livekit::RtcTransportStats transport_stats;
  transport_stats.transport.ice_state = ice_state;
  transport_stats.transport.dtls_state = dtls_state;
  stats.publisher_stats.push_back(livekit::RtcStats{transport_stats});
  return stats;
}

std::future<livekit::SessionStats> readyFuture(livekit::SessionStats stats)
{
  std::promise<livekit::SessionStats> promise;
  promise.set_value(std::move(stats));
  return promise.get_future();
}

std::future<livekit::SessionStats> failedFuture(const char * message)
{
  std::promise<livekit::SessionStats> promise;
  promise.set_exception(std::make_exception_ptr(std::runtime_error(message)));
  return promise.get_future();
}

PublisherTransportMonitor::Config fastConfig(
  std::chrono::milliseconds poll_interval = std::chrono::milliseconds(15),
  std::chrono::milliseconds probe_timeout = std::chrono::milliseconds(60),
  std::chrono::milliseconds failure_threshold = std::chrono::milliseconds(40),
  std::chrono::milliseconds wait_slice = std::chrono::milliseconds(10))
{
  PublisherTransportMonitor::Config config;
  config.poll_interval = poll_interval;
  config.probe_timeout = probe_timeout;
  config.failure_threshold = failure_threshold;
  config.wait_slice = wait_slice;
  return config;
}

}  // namespace

TEST(PublisherTransportMonitorTest, ClassifiesAllIceAndDtlsStates)
{
  EXPECT_EQ(classifyPublisherTransport(livekit::SessionStats{}), PublisherTransportHealth::Ok);
  EXPECT_EQ(classifyPublisherTransport(makeTransportStats(std::nullopt, std::nullopt)), PublisherTransportHealth::Ok);

  const livekit::IceTransportState ok_ice_states[] = {
    livekit::IceTransportState::New,
    livekit::IceTransportState::Checking,
    livekit::IceTransportState::Connected,
    livekit::IceTransportState::Completed,
    livekit::IceTransportState::Disconnected,
    livekit::IceTransportState::Closed,
    livekit::IceTransportState::Unknown,
  };
  for (const auto state : ok_ice_states) {
    EXPECT_EQ(
      classifyPublisherTransport(makeTransportStats(state, livekit::DtlsTransportState::Connected)),
      PublisherTransportHealth::Ok);
  }

  const livekit::DtlsTransportState ok_dtls_states[] = {
    livekit::DtlsTransportState::New,
    livekit::DtlsTransportState::Connecting,
    livekit::DtlsTransportState::Connected,
    livekit::DtlsTransportState::Closed,
    livekit::DtlsTransportState::Unknown,
  };
  for (const auto state : ok_dtls_states) {
    EXPECT_EQ(
      classifyPublisherTransport(makeTransportStats(livekit::IceTransportState::Connected, state)),
      PublisherTransportHealth::Ok);
  }

  EXPECT_EQ(
    classifyPublisherTransport(
      makeTransportStats(livekit::IceTransportState::Failed, livekit::DtlsTransportState::Connected)),
    PublisherTransportHealth::IceFailed);
  EXPECT_EQ(
    classifyPublisherTransport(
      makeTransportStats(livekit::IceTransportState::Connected, livekit::DtlsTransportState::Failed)),
    PublisherTransportHealth::DtlsFailed);
  EXPECT_EQ(
    classifyPublisherTransport(
      makeTransportStats(livekit::IceTransportState::Failed, livekit::DtlsTransportState::Failed)),
    PublisherTransportHealth::IceFailed);

  // Subscriber-only transport failure must not trigger publisher failure classification.
  livekit::SessionStats subscriber_only;
  livekit::RtcTransportStats transport_stats;
  transport_stats.transport.ice_state = livekit::IceTransportState::Failed;
  subscriber_only.subscriber_stats.push_back(livekit::RtcStats{transport_stats});
  EXPECT_EQ(classifyPublisherTransport(subscriber_only), PublisherTransportHealth::Ok);
}

TEST(PublisherTransportMonitorTest, MarksFailedAfterSustainedThresholdAndRecovers)
{
  std::atomic<bool> fail_probe{true};
  test_support::ScopedLogCapture logs;
  PublisherTransportMonitor monitor(
    [&fail_probe]() -> std::optional<std::future<livekit::SessionStats>> {
      if (fail_probe.load()) {
        return readyFuture(
          makeTransportStats(livekit::IceTransportState::Failed, livekit::DtlsTransportState::Connected));
      }
      return readyFuture(
        makeTransportStats(livekit::IceTransportState::Connected, livekit::DtlsTransportState::Connected));
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig());

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  monitor.start();

  ASSERT_TRUE(test_support::waitUntil([&monitor]() { return monitor.snapshot().failed; }, std::chrono::seconds(2)));
  EXPECT_EQ(monitor.snapshot().state, PublisherTransportHealth::IceFailed);
  EXPECT_GT(monitor.snapshot().failed_seconds, 0.0);
  EXPECT_EQ(logs.countLines({"event=publisher_transport_unhealthy", "state=ice_failed"}), 1U);

  fail_probe.store(false);
  ASSERT_TRUE(test_support::waitUntil(
    [&monitor]() {
      const auto snap = monitor.snapshot();
      return !snap.failed && snap.state == PublisherTransportHealth::Ok;
    },
    std::chrono::seconds(2)));
  EXPECT_EQ(logs.countLines({"event=publisher_transport_recovered"}), 1U);
  monitor.stop();
}

TEST(PublisherTransportMonitorTest, TreatsExceptionsAndTimeoutsAsStatsUnavailable)
{
  std::atomic<bool> throw_sync{true};
  PublisherTransportMonitor exception_monitor(
    [&throw_sync]() -> std::optional<std::future<livekit::SessionStats>> {
      if (throw_sync.load()) {
        throw std::runtime_error("sync probe failure");
      }
      return failedFuture("async probe failure");
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig());

  exception_monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  exception_monitor.start();
  ASSERT_TRUE(test_support::waitUntil(
    [&exception_monitor]() { return exception_monitor.snapshot().failed; }, std::chrono::seconds(2)));
  EXPECT_EQ(exception_monitor.snapshot().state, PublisherTransportHealth::StatsUnavailable);

  throw_sync.store(false);
  EXPECT_TRUE(test_support::waitUntil(
    [&exception_monitor]() {
      const auto snap = exception_monitor.snapshot();
      return snap.failed && snap.state == PublisherTransportHealth::StatsUnavailable;
    },
    std::chrono::seconds(2)));
  exception_monitor.stop();

  PublisherTransportMonitor timeout_monitor(
    []() -> std::optional<std::future<livekit::SessionStats>> {
      std::promise<livekit::SessionStats> pending;
      return pending.get_future();
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig(
      std::chrono::milliseconds(15),
      std::chrono::milliseconds(25),
      std::chrono::milliseconds(20),
      std::chrono::milliseconds(5)));

  timeout_monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  timeout_monitor.start();
  ASSERT_TRUE(test_support::waitUntil(
    [&timeout_monitor]() { return timeout_monitor.snapshot().failed; }, std::chrono::seconds(2)));
  EXPECT_EQ(timeout_monitor.snapshot().state, PublisherTransportHealth::StatsUnavailable);
  timeout_monitor.stop();
}

TEST(PublisherTransportMonitorTest, ClearsFailureWhenConnectionLeavesConnected)
{
  PublisherTransportMonitor monitor(
    []() -> std::optional<std::future<livekit::SessionStats>> {
      return readyFuture(
        makeTransportStats(livekit::IceTransportState::Connected, livekit::DtlsTransportState::Failed));
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig());

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  monitor.start();
  ASSERT_TRUE(test_support::waitUntil([&monitor]() { return monitor.snapshot().failed; }, std::chrono::seconds(2)));
  EXPECT_EQ(monitor.snapshot().state, PublisherTransportHealth::DtlsFailed);

  monitor.onConnectionStateChanged(livekit::ConnectionState::Reconnecting);
  auto snap = monitor.snapshot();
  EXPECT_FALSE(snap.failed);
  EXPECT_EQ(snap.state, PublisherTransportHealth::Ok);
  EXPECT_EQ(snap.failed_seconds, 0.0);

  monitor.onConnectionStateChanged(livekit::ConnectionState::Disconnected);
  snap = monitor.snapshot();
  EXPECT_FALSE(snap.failed);
  EXPECT_EQ(snap.state, PublisherTransportHealth::Ok);
  monitor.stop();
}

TEST(PublisherTransportMonitorTest, StopsPromptlyWhileProbeIsHung)
{
  std::atomic<bool> probe_started{false};

  PublisherTransportMonitor monitor(
    [&probe_started]() -> std::optional<std::future<livekit::SessionStats>> {
      probe_started.store(true);
      std::promise<livekit::SessionStats> pending;
      return pending.get_future();
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig(
      std::chrono::milliseconds(10),
      std::chrono::seconds(30),
      std::chrono::seconds(30),
      std::chrono::milliseconds(20)));

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  monitor.start();
  ASSERT_TRUE(test_support::waitUntil([&probe_started]() { return probe_started.load(); }, std::chrono::seconds(2)));

  const auto start = std::chrono::steady_clock::now();
  monitor.stop();
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_LT(elapsed, std::chrono::milliseconds(500));
}

}  // namespace livekit_ros2_bridge
