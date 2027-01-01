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
#include <cstdarg>
#include <cstdio>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "core/publisher_transport_monitor.hpp"
#include "gtest/gtest.h"
#include "rclcpp/logger.hpp"
#include "rcutils/logging.h"
#include "support/detached_task.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "utils/scope_exit.hpp"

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
  std::chrono::milliseconds failure_threshold = std::chrono::milliseconds(40))
{
  PublisherTransportMonitor::Config config;
  config.poll_interval = poll_interval;
  config.probe_timeout = probe_timeout;
  config.failure_threshold = failure_threshold;
  return config;
}

struct ReconnectOnLogHook
{
  static inline std::atomic<PublisherTransportMonitor *> monitor{nullptr};
  static inline std::atomic<bool> armed{false};
  static inline rcutils_logging_output_handler_t previous{nullptr};

  static void handle(
    const rcutils_log_location_t * location,
    int severity,
    const char * name,
    rcutils_time_point_value_t timestamp,
    const char * format,
    va_list * args)
  {
    va_list copy;
    va_copy(copy, *args);
    char buffer[1024];
    std::vsnprintf(buffer, sizeof(buffer), format, copy);
    va_end(copy);

    if (
      armed.load(std::memory_order_acquire) &&
      std::string_view(buffer).find("event=publisher_transport_unhealthy") != std::string_view::npos &&
      armed.exchange(false, std::memory_order_acq_rel))
    {
      if (auto * target = monitor.load(std::memory_order_acquire)) {
        target->onConnectionStateChanged(livekit::ConnectionState::Reconnecting);
        target->onConnectionStateChanged(livekit::ConnectionState::Connected);
      }
    }
    if (previous != nullptr) {
      previous(location, severity, name, timestamp, format, args);
    }
  }
};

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
  const auto config =
    fastConfig(std::chrono::milliseconds(10), std::chrono::milliseconds(60), std::chrono::milliseconds(80));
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
    config);

  const auto start = std::chrono::steady_clock::now();
  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);

  ASSERT_TRUE(test_support::waitUntil(
    [&monitor, &logs]() {
      return monitor.snapshot().failed &&
             logs.countLines({"event=publisher_transport_unhealthy", "state=ice_failed"}) == 1U;
    },
    std::chrono::seconds(2)));
  EXPECT_GE(std::chrono::steady_clock::now() - start, config.failure_threshold);
  EXPECT_EQ(monitor.snapshot().state, PublisherTransportHealth::IceFailed);

  fail_probe.store(false);
  ASSERT_TRUE(test_support::waitUntil(
    [&monitor]() {
      const auto snap = monitor.snapshot();
      return !snap.failed && snap.state == PublisherTransportHealth::Ok;
    },
    std::chrono::seconds(2)));
  monitor.stop();
  EXPECT_EQ(logs.countLines({"event=publisher_transport_recovered"}), 1U);
}

TEST(PublisherTransportMonitorTest, TreatsProbeExceptionsAsStatsUnavailable)
{
  {
    test_support::ScopedLogCapture logs;
    std::atomic<int> sync_calls{0};
    PublisherTransportMonitor sync_monitor(
      [&sync_calls]() -> std::optional<std::future<livekit::SessionStats>> {
        ++sync_calls;
        throw std::runtime_error("sync probe failure");
      },
      rclcpp::get_logger("test_publisher_transport_monitor"),
      fastConfig());

    sync_monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
    ASSERT_TRUE(
      test_support::waitUntil([&sync_monitor]() { return sync_monitor.snapshot().failed; }, std::chrono::seconds(2)));
    sync_monitor.stop();
    EXPECT_EQ(sync_monitor.snapshot().state, PublisherTransportHealth::StatsUnavailable);
    EXPECT_GT(sync_calls.load(), 0);
    EXPECT_EQ(
      logs.countLines({"event=publisher_transport_unhealthy", "state=stats_unavailable", "sync probe failure"}), 1U);
  }

  {
    test_support::ScopedLogCapture logs;
    std::atomic<int> async_calls{0};
    PublisherTransportMonitor async_monitor(
      [&async_calls]() -> std::optional<std::future<livekit::SessionStats>> {
        ++async_calls;
        return failedFuture("async probe failure");
      },
      rclcpp::get_logger("test_publisher_transport_monitor"),
      fastConfig());

    async_monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
    ASSERT_TRUE(
      test_support::waitUntil([&async_monitor]() { return async_monitor.snapshot().failed; }, std::chrono::seconds(2)));
    async_monitor.stop();
    EXPECT_EQ(async_monitor.snapshot().state, PublisherTransportHealth::StatsUnavailable);
    EXPECT_GT(async_calls.load(), 0);
    EXPECT_EQ(
      logs.countLines({"event=publisher_transport_unhealthy", "state=stats_unavailable", "async probe failure"}), 1U);
  }
}

TEST(PublisherTransportMonitorTest, RetainsTimedOutProbeFutureAndMarksStatsUnavailable)
{
  test_support::ScopedLogCapture logs;
  // Keep pending promises alive past the monitor so their futures stay genuinely unresolved.
  std::mutex promises_mutex;
  std::vector<std::promise<livekit::SessionStats>> pending_promises;
  std::atomic<int> timeout_calls{0};
  constexpr auto kProbeTimeout = std::chrono::milliseconds(25);

  PublisherTransportMonitor timeout_monitor(
    [&promises_mutex, &pending_promises, &timeout_calls]() -> std::optional<std::future<livekit::SessionStats>> {
      ++timeout_calls;
      std::lock_guard<std::mutex> lock(promises_mutex);
      pending_promises.emplace_back();
      return pending_promises.back().get_future();
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig(std::chrono::milliseconds(10), kProbeTimeout, std::chrono::milliseconds(40)));

  const auto start = std::chrono::steady_clock::now();
  timeout_monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  ASSERT_TRUE(test_support::waitUntil(
    [&timeout_monitor]() { return timeout_monitor.snapshot().failed; }, std::chrono::seconds(2)));
  const auto elapsed = std::chrono::steady_clock::now() - start;
  timeout_monitor.stop();
  EXPECT_GE(elapsed, kProbeTimeout);
  EXPECT_EQ(timeout_monitor.snapshot().state, PublisherTransportHealth::StatsUnavailable);
  // An unresolved future must be retained across poll cycles rather than issuing overlapping probes.
  EXPECT_EQ(timeout_calls.load(), 1);
  EXPECT_EQ(
    logs.countLines({"event=publisher_transport_unhealthy", "state=stats_unavailable", "detail=probe_timeout"}), 1U);
}

TEST(PublisherTransportMonitorTest, HandlesInvalidFutureAsStatsUnavailable)
{
  test_support::ScopedLogCapture logs;
  PublisherTransportMonitor monitor(
    []() -> std::optional<std::future<livekit::SessionStats>> { return std::future<livekit::SessionStats>{}; },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig());

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  ASSERT_TRUE(test_support::waitUntil([&monitor]() { return monitor.snapshot().failed; }, std::chrono::seconds(2)));
  monitor.stop();
  EXPECT_EQ(monitor.snapshot().state, PublisherTransportHealth::StatsUnavailable);
  EXPECT_EQ(
    logs.countLines({"event=publisher_transport_unhealthy", "state=stats_unavailable", "detail=invalid_future"}), 1U);
}

TEST(PublisherTransportMonitorTest, DiscardsStaleGenerationProbeResult)
{
  test_support::ScopedLogCapture logs;
  std::mutex promises_mutex;
  std::vector<std::promise<livekit::SessionStats>> pending_promises;
  std::atomic<bool> first_probe_started{false};
  std::atomic<int> probe_calls{0};
  std::atomic<int> ok_probes{0};

  PublisherTransportMonitor monitor(
    [&]() -> std::optional<std::future<livekit::SessionStats>> {
      const int call = ++probe_calls;
      if (call == 1) {
        std::lock_guard<std::mutex> lock(promises_mutex);
        pending_promises.emplace_back();
        first_probe_started.store(true);
        return pending_promises.back().get_future();
      }
      ++ok_probes;
      return readyFuture(
        makeTransportStats(livekit::IceTransportState::Connected, livekit::DtlsTransportState::Connected));
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig(std::chrono::milliseconds(10), std::chrono::seconds(5), std::chrono::milliseconds(0)));

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  ASSERT_TRUE(
    test_support::waitUntil([&first_probe_started]() { return first_probe_started.load(); }, std::chrono::seconds(2)));

  // Advance connection generation across Reconnecting -> Connected before the first probe resolves.
  monitor.onConnectionStateChanged(livekit::ConnectionState::Reconnecting);
  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  {
    std::lock_guard<std::mutex> lock(promises_mutex);
    ASSERT_EQ(pending_promises.size(), 1U);
    pending_promises.front().set_value(
      makeTransportStats(livekit::IceTransportState::Failed, livekit::DtlsTransportState::Connected));
  }

  ASSERT_TRUE(test_support::waitUntil([&ok_probes]() { return ok_probes.load() >= 2; }, std::chrono::seconds(2)));
  monitor.stop();
  const auto snap = monitor.snapshot();
  EXPECT_FALSE(snap.failed);
  EXPECT_EQ(snap.state, PublisherTransportHealth::Ok);
  EXPECT_EQ(logs.countLines({"event=publisher_transport_unhealthy"}), 0U);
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
  ASSERT_TRUE(test_support::waitUntil([&monitor]() { return monitor.snapshot().failed; }, std::chrono::seconds(2)));
  EXPECT_EQ(monitor.snapshot().state, PublisherTransportHealth::DtlsFailed);

  monitor.onConnectionStateChanged(livekit::ConnectionState::Reconnecting);
  auto snap = monitor.snapshot();
  EXPECT_FALSE(snap.failed);
  EXPECT_EQ(snap.state, PublisherTransportHealth::Ok);

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  ASSERT_TRUE(test_support::waitUntil([&monitor]() { return monitor.snapshot().failed; }, std::chrono::seconds(2)));
  EXPECT_EQ(monitor.snapshot().state, PublisherTransportHealth::DtlsFailed);

  monitor.onConnectionStateChanged(livekit::ConnectionState::Disconnected);
  snap = monitor.snapshot();
  EXPECT_FALSE(snap.failed);
  EXPECT_EQ(snap.state, PublisherTransportHealth::Ok);
  monitor.stop();
}

TEST(PublisherTransportMonitorTest, StopsPromptlyWhileProbeIsHung)
{
  // Keep shared state alive for the detached stop() task if stop() ever hangs.
  auto promises_mutex = std::make_shared<std::mutex>();
  auto pending_promises = std::make_shared<std::vector<std::promise<livekit::SessionStats>>>();
  auto probe_started = std::make_shared<std::atomic<bool>>(false);

  auto monitor = std::make_shared<PublisherTransportMonitor>(
    [promises_mutex, pending_promises, probe_started]() -> std::optional<std::future<livekit::SessionStats>> {
      std::lock_guard<std::mutex> lock(*promises_mutex);
      pending_promises->emplace_back();
      probe_started->store(true);
      return pending_promises->back().get_future();
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig(std::chrono::milliseconds(10), std::chrono::seconds(30), std::chrono::seconds(30)));

  monitor->onConnectionStateChanged(livekit::ConnectionState::Connected);
  ASSERT_TRUE(test_support::waitUntil([probe_started]() { return probe_started->load(); }, std::chrono::seconds(2)));

  ASSERT_TRUE(test_support::finishesWithin(std::chrono::milliseconds(500), [monitor]() { monitor->stop(); }));
}

TEST(PublisherTransportMonitorTest, RejectsInvalidConfiguration)
{
  const auto logger = rclcpp::get_logger("test_publisher_transport_monitor");
  const auto ok_probe = []() -> std::optional<std::future<livekit::SessionStats>> { return std::nullopt; };

  EXPECT_THROW(PublisherTransportMonitor(nullptr, logger, fastConfig()), std::invalid_argument);
  EXPECT_THROW(
    PublisherTransportMonitor(
      ok_probe,
      logger,
      fastConfig(std::chrono::milliseconds::zero(), std::chrono::milliseconds(60), std::chrono::milliseconds(40))),
    std::invalid_argument);
  EXPECT_THROW(
    PublisherTransportMonitor(
      ok_probe,
      logger,
      fastConfig(std::chrono::milliseconds(10), std::chrono::milliseconds::zero(), std::chrono::milliseconds(40))),
    std::invalid_argument);
  EXPECT_THROW(
    PublisherTransportMonitor(
      ok_probe,
      logger,
      fastConfig(std::chrono::milliseconds(10), std::chrono::milliseconds(60), std::chrono::milliseconds(-1))),
    std::invalid_argument);
}

TEST(PublisherTransportMonitorTest, RecoversFromTransientFailureBelowThresholdWithoutLogging)
{
  test_support::ScopedLogCapture logs;
  std::atomic<int> probe_calls{0};
  std::atomic<int> ok_probes{0};
  std::atomic<bool> saw_failed_snapshot{false};

  PublisherTransportMonitor monitor(
    [&]() -> std::optional<std::future<livekit::SessionStats>> {
      const int call = ++probe_calls;
      if (call <= 2) {
        return readyFuture(
          makeTransportStats(livekit::IceTransportState::Failed, livekit::DtlsTransportState::Connected));
      }
      ++ok_probes;
      return readyFuture(
        makeTransportStats(livekit::IceTransportState::Connected, livekit::DtlsTransportState::Connected));
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig(std::chrono::milliseconds(10), std::chrono::milliseconds(60), std::chrono::seconds(5)));

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  ASSERT_TRUE(test_support::waitUntil(
    [&]() {
      if (monitor.snapshot().failed) {
        saw_failed_snapshot.store(true);
      }
      return probe_calls.load() >= 4 && ok_probes.load() >= 2;
    },
    std::chrono::seconds(2)));
  monitor.stop();

  EXPECT_FALSE(saw_failed_snapshot.load());
  EXPECT_FALSE(monitor.snapshot().failed);
  EXPECT_EQ(monitor.snapshot().state, PublisherTransportHealth::Ok);
  EXPECT_EQ(logs.countLines({"event=publisher_transport_unhealthy"}), 0U);
  EXPECT_EQ(logs.countLines({"event=publisher_transport_recovered"}), 0U);
}

TEST(PublisherTransportMonitorTest, NulloptProbeClearsActiveFailureWithoutLoggingRecovery)
{
  test_support::ScopedLogCapture logs;
  std::atomic<bool> return_nullopt{false};

  PublisherTransportMonitor monitor(
    [&return_nullopt]() -> std::optional<std::future<livekit::SessionStats>> {
      if (return_nullopt.load()) {
        return std::nullopt;
      }
      return readyFuture(
        makeTransportStats(livekit::IceTransportState::Failed, livekit::DtlsTransportState::Connected));
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig(std::chrono::milliseconds(10), std::chrono::milliseconds(60), std::chrono::milliseconds(20)));

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);
  ASSERT_TRUE(test_support::waitUntil(
    [&]() { return monitor.snapshot().failed && logs.countLines({"event=publisher_transport_unhealthy"}) == 1U; },
    std::chrono::seconds(2)));

  return_nullopt.store(true);
  ASSERT_TRUE(test_support::waitUntil(
    [&]() {
      const auto snap = monitor.snapshot();
      return !snap.failed && snap.state == PublisherTransportHealth::Ok;
    },
    std::chrono::seconds(2)));
  monitor.stop();

  EXPECT_EQ(logs.countLines({"event=publisher_transport_recovered"}), 0U);
}

TEST(PublisherTransportMonitorTest, DiscardsStalePendingProbeOnReconnectDuringUnhealthyLog)
{
  test_support::ScopedLogCapture logs;
  // Keep the generation-1 promise alive so its future remains genuinely unresolved.
  std::mutex promises_mutex;
  std::vector<std::promise<livekit::SessionStats>> pending_promises;
  std::atomic<int> probe_calls{0};
  std::atomic<int> ok_probes{0};

  PublisherTransportMonitor monitor(
    [&]() -> std::optional<std::future<livekit::SessionStats>> {
      const int call = ++probe_calls;
      if (call == 1) {
        std::lock_guard<std::mutex> lock(promises_mutex);
        pending_promises.emplace_back();
        return pending_promises.back().get_future();
      }
      ++ok_probes;
      return readyFuture(
        makeTransportStats(livekit::IceTransportState::Connected, livekit::DtlsTransportState::Connected));
    },
    rclcpp::get_logger("test_publisher_transport_monitor"),
    fastConfig(std::chrono::milliseconds(10), std::chrono::milliseconds(30), std::chrono::milliseconds(0)));

  ReconnectOnLogHook::previous = rcutils_logging_get_output_handler();
  ReconnectOnLogHook::monitor.store(&monitor, std::memory_order_release);
  ReconnectOnLogHook::armed.store(true, std::memory_order_release);
  rcutils_logging_set_output_handler(&ReconnectOnLogHook::handle);
  const ScopeExit stop_and_restore([&]() {
    monitor.stop();
    ReconnectOnLogHook::armed.store(false, std::memory_order_release);
    ReconnectOnLogHook::monitor.store(nullptr, std::memory_order_release);
    rcutils_logging_set_output_handler(ReconnectOnLogHook::previous);
    ReconnectOnLogHook::previous = nullptr;
  });

  monitor.onConnectionStateChanged(livekit::ConnectionState::Connected);

  // If the generation-1 hung future leaked past the unlocked unhealthy log, generation 2 would
  // keep polling the hung future instead of probing again and staying healthy.
  ASSERT_TRUE(test_support::waitUntil([&]() { return ok_probes.load() >= 2; }, std::chrono::seconds(2)));
  EXPECT_FALSE(ReconnectOnLogHook::armed.load());
  EXPECT_FALSE(monitor.snapshot().failed);
  EXPECT_EQ(monitor.snapshot().state, PublisherTransportHealth::Ok);
  EXPECT_EQ(logs.countLines({"event=publisher_transport_unhealthy"}), 1U);
}

}  // namespace livekit_ros2_bridge
