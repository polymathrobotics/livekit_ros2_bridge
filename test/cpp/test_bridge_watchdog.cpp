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

#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "gtest/gtest.h"
#include "watchdog/bridge_watchdog.hpp"

namespace livekit_ros2_bridge
{

namespace
{

constexpr char kTargetStatusName[] = "livekit_ros2_bridge: connection";

BridgeWatchdogConfig makeConfig()
{
  BridgeWatchdogConfig config;
  config.target_status_name = kTargetStatusName;
  config.startup_grace = std::chrono::seconds(30);
  config.stale_timeout = std::chrono::seconds(15);
  config.unhealthy_timeout = std::chrono::seconds(10);
  return config;
}

diagnostic_msgs::msg::DiagnosticStatus makeStatus(
  const std::string & name, uint8_t level, const std::string & message, std::optional<std::string> health_state)
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = name;
  status.level = level;
  status.message = message;
  if (health_state.has_value()) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = "health_state";
    kv.value = *health_state;
    status.values.push_back(std::move(kv));
  }
  return status;
}

}  // namespace

TEST(BridgeWatchdogTest, TripsAfterStartupGraceWhenNoTargetDiagnosticArrives)
{
  const auto t0 = BridgeWatchdogMonitor::SteadyClock::time_point{};
  BridgeWatchdogMonitor monitor(makeConfig(), t0);

  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::milliseconds(29999)).has_value());

  const auto trip = monitor.evaluate(t0 + std::chrono::seconds(30));
  ASSERT_TRUE(trip.has_value());
  EXPECT_EQ(trip->reason, "diagnostics_startup_timeout");
  EXPECT_DOUBLE_EQ(trip->elapsed_seconds, 30.0);
}

TEST(BridgeWatchdogTest, IgnoresDiagnosticsFromOtherNodes)
{
  const auto t0 = BridgeWatchdogMonitor::SteadyClock::time_point{};
  BridgeWatchdogMonitor monitor(makeConfig(), t0);

  monitor.onDiagnostic(
    makeStatus("other_node: status", diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Broken", "worker_stalled"),
    t0 + std::chrono::seconds(10));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(20)).has_value());

  const auto trip = monitor.evaluate(t0 + std::chrono::seconds(30));
  ASSERT_TRUE(trip.has_value());
  EXPECT_EQ(trip->reason, "diagnostics_startup_timeout");
}

TEST(BridgeWatchdogTest, TripsOnStaleDiagnosticsAndResetsOnFreshDiagnostic)
{
  const auto t0 = BridgeWatchdogMonitor::SteadyClock::time_point{};
  BridgeWatchdogMonitor monitor(makeConfig(), t0);

  monitor.onDiagnostic(
    makeStatus(kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::OK, "Connected", "healthy"),
    t0 + std::chrono::seconds(1));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(15)).has_value());

  monitor.onDiagnostic(
    makeStatus(kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::OK, "Connected", "healthy"),
    t0 + std::chrono::seconds(15));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(29)).has_value());

  const auto trip = monitor.evaluate(t0 + std::chrono::seconds(30));
  ASSERT_TRUE(trip.has_value());
  EXPECT_EQ(trip->reason, "diagnostics_stale");
  EXPECT_DOUBLE_EQ(trip->elapsed_seconds, 15.0);
}

TEST(BridgeWatchdogTest, IgnoresReconnectAndDisconnectWhenHealthStateIsHealthy)
{
  const auto t0 = BridgeWatchdogMonitor::SteadyClock::time_point{};
  BridgeWatchdogMonitor monitor(makeConfig(), t0);

  monitor.onDiagnostic(
    makeStatus(kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::WARN, "Reconnecting", "healthy"),
    t0 + std::chrono::seconds(1));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(12)).has_value());

  monitor.onDiagnostic(
    makeStatus(kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Disconnected", "healthy"),
    t0 + std::chrono::seconds(13));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(25)).has_value());
}

TEST(BridgeWatchdogTest, TreatsMissingHealthStateAsHealthyForBackwardsCompatibility)
{
  const auto t0 = BridgeWatchdogMonitor::SteadyClock::time_point{};
  BridgeWatchdogMonitor monitor(makeConfig(), t0);

  monitor.onDiagnostic(
    makeStatus(kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Disconnected", std::nullopt),
    t0 + std::chrono::seconds(1));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(15)).has_value());
}

TEST(BridgeWatchdogTest, NormalizesEmptyHealthStateToUnknownHealthState)
{
  const auto t0 = BridgeWatchdogMonitor::SteadyClock::time_point{};
  BridgeWatchdogMonitor monitor(makeConfig(), t0);

  monitor.onDiagnostic(
    makeStatus(kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Connected", ""),
    t0 + std::chrono::seconds(1));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(10)).has_value());

  const auto trip = monitor.evaluate(t0 + std::chrono::seconds(11));
  ASSERT_TRUE(trip.has_value());
  EXPECT_EQ(trip->reason, "unknown_health_state");
  EXPECT_DOUBLE_EQ(trip->elapsed_seconds, 10.0);
}

TEST(BridgeWatchdogTest, TripsOnSustainedUnhealthyStatesAndClearsOnRecovery)
{
  const auto t0 = BridgeWatchdogMonitor::SteadyClock::time_point{};
  BridgeWatchdogMonitor monitor(makeConfig(), t0);

  monitor.onDiagnostic(
    makeStatus(
      kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Connected (worker stalled)", "worker_stalled"),
    t0 + std::chrono::seconds(1));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(10)).has_value());

  // Recovery before unhealthy_timeout clears the pending trip.
  monitor.onDiagnostic(
    makeStatus(kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::OK, "Connected", "healthy"),
    t0 + std::chrono::seconds(10));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(20)).has_value());

  // Changing unhealthy reason without returning to healthy preserves the original unhealthy start time.
  monitor.onDiagnostic(
    makeStatus(
      kTargetStatusName, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Connected (worker stalled)", "worker_stalled"),
    t0 + std::chrono::seconds(20));
  monitor.onDiagnostic(
    makeStatus(
      kTargetStatusName,
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "Connected (publisher transport failed)",
      "publisher_transport_failed"),
    t0 + std::chrono::seconds(25));
  EXPECT_FALSE(monitor.evaluate(t0 + std::chrono::seconds(29)).has_value());

  const auto trip = monitor.evaluate(t0 + std::chrono::seconds(30));
  ASSERT_TRUE(trip.has_value());
  EXPECT_EQ(trip->reason, "publisher_transport_failed");
  EXPECT_DOUBLE_EQ(trip->elapsed_seconds, 10.0);
}

TEST(BridgeWatchdogTest, RejectsInvalidConfig)
{
  const auto t0 = BridgeWatchdogMonitor::SteadyClock::time_point{};

  auto empty_name = makeConfig();
  empty_name.target_status_name.clear();
  EXPECT_THROW(BridgeWatchdogMonitor(empty_name, t0), std::invalid_argument);

  auto zero_startup = makeConfig();
  zero_startup.startup_grace = std::chrono::milliseconds(0);
  EXPECT_THROW(BridgeWatchdogMonitor(zero_startup, t0), std::invalid_argument);

  auto negative_stale = makeConfig();
  negative_stale.stale_timeout = std::chrono::milliseconds(-1);
  EXPECT_THROW(BridgeWatchdogMonitor(negative_stale, t0), std::invalid_argument);

  auto zero_unhealthy = makeConfig();
  zero_unhealthy.unhealthy_timeout = std::chrono::milliseconds(0);
  EXPECT_THROW(BridgeWatchdogMonitor(zero_unhealthy, t0), std::invalid_argument);
}

}  // namespace livekit_ros2_bridge
