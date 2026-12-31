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
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "utils/log_event.hpp"
#include "watchdog/bridge_watchdog.hpp"

namespace
{

constexpr double kMaxTimeoutSeconds = 86400.0 * 365.0;

double declareSecondsParameter(rclcpp::Node & node, const char * param_name, double default_value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  const rclcpp::ParameterValue value =
    node.declare_parameter(param_name, rclcpp::ParameterValue(default_value), descriptor);
  switch (value.get_type()) {
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      return value.get<double>();
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return static_cast<double>(value.get<std::int64_t>());
    default:
      throw std::invalid_argument(std::string(param_name) + " must be a double or integer.");
  }
}

std::chrono::milliseconds millisecondsFromSeconds(const char * param_name, double seconds)
{
  if (!std::isfinite(seconds) || seconds <= 0.0 || seconds > kMaxTimeoutSeconds) {
    throw std::invalid_argument(
      std::string(param_name) + " must be a finite positive number up to " + std::to_string(kMaxTimeoutSeconds) +
      " seconds.");
  }
  const auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::duration<double>(seconds));
  if (duration <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument(std::string(param_name) + " must be at least 1 millisecond.");
  }
  return duration;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("livekit_ros2_bridge_watchdog");
  const auto logger = node->get_logger();

  livekit_ros2_bridge::BridgeWatchdogConfig config;
  std::chrono::milliseconds check_period{1000};
  std::unique_ptr<livekit_ros2_bridge::BridgeWatchdogMonitor> monitor;
  try {
    config.target_status_name =
      node->declare_parameter<std::string>("target_status_name", "livekit_ros2_bridge: connection");
    config.startup_grace =
      millisecondsFromSeconds("startup_grace_seconds", declareSecondsParameter(*node, "startup_grace_seconds", 30.0));
    config.stale_timeout =
      millisecondsFromSeconds("stale_timeout_seconds", declareSecondsParameter(*node, "stale_timeout_seconds", 15.0));
    config.unhealthy_timeout = millisecondsFromSeconds(
      "unhealthy_timeout_seconds", declareSecondsParameter(*node, "unhealthy_timeout_seconds", 15.0));
    check_period =
      millisecondsFromSeconds("check_period_seconds", declareSecondsParameter(*node, "check_period_seconds", 1.0));
    monitor = std::make_unique<livekit_ros2_bridge::BridgeWatchdogMonitor>(
      config, livekit_ros2_bridge::BridgeWatchdogMonitor::SteadyClock::now());
  } catch (const std::exception & exc) {
    livekit_ros2_bridge::LogEvent(logger, "bridge_watchdog_config_invalid").fieldQuoted("error", exc.what()).error();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  std::atomic<bool> tripped{false};
  auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(50), [&monitor](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      const auto now = livekit_ros2_bridge::BridgeWatchdogMonitor::SteadyClock::now();
      for (const auto & status : message->status) {
        monitor->onDiagnostic(status, now);
      }
    });

  auto timer = node->create_wall_timer(check_period, [&monitor, &tripped, &logger, &config]() {
    const auto trip = monitor->evaluate(livekit_ros2_bridge::BridgeWatchdogMonitor::SteadyClock::now());
    if (!trip.has_value() || tripped.exchange(true)) {
      return;
    }

    livekit_ros2_bridge::LogEvent(logger, "bridge_watchdog_trip")
      .field("reason", trip->reason)
      .field("elapsed_seconds", trip->elapsed_seconds)
      .field("target_status_name", config.target_status_name)
      .error();
    rclcpp::shutdown();
  });

  rclcpp::spin(node);
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return tripped.load() ? EXIT_FAILURE : EXIT_SUCCESS;
}
