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

constexpr auto kCheckPeriod = std::chrono::seconds(1);
constexpr double kMaxTimeoutSeconds = 86400.0 * 365.0;

std::chrono::milliseconds declareTimeoutParameter(
  rclcpp::Node & node, const char * name, std::chrono::milliseconds default_value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  const double default_seconds = std::chrono::duration<double>(default_value).count();
  const rclcpp::ParameterValue value =
    node.declare_parameter(name, rclcpp::ParameterValue(default_seconds), descriptor);
  double seconds = 0.0;
  switch (value.get_type()) {
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      seconds = value.get<double>();
      break;
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      seconds = static_cast<double>(value.get<std::int64_t>());
      break;
    default:
      throw std::invalid_argument(std::string(name) + " must be a double or integer.");
  }
  if (!std::isfinite(seconds) || seconds <= 0.0 || seconds > kMaxTimeoutSeconds) {
    throw std::invalid_argument(
      std::string(name) + " must be a finite positive number up to " + std::to_string(kMaxTimeoutSeconds) +
      " seconds.");
  }
  const auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::duration<double>(seconds));
  if (duration <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument(std::string(name) + " must be at least 1 millisecond.");
  }
  return duration;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  bool tripped = false;
  try {
    auto node = std::make_shared<rclcpp::Node>("livekit_ros2_bridge_watchdog");
    const auto logger = node->get_logger();

    livekit_ros2_bridge::BridgeWatchdogConfig config;
    config.target_status_name = node->declare_parameter<std::string>("target_status_name", config.target_status_name);
    config.startup_grace = declareTimeoutParameter(*node, "startup_grace_seconds", config.startup_grace);
    config.stale_timeout = declareTimeoutParameter(*node, "stale_timeout_seconds", config.stale_timeout);
    config.unhealthy_timeout = declareTimeoutParameter(*node, "unhealthy_timeout_seconds", config.unhealthy_timeout);
    livekit_ros2_bridge::BridgeWatchdogMonitor monitor(
      config, livekit_ros2_bridge::BridgeWatchdogMonitor::SteadyClock::now());

    auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(50), [&monitor](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        const auto now = livekit_ros2_bridge::BridgeWatchdogMonitor::SteadyClock::now();
        for (const auto & status : message->status) {
          monitor.onDiagnostic(status, now);
        }
      });

    auto timer = node->create_wall_timer(kCheckPeriod, [&monitor, &tripped, &logger, &config]() {
      const auto trip = monitor.evaluate(livekit_ros2_bridge::BridgeWatchdogMonitor::SteadyClock::now());
      if (!trip.has_value() || tripped) {
        return;
      }
      tripped = true;

      livekit_ros2_bridge::LogEvent(logger, "bridge_watchdog_trip")
        .field("reason", trip->reason)
        .field("elapsed_seconds", trip->elapsed_seconds)
        .field("target_status_name", config.target_status_name)
        .error();
      rclcpp::shutdown();
    });

    rclcpp::spin(node);
  } catch (const std::exception & error) {
    if (!rclcpp::ok()) {
      return EXIT_SUCCESS;
    }
    const auto logger = rclcpp::get_logger("livekit_ros2_bridge_watchdog");
    livekit_ros2_bridge::LogEvent(logger, "bridge_watchdog_config_invalid").fieldQuoted("error", error.what()).error();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return tripped ? EXIT_FAILURE : EXIT_SUCCESS;
}
