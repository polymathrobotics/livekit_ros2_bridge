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

#include "watchdog/bridge_watchdog.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>

namespace livekit_ros2_bridge
{

namespace
{

constexpr char kHealthStateKey[] = "health_state";
constexpr char kHealthyState[] = "healthy";
constexpr char kUnknownHealthState[] = "unknown_health_state";

std::string lookupHealthState(const diagnostic_msgs::msg::DiagnosticStatus & status)
{
  for (const auto & pair : status.values) {
    if (pair.key == kHealthStateKey) {
      return pair.value.empty() ? kUnknownHealthState : pair.value;
    }
  }
  return kHealthyState;
}

double elapsedSeconds(BridgeWatchdogMonitor::SteadyClock::duration duration)
{
  return std::max(0.0, std::chrono::duration<double>(duration).count());
}

}  // namespace

BridgeWatchdogMonitor::BridgeWatchdogMonitor(BridgeWatchdogConfig config, SteadyClock::time_point started_at)
: config_(std::move(config))
, started_at_(started_at)
{
  if (config_.target_status_name.empty()) {
    throw std::invalid_argument("target_status_name must not be empty.");
  }
  if (config_.startup_grace <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("startup_grace must be positive.");
  }
  if (config_.stale_timeout <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("stale_timeout must be positive.");
  }
  if (config_.unhealthy_timeout <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("unhealthy_timeout must be positive.");
  }
}

void BridgeWatchdogMonitor::onDiagnostic(
  const diagnostic_msgs::msg::DiagnosticStatus & status, SteadyClock::time_point now)
{
  if (status.name != config_.target_status_name) {
    return;
  }

  last_seen_ = now;
  const std::string health_state = lookupHealthState(status);
  if (health_state == kHealthyState) {
    unhealthy_since_.reset();
    unhealthy_reason_.reset();
    return;
  }

  if (!unhealthy_since_.has_value()) {
    unhealthy_since_ = now;
  }
  unhealthy_reason_ = health_state;
}

std::optional<WatchdogTrip> BridgeWatchdogMonitor::evaluate(SteadyClock::time_point now) const
{
  if (!last_seen_.has_value()) {
    const auto elapsed = now - started_at_;
    if (elapsed >= config_.startup_grace) {
      return WatchdogTrip{"diagnostics_startup_timeout", elapsedSeconds(elapsed)};
    }
    return std::nullopt;
  }

  const auto stale_elapsed = now - *last_seen_;
  if (stale_elapsed >= config_.stale_timeout) {
    return WatchdogTrip{"diagnostics_stale", elapsedSeconds(stale_elapsed)};
  }

  if (unhealthy_since_.has_value() && unhealthy_reason_.has_value()) {
    const auto unhealthy_elapsed = now - *unhealthy_since_;
    if (unhealthy_elapsed >= config_.unhealthy_timeout) {
      return WatchdogTrip{*unhealthy_reason_, elapsedSeconds(unhealthy_elapsed)};
    }
  }

  return std::nullopt;
}

}  // namespace livekit_ros2_bridge
