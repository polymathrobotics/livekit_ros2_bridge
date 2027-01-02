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

#pragma once

#include <chrono>
#include <optional>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"

namespace livekit_ros2_bridge
{

struct BridgeWatchdogConfig
{
  std::string target_status_name = "livekit_ros2_bridge: connection";
  std::chrono::milliseconds startup_grace{30000};
  std::chrono::milliseconds stale_timeout{15000};
  std::chrono::milliseconds unhealthy_timeout{15000};
};

struct WatchdogTrip
{
  std::string reason;
  double elapsed_seconds = 0.0;
};

class BridgeWatchdogMonitor final
{
public:
  using SteadyClock = std::chrono::steady_clock;

  BridgeWatchdogMonitor(BridgeWatchdogConfig config, SteadyClock::time_point started_at);

  void onDiagnostic(const diagnostic_msgs::msg::DiagnosticStatus & status, SteadyClock::time_point now);
  std::optional<WatchdogTrip> evaluate(SteadyClock::time_point now) const;

private:
  struct Unhealthy
  {
    SteadyClock::time_point since;
    std::string reason;
  };

  BridgeWatchdogConfig config_;
  SteadyClock::time_point started_at_;
  std::optional<SteadyClock::time_point> last_seen_;
  std::optional<Unhealthy> unhealthy_;
};

}  // namespace livekit_ros2_bridge
