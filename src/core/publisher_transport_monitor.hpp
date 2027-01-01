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
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "livekit/room_event_types.h"
#include "livekit/stats.h"
#include "rclcpp/logger.hpp"

namespace livekit_ros2_bridge
{

enum class PublisherTransportHealth
{
  Ok,
  IceFailed,
  DtlsFailed,
  StatsUnavailable,
};

std::string_view publisherTransportHealthName(PublisherTransportHealth health);

PublisherTransportHealth classifyPublisherTransport(const livekit::SessionStats & stats);

class PublisherTransportMonitor final
{
public:
  using SteadyClock = std::chrono::steady_clock;
  using ProbeFn = std::function<std::optional<std::future<livekit::SessionStats>>()>;

  struct Config
  {
    std::chrono::milliseconds poll_interval{std::chrono::seconds(10)};
    std::chrono::milliseconds probe_timeout{std::chrono::seconds(5)};
    std::chrono::milliseconds failure_threshold{std::chrono::seconds(30)};
  };

  struct Snapshot
  {
    bool failed = false;
    PublisherTransportHealth state = PublisherTransportHealth::Ok;
  };

  PublisherTransportMonitor(ProbeFn probe, rclcpp::Logger logger, Config config);

  explicit PublisherTransportMonitor(ProbeFn probe, rclcpp::Logger logger)
  : PublisherTransportMonitor(std::move(probe), std::move(logger), Config{})
  {}

  ~PublisherTransportMonitor();

  PublisherTransportMonitor(const PublisherTransportMonitor &) = delete;
  PublisherTransportMonitor & operator=(const PublisherTransportMonitor &) = delete;
  PublisherTransportMonitor(PublisherTransportMonitor &&) = delete;
  PublisherTransportMonitor & operator=(PublisherTransportMonitor &&) = delete;

  // Stops and joins the background thread; idempotent for sequential calls (not safe for concurrent callers).
  void stop();
  void onConnectionStateChanged(livekit::ConnectionState state);
  Snapshot snapshot() const;

private:
  struct PendingProbe
  {
    std::future<livekit::SessionStats> future;
    std::uint64_t generation = 0;
  };

  struct ProbeResult
  {
    PublisherTransportHealth health = PublisherTransportHealth::Ok;
    std::string detail;
    bool resolved = true;
  };

  static void releasePendingProbeUnlocked(std::unique_lock<std::mutex> & lock, PendingProbe & pending);
  ProbeResult waitForProbeResult(std::future<livekit::SessionStats> & future, std::uint64_t generation);
  void clearFailureLocked();
  void run();

  ProbeFn probe_;
  rclcpp::Logger logger_;
  Config config_;

  mutable std::mutex mutex_;
  std::condition_variable wake_;
  bool stop_requested_ = false;
  bool connected_ = false;
  std::uint64_t connection_generation_ = 0;
  PublisherTransportHealth health_ = PublisherTransportHealth::Ok;
  std::optional<SteadyClock::time_point> failed_since_;
  bool failed_ = false;
  std::thread thread_;
};

}  // namespace livekit_ros2_bridge
