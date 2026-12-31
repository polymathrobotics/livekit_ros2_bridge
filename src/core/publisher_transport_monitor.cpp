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

#include "core/publisher_transport_monitor.hpp"

#include <algorithm>
#include <exception>
#include <stdexcept>
#include <utility>
#include <variant>

#include "utils/log_event.hpp"

namespace livekit_ros2_bridge
{

std::string_view publisherTransportHealthName(PublisherTransportHealth health)
{
  switch (health) {
    case PublisherTransportHealth::Ok:
      return "ok";
    case PublisherTransportHealth::IceFailed:
      return "ice_failed";
    case PublisherTransportHealth::DtlsFailed:
      return "dtls_failed";
    case PublisherTransportHealth::StatsUnavailable:
      return "stats_unavailable";
  }
  return "stats_unavailable";
}

PublisherTransportHealth classifyPublisherTransport(const livekit::SessionStats & stats)
{
  bool dtls_failed = false;
  for (const auto & entry : stats.publisher_stats) {
    const auto * transport_stats = std::get_if<livekit::RtcTransportStats>(&entry.stats);
    if (transport_stats == nullptr) {
      continue;
    }
    if (transport_stats->transport.ice_state == livekit::IceTransportState::Failed) {
      return PublisherTransportHealth::IceFailed;
    }
    if (transport_stats->transport.dtls_state == livekit::DtlsTransportState::Failed) {
      dtls_failed = true;
    }
  }
  return dtls_failed ? PublisherTransportHealth::DtlsFailed : PublisherTransportHealth::Ok;
}

PublisherTransportMonitor::PublisherTransportMonitor(ProbeFn probe, rclcpp::Logger logger, Config config)
: probe_(std::move(probe))
, logger_(std::move(logger))
, config_(config)
{
  if (config_.poll_interval <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor poll_interval must be positive.");
  }
  if (config_.probe_timeout <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor probe_timeout must be positive.");
  }
  if (config_.failure_threshold < std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor failure_threshold must be non-negative.");
  }
  if (config_.wait_slice <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor wait_slice must be positive.");
  }
}

PublisherTransportMonitor::~PublisherTransportMonitor()
{
  stop();
}

void PublisherTransportMonitor::start()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (started_ || stop_requested_ || !probe_) {
    return;
  }
  started_ = true;
  thread_ = std::thread([this]() { run(); });
}

void PublisherTransportMonitor::stop()
{
  std::thread thread;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_requested_ = true;
    thread = std::move(thread_);
  }
  wake_.notify_all();
  if (thread.joinable()) {
    thread.join();
  }
}

void PublisherTransportMonitor::onConnectionStateChanged(livekit::ConnectionState state)
{
  const bool now_connected = state == livekit::ConnectionState::Connected;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (connected_ != now_connected) {
      ++connection_generation_;
    }
    connected_ = now_connected;
    if (!now_connected) {
      clearFailureLocked();
    }
  }
  wake_.notify_all();
}

PublisherTransportMonitor::Snapshot PublisherTransportMonitor::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  Snapshot result;
  result.failed = failed_;
  result.state = health_;
  if (failed_since_.has_value()) {
    result.failed_seconds = std::max(0.0, std::chrono::duration<double>(SteadyClock::now() - *failed_since_).count());
  }
  return result;
}

std::optional<std::future<livekit::SessionStats>> PublisherTransportMonitor::invokeProbe() const
{
  try {
    return probe_();
  } catch (...) {
    std::promise<livekit::SessionStats> failed;
    failed.set_exception(std::current_exception());
    return failed.get_future();
  }
}

PublisherTransportHealth PublisherTransportMonitor::waitForProbeResult(
  std::future<livekit::SessionStats> & future, std::uint64_t generation)
{
  const auto deadline = SteadyClock::now() + config_.probe_timeout;
  while (true) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stop_requested_ || !connected_ || generation != connection_generation_) {
        return PublisherTransportHealth::Ok;
      }
    }

    if (future.wait_for(std::chrono::milliseconds::zero()) == std::future_status::ready) {
      try {
        return classifyPublisherTransport(future.get());
      } catch (...) {
        return PublisherTransportHealth::StatsUnavailable;
      }
    }

    const auto now = SteadyClock::now();
    if (now >= deadline) {
      return PublisherTransportHealth::StatsUnavailable;
    }

    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
    const auto wait_for = std::min(config_.wait_slice, std::max(remaining, std::chrono::milliseconds(1)));
    if (future.wait_for(wait_for) == std::future_status::ready) {
      try {
        return classifyPublisherTransport(future.get());
      } catch (...) {
        return PublisherTransportHealth::StatsUnavailable;
      }
    }
  }
}

void PublisherTransportMonitor::clearFailureLocked()
{
  failed_since_.reset();
  health_ = PublisherTransportHealth::Ok;
  failed_ = false;
}

void PublisherTransportMonitor::run()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (!stop_requested_) {
    const std::uint64_t wait_generation = connection_generation_;
    wake_.wait_for(lock, config_.poll_interval, [this, wait_generation]() {
      return stop_requested_ || connection_generation_ != wait_generation;
    });
    if (stop_requested_) {
      break;
    }
    if (!connected_) {
      clearFailureLocked();
      continue;
    }
    if (connection_generation_ != wait_generation) {
      // Restart poll_interval cleanly after entering Connected so startup/reconnect is not rushed.
      continue;
    }

    const std::uint64_t generation = connection_generation_;
    lock.unlock();

    auto maybe_future = invokeProbe();
    if (!maybe_future.has_value()) {
      lock.lock();
      if (stop_requested_) {
        break;
      }
      if (connected_ && generation == connection_generation_) {
        clearFailureLocked();
      }
      continue;
    }

    const auto health = waitForProbeResult(*maybe_future, generation);

    bool log_unhealthy = false;
    bool log_recovered = false;
    double duration_seconds = 0.0;

    lock.lock();
    if (stop_requested_) {
      break;
    }
    if (!connected_ || generation != connection_generation_) {
      continue;
    }

    const auto now = SteadyClock::now();
    if (health == PublisherTransportHealth::Ok) {
      if (failed_ && failed_since_.has_value()) {
        log_recovered = true;
        duration_seconds = std::max(0.0, std::chrono::duration<double>(now - *failed_since_).count());
      }
      clearFailureLocked();
    } else {
      if (!failed_since_.has_value()) {
        failed_since_ = now;
      }
      health_ = health;
      const auto failed_elapsed = now - *failed_since_;
      if (!failed_ && failed_elapsed >= config_.failure_threshold) {
        failed_ = true;
        log_unhealthy = true;
        duration_seconds = std::max(0.0, std::chrono::duration<double>(failed_elapsed).count());
      }
    }

    if (log_unhealthy || log_recovered) {
      lock.unlock();
      if (log_unhealthy) {
        LogEvent(logger_, "publisher_transport_unhealthy")
          .field("state", publisherTransportHealthName(health))
          .field("failed_duration_seconds", duration_seconds)
          .error();
      } else {
        LogEvent(logger_, "publisher_transport_recovered").field("failed_duration_seconds", duration_seconds).info();
      }
      lock.lock();
    }
  }
}

}  // namespace livekit_ros2_bridge
