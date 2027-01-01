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

namespace
{

constexpr auto kWaitSlice = std::chrono::milliseconds(20);

}  // namespace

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
  if (!probe_) {
    throw std::invalid_argument("Publisher transport monitor probe must not be empty.");
  }
  if (config_.poll_interval <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor poll_interval must be positive.");
  }
  if (config_.probe_timeout <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor probe_timeout must be positive.");
  }
  if (config_.failure_threshold < std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor failure_threshold must be non-negative.");
  }

  thread_ = std::thread(&PublisherTransportMonitor::run, this);
}

PublisherTransportMonitor::~PublisherTransportMonitor()
{
  stop();
}

void PublisherTransportMonitor::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_requested_ = true;
  }
  wake_.notify_all();

  if (thread_.joinable()) {
    thread_.join();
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
  return result;
}

PublisherTransportMonitor::ProbeResult PublisherTransportMonitor::waitForProbeResult(
  std::future<livekit::SessionStats> & future, std::uint64_t generation)
{
  const auto deadline = SteadyClock::now() + config_.probe_timeout;
  while (true) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stop_requested_ || !connected_ || generation != connection_generation_) {
        return {PublisherTransportHealth::Ok, {}, true};
      }
    }

    const auto now = SteadyClock::now();
    const auto wait_duration =
      now >= deadline ? SteadyClock::duration::zero() : std::min<SteadyClock::duration>(kWaitSlice, deadline - now);

    if (future.wait_for(wait_duration) == std::future_status::ready) {
      try {
        return {classifyPublisherTransport(future.get()), {}, true};
      } catch (const std::exception & exc) {
        return {PublisherTransportHealth::StatsUnavailable, exc.what(), true};
      } catch (...) {
        return {PublisherTransportHealth::StatsUnavailable, "unknown_exception", true};
      }
    }

    if (now >= deadline) {
      return {PublisherTransportHealth::StatsUnavailable, "probe_timeout", false};
    }
  }
}

void PublisherTransportMonitor::clearFailureLocked()
{
  failed_since_.reset();
  health_ = PublisherTransportHealth::Ok;
  failed_ = false;
}

void PublisherTransportMonitor::releasePendingProbeUnlocked(std::unique_lock<std::mutex> & lock, PendingProbe & pending)
{
  if (!pending.future.valid()) {
    pending.generation = 0;
    return;
  }
  auto dropped = std::move(pending.future);
  pending.generation = 0;
  lock.unlock();
  dropped = {};
  lock.lock();
}

void PublisherTransportMonitor::run()
{
  // Retain an unresolved future within the same connection generation so timeouts do not pile up
  // overlapping room->getStats() FFI requests. Declared before `lock` so loop exit destroys it unlocked.
  PendingProbe pending_probe;

  std::unique_lock<std::mutex> lock(mutex_);
  while (!stop_requested_) {
    if (!connected_ || (pending_probe.future.valid() && pending_probe.generation != connection_generation_)) {
      releasePendingProbeUnlocked(lock, pending_probe);
      if (stop_requested_) {
        break;
      }
      if (!connected_) {
        clearFailureLocked();
        wake_.wait(lock, [this]() { return stop_requested_ || connected_; });
        continue;
      }
    }

    const std::uint64_t wait_generation = connection_generation_;
    wake_.wait_for(lock, config_.poll_interval, [this, wait_generation]() {
      return stop_requested_ || connection_generation_ != wait_generation;
    });
    if (stop_requested_) {
      break;
    }
    if (!connected_ || connection_generation_ != wait_generation) {
      releasePendingProbeUnlocked(lock, pending_probe);
      // Restart poll_interval cleanly after entering Connected so startup/reconnect is not rushed.
      continue;
    }

    const std::uint64_t generation = wait_generation;
    std::optional<ProbeResult> immediate_result;
    if (!pending_probe.future.valid()) {
      lock.unlock();
      std::optional<std::future<livekit::SessionStats>> maybe_future;
      try {
        maybe_future = probe_();
      } catch (const std::exception & exc) {
        immediate_result = ProbeResult{PublisherTransportHealth::StatsUnavailable, exc.what(), true};
      } catch (...) {
        immediate_result = ProbeResult{PublisherTransportHealth::StatsUnavailable, "unknown_exception", true};
      }
      if (!immediate_result.has_value()) {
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
        if (maybe_future->valid()) {
          pending_probe.future = std::move(*maybe_future);
          pending_probe.generation = generation;
        } else {
          immediate_result = ProbeResult{PublisherTransportHealth::StatsUnavailable, "invalid_future", true};
        }
      }
    } else {
      lock.unlock();
    }

    const ProbeResult result = immediate_result.has_value() ? std::move(*immediate_result)
                                                            : waitForProbeResult(pending_probe.future, generation);
    if (result.resolved) {
      pending_probe.future = {};
      pending_probe.generation = 0;
    }

    bool log_unhealthy = false;
    bool log_recovered = false;
    double duration_seconds = 0.0;

    lock.lock();
    if (stop_requested_) {
      break;
    }
    if (!connected_ || generation != connection_generation_) {
      releasePendingProbeUnlocked(lock, pending_probe);
      continue;
    }

    const auto now = SteadyClock::now();
    if (result.health == PublisherTransportHealth::Ok) {
      if (failed_ && failed_since_.has_value()) {
        log_recovered = true;
        duration_seconds = std::max(0.0, std::chrono::duration<double>(now - *failed_since_).count());
      }
      clearFailureLocked();
    } else {
      if (!failed_since_.has_value()) {
        failed_since_ = now;
      }
      health_ = result.health;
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
          .field("state", publisherTransportHealthName(result.health))
          .field("failed_duration_seconds", duration_seconds)
          .fieldIfNotEmpty("detail", result.detail)
          .error();
      } else {
        LogEvent(logger_, "publisher_transport_recovered").field("failed_duration_seconds", duration_seconds).info();
      }
      lock.lock();
      if (stop_requested_) {
        break;
      }
      if (!connected_ || (pending_probe.future.valid() && pending_probe.generation != connection_generation_)) {
        releasePendingProbeUnlocked(lock, pending_probe);
      }
    }
  }
}

}  // namespace livekit_ros2_bridge
