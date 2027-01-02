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

#include "core/runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <future>
#include <iomanip>
#include <locale>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "audio/audio_output_manager.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "livekit/remote_participant.h"
#include "livekit/room_event_types.h"
#include "protocol/constants.hpp"
#include "rclcpp/create_timer.hpp"
#include "ros_interfaces/topic_creation.hpp"
#include "utils/log_event.hpp"
#include "utils/scope_exit.hpp"

namespace livekit_ros2_bridge
{

namespace
{

constexpr auto kDiagnosticsPeriod = std::chrono::milliseconds(1000);
constexpr auto kPruneInterval = std::chrono::seconds(1);

std::int64_t steadyNowNs()
{
  return std::max<std::int64_t>(
    1,
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
}

std::string formatSeconds(double seconds)
{
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::fixed << std::setprecision(2) << seconds;
  return stream.str();
}

diagnostic_msgs::msg::KeyValue makeKeyValue(std::string key, std::string value)
{
  diagnostic_msgs::msg::KeyValue pair;
  pair.key = std::move(key);
  pair.value = std::move(value);
  return pair;
}

template <typename StreamConfig>
std::vector<std::string> otherSourceIds(const StreamConfig & config)
{
  std::vector<std::string> ids;
  ids.reserve(config.other_sources.size());
  for (const auto & source : config.other_sources) {
    ids.push_back(source.name);
  }
  return ids;
}

CapabilityFeatures makeCapabilityFeatures(const RuntimeConfig & config)
{
  CapabilityFeatures features;
  features.audio_output_enabled = !config.audio_output.sink_fragment.empty();
  features.audio_other_ids = otherSourceIds(config.audio_stream);
  features.video_other_ids = otherSourceIds(config.video_stream);
  return features;
}

RuntimeConfig validateRuntimeConfig(RuntimeConfig config)
{
  if (config.worker_stall_threshold <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Runtime worker_stall_threshold must be positive.");
  }
  if (config.publisher_transport_monitor.poll_interval <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor poll_interval must be positive.");
  }
  if (config.publisher_transport_monitor.probe_timeout <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor probe_timeout must be positive.");
  }
  if (config.publisher_transport_monitor.failure_threshold < std::chrono::milliseconds::zero()) {
    throw std::invalid_argument("Publisher transport monitor failure_threshold must be non-negative.");
  }
  return config;
}

uint8_t diagnosticLevel(livekit::ConnectionState state)
{
  switch (state) {
    case livekit::ConnectionState::Connected:
      return diagnostic_msgs::msg::DiagnosticStatus::OK;
    case livekit::ConnectionState::Reconnecting:
      return diagnostic_msgs::msg::DiagnosticStatus::WARN;
    case livekit::ConnectionState::Disconnected:
      return diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  }
  return diagnostic_msgs::msg::DiagnosticStatus::STALE;
}

}  // namespace

Runtime::Runtime(
  Runtime::NodeInterfaces interfaces,
  std::unique_ptr<RoomConnection> connection,
  RuntimeConfig config,
  SubscriptionLeaseManager::Clock::duration heartbeat_lease_duration)
: clock_(interfaces.get_node_clock_interface()->get_clock())
, logger_(interfaces.get_node_logging_interface()->get_logger())
, config_(validateRuntimeConfig(std::move(config)))
, room_connection_(std::move(connection))
, ros_topic_publisher_(
    interfaces.get_node_topics_interface(), interfaces.get_node_graph_interface(), config_.access_policy)
, ros_service_caller_(
    interfaces.get_node_base_interface(),
    interfaces.get_node_graph_interface(),
    interfaces.get_node_waitables_interface(),
    config_.rpc.service_call_default_timeout)
, subscription_lease_manager_(
    interfaces.get_node_parameters_interface(),
    interfaces.get_node_topics_interface(),
    interfaces.get_node_graph_interface(),
    *room_connection_,
    config_.access_policy,
    &config_.subscription_qos,
    &config_.video_stream,
    &config_.audio_stream,
    heartbeat_lease_duration)
, rpc_router_(
    interfaces.get_node_graph_interface(),
    config_.access_policy,
    ros_service_caller_,
    subscription_lease_manager_,
    makeCapabilityFeatures(config_))
, publisher_transport_monitor_(
    [this]() { return room_connection_->requestSessionStats(); }, logger_, config_.publisher_transport_monitor)
, watchdog_(config_.watchdog, logger_)
{
  try {
    start(interfaces);
  } catch (...) {
    // A failed constructor has no destructor to close the callback gate.
    shutdown();
    throw;
  }
}

void Runtime::start(NodeInterfaces interfaces)
{
  prune_timer_ = rclcpp::create_wall_timer(
    kPruneInterval,
    [this, gate = callback_gate_]() {
      (void)gate->run([this]() {
        runGuardedCallback(prune_failed_throttle_, "subscription_prune_failed", [this]() { startPrune(); });
      });
    },
    nullptr,
    interfaces.get_node_base_interface().get(),
    interfaces.get_node_timers_interface().get());

  // Created only when a sink is configured, so an unconfigured bridge ignores track events.
  if (!config_.audio_output.sink_fragment.empty()) {
    audio_output_manager_ =
      std::make_unique<audio::AudioOutputManager>(*room_connection_, config_.audio_output.sink_fragment);
    LogEvent(logger_, "audio_out_enabled").info();
  }

  diagnostics_publisher_ =
    ros_interfaces::createPublisher<diagnostic_msgs::msg::DiagnosticArray>(interfaces, "/diagnostics", rclcpp::QoS(10));
  diagnostics_timer_ = rclcpp::create_wall_timer(
    kDiagnosticsPeriod,
    [this, gate = callback_gate_]() { (void)gate->run([this]() { publishDiagnostics(); }); },
    nullptr,
    interfaces.get_node_base_interface().get(),
    interfaces.get_node_timers_interface().get());

  const bool rpcs_registered = rpc_router_.registerRpcs(*room_connection_);
  if (!rpcs_registered) {
    throw std::runtime_error("Failed to register required RPC methods");
  }

  room_connection_->start(config_.livekit, makeRoomCallbacks());
}

Runtime::~Runtime()
{
  shutdown();
}

void Runtime::shutdown()
{
  callback_gate_->close();
  // Recovery callbacks are closed. Teardown can block past the watchdog deadline.
  watchdog_.stop();
  publisher_transport_monitor_.stop();
  rpc_router_.beginShutdown();
  subscription_lease_manager_.beginShutdown();
  LogEvent(logger_, "node_shutdown_start").info();
  ros_service_caller_.shutdown();
  diagnostics_timer_.reset();
  prune_timer_.reset();
  callback_gate_->waitForIdle();
  rpc_router_.waitForHandlers();
  subscription_lease_manager_.shutdown();
  // No callback can add work now. Releasing the last std::async futures joins
  // the running calls while the manager, room and SDK are all still alive.
  for (auto & slot : heartbeat_slots_) {
    slot.task = {};
  }
  prune_slot_.task = {};
  ros_topic_publisher_.shutdown();
  // Destroy the audio output manager before the room stops: it flips every
  // reader's stop flag and closes the streams so no reader thread outlives
  // this Runtime.
  audio_output_manager_.reset();
  room_connection_->stop();
}

template <typename Callback>
void Runtime::runGuardedCallback(EventThrottle & throttle, const char * event_name, Callback && callback)
{
  try {
    callback();
  } catch (...) {
    const std::size_t pending = throttle.record();
    if (pending == 0U) {
      return;
    }

    LogEvent(logger_, event_name).fieldException("error", std::current_exception()).field("count", pending).error();
  }
}

RoomEventCallbacks Runtime::makeRoomCallbacks()
{
  const auto gate = callback_gate_;
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [this, gate](livekit::ConnectionState state) {
    (void)gate->run([this, state]() { onConnectionStateChanged(state); });
  };
  callbacks.on_user_packet_received = [this, gate](const livekit::UserDataPacketEvent & event) {
    (void)gate->run([this, &event]() {
      runGuardedCallback(packet_handler_failed_throttle_, "livekit_packet_handler_failed", [this, &event]() {
        onUserPacketReceived(event);
      });
    });
  };
  callbacks.on_participant_disconnected = [this, gate](const livekit::ParticipantDisconnectedEvent & event) {
    (void)gate->run([this, &event]() {
      runGuardedCallback(
        participant_disconnected_failed_throttle_, "livekit_participant_disconnected_failed", [this, &event]() {
          if (audio_output_manager_ != nullptr) {
            audio_output_manager_->onParticipantDisconnected(event);
          }
          const std::string identity = event.participant->identity();
          ros_service_caller_.cancelForRequester(identity);
        });
    });
  };

  // Audio output track events run on SDK delegate threads and are wrapped in
  // callback_gate_ like every other callback. They only log, subscribe, and
  // start or stop the reader threads that feed the sink; no ROS work is submitted.
  if (audio_output_manager_ != nullptr) {
    audio::AudioOutputManager * audio_output_manager = audio_output_manager_.get();
    // Readers survive a reconnect; catching up only subscribes output tracks
    // the snapshot reports as not yet subscribed, including re-announced ones.
    callbacks.on_remote_tracks_ready = [gate, audio_output_manager]() {
      (void)gate->run([audio_output_manager]() { audio_output_manager->onConnected(); });
    };
    callbacks.on_remote_track_published = [gate, audio_output_manager](const RemoteTrackEvent & event) {
      (void)gate->run([audio_output_manager, &event]() { audio_output_manager->onRemoteTrackPublished(event); });
    };
    callbacks.on_remote_track_unpublished = [gate, audio_output_manager](const RemoteTrackEvent & event) {
      (void)gate->run([audio_output_manager, &event]() { audio_output_manager->onRemoteTrackUnpublished(event); });
    };
    callbacks.on_remote_track_subscribed = [gate, audio_output_manager](const RemoteTrackEvent & event) {
      (void)gate->run([audio_output_manager, &event]() { audio_output_manager->onRemoteTrackSubscribed(event); });
    };
    callbacks.on_remote_track_unsubscribed = [gate, audio_output_manager](const RemoteTrackEvent & event) {
      (void)gate->run([audio_output_manager, &event]() { audio_output_manager->onRemoteTrackUnsubscribed(event); });
    };
    callbacks.on_remote_track_subscription_failed =
      [gate, audio_output_manager](const RemoteTrackSubscriptionFailedEvent & event) {
        (void)gate->run(
          [audio_output_manager, &event]() { audio_output_manager->onRemoteTrackSubscriptionFailed(event); });
      };
  }

  return callbacks;
}

void Runtime::onUserPacketReceived(const livekit::UserDataPacketEvent & event)
{
  const auto & topic = event.topic;
  const std::string requester = event.participant == nullptr ? "" : event.participant->identity();

  if (topic == protocol::kPublishRequestTopic) {
    ros_topic_publisher_.handlePayload(requester, event.data);
    return;
  }

  if (topic == protocol::kHeartbeatTopic) {
    // Renew in receipt order before any slow track or status publication.
    if (auto accepted = subscription_lease_manager_.acceptHeartbeat(requester, event.data)) {
      startHeartbeat(std::move(*accepted));
    }
    return;
  }

  const std::size_t pending = unsupported_topic_throttle_.record();
  if (pending == 0U) {
    return;
  }

  LogEvent(logger_, "livekit_packet_dropped")
    .field("reason", "unsupported_topic")
    .fieldOr("topic", topic)
    .fieldOr("requester_identity", requester)
    .field("count", pending)
    .warn();
}

template <typename Callback>
void Runtime::launchWorker(WorkerSlot & slot, Callback && callback)
{
  slot.task = {};
  slot.started_ns.store(steadyNowNs(), std::memory_order_relaxed);
  try {
    slot.task = std::async(std::launch::async, [&slot, callback = std::forward<Callback>(callback)]() mutable {
      ScopeExit clear_started([&slot]() { slot.started_ns.store(0, std::memory_order_relaxed); });
      callback();
    });
  } catch (...) {
    slot.started_ns.store(0, std::memory_order_relaxed);
    throw;
  }
}

// Unpublishing can need the same SDK workers that are waiting for ROS service replies.
void Runtime::startPrune()
{
  if (prune_slot_.task.valid() && prune_slot_.task.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    return;
  }
  if (subscription_lease_manager_.needsPrune()) {
    launchWorker(prune_slot_, [this]() {
      runGuardedCallback(prune_failed_throttle_, "subscription_prune_failed", [this]() {
        subscription_lease_manager_.pruneExpiredLeases();
      });
    });
  }
}

// LiveKit may need the packet callback to return before a publish can finish.
// Start each heartbeat immediately or decline it. Shutdown joins all started work.
void Runtime::startHeartbeat(SubscriptionLeaseManager::AcceptedHeartbeat heartbeat)
{
  std::lock_guard<std::mutex> lock(heartbeat_tasks_mutex_);
  for (auto & slot : heartbeat_slots_) {
    if (!slot.task.valid() || slot.task.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      launchWorker(slot, [this, heartbeat = std::move(heartbeat)]() mutable {
        runGuardedCallback(packet_handler_failed_throttle_, "livekit_packet_handler_failed", [this, &heartbeat]() {
          subscription_lease_manager_.completeHeartbeat(std::move(heartbeat));
        });
      });
      return;
    }
  }
  if (const auto count = packet_handler_failed_throttle_.record()) {
    LogEvent(logger_, "livekit_packet_handler_failed")
      .field("reason", "too_many_in_flight")
      .field("limit", heartbeat_slots_.size())
      .field("count", count)
      .warn();
  }
}

void Runtime::onConnectionStateChanged(livekit::ConnectionState state)
{
  watchdog_.onStateChanged(state);
  LogEvent(logger_, "connection_state_changed").fieldEnum("state", state).info();
  std::lock_guard<std::mutex> lock(diagnostics_mutex_);
  publisher_transport_monitor_.onConnectionStateChanged(state);
  connection_state_.store(state, std::memory_order_release);
  publishDiagnosticsLocked();
}

Runtime::WorkerAgeInfo Runtime::maxWorkerAge() const
{
  const std::int64_t now_ns = steadyNowNs();
  std::int64_t max_age_ns = 0;
  const char * worker = "none";
  const auto consider = [now_ns, &max_age_ns, &worker](const WorkerSlot & slot, const char * name) {
    const std::int64_t start = slot.started_ns.load(std::memory_order_relaxed);
    if (start > 0 && now_ns > start) {
      const std::int64_t age_ns = now_ns - start;
      if (age_ns > max_age_ns) {
        max_age_ns = age_ns;
        worker = name;
      }
    }
  };
  consider(prune_slot_, "prune");
  for (const auto & slot : heartbeat_slots_) {
    consider(slot, "heartbeat");
  }
  return {std::chrono::nanoseconds(max_age_ns), worker};
}

void Runtime::publishDiagnostics()
{
  std::lock_guard<std::mutex> lock(diagnostics_mutex_);
  publishDiagnosticsLocked();
}

void Runtime::publishDiagnosticsLocked()
{
  const auto state = connection_state_.load(std::memory_order_acquire);
  const auto worker_age = maxWorkerAge();
  const auto transport = publisher_transport_monitor_.snapshot();
  const std::string connection_state_name(magic_enum::enum_name(state));
  const bool worker_stalled = worker_age.max_age >= config_.worker_stall_threshold;

  if (worker_stalled) {
    if (!worker_stalled_logged_) {
      worker_stalled_logged_ = true;
      LogEvent(logger_, "worker_stalled")
        .field("worker", worker_age.worker)
        .field("age_seconds", formatSeconds(std::chrono::duration<double>(worker_age.max_age).count()))
        .error();
    }
  } else if (worker_stalled_logged_) {
    worker_stalled_logged_ = false;
    LogEvent(logger_, "worker_recovered")
      .field("max_worker_age_seconds", formatSeconds(std::chrono::duration<double>(worker_age.max_age).count()))
      .info();
  }

  std::string health_state = "healthy";
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "livekit_ros2_bridge: connection";
  status.hardware_id = "livekit";
  if (state == livekit::ConnectionState::Connected) {
    if (worker_stalled) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "Connected (worker stalled)";
      health_state = "worker_stalled";
    } else if (transport.failed) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "Connected (publisher transport failed)";
      health_state = "publisher_transport_failed";
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "Connected";
    }
  } else {
    // Intentionally keep health_state="healthy" when not Connected so the external watchdog
    // delegates disconnect/reconnect recovery to the internal ConnectionWatchdog (75s timeout)
    // instead of competing with it.
    status.level = diagnosticLevel(state);
    status.message = connection_state_name;
  }

  status.values.push_back(makeKeyValue("connection_state", connection_state_name));
  status.values.push_back(makeKeyValue("health_state", std::move(health_state)));
  status.values.push_back(
    makeKeyValue("max_worker_age_seconds", formatSeconds(std::chrono::duration<double>(worker_age.max_age).count())));
  status.values.push_back(
    makeKeyValue("publisher_transport_state", std::string(publisherTransportHealthName(transport.state))));

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = clock_->now();
  array.status.push_back(std::move(status));
  diagnostics_publisher_->publish(array);
}

}  // namespace livekit_ros2_bridge
