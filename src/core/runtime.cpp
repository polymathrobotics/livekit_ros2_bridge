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

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "audio/audio_output_manager.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "livekit/remote_participant.h"
#include "livekit/room_event_types.h"
#include "protocol/constants.hpp"
#include "rclcpp/create_publisher.hpp"
#include "rclcpp/create_timer.hpp"
#include "utils/log_event.hpp"
#include "utils/scope_exit.hpp"

namespace livekit_ros2_bridge
{

namespace
{

constexpr auto kDiagnosticsPeriod = std::chrono::milliseconds(1000);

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

template <typename Callback>
void runGuardedCallback(
  const rclcpp::Logger & logger, EventThrottle & throttle, const char * event_name, Callback && callback)
{
  try {
    callback();
  } catch (...) {
    const std::size_t pending = throttle.record();
    if (pending == 0U) {
      return;
    }

    LogEvent(logger, event_name).fieldException("error", std::current_exception()).field("count", pending).error();
  }
}

}  // namespace

// LiveKit can block a publish until the SDK callback returns. A late operation
// owns everything the manager borrows and never refers back to Runtime.
struct Runtime::LeaseState : std::enable_shared_from_this<LeaseState>
{
  LeaseState(
    NodeInterfaces interfaces,
    std::unique_ptr<RoomConnection> connection,
    RuntimeConfig runtime_config,
    SubscriptionLeaseManager::Clock::duration duration)
  : nodes(std::move(interfaces))
  , config(std::move(runtime_config))
  , room(std::move(connection))
  , manager(
      nodes.get_node_parameters_interface(),
      nodes.get_node_topics_interface(),
      nodes.get_node_graph_interface(),
      *room,
      config.access_policy,
      &config.subscription_qos,
      &config.video_stream,
      &config.audio_stream,
      duration)
  {}

  // Bound outstanding SDK calls even if the server never responds. The timer
  // has its own allowance so a burst of reports cannot prevent expiry.
  template <typename Callback>
  void launch(
    std::atomic<std::size_t> & active,
    std::size_t limit,
    EventThrottle & throttle,
    const char * event,
    Callback callback)
  {
    if (active.fetch_add(1) >= limit) {
      --active;
      if (const auto count = throttle.record()) {
        LogEvent(nodes.get_node_logging_interface()->get_logger(), event)
          .field("reason", "too_many_in_flight")
          .field("limit", limit)
          .field("count", count)
          .warn();
      }
      return;
    }
    try {
      std::thread([self = shared_from_this(), &active, &throttle, event, callback = std::move(callback)]() mutable {
        const ScopeExit release([&active]() { --active; });
        runGuardedCallback(
          self->nodes.get_node_logging_interface()->get_logger(), throttle, event, [&]() { callback(self->manager); });
      }).detach();
    } catch (...) {
      --active;
      throw;
    }
  }

  NodeInterfaces nodes;
  RuntimeConfig config;
  std::unique_ptr<RoomConnection> room;
  SubscriptionLeaseManager manager;
  EventThrottle prune_failed{kLogThrottle};
  EventThrottle heartbeat_failed{kLogThrottle};
  // Slots stay occupied across component reloads if the SDK never returns.
  inline static std::atomic<std::size_t> prunes{0};
  inline static std::atomic<std::size_t> heartbeats{0};
};

Runtime::Runtime(
  Runtime::NodeInterfaces interfaces,
  std::unique_ptr<RoomConnection> connection,
  RuntimeConfig config,
  SubscriptionLeaseManager::Clock::duration heartbeat_lease_duration)
: clock_(interfaces.get_node_clock_interface()->get_clock())
, logger_(interfaces.get_node_logging_interface()->get_logger())
, leases_(std::make_shared<LeaseState>(interfaces, std::move(connection), std::move(config), heartbeat_lease_duration))
, ros_topic_publisher_(
    interfaces.get_node_topics_interface(), interfaces.get_node_graph_interface(), leases_->config.access_policy)
, ros_service_caller_(
    interfaces.get_node_base_interface(),
    interfaces.get_node_graph_interface(),
    interfaces.get_node_waitables_interface(),
    leases_->config.rpc.service_call_default_timeout)
, rpc_router_(
    interfaces.get_node_graph_interface(),
    leases_->config.access_policy,
    ros_service_caller_,
    leases_->manager,
    makeCapabilityFeatures(leases_->config))
, watchdog_(leases_->config.watchdog, logger_)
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
  leases_->manager.startPruneTimer(
    interfaces.get_node_base_interface(), interfaces.get_node_timers_interface(), [this, gate = callback_gate_]() {
      (void)gate->run([this]() {
        runGuardedCallback(logger_, leases_->prune_failed, "subscription_prune_failed", [this]() {
          if (leases_->manager.needsPrune()) {
            // Continue pruning unrelated targets while an earlier unpublish is stalled.
            constexpr std::size_t kMaxPruneCalls = 4;
            leases_->launch(
              LeaseState::prunes,
              kMaxPruneCalls,
              leases_->prune_failed,
              "subscription_prune_failed",
              [](auto & manager) { manager.pruneExpiredLeases(); });
          }
        });
      });
    });

  // Created only when a sink is configured, so an unconfigured bridge ignores track events.
  if (!leases_->config.audio_output.sink_fragment.empty()) {
    audio_output_manager_ =
      std::make_unique<audio::AudioOutputManager>(*leases_->room, leases_->config.audio_output.sink_fragment);
    LogEvent(logger_, "audio_out_enabled").info();
  }

  diagnostics_publisher_ =
    rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(interfaces, "/diagnostics", rclcpp::QoS(10));
  diagnostics_timer_ = rclcpp::create_wall_timer(
    kDiagnosticsPeriod,
    [this, gate = callback_gate_]() { (void)gate->run([this]() { publishDiagnostics(); }); },
    nullptr,
    interfaces.get_node_base_interface().get(),
    interfaces.get_node_timers_interface().get());

  const bool rpcs_registered = rpc_router_.registerRpcs(*leases_->room);
  if (!rpcs_registered) {
    throw std::runtime_error("Failed to register required RPC methods");
  }

  leases_->room->start(leases_->config.livekit, makeRoomCallbacks());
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
  rpc_router_.beginShutdown();
  leases_->manager.beginShutdown();
  LogEvent(logger_, "node_shutdown_start").info();
  ros_service_caller_.shutdown();
  diagnostics_timer_.reset();
  callback_gate_->waitForIdle();
  rpc_router_.waitForHandlers();
  // Normally retire tracks before disconnect. If an SDK call stalls, stopping
  // the room must still be able to cancel it. No worker captures this Runtime.
  constexpr auto kLeaseShutdownGrace = std::chrono::milliseconds(250);
  try {
    std::packaged_task<void()> retire([leases = leases_]() { leases->manager.shutdown(); });
    auto done = retire.get_future();
    std::thread(std::move(retire)).detach();
    if (done.wait_for(kLeaseShutdownGrace) == std::future_status::ready) {
      done.get();
    } else {
      LogEvent(logger_, "subscription_shutdown_timeout").warn();
    }
  } catch (...) {
    LogEvent(logger_, "subscription_shutdown_failed").fieldException("error", std::current_exception()).error();
  }
  ros_topic_publisher_.shutdown();
  // Destroy the audio output manager before the room stops: it flips every
  // reader's stop flag and closes the streams so no reader thread outlives
  // this Runtime.
  audio_output_manager_.reset();
  leases_->room->stop();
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
      runGuardedCallback(logger_, packet_handler_failed_throttle_, "livekit_packet_handler_failed", [this, &event]() {
        onUserPacketReceived(event);
      });
    });
  };
  callbacks.on_participant_disconnected = [this, gate](const livekit::ParticipantDisconnectedEvent & event) {
    (void)gate->run([this, &event]() {
      runGuardedCallback(
        logger_,
        participant_disconnected_failed_throttle_,
        "livekit_participant_disconnected_failed",
        [this, &event]() {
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
    // Renew in receipt order. Only the SDK-dependent work may finish out of order.
    if (auto accepted = leases_->manager.acceptHeartbeat(requester, event.data)) {
      constexpr std::size_t kMaxHeartbeatCalls = 64;
      leases_->launch(
        LeaseState::heartbeats,
        kMaxHeartbeatCalls,
        leases_->heartbeat_failed,
        "livekit_packet_handler_failed",
        [heartbeat = std::move(*accepted)](auto & manager) mutable {
          manager.completeHeartbeat(std::move(heartbeat));
        });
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

void Runtime::onConnectionStateChanged(livekit::ConnectionState state)
{
  watchdog_.onStateChanged(state);
  connection_state_ = state;
  LogEvent(logger_, "connection_state_changed").fieldEnum("state", state).info();
  publishDiagnostics();
}

void Runtime::publishDiagnostics()
{
  const auto state = connection_state_.load();

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = diagnosticLevel(state);
  status.name = "livekit_ros2_bridge: connection";
  status.message = std::string(magic_enum::enum_name(state));
  status.hardware_id = "livekit";

  diagnostic_msgs::msg::KeyValue connection_state;
  connection_state.key = "connection_state";
  connection_state.value = status.message;
  status.values.push_back(std::move(connection_state));

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = clock_->now();
  array.status.push_back(std::move(status));
  diagnostics_publisher_->publish(array);
}

}  // namespace livekit_ros2_bridge
