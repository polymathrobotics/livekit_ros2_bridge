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
#include <future>
#include <memory>
#include <mutex>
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

namespace livekit_ros2_bridge
{

namespace
{

constexpr auto kDiagnosticsPeriod = std::chrono::milliseconds(1000);
constexpr auto kPruneInterval = std::chrono::seconds(1);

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

}  // namespace

Runtime::Runtime(
  Runtime::NodeInterfaces interfaces,
  std::unique_ptr<RoomConnection> connection,
  RuntimeConfig config,
  SubscriptionLeaseManager::Clock::duration heartbeat_lease_duration)
: context_(interfaces.get_node_base_interface()->get_context())
, clock_(interfaces.get_node_clock_interface()->get_clock())
, logger_(interfaces.get_node_logging_interface()->get_logger())
, config_(std::move(config))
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
  watchdog_.beginShutdown(context_);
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
  heartbeat_tasks_ = {};
  prune_task_ = {};
  ros_topic_publisher_.shutdown();
  // Destroy the audio output manager before the room stops: it flips every
  // reader's stop flag and closes the streams so no reader thread outlives
  // this Runtime.
  audio_output_manager_.reset();
  room_connection_->stop();
  // Final publisher release can wait on another context's ROS lifecycle operation.
  diagnostics_publisher_.reset();
  watchdog_.stop();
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

// Unpublishing can need the same SDK workers that are waiting for ROS service replies.
void Runtime::startPrune()
{
  if (prune_task_.valid() && prune_task_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    return;
  }
  if (subscription_lease_manager_.needsPrune()) {
    prune_task_ = std::async(std::launch::async, [this]() {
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
  for (auto & task : heartbeat_tasks_) {
    if (!task.valid() || task.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      task = std::async(std::launch::async, [this, heartbeat = std::move(heartbeat)]() mutable {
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
      .field("limit", heartbeat_tasks_.size())
      .field("count", count)
      .warn();
  }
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
