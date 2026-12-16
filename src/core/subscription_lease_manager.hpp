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
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include "audio/stream_spec.hpp"
#include "core/access_policy.hpp"
#include "protocol/echo_once.hpp"
#include "protocol/subscriptions.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "utils/event_throttle.hpp"
#include "video/stream_spec.hpp"

namespace livekit_ros2_bridge
{

class DataTrackPublisher;
class LeaseDeadline;
class RoomConnection;
struct SubscriptionQosConfig;

namespace video
{
class TrackPublisher;
}  // namespace video

namespace audio
{
class TrackPublisher;
}  // namespace audio

// Maintains per-requester leases for shared publishers and reports subscription status.
class SubscriptionLeaseManager final
{
  struct ResolvedDemand
  {
    SubscriptionTargetKind kind = SubscriptionTargetKind::Topic;
    std::string name;
    std::string key;
    std::shared_ptr<LeaseDeadline> deadline;
    std::string interface_type;
    int preferred_interval_ms = 0;
    std::optional<video::StreamSpec> video_spec;
    std::optional<audio::StreamSpec> audio_spec;
  };

  using Request = std::variant<ResolvedDemand, SubscriptionErrorStatus>;

public:
  using Clock = std::chrono::steady_clock;
  using NowProvider = std::function<Clock::time_point()>;
  static constexpr auto kHeartbeatLeaseDuration = std::chrono::seconds(45);

  SubscriptionLeaseManager(
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    RoomConnection & room_connection,
    AccessPolicy access_policy,
    const SubscriptionQosConfig * qos_config = nullptr,
    const video::StreamConfig * video_stream_config = nullptr,
    const audio::StreamConfig * audio_stream_config = nullptr,
    NowProvider now = Clock::now);
  ~SubscriptionLeaseManager();

  struct Heartbeat
  {
    Clock::time_point received_at;
    std::string requester;
    std::optional<std::string> session_id;
    std::vector<Request> demands;
    std::vector<UnsupportedSubscription> unsupported;
  };

  // Admission updates live deadlines without doing graph lookups or waiting for the SDK.
  std::optional<Heartbeat> admitHeartbeat(
    const std::string & requester_identity, const std::vector<std::uint8_t> & payload, Clock::time_point received_at);
  void processHeartbeat(Heartbeat heartbeat);
  void handleHeartbeatPayload(
    const std::string & requester_identity,
    const std::vector<std::uint8_t> & payload,
    Clock::time_point received_at = Clock::now());
  void pruneExpiredLeases(Clock::time_point now = Clock::now());
  void shutdown();

  // Dispatches the cached last message to one requester via a targeted byte stream.
  // Returns Sent when a cached value existed and was handed to the non-blocking sender, None otherwise.
  // Requester access is the RPC handler's responsibility, not this method's.
  EchoOnceResult dispatchEchoOnce(
    SubscriptionTargetKind kind, const std::string & name, const std::string & requester_identity);

private:
  struct SessionLease
  {
    std::string requester_identity;
    Clock::time_point expiry;
  };

  struct Lease
  {
    int preferred_interval_ms = 0;
    Clock::time_point expiry;
  };

  using DataPublisher = std::shared_ptr<DataTrackPublisher>;
  using VideoPublisher = std::shared_ptr<video::TrackPublisher>;
  using AudioPublisher = std::shared_ptr<audio::TrackPublisher>;
  using Runtime = std::variant<DataPublisher, VideoPublisher, AudioPublisher>;

  struct Subscription
  {
    SubscriptionTargetKind kind = SubscriptionTargetKind::Topic;
    std::string name;
    std::string interface_type;
    std::map<std::string, Lease> leases;
    std::shared_ptr<LeaseDeadline> deadline;
    Runtime runtime;
  };

  using Subscriptions = std::unordered_map<std::string, std::unique_ptr<Subscription>>;

  static constexpr auto kLogThrottle = std::chrono::seconds(5);
  static int minimumIntervalMs(const std::map<std::string, Lease> & leases);

  rclcpp::node_interfaces::NodeInterfaces<
    rclcpp::node_interfaces::NodeParametersInterface,
    rclcpp::node_interfaces::NodeTopicsInterface,
    rclcpp::node_interfaces::NodeGraphInterface>
    node_interfaces_;
  RoomConnection & room_connection_;
  AccessPolicy access_policy_;
  const SubscriptionQosConfig * qos_config_;
  const video::StreamConfig * video_stream_config_;
  const audio::StreamConfig * audio_stream_config_;
  NowProvider now_;

  // Guards the maps, active calls, and shutdown flags.
  mutable std::mutex mutex_;
  std::condition_variable state_changed_;
  std::condition_variable shutdown_changed_;
  // Admitted calls refuse while shutdown_started_ && !shutdown_complete_, then drain.
  bool shutdown_started_ = false;
  bool shutdown_complete_ = false;
  std::size_t active_calls_ = 0U;

  // Browser-tab scoped leases resolve anonymous heartbeats when LiveKit omits identity.
  std::unordered_map<std::string, SessionLease> session_leases_;

  // Queued demands and their publishers share one deadline per continuous lease.
  // Weak references avoid retaining rejected or abandoned requests.
  std::unordered_map<std::string, std::weak_ptr<LeaseDeadline>> deadlines_;

  // A null entry reserves a target while a caller creates, republishes, or destroys its
  // publisher outside the lock. Only that caller may fill or erase the entry.
  Subscriptions subscriptions_;

  // One throttle per log site, so a flood of one failure never hides another.
  EventThrottle invalid_heartbeat_throttle_{kLogThrottle};
  EventThrottle anonymous_heartbeat_throttle_{kLogThrottle};
  EventThrottle conflict_throttle_{kLogThrottle};
  EventThrottle unsupported_kind_throttle_{kLogThrottle};
  EventThrottle echo_once_send_failed_throttle_{kLogThrottle};
  EventThrottle status_publish_failed_throttle_{kLogThrottle};

  bool beginActiveCall();
  void endActiveCall();
  std::optional<std::string> resolveAndRenewSession(
    const std::string & requester_identity,
    const std::optional<std::string> & session_id,
    Clock::time_point received_at,
    Clock::time_point expiry);
  const video::StreamConfig & videoStreamConfig() const;
  const audio::StreamConfig & audioStreamConfig() const;
  video::StreamSpec resolveVideoSpec(
    SubscriptionTargetKind kind, const std::string & name, const std::string & interface_type) const;
  audio::StreamSpec resolveAudioSpec(SubscriptionTargetKind kind, const std::string & name) const;
  Request admitDemand(const SubscriptionDemand & demand, Clock::time_point received_at);
  void resolveDemandDelivery(ResolvedDemand & demand) const;
  Subscription createSubscription(
    const ResolvedDemand & demand, const std::string & requester_identity, const Lease & lease);
  std::optional<SubscriptionStatus> ensure(
    const std::string & requester_identity, ResolvedDemand & demand, Clock::time_point expiry);
  SubscriptionStatus status(const Subscription & subscription) const;
  void appendUnsupportedStatus(
    SubscriptionStatusReport & report,
    const std::string & requester_identity,
    const UnsupportedSubscription & unsupported);
  void publishStatusReport(
    const std::string & requester_identity,
    const std::optional<std::string> & session_id,
    const SubscriptionStatusReport & report);
};

}  // namespace livekit_ros2_bridge
