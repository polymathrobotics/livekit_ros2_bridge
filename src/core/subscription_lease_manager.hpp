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

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include "audio/stream_spec.hpp"
#include "core/access_policy.hpp"
#include "protocol/echo_once.hpp"
#include "protocol/subscriptions.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_timers_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "rclcpp/timer.hpp"
#include "utils/event_throttle.hpp"
#include "video/stream_spec.hpp"

namespace livekit_ros2_bridge
{

class DataTrackPublisher;
class PublishProbe;
class RoomConnection;
class TrackLanes;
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
  struct Subscription;

public:
  using Clock = std::chrono::steady_clock;
  using ExecutorSubmitter = std::function<void(std::function<void()> work)>;
  // Optional test seam called on the status worker when a report starts, with its wait deadline.
  using StatusSendStartHook = std::function<void(Clock::time_point deadline)>;

  SubscriptionLeaseManager(
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    RoomConnection & room_connection,
    AccessPolicy access_policy,
    const SubscriptionQosConfig * qos_config = nullptr,
    const video::StreamConfig * video_stream_config = nullptr,
    const audio::StreamConfig * audio_stream_config = nullptr,
    Clock::duration heartbeat_lease_duration = std::chrono::seconds(45),
    Clock::duration status_create_wait = std::chrono::seconds(3),
    StatusSendStartHook on_status_send_start = {});
  ~SubscriptionLeaseManager();

  // Runs lease expiry through the executor path shared with heartbeat handling.
  void startPruneTimer(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers,
    ExecutorSubmitter submit_to_executor);
  void handleHeartbeatPayload(const std::string & requester_identity, const std::vector<std::uint8_t> & payload);
  void pruneExpiredLeases();
  void shutdown();

  // Answers a client's "request a topic's last message" by dispatching the cached last
  // message to that one requester via a targeted byte stream. Returns Sent when a cached value
  // existed and was handed to the (non-blocking) sender, None otherwise (no subscription, no cache,
  // or a non-data delivery such as video). Must run on the ROS executor: it reads the shared
  // subscription map. The requester's own access is the RPC handler's responsibility, not this
  // method's — see RpcRouter::requestEchoOnce.
  EchoOnceResult dispatchEchoOnce(
    SubscriptionTargetKind kind, const std::string & name, const std::string & requester_identity);

private:
  // Sends status packets off the ROS executor, one latest-wins queue per requester session.
  class StatusOutbox;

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
    Runtime runtime;
  };

  struct ResolvedDemand
  {
    SubscriptionTargetKind kind = SubscriptionTargetKind::Topic;
    std::string name;
    std::string key;
    std::string interface_type;
    int preferred_interval_ms = 0;
    std::optional<video::StreamSpec> video_spec;
    std::optional<audio::StreamSpec> audio_spec;
  };

  using Subscriptions = std::unordered_map<std::string, Subscription>;

  // A data entry whose track was still being created when the report was built. The status task
  // fills in its track name and QoS once the create call settles, or leaves the placeholder.
  struct PendingTrack
  {
    std::size_t entry_index = 0U;
    std::string track_name;
    std::shared_ptr<PublishProbe> probe;
  };

  struct StatusDraft
  {
    SubscriptionStatusReport report;
    std::vector<PendingTrack> pending_tracks;
  };

  struct EnsuredStatus
  {
    SubscriptionStatus status;
    // Set while a data track create call is still in flight, with the name the track will get.
    std::shared_ptr<PublishProbe> probe;
    std::string track_name;
  };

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
  Clock::duration heartbeat_lease_duration_;
  Clock::duration status_create_wait_;
  std::shared_ptr<TrackLanes> track_lanes_;
  std::shared_ptr<StatusOutbox> status_outbox_;

  std::atomic<bool> is_shutdown_{false};
  rclcpp::TimerBase::SharedPtr prune_timer_;

  // Browser-tab scoped leases resolve anonymous heartbeats when LiveKit omits identity.
  std::unordered_map<std::string, SessionLease> session_leases_;

  // Canonical target (`kind:name`) to the data or video runtime shared by live requesters.
  Subscriptions subscriptions_;

  // One throttle per log site, so a flood of one failure never hides another. Every site runs on the ROS
  // executor through RosExecutorQueue, one drain at a time.
  EventThrottle invalid_heartbeat_throttle_{kLogThrottle};
  EventThrottle anonymous_heartbeat_throttle_{kLogThrottle};
  EventThrottle conflict_throttle_{kLogThrottle};
  EventThrottle unsupported_kind_throttle_{kLogThrottle};
  EventThrottle echo_once_send_failed_throttle_{kLogThrottle};

  void handleHeartbeat(const std::string & requester_identity, const SubscriptionHeartbeat & heartbeat);
  std::optional<std::string> resolveIdentity(
    const std::string & requester_identity, const std::optional<std::string> & session_id);
  void renewSessionLease(
    const std::string & requester_identity, const std::optional<std::string> & session_id, Clock::time_point expiry);
  void pruneSessionLeases(Clock::time_point now);
  const video::StreamConfig & videoStreamConfig() const;
  const audio::StreamConfig & audioStreamConfig() const;
  video::StreamSpec resolveVideoSpec(
    SubscriptionTargetKind kind, const std::string & name, const std::string & interface_type) const;
  audio::StreamSpec resolveAudioSpec(SubscriptionTargetKind kind, const std::string & name) const;
  ResolvedDemand resolveDemand(const SubscriptionDemand & demand) const;
  void resolveDemandDelivery(ResolvedDemand & demand) const;
  EnsuredStatus create(const ResolvedDemand & demand, const std::string & requester_identity, const Lease & lease);
  EnsuredStatus renew(Subscription & subscription, const std::string & requester_identity, const Lease & lease);
  EnsuredStatus ensure(const std::string & requester_identity, const ResolvedDemand & demand, Clock::time_point expiry);
  SubscriptionStatus status(const Subscription & subscription) const;
  StatusDraft createStatusReport(
    const SubscriptionHeartbeat & heartbeat, const std::string & requester_identity, Clock::time_point expiry);
  void appendDemandStatus(
    StatusDraft & draft,
    const std::string & requester_identity,
    const SubscriptionDemand & demand,
    Clock::time_point expiry);
  void appendUnsupportedStatus(
    SubscriptionStatusReport & report,
    const std::string & requester_identity,
    const UnsupportedSubscription & unsupported);
  void publishStatusReport(
    const std::string & requester_identity,
    const std::optional<std::string> & session_id,
    Clock::time_point deadline,
    StatusDraft draft);

  void pruneLeases(Clock::time_point now);
};

}  // namespace livekit_ros2_bridge
