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
public:
  using Clock = std::chrono::steady_clock;
  static constexpr auto kDefaultLeaseDuration = std::chrono::seconds(45);

  SubscriptionLeaseManager(
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    RoomConnection & room_connection,
    AccessPolicy access_policy,
    const SubscriptionQosConfig * qos_config = nullptr,
    const video::StreamConfig * video_stream_config = nullptr,
    const audio::StreamConfig * audio_stream_config = nullptr,
    Clock::duration heartbeat_lease_duration = kDefaultLeaseDuration);
  ~SubscriptionLeaseManager();

  // Creates the prune timer and invokes run_prune on each tick.
  void startPruneTimer(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers,
    std::function<void()> run_prune);

  struct AcceptedHeartbeat
  {
    std::string requester_identity;
    SubscriptionHeartbeat heartbeat;
    Clock::time_point expiry;
  };

  // Admission renews existing leases without waiting for publication. Completion may block on the SDK.
  std::optional<AcceptedHeartbeat> acceptHeartbeat(
    const std::string & requester_identity, const std::vector<std::uint8_t> & payload);
  void completeHeartbeat(AcceptedHeartbeat heartbeat);
  void handleHeartbeatPayload(const std::string & requester_identity, const std::vector<std::uint8_t> & payload);
  bool needsPrune() const;
  void pruneExpiredLeases();
  void beginShutdown();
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
    Runtime runtime;
  };

  struct Target
  {
    // Leases stay visible to admission and pruning while a publisher is being created or retried.
    std::map<std::string, Lease> leases;
    std::unique_ptr<Subscription> subscription;

    void renew(const std::string & requester_identity, Lease lease);
    void applyInterval() const;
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

  using Subscriptions = std::unordered_map<std::string, Target>;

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

  // Guards the maps, active calls, and shutdown flags.
  mutable std::mutex mutex_;
  std::condition_variable state_changed_;
  std::condition_variable shutdown_changed_;
  bool shutdown_started_ = false;
  bool cleanup_started_ = false;
  bool shutdown_complete_ = false;
  std::size_t active_calls_ = 0U;
  rclcpp::TimerBase::SharedPtr prune_timer_;

  // Browser-tab scoped leases resolve anonymous heartbeats when LiveKit omits identity.
  std::unordered_map<std::string, SessionLease> session_leases_;

  // A null subscription reserves its key for creation, retry, or teardown outside the lock.
  // Completions older than the last prune cannot recreate an expired lease.
  Clock::time_point last_prune_ = Clock::time_point::min();
  Subscriptions subscriptions_;

  // One throttle per log site, so a flood of one failure never hides another.
  EventThrottle invalid_heartbeat_throttle_{kLogThrottle};
  EventThrottle anonymous_heartbeat_throttle_{kLogThrottle};
  EventThrottle conflict_throttle_{kLogThrottle};
  EventThrottle unsupported_kind_throttle_{kLogThrottle};
  EventThrottle echo_once_send_failed_throttle_{kLogThrottle};
  EventThrottle status_publish_failed_throttle_{kLogThrottle};

  Clock::time_point expiryCutoff() const;
  bool beginActiveCall();
  void endActiveCall();
  std::optional<SubscriptionHeartbeat> parseHeartbeat(
    const std::string & requester_identity, const std::vector<std::uint8_t> & payload);
  std::optional<std::string> resolveIdentity(
    const std::string & requester_identity,
    const std::optional<std::string> & session_id,
    Clock::time_point received_at);
  void renewSessionLease(
    const std::string & requester_identity, const std::optional<std::string> & session_id, Clock::time_point expiry);
  const video::StreamConfig & videoStreamConfig() const;
  const audio::StreamConfig & audioStreamConfig() const;
  video::StreamSpec resolveVideoSpec(
    SubscriptionTargetKind kind, const std::string & name, const std::string & interface_type) const;
  audio::StreamSpec resolveAudioSpec(SubscriptionTargetKind kind, const std::string & name) const;
  ResolvedDemand resolveDemand(const SubscriptionDemand & demand) const;
  void resolveDemandDelivery(ResolvedDemand & demand) const;
  Subscription createSubscription(const ResolvedDemand & demand, int interval_ms);
  SubscriptionStatus ensure(const std::string & requester_identity, ResolvedDemand demand, Clock::time_point expiry);
  SubscriptionStatus status(const Subscription & subscription) const;
  SubscriptionStatusReport createStatusReport(
    const SubscriptionHeartbeat & heartbeat, const std::string & requester_identity, Clock::time_point expiry);
  void appendDemandStatus(
    SubscriptionStatusReport & report,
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
    const SubscriptionStatusReport & report);
};

}  // namespace livekit_ros2_bridge
