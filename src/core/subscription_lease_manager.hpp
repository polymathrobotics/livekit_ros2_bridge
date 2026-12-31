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
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "audio/stream_spec.hpp"
#include "core/access_policy.hpp"
#include "core/forwarding_lease.hpp"
#include "protocol/echo_once.hpp"
#include "protocol/subscriptions.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "utils/callback_gate.hpp"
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
  struct ResolvedDemand
  {
    SubscriptionTargetKind kind = SubscriptionTargetKind::Topic;
    std::string requested_name;
    std::string name;
    std::string key;
    std::string interface_type;
    std::optional<video::StreamSpec> video_spec;
    std::optional<audio::StreamSpec> audio_spec;
  };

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

  struct AcceptedHeartbeat
  {
    std::string requester_identity;
    Clock::time_point expiry;
    std::uint64_t admission_id = 0;
    std::optional<std::string> session_id;
    std::vector<std::variant<ResolvedDemand, SubscriptionErrorStatus>> demands;
    std::vector<UnsupportedSubscription> unsupported;
  };

  // Admission records all leases without waiting for publication. Completion may block on the SDK.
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
    std::uint64_t admission_id = 0;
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
    std::uint64_t lease_epoch = 0;
  };

  struct Target
  {
    // Admission can precede the first worker, so a missing subscription can also mean idle.
    std::map<std::string, Lease> leases;
    ForwardingLease forwarding;
    std::unique_ptr<Subscription> subscription;
    bool busy = false;  // A worker owns this key for creation, retry, or teardown outside the lock.

    // Increments whenever a lease is admitted after a gap so installed or in-flight publications
    // from an older epoch are not reused.
    std::uint64_t lease_epoch = 0;

    bool hasLiveSubscription() const
    {
      return subscription && subscription->lease_epoch == lease_epoch;
    }

    bool needsRetirement() const
    {
      // A heartbeat admitted after a gap may never reach a worker to retire the old publication.
      return !busy && (leases.empty() || (subscription && subscription->lease_epoch != lease_epoch));
    }

    void applyLeases(Clock::duration duration);
  };

  struct StatusSender
  {
    // All fields are guarded by the manager mutex.
    std::size_t workers = 0;  // One publisher and at most one waiter.
    bool sending = false;
    bool skipped = false;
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

  mutable std::mutex mutex_;
  std::condition_variable state_changed_;
  using Recipient = std::pair<std::string, std::optional<std::string>>;
  // Must remain node-based: reportHeartbeat holds iterators/references across unlocks and erases by iterator.
  std::map<Recipient, StatusSender> status_senders_;
  CallbackGate calls_;
  std::once_flag cleanup_;

  // Browser-tab scoped leases resolve anonymous heartbeats when LiveKit omits identity.
  std::unordered_map<std::string, SessionLease> session_leases_;

  // Completions older than the last prune cannot recreate an expired lease.
  Clock::time_point last_prune_ = Clock::time_point::min();
  std::uint64_t next_admission_id_ = 0;
  Subscriptions subscriptions_;

  // One throttle per log site, so a flood of one failure never hides another.
  EventThrottle invalid_heartbeat_throttle_{kLogThrottle};
  EventThrottle anonymous_heartbeat_throttle_{kLogThrottle};
  EventThrottle conflict_throttle_{kLogThrottle};
  EventThrottle unsupported_kind_throttle_{kLogThrottle};
  EventThrottle echo_once_send_failed_throttle_{kLogThrottle};
  EventThrottle status_skipped_throttle_{kLogThrottle};
  EventThrottle status_publish_failed_throttle_{kLogThrottle};

  Clock::time_point expiryCutoff(Clock::time_point now = Clock::now()) const;

  template <typename Predicate>
  bool waitWhileLive(std::unique_lock<std::mutex> & lock, Clock::time_point expiry, Predicate ready)
  {
    const auto wake = [&]() { return calls_.isClosed() || expiry <= expiryCutoff() || ready(); };
    if (heartbeat_lease_duration_ == Clock::duration::zero()) {
      state_changed_.wait(lock, wake);
    } else {
      // Newer renewals can prevent prune from ever waking this older report.
      state_changed_.wait_until(lock, expiry, wake);
    }
    return !calls_.isClosed() && expiry > expiryCutoff();
  }

  std::optional<SubscriptionHeartbeat> parseHeartbeat(
    const std::string & requester_identity, const std::vector<std::uint8_t> & payload);
  std::optional<std::string> resolveIdentity(
    const std::string & requester_identity,
    const std::optional<std::string> & session_id,
    Clock::time_point received_at);
  const video::StreamConfig & videoStreamConfig() const;
  const audio::StreamConfig & audioStreamConfig() const;
  video::StreamSpec resolveVideoSpec(
    SubscriptionTargetKind kind, const std::string & name, const std::string & interface_type) const;
  audio::StreamSpec resolveAudioSpec(SubscriptionTargetKind kind, const std::string & name) const;
  void pruneLeases();
  EchoOnceResult echoCachedMessage(
    SubscriptionTargetKind kind, const std::string & name, const std::string & requester_identity);
  void resolveDemandDelivery(ResolvedDemand & demand) const;
  Subscription createSubscription(const ResolvedDemand & demand, int interval_ms, const ForwardingLease & forwarding);
  std::optional<SubscriptionStatusEntry> ensure(const AcceptedHeartbeat & accepted, ResolvedDemand & demand);
  void releaseTargetLocked(Subscriptions::iterator it);
  SubscriptionStatus status(const Subscription & subscription) const;
  void reportHeartbeat(AcceptedHeartbeat & accepted);
  bool refreshStatusReport(const AcceptedHeartbeat & accepted, SubscriptionStatusReport & report) const;
  void appendUnsupportedStatus(
    SubscriptionStatusReport & report,
    const std::string & requester_identity,
    const UnsupportedSubscription & unsupported);
  void publishStatusReport(const std::string & requester_identity, const SubscriptionStatusReport & report);
};

}  // namespace livekit_ros2_bridge
