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

#include "core/subscription_lease_manager.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "audio/stream_spec.hpp"
#include "audio/track_publisher.hpp"
#include "core/data_track_publisher.hpp"
#include "core/lease_deadline.hpp"
#include "core/room_connection.hpp"
#include "protocol/constants.hpp"
#include "protocol/subscriptions_json.hpp"
#include "protocol/validation_error.hpp"
#include "rclcpp/logging.hpp"
#include "ros_interfaces/graph_lookup.hpp"
#include "utils/log_event.hpp"
#include "utils/scope_exit.hpp"
#include "utils/trim.hpp"
#include "video/stream_spec.hpp"
#include "video/track_publisher.hpp"

namespace livekit_ros2_bridge
{

namespace
{

const auto kLogger = rclcpp::get_logger("livekit_ros2_bridge.subscription_lease_manager");
constexpr const char * kLeaseExpiredReason = "lease_expired";
constexpr const char * kShutdownError = "Subscription registry is shut down.";

const video::StreamConfig & defaultStreamConfig()
{
  static const video::StreamConfig kDefaultConfig = video::makeDefaultConfig();
  return kDefaultConfig;
}

const audio::StreamConfig & defaultAudioStreamConfig()
{
  static const audio::StreamConfig kDefaultConfig = audio::makeDefaultConfig();
  return kDefaultConfig;
}

const char * targetKindKeyPrefix(SubscriptionTargetKind kind)
{
  switch (kind) {
    case SubscriptionTargetKind::Topic:
      return "topic";
    case SubscriptionTargetKind::OtherVideo:
      return "other_video";
    case SubscriptionTargetKind::OtherAudio:
      return "other_audio";
  }

  throw std::invalid_argument("subscription target kind is invalid");
}

std::string makeKey(SubscriptionTargetKind kind, const std::string & name)
{
  const auto label = targetKindKeyPrefix(kind);
  std::string key;
  key.reserve(std::char_traits<char>::length(label) + 1U + name.size());
  key.append(label);
  key.push_back(':');
  key.append(name);
  return key;
}

std::string resolveName(
  const rclcpp::node_interfaces::NodeTopicsInterface & topics, SubscriptionTargetKind kind, const std::string & name)
{
  if (kind == SubscriptionTargetKind::Topic) {
    return topics.resolve_topic_name(trim(name));
  }

  if (kind == SubscriptionTargetKind::OtherVideo || kind == SubscriptionTargetKind::OtherAudio) {
    return trim(name);
  }

  return name;
}

template <typename LeaseMap>
bool removeExpiredLeases(LeaseMap & leases, SubscriptionLeaseManager::Clock::time_point now)
{
  const auto before = leases.size();
  for (auto it = leases.begin(); it != leases.end();) {
    if (it->second.expiry <= now) {
      it = leases.erase(it);
    } else {
      ++it;
    }
  }
  return leases.size() != before;
}

}  // namespace

SubscriptionLeaseManager::SubscriptionLeaseManager(
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
  RoomConnection & room_connection,
  AccessPolicy access_policy,
  const SubscriptionQosConfig * qos_config,
  const video::StreamConfig * video_stream_config,
  const audio::StreamConfig * audio_stream_config,
  NowProvider now)
: node_interfaces_(std::move(parameters), std::move(topics), std::move(graph))
, room_connection_(room_connection)
, access_policy_(std::move(access_policy))
, qos_config_(qos_config)
, video_stream_config_(video_stream_config)
, audio_stream_config_(audio_stream_config)
, now_(std::move(now))
{}

SubscriptionLeaseManager::~SubscriptionLeaseManager()
{
  shutdown();
}

bool SubscriptionLeaseManager::beginActiveCall()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (shutdown_started_ && !shutdown_complete_) {
    return false;
  }
  ++active_calls_;
  return true;
}

void SubscriptionLeaseManager::endActiveCall()
{
  std::lock_guard<std::mutex> lock(mutex_);
  --active_calls_;
  if (active_calls_ == 0U) {
    shutdown_changed_.notify_all();
  }
}

void SubscriptionLeaseManager::handleHeartbeatPayload(
  const std::string & requester_identity, const std::vector<std::uint8_t> & payload, Clock::time_point received_at)
{
  if (auto admitted = admitHeartbeat(requester_identity, payload, received_at)) {
    processHeartbeat(std::move(*admitted));
  }
}

std::optional<SubscriptionLeaseManager::Heartbeat> SubscriptionLeaseManager::admitHeartbeat(
  const std::string & requester_identity, const std::vector<std::uint8_t> & payload, Clock::time_point received_at)
{
  if (!beginActiveCall()) {
    return std::nullopt;
  }
  ScopeExit finish([this]() { endActiveCall(); });

  std::optional<SubscriptionHeartbeat> heartbeat;
  try {
    heartbeat = protocol::subscriptions::parse(payload);
  } catch (const std::exception & exc) {
    const std::size_t pending = invalid_heartbeat_throttle_.record();
    if (pending == 0U) {
      return std::nullopt;
    }

    LogEvent event(kLogger, "livekit_packet_rejected");
    event.field("reason", "invalid_heartbeat").fieldOr("requester_identity", requester_identity);
    if (const auto * validation = dynamic_cast<const protocol::ValidationError *>(&exc); validation != nullptr) {
      event.field("request_field", validation->field());
    }
    event.fieldQuoted("error", exc.what()).field("count", pending).warn();
    return std::nullopt;
  }

  const auto expiry = received_at + kHeartbeatLeaseDuration;
  auto requester = resolveAndRenewSession(requester_identity, heartbeat->session_id, received_at, expiry);
  if (!requester) {
    return std::nullopt;
  }

  Heartbeat result{
    received_at, std::move(*requester), std::move(heartbeat->session_id), {}, std::move(heartbeat->unsupported)};
  result.demands.reserve(heartbeat->demands.size());
  for (const auto & demand : heartbeat->demands) {
    result.demands.emplace_back(admitDemand(demand, received_at));
  }
  return result;
}

std::optional<std::string> SubscriptionLeaseManager::resolveAndRenewSession(
  const std::string & requester_identity,
  const std::optional<std::string> & session_id,
  Clock::time_point received_at,
  Clock::time_point expiry)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (now_() >= expiry) {
    return std::nullopt;
  }
  auto it = session_id.has_value() ? session_leases_.find(*session_id) : session_leases_.end();
  if (it != session_leases_.end() && it->second.expiry <= received_at) {
    session_leases_.erase(it);
    it = session_leases_.end();
  }

  if (it == session_leases_.end()) {
    if (requester_identity.empty()) {
      if (const std::size_t pending = anonymous_heartbeat_throttle_.record(); pending > 0U) {
        LogEvent(kLogger, "heartbeat_dropped")
          .field("reason", "anonymous_requester_without_resolvable_client_session")
          .fieldOr("session_id", session_id, "<absent>")
          .field("count", pending)
          .warn();
      }

      return std::nullopt;
    }

    if (session_id && !shutdown_started_) {
      session_leases_.emplace(*session_id, SessionLease{requester_identity, expiry});
    }
    return requester_identity;
  }

  if (!requester_identity.empty() && it->second.requester_identity != requester_identity) {
    if (const std::size_t pending = conflict_throttle_.record(); pending > 0U) {
      LogEvent(kLogger, "heartbeat_client_session_conflict")
        .field("requester_identity", requester_identity)
        .fieldOr("session_id", session_id, "<absent>")
        .field("existing_requester_identity", it->second.requester_identity)
        .field("count", pending)
        .warn();
    }

    return std::nullopt;
  }

  // A live session also authenticates a heartbeat when LiveKit omits the identity.
  if (!shutdown_started_) {
    it->second.expiry = std::max(it->second.expiry, expiry);
  }
  return it->second.requester_identity;
}

const video::StreamConfig & SubscriptionLeaseManager::videoStreamConfig() const
{
  return video_stream_config_ == nullptr ? defaultStreamConfig() : *video_stream_config_;
}

const audio::StreamConfig & SubscriptionLeaseManager::audioStreamConfig() const
{
  return audio_stream_config_ == nullptr ? defaultAudioStreamConfig() : *audio_stream_config_;
}

video::StreamSpec SubscriptionLeaseManager::resolveVideoSpec(
  SubscriptionTargetKind kind, const std::string & name, const std::string & interface_type) const
{
  switch (kind) {
    case SubscriptionTargetKind::Topic:
      return video::resolveRosTopicSpec(videoStreamConfig(), name, interface_type);
    case SubscriptionTargetKind::OtherVideo:
      return video::resolveOtherSourceSpec(videoStreamConfig(), name);
    case SubscriptionTargetKind::OtherAudio:
      throw std::invalid_argument("other audio is not a video stream request");
  }

  // All SubscriptionTargetKind enumerators are handled above; the switch cannot
  // fall through here, but GCC still requires a return path after the switch.
  throw std::logic_error("unreachable video stream request kind");
}

audio::StreamSpec SubscriptionLeaseManager::resolveAudioSpec(
  SubscriptionTargetKind kind, const std::string & name) const
{
  switch (kind) {
    case SubscriptionTargetKind::OtherAudio:
      return audio::resolveOtherSourceSpec(audioStreamConfig(), name);
    case SubscriptionTargetKind::Topic:
    case SubscriptionTargetKind::OtherVideo:
      throw std::invalid_argument("only other audio requests resolve to audio streams");
  }

  // All SubscriptionTargetKind enumerators are handled above; the switch cannot
  // fall through here, but GCC still requires a return path after the switch.
  throw std::logic_error("unreachable audio stream request kind");
}

SubscriptionLeaseManager::Request SubscriptionLeaseManager::admitDemand(
  const SubscriptionDemand & demand, Clock::time_point received_at)
{
  // A denied request must never extend the deadline of a shared track.
  if (demand.kind == SubscriptionTargetKind::Topic && !access_policy_.allows(AccessOperation::Subscribe, demand.name)) {
    return SubscriptionErrorStatus{
      demand.kind,
      demand.name,
      "",
      std::nullopt,
      SubscriptionErrorReason::Forbidden,
      "ROS topic '" + demand.name + "' not permitted."};
  }

  ResolvedDemand resolved;
  resolved.kind = demand.kind;
  resolved.preferred_interval_ms = std::max(demand.preferred_interval_ms.value_or(0), 0);
  try {
    resolved.name = resolveName(*node_interfaces_.get_node_topics_interface(), demand.kind, demand.name);
  } catch (const std::exception & exc) {
    return SubscriptionErrorStatus{
      demand.kind, demand.name, "", std::nullopt, SubscriptionErrorReason::NotFound, exc.what()};
  }
  resolved.key = makeKey(demand.kind, resolved.name);
  const auto expiry = received_at + kHeartbeatLeaseDuration;
  std::lock_guard<std::mutex> lock(mutex_);
  if (shutdown_started_) {
    return SubscriptionErrorStatus{
      demand.kind, demand.name, "", std::nullopt, SubscriptionErrorReason::NotFound, kShutdownError};
  }
  auto & latest = deadlines_[resolved.key];
  resolved.deadline = latest.lock();
  if (!resolved.deadline || !resolved.deadline->active(received_at)) {
    // A lease gap must never revive an old publisher's cached data.
    resolved.deadline = std::make_shared<LeaseDeadline>(expiry, now_);
    latest = resolved.deadline;
  } else {
    resolved.deadline->extend(expiry);
  }
  return resolved;
}

void SubscriptionLeaseManager::resolveDemandDelivery(ResolvedDemand & demand) const
{
  if (demand.kind == SubscriptionTargetKind::Topic) {
    const auto graph = node_interfaces_.get_node_graph_interface();
    demand.interface_type = ros_interfaces::requireSingleType(graph->get_topic_names_and_types(), demand.name, "topic");
    if (!video::classifyRosIngestMode(demand.interface_type).has_value()) {
      return;
    }
  }

  if (demand.kind == SubscriptionTargetKind::OtherAudio) {
    demand.audio_spec = resolveAudioSpec(demand.kind, demand.name);
    return;
  }

  demand.video_spec = resolveVideoSpec(demand.kind, demand.name, demand.interface_type);
}

void SubscriptionLeaseManager::processHeartbeat(Heartbeat heartbeat)
{
  const auto expiry = heartbeat.received_at + kHeartbeatLeaseDuration;
  if (now_() >= expiry || !beginActiveCall()) {
    return;
  }
  ScopeExit finish([this]() { endActiveCall(); });

  SubscriptionStatusReport report;
  report.session_id = heartbeat.session_id;
  report.lease_expiry = expiry;
  report.statuses.reserve(heartbeat.demands.size() + heartbeat.unsupported.size());
  for (auto & request : heartbeat.demands) {
    if (now_() >= expiry) {
      return;
    }
    if (auto * error = std::get_if<SubscriptionErrorStatus>(&request)) {
      report.statuses.emplace_back(std::move(*error));
      continue;
    }
    auto & demand = std::get<ResolvedDemand>(request);
    try {
      auto status = ensure(heartbeat.requester, demand, expiry);
      if (!status) {
        return;
      }
      report.statuses.emplace_back(std::move(*status));
    } catch (const std::exception & exc) {
      report.statuses.emplace_back(SubscriptionErrorStatus{
        demand.kind, demand.name, "", std::nullopt, SubscriptionErrorReason::NotFound, exc.what()});
    }
  }
  for (const auto & unsupported : heartbeat.unsupported) {
    if (now_() >= expiry) {
      return;
    }
    appendUnsupportedStatus(report, heartbeat.requester, unsupported);
  }
  publishStatusReport(heartbeat.requester, heartbeat.session_id, report);
}

void SubscriptionLeaseManager::appendUnsupportedStatus(
  SubscriptionStatusReport & report,
  const std::string & requester_identity,
  const UnsupportedSubscription & unsupported)
{
  // The entry is answered on the client-visible status channel; the bridge-side log is
  // derived from the same data so the operator view can never diverge from what the
  // client was told. Kind and name are raw client strings, so they are quoted and escaped.
  if (const std::size_t pending = unsupported_kind_throttle_.record(); pending > 0U) {
    LogEvent(kLogger, "unsupported_heartbeat_kind")
      .fieldQuoted("kind", unsupported.kind)
      .fieldOrQuoted("name", unsupported.name, "<absent>")
      .field("requester_identity", requester_identity)
      .field("count", pending)
      .warn();
  }

  report.statuses.emplace_back(SubscriptionErrorStatus{
    SubscriptionTargetKind::Topic,
    "",
    unsupported.kind,
    unsupported.name,
    SubscriptionErrorReason::UnsupportedKind,
    "This bridge does not support subscription kind '" + unsupported.kind + "'.",
  });
}

EchoOnceResult SubscriptionLeaseManager::dispatchEchoOnce(
  SubscriptionTargetKind kind, const std::string & name, const std::string & requester_identity)
{
  if (!beginActiveCall()) {
    return EchoOnceResult::None;
  }
  ScopeExit finish([this]() { endActiveCall(); });

  // Key off the canonically resolved name, exactly as subscriptions are keyed, so a request finds
  // the publisher another client's subscription created and cached.
  const auto topics = node_interfaces_.get_node_topics_interface();
  const auto key = makeKey(kind, resolveName(*topics, kind, name));
  std::optional<CachedMessage> snapshot;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutdown_started_) {
      return EchoOnceResult::None;
    }
    const auto it = subscriptions_.find(key);
    if (it == subscriptions_.end() || !it->second) {
      return EchoOnceResult::None;
    }

    // Only data deliveries carry a cache; video and other non-data runtimes never do.
    const auto * data_publisher_ptr = std::get_if<DataPublisher>(&it->second->runtime);
    if (data_publisher_ptr == nullptr) {
      return EchoOnceResult::None;
    }
    snapshot = (*data_publisher_ptr)->cachedMessage();
  }
  if (!snapshot.has_value()) {
    return EchoOnceResult::None;
  }

  try {
    // The send is non-blocking (fire-and-forget on a detached thread), so a later transfer failure
    // is logged inside the sender, not surfaced here. We report Sent the moment the cached bytes are
    // handed off. `name` carries the resolved ROS topic so the client's one handler can route it.
    room_connection_.sendByteStream(
      protocol::kEchoOnceTopic,
      /*name=*/snapshot->name,
      protocol::kCdrContentType,
      snapshot->cdr,
      requester_identity);
  } catch (const std::exception & exc) {
    // The dispatch failed synchronously (e.g. the room dropped between lookup and send). Report None
    // so the client's retry loop tries again rather than assuming a delivery that never left.
    if (const std::size_t pending = echo_once_send_failed_throttle_.record(); pending > 0U) {
      LogEvent(kLogger, "echo_once_send_failed")
        .field("resource", snapshot->name)
        .field("requester_identity", requester_identity)
        .fieldQuoted("error", exc.what())
        .field("count", pending)
        .warn();
    }
    return EchoOnceResult::None;
  }

  return EchoOnceResult::Sent;
}

void SubscriptionLeaseManager::publishStatusReport(
  const std::string & requester_identity,
  const std::optional<std::string> & session_id,
  const SubscriptionStatusReport & report)
{
  // Use the same instant to check the deadline and report the remaining lease.
  const auto now = now_();
  if (report.statuses.empty() || (report.lease_expiry && now >= *report.lease_expiry)) {
    return;
  }

  const std::string body = protocol::subscriptions::serialize(report, now);
  const std::vector<std::uint8_t> payload(body.begin(), body.end());
  const std::vector<std::string> destinations{requester_identity};
  if (report.lease_expiry && now_() >= *report.lease_expiry) {
    return;
  }

  try {
    room_connection_.publishData(payload, true, destinations, protocol::kStatusTopic);
  } catch (const std::exception & exc) {
    const std::size_t pending = status_publish_failed_throttle_.record();
    if (pending == 0U) {
      return;
    }

    LogEvent(kLogger, "subscription_status_publish_failed")
      .field("requester_identity", requester_identity)
      .fieldOr("session_id", session_id, "<absent>")
      .fieldQuoted("error", exc.what())
      .field("count", pending)
      .warn();
  }
}

SubscriptionLeaseManager::Subscription SubscriptionLeaseManager::createSubscription(
  const ResolvedDemand & demand, const std::string & requester_identity, const Lease & lease)
{
  std::map<std::string, Lease> leases;
  leases.emplace(requester_identity, lease);

  Runtime runtime = [&]() -> Runtime {
    if (demand.audio_spec.has_value()) {
      return Runtime{audio::TrackPublisher::create(
        room_connection_, *demand.audio_spec, audio::TrackPublisher::kDefaultPublishRetryInterval, demand.deadline)};
    }
    if (demand.video_spec.has_value()) {
      return Runtime{video::TrackPublisher::create(
        node_interfaces_, room_connection_, *demand.video_spec, qos_config_, demand.deadline)};
    }

    auto publisher = std::make_shared<DataTrackPublisher>(
      demand.name,
      demand.interface_type,
      node_interfaces_.get_node_topics_interface(),
      node_interfaces_.get_node_graph_interface(),
      room_connection_,
      qos_config_,
      demand.deadline);
    publisher->setIntervalMs(minimumIntervalMs(leases));
    publisher->publish();
    return Runtime{std::move(publisher)};
  }();

  return Subscription{
    demand.kind,
    demand.name,
    demand.interface_type,
    std::move(leases),
    demand.deadline,
    std::move(runtime),
  };
}

std::optional<SubscriptionStatus> SubscriptionLeaseManager::ensure(
  const std::string & requester_identity, ResolvedDemand & demand, Clock::time_point expiry)
{
  const Lease lease{demand.preferred_interval_ms, expiry};
  std::unique_lock<std::mutex> lock(mutex_);
  const bool ready = state_changed_.wait_for(lock, expiry - now_(), [&]() {
    const auto it = subscriptions_.find(demand.key);
    return shutdown_started_ || it == subscriptions_.end() || it->second != nullptr;
  });
  const auto ready_at = now_();
  if (!ready || ready_at >= expiry) {
    return std::nullopt;
  }
  if (shutdown_started_) {
    throw std::runtime_error(kShutdownError);
  }

  auto & slot = subscriptions_[demand.key];
  if (slot && slot->deadline == demand.deadline) {
    try {
      // A previous target can take long enough for other requesters to expire between prunes.
      removeExpiredLeases(slot->leases, ready_at);
      // A heartbeat delayed by an earlier target must not undo a newer renewal.
      auto [it, inserted] = slot->leases.try_emplace(requester_identity, lease);
      if (!inserted && it->second.expiry <= expiry) {
        it->second = lease;
      }
      const auto * publisher = std::get_if<DataPublisher>(&slot->runtime);
      if (publisher == nullptr) {
        return status(*slot);
      }
      (*publisher)->setIntervalMs(minimumIntervalMs(slot->leases));
      if ((*publisher)->isPublished()) {
        return status(*slot);
      }
    } catch (...) {
      LogEvent(kLogger, "subscription_renew_failed")
        .field("resource", demand.name)
        .fieldEnum("kind", demand.kind)
        .field("requester_identity", requester_identity)
        .fieldException("error", std::current_exception())
        .warn();
      throw;
    }
  }

  // The empty slot excludes only this key. Restore it even if a retry throws,
  // or erase it after a failed creation so a waiter can try again.
  auto pending = std::move(slot);
  lock.unlock();
  ScopeExit release([&]() {
    std::lock_guard<std::mutex> guard(mutex_);
    if (pending) {
      slot = std::move(pending);
    } else {
      subscriptions_.erase(demand.key);
    }
    state_changed_.notify_all();
  });

  if (pending && pending->deadline != demand.deadline) {
    // Retire the old track outside the lock, before reusing its name.
    pending.reset();
    if (now_() >= expiry) {
      return std::nullopt;
    }
  }
  if (pending) {
    const auto & publisher = std::get<DataPublisher>(pending->runtime);
    publisher->publish();
    const auto now = now_();
    // A queued renewal can keep the track live even before it adds a requester.
    if (!pending->deadline->active(now)) {
      pending.reset();
      return std::nullopt;
    }
    if (removeExpiredLeases(pending->leases, now) && !pending->leases.empty()) {
      publisher->setIntervalMs(minimumIntervalMs(pending->leases));
    }
    if (now >= expiry) {
      return std::nullopt;
    }
    return status(*pending);
  }

  resolveDemandDelivery(demand);
  if (now_() >= expiry) {
    return std::nullopt;
  }
  std::unique_ptr<Subscription> created;
  try {
    created = std::make_unique<Subscription>(createSubscription(demand, requester_identity, lease));
  } catch (...) {
    LogEvent(kLogger, "subscription_create_failed")
      .field("resource", demand.name)
      .fieldEnum("kind", demand.kind)
      .field("requester_identity", requester_identity)
      .fieldException("error", std::current_exception())
      .warn();
    throw;
  }
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (shutdown_started_) {
      throw std::runtime_error(kShutdownError);
    }
    const auto now = now_();
    if (now >= expiry) {
      // Keep the publisher for a renewal admitted while creation was in flight.
      if (created->deadline->active(now)) {
        created->leases.clear();
        pending = std::move(created);
      }
      return std::nullopt;
    }
  }
  pending = std::move(created);
  auto result = status(*pending);
  LogEvent(kLogger, "subscription_created")
    .field("resource", demand.name)
    .fieldEnum("kind", demand.kind)
    .fieldEnum("delivery", result.delivery)
    .field("requester_identity", requester_identity)
    .info();
  return result;
}

void SubscriptionLeaseManager::pruneExpiredLeases(Clock::time_point now)
{
  if (!beginActiveCall()) {
    return;
  }
  std::vector<std::pair<std::string, std::unique_ptr<Subscription>>> retired;
  // Release every reserved key even if collecting or logging a later expiry fails.
  ScopeExit finish([&]() {
    for (auto & [key, subscription] : retired) {
      subscription.reset();
      std::lock_guard<std::mutex> lock(mutex_);
      subscriptions_.erase(key);
      state_changed_.notify_all();
    }
    endActiveCall();
  });

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutdown_started_) {
      return;
    }
    removeExpiredLeases(session_leases_, now);
    for (auto it = deadlines_.begin(); it != deadlines_.end();) {
      if (it->second.expired()) {
        it = deadlines_.erase(it);
      } else {
        ++it;
      }
    }
    for (auto & [key, subscription] : subscriptions_) {
      if (!subscription) {
        continue;
      }
      const bool removed = removeExpiredLeases(subscription->leases, now);
      if (!subscription->deadline->active(now)) {
        retired.emplace_back(key, std::move(subscription));
      } else if (const auto * publisher = std::get_if<DataPublisher>(&subscription->runtime);
                 removed && !subscription->leases.empty() && publisher)
      {
        (*publisher)->setIntervalMs(minimumIntervalMs(subscription->leases));
      }
    }
  }

  for (const auto & [key, subscription] : retired) {
    LogEvent(kLogger, "subscription_pruned")
      .field("resource", subscription->name)
      .fieldEnum("kind", subscription->kind)
      .field("reason", kLeaseExpiredReason)
      .info();
  }
}

SubscriptionStatus SubscriptionLeaseManager::status(const Subscription & subscription) const
{
  SubscriptionStatus status;
  status.kind = subscription.kind;
  status.name = subscription.name;
  status.interface_type = subscription.interface_type;

  struct StatusVisitor
  {
    SubscriptionStatus & status;

    void operator()(const DataPublisher & publisher_ptr) const
    {
      const auto & publisher = *publisher_ptr;
      status.delivery = SubscriptionDeliveryKind::Data;
      if (publisher.isPublished()) {
        status.track_name = publisher.trackName();
        // Durability is only known once the publication (and its resolved subscription QoS) exists;
        // before then leave qos unset so the wire omits it rather than asserting "volatile".
        status.qos = publisher.qos();
      }
      status.interval_ms = publisher.intervalMs();
    }

    void operator()(const VideoPublisher & publisher) const
    {
      const auto & video_spec = publisher->spec();
      status.delivery = SubscriptionDeliveryKind::Video;
      status.track_name = video_spec.track_name;
    }

    void operator()(const AudioPublisher & publisher) const
    {
      const auto & audio_spec = publisher->spec();
      status.delivery = SubscriptionDeliveryKind::Audio;
      status.track_name = audio_spec.track_name;
    }
  };

  std::visit(StatusVisitor{status}, subscription.runtime);
  return status;
}

int SubscriptionLeaseManager::minimumIntervalMs(const std::map<std::string, Lease> & leases)
{
  int interval_ms = leases.begin()->second.preferred_interval_ms;
  for (const auto & [id, lease] : leases) {
    (void)id;
    interval_ms = std::min(interval_ms, lease.preferred_interval_ms);
  }
  return interval_ms;
}

void SubscriptionLeaseManager::shutdown()
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (shutdown_started_) {
    shutdown_changed_.wait(lock, [this]() { return shutdown_complete_; });
    return;
  }

  shutdown_started_ = true;
  state_changed_.notify_all();
  shutdown_changed_.wait(lock, [this]() { return active_calls_ == 0U; });
  ScopeExit complete([this]() {
    std::lock_guard<std::mutex> guard(mutex_);
    shutdown_complete_ = true;
    shutdown_changed_.notify_all();
  });
  Subscriptions owned_subscriptions;
  owned_subscriptions.swap(subscriptions_);
  session_leases_.clear();
  deadlines_.clear();
  lock.unlock();

  if (!owned_subscriptions.empty()) {
    LogEvent(kLogger, "subscription_registry_shutdown_begin")
      .field("subscription_count", owned_subscriptions.size())
      .info();
  }
}

}  // namespace livekit_ros2_bridge
