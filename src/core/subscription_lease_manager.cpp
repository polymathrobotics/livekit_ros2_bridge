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
constexpr const char * kLeaseSupersededError = "Subscription request was superseded after a failed setup.";

void logSubscriptionPruned(const std::string & resource, SubscriptionTargetKind kind)
{
  LogEvent(kLogger, "subscription_pruned")
    .field("resource", resource)
    .fieldEnum("kind", kind)
    .field("reason", kLeaseExpiredReason)
    .info();
}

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
  Clock::duration heartbeat_lease_duration)
: node_interfaces_(std::move(parameters), std::move(topics), std::move(graph))
, room_connection_(room_connection)
, access_policy_(std::move(access_policy))
, qos_config_(qos_config)
, video_stream_config_(video_stream_config)
, audio_stream_config_(audio_stream_config)
, heartbeat_lease_duration_(heartbeat_lease_duration)
{}

SubscriptionLeaseManager::~SubscriptionLeaseManager()
{
  shutdown();
}

std::optional<SubscriptionHeartbeat> SubscriptionLeaseManager::parseHeartbeat(
  const std::string & requester_identity, const std::vector<std::uint8_t> & payload)
{
  try {
    return protocol::subscriptions::parse(payload);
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
}

std::optional<SubscriptionLeaseManager::AcceptedHeartbeat> SubscriptionLeaseManager::acceptHeartbeat(
  const std::string & requester_identity, const std::vector<std::uint8_t> & payload)
{
  // Admission and prune must see one another in receipt order, even when completion runs much later.
  std::lock_guard<std::mutex> lock(mutex_);
  if (calls_.isClosed()) {
    return std::nullopt;
  }
  const auto received_at = Clock::now();
  const auto expiry = received_at + heartbeat_lease_duration_;
  auto heartbeat = parseHeartbeat(requester_identity, payload);
  if (!heartbeat) {
    return std::nullopt;
  }
  auto identity = resolveIdentity(requester_identity, heartbeat->session_id, received_at);
  if (!identity) {
    return std::nullopt;
  }
  if (heartbeat->session_id) {
    session_leases_.insert_or_assign(*heartbeat->session_id, SessionLease{*identity, expiry});
  }
  if (heartbeat->demands.empty() && heartbeat->unsupported.empty()) {
    return std::nullopt;
  }

  const auto admission_id = ++next_admission_id_;
  AcceptedHeartbeat accepted{
    std::move(*identity),
    expiry,
    admission_id,
    std::move(heartbeat->session_id),
    {},
    std::move(heartbeat->unsupported)};
  accepted.demands.reserve(heartbeat->demands.size());
  // Record every lease in receipt order, even if no worker has reached this target yet.
  const auto topics = node_interfaces_.get_node_topics_interface();
  for (const auto & demand : heartbeat->demands) {
    if (demand.kind == SubscriptionTargetKind::Topic && !access_policy_.allows(AccessOperation::Subscribe, demand.name))
    {
      accepted.demands.emplace_back(SubscriptionErrorStatus{
        demand.kind,
        demand.name,
        "",
        std::nullopt,
        SubscriptionErrorReason::Forbidden,
        "ROS topic '" + demand.name + "' not permitted."});
      continue;
    }

    try {
      ResolvedDemand resolved;
      resolved.kind = demand.kind;
      resolved.requested_name = demand.name;
      resolved.name = resolveName(*topics, demand.kind, demand.name);
      resolved.key = makeKey(demand.kind, resolved.name);
      auto & target = subscriptions_[resolved.key];
      removeExpiredLeases(target.leases, expiryCutoff(received_at));
      if (target.leases.empty()) {
        if (target.subscription || target.busy) {
          // The old publisher can still be running. Expire it and give its replacement a new handle.
          target.forwarding.setExpiry(Clock::time_point::min());
          target.forwarding = {};
        }
        ++target.lease_epoch;
      }
      const auto interval_ms = std::max(demand.preferred_interval_ms.value_or(0), 0);
      target.leases.insert_or_assign(accepted.requester_identity, Lease{interval_ms, expiry, admission_id});
      target.applyLeases(heartbeat_lease_duration_);
      accepted.demands.emplace_back(std::move(resolved));
    } catch (const std::exception & exc) {
      accepted.demands.emplace_back(SubscriptionErrorStatus{
        demand.kind, demand.name, "", std::nullopt, SubscriptionErrorReason::NotFound, exc.what()});
    }
  }
  return accepted;
}

void SubscriptionLeaseManager::completeHeartbeat(AcceptedHeartbeat accepted)
{
  calls_.run([&]() { reportHeartbeat(accepted); });
}

void SubscriptionLeaseManager::handleHeartbeatPayload(
  const std::string & requester_identity, const std::vector<std::uint8_t> & payload)
{
  if (auto accepted = acceptHeartbeat(requester_identity, payload)) {
    completeHeartbeat(std::move(*accepted));
  }
}

std::optional<std::string> SubscriptionLeaseManager::resolveIdentity(
  const std::string & requester_identity, const std::optional<std::string> & session_id, Clock::time_point received_at)
{
  auto it = session_id.has_value() ? session_leases_.find(*session_id) : session_leases_.end();
  if (it != session_leases_.end() && it->second.expiry <= received_at) {
    session_leases_.erase(it);
    it = session_leases_.end();
  }
  if (requester_identity.empty()) {
    // A live client-session lease can authenticate anonymous heartbeats when LiveKit omits identity.
    if (it == session_leases_.end()) {
      if (const std::size_t pending = anonymous_heartbeat_throttle_.record(); pending > 0U) {
        LogEvent(kLogger, "heartbeat_dropped")
          .field("reason", "anonymous_requester_without_resolvable_client_session")
          .fieldOr("session_id", session_id, "<absent>")
          .field("count", pending)
          .warn();
      }

      return std::nullopt;
    }

    return it->second.requester_identity;
  }

  if (it != session_leases_.end() && it->second.requester_identity != requester_identity) {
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

  return requester_identity;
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

void SubscriptionLeaseManager::resolveDemandDelivery(ResolvedDemand & demand) const
{
  if (demand.kind == SubscriptionTargetKind::Topic) {
    const auto graph = node_interfaces_.get_node_graph_interface();
    demand.interface_type = ros_interfaces::requireSingleType(graph->get_topic_names_and_types(), demand.name, "topic");
    if (!video::classifyRosIngestMode(demand.interface_type).has_value()) {
      if (graph->count_publishers(demand.name) != 0U) {
        return;
      }
      // A wait set can keep our retired subscription in the graph. Don't replace it
      // with volatile QoS before the next heartbeat can discover the returning publisher.
      const auto * node = node_interfaces_.get_node_topics_interface()->get_node_base_interface();
      const auto subscriptions = graph->get_subscriptions_info_by_topic(demand.name);
      const auto is_local = [node](const auto & endpoint) {
        return endpoint.node_name() == node->get_name() && endpoint.node_namespace() == node->get_namespace();
      };
      if (subscriptions.empty() || std::any_of(subscriptions.begin(), subscriptions.end(), is_local)) {
        throw std::invalid_argument("No ROS publisher found for topic '" + demand.name + "'.");
      }
      return;
    }
  }

  if (demand.kind == SubscriptionTargetKind::OtherAudio) {
    demand.audio_spec = resolveAudioSpec(demand.kind, demand.name);
    return;
  }

  demand.video_spec = resolveVideoSpec(demand.kind, demand.name, demand.interface_type);
}

void SubscriptionLeaseManager::reportHeartbeat(AcceptedHeartbeat & accepted)
{
  SubscriptionStatusReport report;
  report.session_id = accepted.session_id;
  report.lease_expiry = accepted.expiry;
  report.statuses.reserve(accepted.demands.size() + accepted.unsupported.size());

  for (auto & entry : accepted.demands) {
    if (auto * error = std::get_if<SubscriptionErrorStatus>(&entry)) {
      report.statuses.emplace_back(std::move(*error));
      continue;
    }
    auto & demand = std::get<ResolvedDemand>(entry);
    auto status_entry = ensure(accepted, demand);
    if (!status_entry) {
      return;
    }
    report.statuses.emplace_back(std::move(*status_entry));
  }
  for (const auto & unsupported : accepted.unsupported) {
    appendUnsupportedStatus(report, accepted.requester_identity, unsupported);
  }

  // Limit only status sends. Even during a stall, every heartbeat can still renew and create tracks.
  const Recipient recipient{accepted.requester_identity, accepted.session_id};
  std::unique_lock<std::mutex> lock(mutex_);
  if (calls_.isClosed() || accepted.expiry <= expiryCutoff()) {
    return;
  }
  const auto [sender_it, inserted] = status_senders_.try_emplace(recipient);
  (void)inserted;
  auto & sender = sender_it->second;
  if (sender.workers == 2U) {
    sender.skipped = true;
    lock.unlock();
    if (const auto count = status_skipped_throttle_.record()) {
      LogEvent(kLogger, "subscription_status_skipped")
        .field("reason", "too_many_in_flight")
        .field("requester_identity", accepted.requester_identity)
        .fieldOr("session_id", accepted.session_id, "<absent>")
        .field("count", count)
        .warn();
    }
    return;
  }
  ++sender.workers;
  bool owns_send = false;
  ScopeExit release([&]() {
    if (!lock.owns_lock()) {
      lock.lock();
    }
    if (--sender.workers == 0U) {
      status_senders_.erase(sender_it);
    } else if (owns_send) {
      sender.sending = false;
      state_changed_.notify_all();
    }
  });

  if (!waitWhileLive(lock, accepted.expiry, [&]() { return !sender.sending; }) || sender.sending) {
    return;
  }
  sender.sending = true;
  owns_send = true;
  refreshStatusReport(accepted, report);
  do {
    sender.skipped = false;
    lock.unlock();
    publishStatusReport(accepted.requester_identity, report);
    lock.lock();
    // A skipped heartbeat may have fixed an error while the SDK was sending it.
    // Each correction turns at least one error into an active entry, so this is bounded.
    // If publishData stalled past this heartbeat's own lease, leave recovery to the next heartbeat.
  } while (sender.skipped && !calls_.isClosed() && accepted.expiry > expiryCutoff() &&
           refreshStatusReport(accepted, report));
}

bool SubscriptionLeaseManager::refreshStatusReport(
  const AcceptedHeartbeat & accepted, SubscriptionStatusReport & report) const
{
  bool recovered = false;
  rclcpp::node_interfaces::NodeTopicsInterface::ConstSharedPtr topics;
  for (std::size_t i = 0; i < accepted.demands.size(); ++i) {
    auto & entry = report.statuses[i];
    const auto * error = std::get_if<SubscriptionErrorStatus>(&entry);
    if (error != nullptr && error->reason != SubscriptionErrorReason::NotFound) {
      continue;
    }

    std::string resolved_key;
    const std::string * key = nullptr;
    if (const auto * demand = std::get_if<ResolvedDemand>(&accepted.demands[i])) {
      key = &demand->key;
    } else if (const auto * active = std::get_if<SubscriptionStatus>(&entry)) {
      resolved_key = makeKey(active->kind, active->name);
      key = &resolved_key;
    } else {
      // Admission-time resolution errors carry the requested name. Resolution may now succeed, including ROS remapping.
      try {
        if (!topics) {
          topics = node_interfaces_.get_node_topics_interface();
        }
        resolved_key = makeKey(error->kind, resolveName(*topics, error->kind, error->name));
        key = &resolved_key;
      } catch (const std::exception &) {
        continue;
      }
    }

    const auto it = subscriptions_.find(*key);
    if (it != subscriptions_.end() && it->second.hasLiveSubscription()) {
      const auto lease = it->second.leases.find(accepted.requester_identity);
      const bool is_error = error != nullptr;
      const bool eligible =
        lease != it->second.leases.end() && (is_error ? lease->second.admission_id > accepted.admission_id
                                                      : lease->second.admission_id >= accepted.admission_id);
      if (eligible) {
        recovered |= is_error;
        entry = status(*it->second.subscription);
      }
    }
  }
  return recovered;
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
  auto result = EchoOnceResult::None;
  calls_.run([&]() { result = echoCachedMessage(kind, name, requester_identity); });
  return result;
}

EchoOnceResult SubscriptionLeaseManager::echoCachedMessage(
  SubscriptionTargetKind kind, const std::string & name, const std::string & requester_identity)
{
  // Key off the canonically resolved name, exactly as subscriptions are keyed, so a request finds
  // the publisher another client's subscription created and cached.
  const auto topics = node_interfaces_.get_node_topics_interface();
  const auto key = makeKey(kind, resolveName(*topics, kind, name));
  std::optional<CachedMessage> snapshot;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (calls_.isClosed()) {
      return EchoOnceResult::None;
    }
    const auto it = subscriptions_.find(key);
    if (it == subscriptions_.end() || !it->second.hasLiveSubscription() || it->second.forwarding.expired()) {
      return EchoOnceResult::None;
    }

    // Only data deliveries carry a cache; video and other non-data runtimes never do.
    const auto * data_publisher_ptr = std::get_if<DataPublisher>(&it->second.subscription->runtime);
    if (data_publisher_ptr == nullptr) {
      return EchoOnceResult::None;
    }
    snapshot = (*data_publisher_ptr)->cachedMessage();
    // The lease can expire while we wait for the publisher's cache lock.
    if (!snapshot.has_value() || it->second.forwarding.expired()) {
      return EchoOnceResult::None;
    }
  }

  try {
    // The send is non-blocking, so a later transfer failure
    // is logged inside the sender, not surfaced here. We report Sent the moment the cached bytes are
    // handed off. `name` carries the resolved ROS topic so the client's one handler can route it.
    room_connection_.sendByteStream(
      protocol::kEchoOnceTopic,
      /*name=*/snapshot->name,
      protocol::kCdrContentType,
      snapshot->cdr,
      requester_identity);
  } catch (const std::exception & exc) {
    // The dispatch failed synchronously (e.g. the room dropped between lookup and send, or all
    // concurrent echo slots were busy). Report None so the client's retry loop tries again rather
    // than assuming a delivery that never left.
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
  const std::string & requester_identity, const SubscriptionStatusReport & report)
{
  const std::string body = protocol::subscriptions::serialize(report);
  const std::vector<std::uint8_t> payload(body.begin(), body.end());
  const std::vector<std::string> destinations{requester_identity};

  try {
    room_connection_.publishData(payload, true, destinations, protocol::kStatusTopic);
  } catch (const std::exception & exc) {
    const std::size_t pending = status_publish_failed_throttle_.record();
    if (pending == 0U) {
      return;
    }

    LogEvent(kLogger, "subscription_status_publish_failed")
      .field("requester_identity", requester_identity)
      .fieldOr("session_id", report.session_id, "<absent>")
      .fieldQuoted("error", exc.what())
      .field("count", pending)
      .warn();
  }
}

SubscriptionLeaseManager::Subscription SubscriptionLeaseManager::createSubscription(
  const ResolvedDemand & demand, int interval_ms, const ForwardingLease & forwarding)
{
  Runtime runtime = [&]() -> Runtime {
    if (demand.audio_spec.has_value()) {
      return Runtime{audio::TrackPublisher::create(room_connection_, *demand.audio_spec, forwarding)};
    }
    if (demand.video_spec.has_value()) {
      return Runtime{
        video::TrackPublisher::create(node_interfaces_, room_connection_, *demand.video_spec, qos_config_, forwarding)};
    }

    auto publisher = std::make_shared<DataTrackPublisher>(
      demand.name,
      demand.interface_type,
      node_interfaces_.get_node_topics_interface(),
      node_interfaces_.get_node_graph_interface(),
      room_connection_,
      qos_config_,
      forwarding);
    publisher->setIntervalMs(interval_ms);
    publisher->publish();
    return Runtime{std::move(publisher)};
  }();

  return Subscription{
    demand.kind,
    demand.name,
    demand.interface_type,
    std::move(runtime),
    0,
  };
}

void SubscriptionLeaseManager::Target::applyLeases(Clock::duration duration)
{
  if (leases.empty()) {
    forwarding.setExpiry(Clock::time_point::min());
    return;
  }
  if (duration == Clock::duration::zero()) {
    // A zero-duration lease remains valid until explicit pruning.
    forwarding.setExpiry(Clock::time_point::max());
  } else {
    const auto latest = std::max_element(
      leases.begin(), leases.end(), [](const auto & a, const auto & b) { return a.second.expiry < b.second.expiry; });
    forwarding.setExpiry(latest->second.expiry);
  }
  if (!hasLiveSubscription()) {
    return;
  }
  if (const auto * publisher = std::get_if<DataPublisher>(&subscription->runtime)) {
    (*publisher)->setIntervalMs(minimumIntervalMs(leases));
  }
}

void SubscriptionLeaseManager::releaseTargetLocked(Subscriptions::iterator it)
{
  auto & target = it->second;
  target.busy = false;
  // A heartbeat may have renewed the target during a failed creation or teardown.
  if (target.leases.empty()) {
    subscriptions_.erase(it);
  }
  state_changed_.notify_all();
}

std::optional<SubscriptionStatusEntry> SubscriptionLeaseManager::ensure(
  const AcceptedHeartbeat & accepted, ResolvedDemand & demand)
{
  const auto makeNotFoundError = [&](std::string message) {
    return SubscriptionErrorStatus{
      demand.kind, demand.requested_name, "", std::nullopt, SubscriptionErrorReason::NotFound, std::move(message)};
  };

  std::unique_lock<std::mutex> lock(mutex_);
  const auto ready = [&]() {
    const auto it = subscriptions_.find(demand.key);
    return it == subscriptions_.end() || !it->second.busy || it->second.leases.count(accepted.requester_identity) == 0U;
  };
  if (!waitWhileLive(lock, accepted.expiry, ready)) {
    return std::nullopt;
  }
  const auto it = subscriptions_.find(demand.key);
  if (it == subscriptions_.end() || it->second.leases.count(accepted.requester_identity) == 0U) {
    return makeNotFoundError(kLeaseSupersededError);
  }

  auto & target = it->second;
  if (target.hasLiveSubscription()) {
    const auto * publisher = std::get_if<DataPublisher>(&target.subscription->runtime);
    if (publisher == nullptr || (*publisher)->isPublished()) {
      return status(*target.subscription);
    }
  }

  target.busy = true;
  const auto epoch = target.lease_epoch;
  auto pending = std::move(target.subscription);
  const auto forwarding = target.forwarding;
  lock.unlock();
  // Keep the key reserved while destroying a late result. A failed creation must also release waiters.
  bool installed = false;
  ScopeExit release([&]() {
    if (!installed) {
      pending.reset();
      std::lock_guard<std::mutex> guard(mutex_);
      if (const auto target_it = subscriptions_.find(demand.key); target_it != subscriptions_.end()) {
        // Roll back only this admission. A newer heartbeat may have renewed it during setup.
        const auto lease = target_it->second.leases.find(accepted.requester_identity);
        if (lease != target_it->second.leases.end() && lease->second.admission_id == accepted.admission_id) {
          target_it->second.leases.erase(lease);
          target_it->second.applyLeases(heartbeat_lease_duration_);
        }
        releaseTargetLocked(target_it);
      }
    }
  });
  if (pending && pending->lease_epoch != epoch) {
    logSubscriptionPruned(pending->name, pending->kind);
    pending.reset();
  }

  // The original lease may have expired while a newer heartbeat renewed this same target.
  const auto targetIsLive = [&]() {
    if (calls_.isClosed()) {
      return false;
    }
    removeExpiredLeases(target.leases, expiryCutoff());
    return target.lease_epoch == epoch && !target.leases.empty();
  };
  const bool retry = pending != nullptr;
  if (!retry) {
    try {
      resolveDemandDelivery(demand);
    } catch (const std::exception & exc) {
      return makeNotFoundError(exc.what());
    }
  }
  int interval_ms = 0;
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!targetIsLive()) {
      return std::nullopt;
    }
    interval_ms = minimumIntervalMs(target.leases);
  }
  try {
    if (retry) {
      std::get<DataPublisher>(pending->runtime)->publish();
    } else {
      pending = std::make_unique<Subscription>(createSubscription(demand, interval_ms, forwarding));
    }
  } catch (const std::exception & exc) {
    LogEvent(kLogger, retry ? "subscription_renew_failed" : "subscription_create_failed")
      .field("resource", demand.name)
      .fieldEnum("kind", demand.kind)
      .field("requester_identity", accepted.requester_identity)
      .fieldQuoted("error", exc.what())
      .warn();
    return makeNotFoundError(exc.what());
  }

  SubscriptionStatus result;
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!targetIsLive()) {
      return std::nullopt;
    }
    target.subscription = std::move(pending);
    target.subscription->lease_epoch = epoch;
    target.busy = false;
    installed = true;
    state_changed_.notify_all();
    target.applyLeases(heartbeat_lease_duration_);
    result = status(*target.subscription);
  }
  if (!retry) {
    LogEvent(kLogger, "subscription_created")
      .field("resource", demand.name)
      .fieldEnum("kind", demand.kind)
      .fieldEnum("delivery", result.delivery)
      .field("requester_identity", accepted.requester_identity)
      .info();
  }
  return result;
}

SubscriptionLeaseManager::Clock::time_point SubscriptionLeaseManager::expiryCutoff(Clock::time_point now) const
{
  // A zero-duration lease remains valid until the first explicit prune.
  return heartbeat_lease_duration_ == Clock::duration::zero() ? last_prune_ : now;
}

bool SubscriptionLeaseManager::needsPrune() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  const auto expired = [now](const auto & entry) { return entry.second.expiry <= now; };
  if (std::any_of(session_leases_.begin(), session_leases_.end(), expired)) {
    return true;
  }
  for (const auto & [key, target] : subscriptions_) {
    if (target.needsRetirement() || std::any_of(target.leases.begin(), target.leases.end(), expired)) {
      return true;
    }
  }
  return false;
}

void SubscriptionLeaseManager::pruneExpiredLeases()
{
  calls_.run([this]() { pruneLeases(); });
}

void SubscriptionLeaseManager::pruneLeases()
{
  std::vector<std::string> expired;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (calls_.isClosed()) {
      return;
    }
    last_prune_ = Clock::now();
    state_changed_.notify_all();
    removeExpiredLeases(session_leases_, last_prune_);
    for (auto & [key, target] : subscriptions_) {
      if (removeExpiredLeases(target.leases, last_prune_)) {
        target.applyLeases(heartbeat_lease_duration_);
      }
      if (target.needsRetirement()) {
        expired.push_back(key);
      }
    }
  }

  // A heartbeat can renew a later target while an earlier one is being unpublished.
  for (const auto & key : expired) {
    std::unique_ptr<Subscription> subscription;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (calls_.isClosed()) {
        return;
      }
      const auto it = subscriptions_.find(key);
      if (it == subscriptions_.end() || !it->second.needsRetirement()) {
        continue;
      }
      if (!it->second.subscription) {
        subscriptions_.erase(it);
        continue;
      }
      it->second.busy = true;
      subscription = std::move(it->second.subscription);
    }
    ScopeExit release([&]() {
      subscription.reset();
      std::lock_guard<std::mutex> lock(mutex_);
      if (const auto target_it = subscriptions_.find(key); target_it != subscriptions_.end()) {
        releaseTargetLocked(target_it);
      }
    });
    logSubscriptionPruned(subscription->name, subscription->kind);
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

void SubscriptionLeaseManager::beginShutdown()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (calls_.close()) {
    for (auto & [key, target] : subscriptions_) {
      target.forwarding.setExpiry(Clock::time_point::min());
    }
    state_changed_.notify_all();
  }
}

void SubscriptionLeaseManager::shutdown()
{
  beginShutdown();
  std::call_once(cleanup_, [this]() {
    // Retire ready subscriptions before waiting for blocked SDK calls. Active
    // calls still own their keys until they discard any late results.
    std::vector<std::unique_ptr<Subscription>> ready;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ready.reserve(subscriptions_.size());
      for (auto & [key, target] : subscriptions_) {
        if (target.subscription) {
          ready.push_back(std::move(target.subscription));
        }
      }
      session_leases_.clear();
    }
    if (!ready.empty()) {
      LogEvent(kLogger, "subscription_registry_shutdown_begin").field("subscription_count", ready.size()).info();
      ready.clear();
    }
    calls_.waitForIdle();
    std::lock_guard<std::mutex> lock(mutex_);
    subscriptions_.clear();
  });
}

}  // namespace livekit_ros2_bridge
