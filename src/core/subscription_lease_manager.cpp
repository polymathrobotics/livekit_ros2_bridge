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
#include "rclcpp/create_timer.hpp"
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
constexpr auto kPruneInterval = std::chrono::seconds(1);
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
  const std::string & requester_identity, const std::vector<std::uint8_t> & payload)
{
  if (!beginActiveCall()) {
    return;
  }
  ScopeExit finish([this]() { endActiveCall(); });

  std::optional<SubscriptionHeartbeat> heartbeat;
  try {
    heartbeat = protocol::subscriptions::parse(payload);
  } catch (const std::exception & exc) {
    const std::size_t pending = invalid_heartbeat_throttle_.record();
    if (pending == 0U) {
      return;
    }

    LogEvent event(kLogger, "livekit_packet_rejected");
    event.field("reason", "invalid_heartbeat").fieldOr("requester_identity", requester_identity);
    if (const auto * validation = dynamic_cast<const protocol::ValidationError *>(&exc); validation != nullptr) {
      event.field("request_field", validation->field());
    }
    event.fieldQuoted("error", exc.what()).field("count", pending).warn();
    return;
  }

  handleHeartbeat(requester_identity, *heartbeat);
}

void SubscriptionLeaseManager::startPruneTimer(
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers,
  WorkRunner run_work)
{
  auto timer = rclcpp::create_wall_timer(
    kPruneInterval,
    [this, run_work = std::move(run_work)]() {
      if (run_work) {
        (void)run_work([this]() { pruneExpiredLeases(); });
      }
    },
    nullptr,
    base.get(),
    timers.get());
  std::lock_guard<std::mutex> lock(mutex_);
  if (is_shutdown_) {
    return;
  }
  prune_timer_ = std::move(timer);
}

void SubscriptionLeaseManager::handleHeartbeat(
  const std::string & requester_identity, const SubscriptionHeartbeat & heartbeat)
{
  const auto expiry = Clock::now() + heartbeat_lease_duration_;
  std::optional<std::string> identity;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    identity = resolveIdentity(requester_identity, heartbeat.session_id);
    if (!identity.has_value()) {
      return;
    }
    if (!is_shutdown_) {
      renewSessionLease(*identity, heartbeat.session_id, expiry);
    }
  }
  const auto & requester = *identity;

  const auto report = createStatusReport(heartbeat, requester, expiry);

  publishStatusReport(requester, heartbeat.session_id, report);
}

std::optional<std::string> SubscriptionLeaseManager::resolveIdentity(
  const std::string & requester_identity, const std::optional<std::string> & session_id)
{
  if (requester_identity.empty()) {
    // A live client-session lease can authenticate anonymous heartbeats when LiveKit omits identity.
    const auto it = session_id.has_value() ? session_leases_.find(*session_id) : session_leases_.end();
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

  if (!session_id.has_value()) {
    return requester_identity;
  }

  const auto it = session_leases_.find(*session_id);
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

void SubscriptionLeaseManager::renewSessionLease(
  const std::string & requester_identity, const std::optional<std::string> & session_id, Clock::time_point expiry)
{
  if (!session_id.has_value()) {
    return;
  }

  auto [it, inserted] = session_leases_.try_emplace(*session_id, SessionLease{requester_identity, expiry});
  if (!inserted && it->second.requester_identity != requester_identity) {
    throw std::logic_error("session lease invariant violated: session_id must resolve to one requester");
  }

  it->second.expiry = expiry;
}

void SubscriptionLeaseManager::pruneSessionLeases(Clock::time_point now)
{
  for (auto it = session_leases_.begin(); it != session_leases_.end();) {
    if (now < it->second.expiry) {
      ++it;
      continue;
    }

    it = session_leases_.erase(it);
  }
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

SubscriptionLeaseManager::ResolvedDemand SubscriptionLeaseManager::resolveDemand(
  const SubscriptionDemand & demand) const
{
  ResolvedDemand resolved;
  resolved.kind = demand.kind;
  resolved.preferred_interval_ms = std::max(demand.preferred_interval_ms.value_or(0), 0);
  const auto topics = node_interfaces_.get_node_topics_interface();
  resolved.name = resolveName(*topics, demand.kind, demand.name);
  resolved.key = makeKey(demand.kind, resolved.name);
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

SubscriptionStatusReport SubscriptionLeaseManager::createStatusReport(
  const SubscriptionHeartbeat & heartbeat, const std::string & requester_identity, Clock::time_point expiry)
{
  SubscriptionStatusReport report;
  report.session_id = heartbeat.session_id;
  report.lease_expiry = expiry;
  report.statuses.reserve(heartbeat.demands.size() + heartbeat.unsupported.size());

  for (const auto & demand : heartbeat.demands) {
    appendDemandStatus(report, requester_identity, demand, expiry);
  }
  for (const auto & unsupported : heartbeat.unsupported) {
    appendUnsupportedStatus(report, requester_identity, unsupported);
  }

  return report;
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

void SubscriptionLeaseManager::appendDemandStatus(
  SubscriptionStatusReport & report,
  const std::string & requester_identity,
  const SubscriptionDemand & demand,
  Clock::time_point expiry)
{
  // Bridge-owned `other_video` sources are config entries; subscribe ACLs apply to ROS topics.
  if (demand.kind == SubscriptionTargetKind::Topic && !access_policy_.allows(AccessOperation::Subscribe, demand.name)) {
    report.statuses.emplace_back(SubscriptionErrorStatus{
      demand.kind,
      demand.name,
      "",
      std::nullopt,
      SubscriptionErrorReason::Forbidden,
      "ROS topic '" + demand.name + "' not permitted.",
    });
    return;
  }

  try {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (is_shutdown_) {
        throw std::runtime_error(kShutdownError);
      }
    }
    const auto resolved = resolveDemand(demand);
    auto subscription_status = ensure(requester_identity, resolved, expiry);
    report.statuses.emplace_back(std::move(subscription_status));
  } catch (const std::exception & exc) {
    report.statuses.emplace_back(SubscriptionErrorStatus{
      demand.kind,
      demand.name,
      "",
      std::nullopt,
      SubscriptionErrorReason::NotFound,
      exc.what(),
    });
  }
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
    if (is_shutdown_) {
      return EchoOnceResult::None;
    }
    const auto it = subscriptions_.find(key);
    if (it == subscriptions_.end()) {
      return EchoOnceResult::None;
    }
    const auto & slot = *it->second;
    if (slot.phase != SlotPhase::Ready || !slot.subscription.has_value()) {
      return EchoOnceResult::None;
    }

    // Only data deliveries carry a cache; video and other non-data runtimes never do.
    const auto * data_publisher_ptr = std::get_if<DataPublisher>(&slot.subscription->runtime);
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
  // Session-only heartbeats skip status envelopes.
  if (report.statuses.empty()) {
    return;
  }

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
      return Runtime{audio::TrackPublisher::create(room_connection_, *demand.audio_spec)};
    }
    if (demand.video_spec.has_value()) {
      return Runtime{
        video::TrackPublisher::create(node_interfaces_, room_connection_, *demand.video_spec, qos_config_)};
    }

    auto publisher = std::make_shared<DataTrackPublisher>(
      demand.name,
      demand.interface_type,
      node_interfaces_.get_node_topics_interface(),
      node_interfaces_.get_node_graph_interface(),
      room_connection_,
      qos_config_);
    publisher->setIntervalMs(minimumIntervalMs(leases));
    publisher->publish();
    return Runtime{std::move(publisher)};
  }();

  return Subscription{
    demand.kind,
    demand.name,
    demand.interface_type,
    std::move(leases),
    std::move(runtime),
  };
}

SubscriptionStatus SubscriptionLeaseManager::ensure(
  const std::string & requester_identity, const ResolvedDemand & demand, Clock::time_point expiry)
{
  const Lease lease{demand.preferred_interval_ms, expiry};

  while (true) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (is_shutdown_) {
      throw std::runtime_error(kShutdownError);
    }

    const auto it = subscriptions_.find(demand.key);
    if (it == subscriptions_.end()) {
      auto slot = std::make_shared<SubscriptionSlot>();
      slot->phase = SlotPhase::Creating;
      subscriptions_.emplace(demand.key, slot);
      lock.unlock();

      std::optional<Subscription> created;
      bool build_started = false;
      try {
        auto create_demand = demand;
        resolveDemandDelivery(create_demand);
        build_started = true;
        created = createSubscription(create_demand, requester_identity, lease);
      } catch (...) {
        const auto failure = std::current_exception();
        lock.lock();
        const auto current = subscriptions_.find(demand.key);
        if (current != subscriptions_.end() && current->second == slot) {
          subscriptions_.erase(current);
        }
        slot->phase = SlotPhase::Failed;
        state_changed_.notify_all();
        lock.unlock();
        if (build_started) {
          LogEvent(kLogger, "subscription_create_failed")
            .field("resource", demand.name)
            .fieldEnum("kind", demand.kind)
            .field("requester_identity", requester_identity)
            .fieldException("error", failure)
            .warn();
        }
        std::rethrow_exception(failure);
      }

      lock.lock();
      if (is_shutdown_) {
        const auto current = subscriptions_.find(demand.key);
        if (current != subscriptions_.end() && current->second == slot) {
          subscriptions_.erase(current);
        }
        slot->phase = SlotPhase::Failed;
        state_changed_.notify_all();
        lock.unlock();
        created.reset();
        throw std::runtime_error(kShutdownError);
      }

      slot->subscription = std::move(*created);
      slot->phase = SlotPhase::Ready;
      SubscriptionStatus result = status(*slot->subscription);
      LogEvent(kLogger, "subscription_created")
        .field("resource", slot->subscription->name)
        .fieldEnum("kind", demand.kind)
        .fieldEnum("delivery", result.delivery)
        .field("requester_identity", requester_identity)
        .info();
      state_changed_.notify_all();
      lock.unlock();
      return result;
    }

    auto slot = it->second;
    if (slot->phase == SlotPhase::Failed) {
      subscriptions_.erase(it);
      state_changed_.notify_all();
      continue;
    }
    if (slot->phase != SlotPhase::Ready) {
      state_changed_.wait(lock, [this, &demand, &slot]() {
        if (is_shutdown_) {
          return true;
        }
        if (slot->phase == SlotPhase::Creating || slot->phase == SlotPhase::Publishing) {
          return false;
        }
        if (slot->phase == SlotPhase::Retiring) {
          const auto current = subscriptions_.find(demand.key);
          return current == subscriptions_.end() || current->second != slot;
        }
        return true;
      });
      continue;
    }
    if (!slot->subscription.has_value()) {
      subscriptions_.erase(it);
      state_changed_.notify_all();
      continue;
    }

    auto & subscription = *slot->subscription;
    DataTrackPublisher * data_publisher = nullptr;
    try {
      subscription.leases[requester_identity] = lease;
      if (auto * publisher_ptr = std::get_if<DataPublisher>(&subscription.runtime); publisher_ptr != nullptr) {
        auto & publisher = **publisher_ptr;
        const bool was_published = publisher.isPublished();
        publisher.setIntervalMs(minimumIntervalMs(subscription.leases));
        if (!was_published) {
          data_publisher = &publisher;
        }
      }
    } catch (...) {
      LogEvent(kLogger, "subscription_renew_failed")
        .field("resource", subscription.name)
        .fieldEnum("kind", subscription.kind)
        .field("requester_identity", requester_identity)
        .fieldException("error", std::current_exception())
        .warn();
      throw;
    }

    if (data_publisher != nullptr) {
      slot->phase = SlotPhase::Publishing;
      lock.unlock();
      try {
        data_publisher->publish();
      } catch (...) {
        lock.lock();
        slot->phase = SlotPhase::Ready;
        state_changed_.notify_all();
        throw;
      }
      lock.lock();
      slot->phase = SlotPhase::Ready;
      state_changed_.notify_all();
    }

    return status(subscription);
  }
}

void SubscriptionLeaseManager::pruneExpiredLeases()
{
  if (!beginActiveCall()) {
    return;
  }
  ScopeExit finish([this]() { endActiveCall(); });

  std::vector<RetiredSubscription> retired;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_) {
      return;
    }
    const auto now = Clock::now();
    pruneSessionLeases(now);
    retired = pruneLeases(now);
  }
  if (retired.empty()) {
    return;
  }

  for (const auto & entry : retired) {
    const auto & subscription = *entry.slot->subscription;
    LogEvent(kLogger, "subscription_pruned")
      .field("resource", subscription.name)
      .fieldEnum("kind", subscription.kind)
      .field("reason", kLeaseExpiredReason)
      .info();
  }

  for (auto & entry : retired) {
    entry.slot->subscription.reset();
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & entry : retired) {
      const auto it = subscriptions_.find(entry.key);
      if (it != subscriptions_.end() && it->second == entry.slot) {
        subscriptions_.erase(it);
      }
    }
    state_changed_.notify_all();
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

std::vector<SubscriptionLeaseManager::RetiredSubscription> SubscriptionLeaseManager::pruneLeases(Clock::time_point now)
{
  std::vector<RetiredSubscription> retired;
  for (auto it = subscriptions_.begin(); it != subscriptions_.end(); ++it) {
    auto & slot = *it->second;
    if (slot.phase != SlotPhase::Ready || !slot.subscription.has_value()) {
      continue;
    }

    auto & subscription = *slot.subscription;
    bool removed_any = false;
    bool all_expired = true;
    for (const auto & [id, lease] : subscription.leases) {
      (void)id;
      if (now < lease.expiry) {
        all_expired = false;
        continue;
      }

      removed_any = true;
    }
    if (!removed_any) {
      continue;
    }

    if (all_expired) {
      RetiredSubscription retired_entry{it->first, it->second};
      retired.push_back(std::move(retired_entry));
      continue;
    }

    for (auto lease_it = subscription.leases.begin(); lease_it != subscription.leases.end();) {
      if (now < lease_it->second.expiry) {
        ++lease_it;
        continue;
      }

      lease_it = subscription.leases.erase(lease_it);
    }
    if (const auto * publisher = std::get_if<DataPublisher>(&subscription.runtime); publisher != nullptr) {
      (*publisher)->setIntervalMs(minimumIntervalMs(subscription.leases));
    }
  }
  for (auto & entry : retired) {
    entry.slot->phase = SlotPhase::Retiring;
  }
  return retired;
}

void SubscriptionLeaseManager::shutdown()
{
  std::shared_ptr<rclcpp::TimerBase> timer;
  Subscriptions owned_subscriptions;
  std::size_t subscription_count = 0U;

  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (shutdown_complete_) {
      return;
    }
    if (shutdown_started_) {
      shutdown_changed_.wait(lock, [this]() { return shutdown_complete_; });
      return;
    }

    shutdown_started_ = true;
    is_shutdown_ = true;
    state_changed_.notify_all();
    shutdown_changed_.wait(lock, [this]() { return active_calls_ == 0U; });
    timer = std::move(prune_timer_);
    subscription_count = subscriptions_.size();
    owned_subscriptions = std::move(subscriptions_);
    subscriptions_.clear();
    session_leases_.clear();
    lock.unlock();

    timer.reset();
    if (subscription_count > 0U) {
      LogEvent(kLogger, "subscription_registry_shutdown_begin").field("subscription_count", subscription_count).info();
    }
    owned_subscriptions.clear();

    lock.lock();
    shutdown_complete_ = true;
    shutdown_changed_.notify_all();
  }
}

}  // namespace livekit_ros2_bridge
