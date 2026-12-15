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
#include <functional>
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
#include "utils/blocking_call_runner.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"
#include "utils/serial_worker.hpp"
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

class SubscriptionLeaseManager::StatusOutbox final
{
public:
  struct Job
  {
    std::string requester_identity;
    std::optional<std::string> session_id;
    SubscriptionStatusReport report;
    std::vector<PendingTrack> pending_tracks;
    // The wait for pending tracks ends here: the heartbeat's arrival plus the create wait.
    Clock::time_point deadline;
  };

  StatusOutbox(
    RoomConnection & room_connection,
    std::shared_ptr<utils::BlockingCallRunner> runner,
    std::function<void(Clock::time_point)> on_send_start)
  : send_context_(std::make_shared<SendContext>(room_connection, std::move(on_send_start)))
  , runner_(std::move(runner))
  {}

  StatusOutbox(const StatusOutbox &) = delete;
  StatusOutbox & operator=(const StatusOutbox &) = delete;

  // Never blocks. At most one send per requester session is in flight and one more waits; a newer
  // report replaces the waiting one, and a different session never waits on this one. Posts after
  // close() are refused silently.
  void post(Job job)
  {
    const std::string requester_identity = job.requester_identity;
    const std::shared_ptr<utils::SerialWorker> worker = workerFor(WorkerKey{requester_identity, job.session_id});
    if (worker == nullptr) {
      return;
    }

    const bool queued =
      worker->post([send_context = send_context_, job = std::move(job)]() mutable { send(*send_context, job); });
    if (queued) {
      return;
    }

    // A post refused after close() raced it is shutdown, not a full runner.
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) {
        return;
      }
    }

    const std::size_t pending = send_context_->dropped_throttle.record();
    if (pending == 0U) {
      return;
    }

    LogEvent(kLogger, "status_send_dropped")
      .field("requester_identity", requester_identity)
      .field("count", pending)
      .warn();
  }

  // Refuses later posts and drops the queued reports; a send already running is left to finish.
  void close()
  {
    std::map<WorkerKey, std::shared_ptr<utils::SerialWorker>> closing;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      closing.swap(workers_);
    }
    for (const auto & worker_entry : closing) {
      worker_entry.second->close();
    }
  }

  // Forgets requester sessions with nothing queued or running.
  void pruneIdle()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    for (auto worker_entry = workers_.begin(); worker_entry != workers_.end();) {
      // A use count above one means a post is handing a task to this worker right now.
      if (worker_entry->second.use_count() > 1 || worker_entry->second->busy()) {
        ++worker_entry;
        continue;
      }
      worker_entry = workers_.erase(worker_entry);
    }
  }

private:
  // A report describes one client session, but it is addressed to the identity: sessions of one
  // identity must not replace each other's waiting report. Without a session id the identity is the key.
  using WorkerKey = std::pair<std::string, std::optional<std::string>>;

  // What a send needs, kept apart from the workers so queued tasks never own their own queue.
  struct SendContext
  {
    SendContext(RoomConnection & room_connection_in, std::function<void(Clock::time_point)> on_send_start_in)
    : room_connection(room_connection_in)
    , on_send_start(std::move(on_send_start_in))
    {}

    RoomConnection & room_connection;
    std::function<void(Clock::time_point)> on_send_start;
    EventThrottle publish_failed_throttle{kLogThrottle};
    EventThrottle dropped_throttle{kLogThrottle};
  };

  // Null once closed.
  std::shared_ptr<utils::SerialWorker> workerFor(const WorkerKey & key)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return nullptr;
    }
    auto & worker = workers_[key];
    if (worker == nullptr) {
      worker = std::make_shared<utils::SerialWorker>(runner_, "status_send", 1U);
    }
    return worker;
  }

  // Runs on the worker thread and never touches lease manager state.
  static void send(SendContext & send_context, Job & job)
  {
    if (send_context.on_send_start != nullptr) {
      send_context.on_send_start(job.deadline);
    }

    for (const auto & pending : job.pending_tracks) {
      const auto qos = pending.probe->waitSettled(job.deadline);
      if (!qos.has_value()) {
        continue;
      }
      auto * status = std::get_if<SubscriptionStatus>(&job.report.statuses[pending.entry_index]);
      if (status == nullptr) {
        continue;
      }
      status->track_name = pending.track_name;
      status->qos = *qos;
    }

    // Recheck right before serializing so a track retired after its probe settled is cleared.
    for (const auto & pending : job.pending_tracks) {
      auto * status = std::get_if<SubscriptionStatus>(&job.report.statuses[pending.entry_index]);
      if (status == nullptr) {
        continue;
      }
      if (!pending.probe->publishedQos().has_value()) {
        status->track_name.clear();
        status->qos.reset();
      }
    }

    try {
      const std::string body = protocol::subscriptions::serialize(job.report);
      const std::vector<std::uint8_t> payload(body.begin(), body.end());
      const std::vector<std::string> destinations{job.requester_identity};
      send_context.room_connection.publishData(payload, true, destinations, protocol::kStatusTopic);
    } catch (const std::exception & exc) {
      const std::size_t pending = send_context.publish_failed_throttle.record();
      if (pending == 0U) {
        return;
      }

      LogEvent(kLogger, "subscription_status_publish_failed")
        .field("requester_identity", job.requester_identity)
        .fieldOr("session_id", job.session_id, "<absent>")
        .fieldQuoted("error", exc.what())
        .field("count", pending)
        .warn();
    }
  }

  std::shared_ptr<SendContext> send_context_;
  std::shared_ptr<utils::BlockingCallRunner> runner_;
  std::mutex mutex_;
  bool closed_ = false;
  std::map<WorkerKey, std::shared_ptr<utils::SerialWorker>> workers_;
};

SubscriptionLeaseManager::SubscriptionLeaseManager(
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
  RoomConnection & room_connection,
  AccessPolicy access_policy,
  const SubscriptionQosConfig * qos_config,
  const video::StreamConfig * video_stream_config,
  const audio::StreamConfig * audio_stream_config,
  Clock::duration heartbeat_lease_duration,
  Clock::duration status_create_wait,
  StatusSendStartHook on_status_send_start)
: node_interfaces_(std::move(parameters), std::move(topics), std::move(graph))
, room_connection_(room_connection)
, access_policy_(std::move(access_policy))
, qos_config_(qos_config)
, video_stream_config_(video_stream_config)
, audio_stream_config_(audio_stream_config)
, heartbeat_lease_duration_(heartbeat_lease_duration)
, status_create_wait_(status_create_wait)
, track_lanes_(std::make_shared<TrackLanes>(room_connection.blockingCalls()))
, status_outbox_(
    std::make_shared<StatusOutbox>(room_connection, room_connection.blockingCalls(), std::move(on_status_send_start)))
{}

SubscriptionLeaseManager::~SubscriptionLeaseManager()
{
  shutdown();
}

void SubscriptionLeaseManager::handleHeartbeatPayload(
  const std::string & requester_identity, const std::vector<std::uint8_t> & payload)
{
  if (is_shutdown_.load()) {
    return;
  }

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
  ExecutorSubmitter submit_to_executor)
{
  prune_timer_ = rclcpp::create_wall_timer(
    kPruneInterval,
    [this, submit_to_executor = std::move(submit_to_executor)]() {
      submit_to_executor([this]() { pruneExpiredLeases(); });
    },
    nullptr,
    base.get(),
    timers.get());
}

void SubscriptionLeaseManager::handleHeartbeat(
  const std::string & requester_identity, const SubscriptionHeartbeat & heartbeat)
{
  if (is_shutdown_.load()) {
    return;
  }

  const auto identity = resolveIdentity(requester_identity, heartbeat.session_id);
  if (!identity.has_value()) {
    return;
  }
  const auto & requester = *identity;

  const auto arrival = Clock::now();
  const auto expiry = arrival + heartbeat_lease_duration_;
  renewSessionLease(requester, heartbeat.session_id, expiry);

  publishStatusReport(
    requester, heartbeat.session_id, arrival + status_create_wait_, createStatusReport(heartbeat, requester, expiry));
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

SubscriptionLeaseManager::StatusDraft SubscriptionLeaseManager::createStatusReport(
  const SubscriptionHeartbeat & heartbeat, const std::string & requester_identity, Clock::time_point expiry)
{
  StatusDraft draft;
  draft.report.session_id = heartbeat.session_id;
  draft.report.lease_expiry = expiry;
  draft.report.statuses.reserve(heartbeat.demands.size() + heartbeat.unsupported.size());

  for (const auto & demand : heartbeat.demands) {
    appendDemandStatus(draft, requester_identity, demand, expiry);
  }
  for (const auto & unsupported : heartbeat.unsupported) {
    appendUnsupportedStatus(draft.report, requester_identity, unsupported);
  }

  return draft;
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
  StatusDraft & draft,
  const std::string & requester_identity,
  const SubscriptionDemand & demand,
  Clock::time_point expiry)
{
  // Bridge-owned `other_video` sources are config entries; subscribe ACLs apply to ROS topics.
  if (demand.kind == SubscriptionTargetKind::Topic && !access_policy_.allows(AccessOperation::Subscribe, demand.name)) {
    draft.report.statuses.emplace_back(SubscriptionErrorStatus{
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
    if (is_shutdown_.load()) {
      throw std::runtime_error("Subscription registry is shut down.");
    }
    const auto resolved = resolveDemand(demand);
    auto ensured = ensure(requester_identity, resolved, expiry);
    if (ensured.probe != nullptr) {
      draft.pending_tracks.push_back(PendingTrack{draft.report.statuses.size(), ensured.track_name, ensured.probe});
    }
    draft.report.statuses.emplace_back(std::move(ensured.status));
  } catch (const std::exception & exc) {
    draft.report.statuses.emplace_back(SubscriptionErrorStatus{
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
  // Key off the canonically resolved name, exactly as subscriptions are keyed, so a request finds
  // the publisher another client's subscription created and cached.
  const auto topics = node_interfaces_.get_node_topics_interface();
  const auto it = subscriptions_.find(makeKey(kind, resolveName(*topics, kind, name)));
  if (it == subscriptions_.end()) {
    return EchoOnceResult::None;
  }

  // Only data deliveries carry a cache; video and other non-data runtimes never do.
  const auto * data_publisher_ptr = std::get_if<DataPublisher>(&it->second.runtime);
  if (data_publisher_ptr == nullptr) {
    return EchoOnceResult::None;
  }

  const auto snapshot = (*data_publisher_ptr)->cachedMessage();
  if (!snapshot.has_value()) {
    return EchoOnceResult::None;
  }

  try {
    // The send is non-blocking (queued as a runner job), so a later transfer failure
    // is logged inside the sender, not surfaced here. We report Sent the moment the cached bytes are
    // handed off. `name` carries the resolved ROS topic so the client's one handler can route it.
    room_connection_.sendByteStream(
      protocol::kEchoOnceTopic,
      /*name=*/snapshot->name,
      protocol::kCdrContentType,
      snapshot->cdr,
      requester_identity);
  } catch (const std::exception & exc) {
    // The dispatch failed synchronously (e.g. the room dropped, or the runner is full). Report None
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
  Clock::time_point deadline,
  StatusDraft draft)
{
  // Session-only heartbeats skip status envelopes.
  if (draft.report.statuses.empty()) {
    return;
  }

  status_outbox_->post(StatusOutbox::Job{
    requester_identity,
    session_id,
    std::move(draft.report),
    std::move(draft.pending_tracks),
    deadline,
  });
}

SubscriptionLeaseManager::EnsuredStatus SubscriptionLeaseManager::ensure(
  const std::string & requester_identity, const ResolvedDemand & demand, Clock::time_point expiry)
{
  if (is_shutdown_.load()) {
    throw std::runtime_error("Subscription registry is shut down.");
  }

  const Lease lease{demand.preferred_interval_ms, expiry};
  if (auto it = subscriptions_.find(demand.key); it != subscriptions_.end()) {
    return renew(it->second, requester_identity, lease);
  }

  auto create_demand = demand;
  resolveDemandDelivery(create_demand);
  return create(create_demand, requester_identity, lease);
}

SubscriptionLeaseManager::EnsuredStatus SubscriptionLeaseManager::renew(
  Subscription & subscription, const std::string & requester_identity, const Lease & lease)
{
  std::shared_ptr<PublishProbe> probe;
  std::string track_name;
  try {
    subscription.leases[requester_identity] = lease;

    auto * runtime = std::get_if<DataPublisher>(&subscription.runtime);
    if (runtime == nullptr) {
      return EnsuredStatus{status(subscription), nullptr, ""};
    }

    auto & publisher = **runtime;
    publisher.setIntervalMs(minimumIntervalMs(subscription.leases));
    probe = publisher.publish();
    track_name = publisher.trackName();
  } catch (...) {
    LogEvent(kLogger, "subscription_renew_failed")
      .field("resource", subscription.name)
      .fieldEnum("kind", subscription.kind)
      .field("requester_identity", requester_identity)
      .fieldException("error", std::current_exception())
      .warn();

    throw;
  }

  return EnsuredStatus{status(subscription), std::move(probe), std::move(track_name)};
}

SubscriptionLeaseManager::EnsuredStatus SubscriptionLeaseManager::create(
  const ResolvedDemand & demand, const std::string & requester_identity, const Lease & lease)
{
  std::map<std::string, Lease> leases;
  leases.emplace(requester_identity, lease);

  try {
    std::shared_ptr<PublishProbe> probe;
    std::string track_name;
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
        qos_config_,
        track_lanes_);
      publisher->setIntervalMs(minimumIntervalMs(leases));
      probe = publisher->publish();
      track_name = publisher->trackName();
      return Runtime{std::move(publisher)};
    }();

    Subscription subscription{
      demand.kind,
      demand.name,
      demand.interface_type,
      std::move(leases),
      std::move(runtime),
    };
    auto it = subscriptions_.emplace(demand.key, std::move(subscription)).first;

    SubscriptionStatus result = status(it->second);
    LogEvent(kLogger, "subscription_created")
      .field("resource", it->second.name)
      .fieldEnum("kind", demand.kind)
      .fieldEnum("delivery", result.delivery)
      .field("requester_identity", requester_identity)
      .info();

    return EnsuredStatus{std::move(result), std::move(probe), std::move(track_name)};
  } catch (...) {
    LogEvent(kLogger, "subscription_create_failed")
      .field("resource", demand.name)
      .fieldEnum("kind", demand.kind)
      .field("requester_identity", requester_identity)
      .fieldException("error", std::current_exception())
      .warn();
    throw;
  }
}

void SubscriptionLeaseManager::pruneExpiredLeases()
{
  if (is_shutdown_.load()) {
    return;
  }

  const auto now = Clock::now();
  pruneSessionLeases(now);
  pruneLeases(now);
  track_lanes_->pruneIdle();
  status_outbox_->pruneIdle();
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

void SubscriptionLeaseManager::pruneLeases(Clock::time_point now)
{
  for (auto it = subscriptions_.begin(); it != subscriptions_.end();) {
    auto & subscription = it->second;
    bool removed_any = false;
    for (auto lease_it = subscription.leases.begin(); lease_it != subscription.leases.end();) {
      if (now < lease_it->second.expiry) {
        ++lease_it;
        continue;
      }

      removed_any = true;
      lease_it = subscription.leases.erase(lease_it);
    }

    if (!removed_any) {
      ++it;
      continue;
    }

    if (!subscription.leases.empty()) {
      if (const auto * publisher = std::get_if<DataPublisher>(&subscription.runtime); publisher != nullptr) {
        (*publisher)->setIntervalMs(minimumIntervalMs(subscription.leases));
      }
      ++it;
      continue;
    }

    LogEvent(kLogger, "subscription_pruned")
      .field("resource", subscription.name)
      .fieldEnum("kind", subscription.kind)
      .field("reason", kLeaseExpiredReason)
      .info();
    it = subscriptions_.erase(it);
  }
}

void SubscriptionLeaseManager::shutdown()
{
  prune_timer_.reset();

  if (is_shutdown_.exchange(true)) {
    return;
  }
  // Late statuses are refused, so nothing is sent for a registry that is going away.
  status_outbox_->close();
  if (!subscriptions_.empty()) {
    LogEvent(kLogger, "subscription_registry_shutdown_begin").field("subscription_count", subscriptions_.size()).info();
  }
  session_leases_.clear();
  auto owned_subscriptions = std::move(subscriptions_);
  subscriptions_.clear();

  owned_subscriptions.clear();
}

}  // namespace livekit_ros2_bridge
