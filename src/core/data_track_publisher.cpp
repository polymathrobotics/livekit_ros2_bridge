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

#include "core/data_track_publisher.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/room_connection.hpp"
#include "core/subscription_qos.hpp"
#include "livekit/data_track_error.h"
#include "livekit/data_track_frame.h"
#include "livekit/result.h"
#include "rclcpp/create_generic_subscription.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/serialized_message.hpp"
#include "utils/blocking_call_runner.hpp"
#include "utils/callback_gate.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"
#include "utils/serial_worker.hpp"

namespace livekit_ros2_bridge
{

namespace
{

constexpr std::size_t kSubscriptionDepth = 2U;
constexpr auto kLogThrottle = std::chrono::seconds(5);
const auto kLogger = rclcpp::get_logger("livekit_ros2_bridge.data_track_publisher");

std::string makeTrackName(const std::string & ros_topic)
{
  std::string name = "lkros.data";
  name.reserve(name.size() + ros_topic.size());
  for (char ch : ros_topic) {
    name.push_back(ch == '/' ? '.' : ch);
  }
  return name;
}

}  // namespace

std::optional<SubscriptionQos> PublishProbe::waitSettled(TimePoint deadline) const
{
  std::unique_lock<std::mutex> lock(mutex_);
  settled_changed_.wait_until(lock, deadline, [this]() { return settled_ || retired_; });
  if (retired_ || !settled_) {
    return std::nullopt;
  }
  return qos_;
}

std::optional<SubscriptionQos> PublishProbe::publishedQos() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (retired_ || !settled_) {
    return std::nullopt;
  }
  return qos_;
}

void PublishProbe::settle(std::optional<SubscriptionQos> qos)
{
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (settled_ || retired_) {
      return;
    }
    settled_ = true;
    qos_ = std::move(qos);
  }
  settled_changed_.notify_all();
}

void PublishProbe::retire()
{
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    retired_ = true;
    qos_.reset();
  }
  settled_changed_.notify_all();
}

TrackLanes::TrackLanes(std::shared_ptr<utils::BlockingCallRunner> runner)
: runner_(std::move(runner))
{}

TrackLanes::~TrackLanes() = default;

bool TrackLanes::post(
  const std::string & track_name, std::function<void()> task, utils::BlockingCallRunner::Priority priority)
{
  std::shared_ptr<utils::SerialWorker> lane;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    auto & slot = lanes_[track_name];
    if (slot == nullptr) {
      slot = std::make_shared<utils::SerialWorker>(runner_, "data_track:" + track_name, kLaneCapacity);
    }
    lane = slot;
  }
  // Posted outside the map lock, because an inline runner runs the task before post returns.
  return lane->post(std::move(task), priority);
}

std::size_t TrackLanes::laneCount() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return lanes_.size();
}

void TrackLanes::pruneIdle()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  for (auto lane_entry = lanes_.begin(); lane_entry != lanes_.end();) {
    // A use count above one means a post is handing a task to this lane right now.
    if (lane_entry->second.use_count() > 1 || lane_entry->second->busy()) {
      ++lane_entry;
      continue;
    }
    lane_entry = lanes_.erase(lane_entry);
  }
}

class DataTrackPublisher::Publication final
{
public:
  // Gates callbacks and owns the LiveKit track, which is created off the executor.
  class State final : public std::enable_shared_from_this<State>
  {
  public:
    State(
      std::string ros_topic,
      std::string interface_type,
      std::string track_name,
      int interval_ms,
      RoomConnection & room_connection,
      std::shared_ptr<TrackLanes> track_lanes)
    : room_connection_(room_connection)
    , track_lanes_(std::move(track_lanes))
    , ros_topic_(std::move(ros_topic))
    , interface_type_(std::move(interface_type))
    , track_name_(std::move(track_name))
    , interval_ms_(interval_ms)
    {}

    State(const State &) = delete;
    State & operator=(const State &) = delete;
    State(State &&) = delete;
    State & operator=(State &&) = delete;

    CallbackGate callback_gate_;

    void setTransientLocal(bool transient_local)
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      is_transient_local_ = transient_local;
    }

    void setIntervalMs(int interval_ms)
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      interval_ms_ = interval_ms;
    }

    bool isTransientLocal() const
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      return is_transient_local_;
    }

    bool isPublished() const
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      return phase_ == Phase::Published;
    }

    // Only a published track answers from the cache, so echo-once never reports Sent without one.
    std::shared_ptr<const std::vector<std::uint8_t>> cachedCdr() const
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (phase_ != Phase::Published) {
        return nullptr;
      }
      return cached_cdr_;
    }

    // Starts the create call unless one is running or done; returns the probe while one is in flight.
    std::shared_ptr<PublishProbe> ensureTrack()
    {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (phase_ == Phase::Creating) {
          return probe_;
        }
        if (phase_ != Phase::NotStarted) {
          return nullptr;
        }
        phase_ = Phase::Creating;
        probe_ = std::make_shared<PublishProbe>();
      }

      // A create that is dropped before it runs settles as failed, so a later call can retry.
      auto guard = std::make_shared<CreateGuard>(weak_from_this());
      (void)track_lanes_->post(
        track_name_,
        [guard = std::move(guard)]() {
          guard->started = true;
          const auto state = guard->state.lock();
          if (state == nullptr) {
            return;
          }
          state->runCreate();
        },
        utils::BlockingCallRunner::Priority::Droppable);

      std::lock_guard<std::mutex> lock(state_mutex_);
      return phase_ == Phase::Creating ? probe_ : nullptr;
    }

    void push(const rclcpp::SerializedMessage & message)
    {
      const auto & cdr = message.get_rcl_serialized_message();
      std::shared_ptr<livekit::LocalDataTrack> track;

      {
        std::lock_guard<std::mutex> lock(state_mutex_);

        if (is_transient_local_) {
          // Build the buffer once and share it immutably; echo-once reads and the byte-stream
          // send then alias this buffer instead of deep-copying the (possibly large) CDR.
          cached_cdr_ = std::make_shared<const std::vector<std::uint8_t>>(cdr.buffer, cdr.buffer + message.size());
        }

        // Without a track the message only feeds the cache, and must not start the suppression window.
        if (track_ == nullptr) {
          return;
        }
        track = track_;

        if (interval_ms_ != 0) {
          const auto now = std::chrono::steady_clock::now();
          if (!last_push_at_) {
            last_push_at_ = now;
          } else if (now - *last_push_at_ < std::chrono::milliseconds(interval_ms_)) {
            return;
          } else {
            last_push_at_ = now;
          }
        }
      }

      const auto result = room_connection_.tryPushDataTrack(
        track, livekit::DataTrackFrame{std::vector<std::uint8_t>(cdr.buffer, cdr.buffer + message.size())});
      if (result) {
        return;
      }

      const std::size_t pending = push_failed_throttle_.record();
      if (pending == 0U) {
        return;
      }

      const auto & error = result.error();
      LogEvent(kLogger, "data_track_push_failed")
        .field("resource", ros_topic_)
        .field("track_name", track_name_)
        .fieldEnum("sdk_error_code", error.code)
        .fieldOrQuoted("error", error.message)
        .field("count", pending)
        .warn();
    }

    // Never blocks. A track that exists is unpublished on its lane; one still being created is
    // unpublished by the create job itself when it returns.
    void retire()
    {
      std::shared_ptr<livekit::LocalDataTrack> track;
      std::shared_ptr<PublishProbe> probe;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (phase_ == Phase::Retired) {
          return;
        }
        phase_ = Phase::Retired;
        track = std::move(track_);
        probe = probe_;
      }

      if (probe != nullptr) {
        probe->retire();
      }
      if (track == nullptr) {
        return;
      }

      // The task keeps the lanes alive, so ~TrackLanes at manager teardown cannot drop a queued unpublish.
      const bool queued = track_lanes_->post(
        track_name_,
        [&room_connection = room_connection_, track, keep_lanes = track_lanes_]() {
          unpublishQuietly(room_connection, track);
        },
        utils::BlockingCallRunner::Priority::Required);
      if (queued) {
        return;
      }

      const std::size_t pending = unpublish_dropped_throttle_.record();
      if (pending == 0U) {
        return;
      }

      LogEvent(kLogger, "data_track_unpublish_dropped")
        .field("resource", ros_topic_)
        .field("track_name", track_name_)
        .field("reason", "refused")
        .field("count", pending)
        .warn();
    }

  private:
    enum class Phase
    {
      NotStarted,
      Creating,
      Published,
      Retired,
    };

    // Settles a create that never ran, so the phase does not stay Creating forever.
    struct CreateGuard
    {
      explicit CreateGuard(std::weak_ptr<State> weak_state)
      : state(std::move(weak_state))
      {}

      ~CreateGuard()
      {
        if (started) {
          return;
        }
        if (const auto locked = state.lock(); locked != nullptr) {
          locked->abandonCreate();
        }
      }

      CreateGuard(const CreateGuard &) = delete;
      CreateGuard & operator=(const CreateGuard &) = delete;

      std::weak_ptr<State> state;
      std::atomic<bool> started{false};
    };

    static void unpublishQuietly(
      RoomConnection & room_connection, const std::shared_ptr<livekit::LocalDataTrack> & track)
    {
      try {
        room_connection.unpublishDataTrack(track);
      } catch (...) {
        // RoomConnection logs SDK unpublish failures before propagating them.
      }
    }

    // Runs on the lane thread, holding no lock across the SDK call.
    void runCreate()
    {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (phase_ != Phase::Creating) {
          return;
        }
      }

      std::shared_ptr<livekit::LocalDataTrack> track;
      std::exception_ptr failure;
      bool already_logged = false;
      try {
        track = room_connection_.publishDataTrack(track_name_);
        if (track == nullptr) {
          throw std::logic_error("LiveKit returned a null data track.");
        }
      } catch (const std::runtime_error &) {
        // RoomConnection logs data_track_publish_failed before it throws a runtime_error.
        failure = std::current_exception();
        already_logged = true;
        track = nullptr;
      } catch (...) {
        failure = std::current_exception();
        track = nullptr;
      }

      std::shared_ptr<livekit::LocalDataTrack> late_track;
      std::shared_ptr<PublishProbe> probe;
      std::optional<SubscriptionQos> qos;
      const auto record_result = [&]() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        probe = probe_;
        if (phase_ == Phase::Retired) {
          late_track = std::move(track);
          return;
        }
        if (failure != nullptr) {
          phase_ = Phase::NotStarted;
          return;
        }
        track_ = std::move(track);
        phase_ = Phase::Published;
        qos = SubscriptionQos{is_transient_local_ ? "transient_local" : "volatile"};
      };
      record_result();

      if (probe != nullptr) {
        probe->settle(qos);
      }
      if (late_track != nullptr) {
        unpublishQuietly(room_connection_, late_track);
        return;
      }
      if (failure == nullptr || already_logged) {
        return;
      }

      const std::size_t pending = create_failed_throttle_.record();
      if (pending == 0U) {
        return;
      }

      LogEvent(kLogger, "data_track_publish_failed")
        .field("resource", ros_topic_)
        .field("interface_type", interface_type_)
        .field("track_name", track_name_)
        .fieldException("error", failure)
        .field("count", pending)
        .warn();
    }

    void abandonCreate()
    {
      std::shared_ptr<PublishProbe> probe;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (phase_ != Phase::Creating) {
          return;
        }
        phase_ = Phase::NotStarted;
        probe = probe_;
      }
      probe->settle(std::nullopt);
    }

    RoomConnection & room_connection_;
    std::shared_ptr<TrackLanes> track_lanes_;
    std::string ros_topic_;
    std::string interface_type_;
    std::string track_name_;

    // Per publication, so a failing topic is counted on its own.
    EventThrottle push_failed_throttle_{kLogThrottle};
    EventThrottle create_failed_throttle_{kLogThrottle};
    EventThrottle unpublish_dropped_throttle_{kLogThrottle};

    mutable std::mutex state_mutex_;
    Phase phase_ = Phase::NotStarted;
    std::shared_ptr<PublishProbe> probe_;
    std::shared_ptr<livekit::LocalDataTrack> track_;
    int interval_ms_ = 0;
    std::optional<std::chrono::steady_clock::time_point> last_push_at_;
    bool is_transient_local_ = false;
    std::shared_ptr<const std::vector<std::uint8_t>> cached_cdr_;
  };

  Publication(
    std::string ros_topic,
    std::string interface_type,
    std::string track_name,
    int interval_ms,
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    RoomConnection & room_connection,
    const SubscriptionQosConfig * qos_config,
    std::shared_ptr<TrackLanes> track_lanes)
  : topics_(std::move(topics))
  , graph_(std::move(graph))
  , qos_config_(qos_config)
  , ros_topic_(std::move(ros_topic))
  , interface_type_(std::move(interface_type))
  , track_name_(std::move(track_name))
  , state_(std::make_shared<State>(
      ros_topic_, interface_type_, track_name_, interval_ms, room_connection, std::move(track_lanes)))
  {
    try {
      subscribe();
    } catch (...) {
      LogEvent(kLogger, "data_track_publish_failed")
        .field("resource", ros_topic_)
        .field("interface_type", interface_type_)
        .field("track_name", track_name_)
        .fieldException("error", std::current_exception())
        .warn();
      throw;
    }
  }

  // Never blocks on the SDK: the track is unpublished on its lane after the callbacks drain.
  ~Publication()
  {
    (void)state_->callback_gate_.closeAndWait();
    subscription_.reset();
    state_->retire();
  }

  Publication(const Publication &) = delete;
  Publication & operator=(const Publication &) = delete;
  Publication(Publication &&) = delete;
  Publication & operator=(Publication &&) = delete;

  void setIntervalMs(int interval_ms)
  {
    state_->setIntervalMs(interval_ms);
  }

  bool isTransientLocal() const
  {
    return state_->isTransientLocal();
  }

  bool isPublished() const
  {
    return state_->isPublished();
  }

  std::shared_ptr<PublishProbe> ensureTrack()
  {
    return state_->ensureTrack();
  }

  std::shared_ptr<const std::vector<std::uint8_t>> cachedCdr() const
  {
    return state_->cachedCdr();
  }

private:
  void subscribe()
  {
    const rclcpp::QoS base_qos{rclcpp::KeepLast(kSubscriptionDepth)};
    const ResolvedSubscriptionQos qos = resolveSubscriptionQos(graph_, ros_topic_, base_qos, qos_config_);

    if (qos.source != SubscriptionQosResolutionSource::Fallback || qos.mixed_reliability || qos.mixed_durability) {
      LogEvent(kLogger, "subscription_qos_resolved")
        .field("resource", ros_topic_)
        .field("interface_type", interface_type_)
        .field("publisher_count", qos.publisher_count)
        .fieldEnum("source", qos.source)
        .fieldEnum("reliability", qos.qos.reliability())
        .fieldEnum("durability", qos.qos.durability())
        .fieldIf(qos.mixed_reliability, "mixed_reliability", true)
        .fieldIf(qos.mixed_durability, "mixed_durability", true)
        .fieldIfNotEmpty("override_id", qos.override_id)
        .info();
    }

    state_->setTransientLocal(qos.qos.durability() == rclcpp::DurabilityPolicy::TransientLocal);

    subscription_ = rclcpp::create_generic_subscription(
      topics_,
      ros_topic_,
      interface_type_,
      qos.qos,
      [weak_state = std::weak_ptr<State>(state_)](std::shared_ptr<rclcpp::SerializedMessage> message) {
        const auto state = weak_state.lock();
        if (state == nullptr) {
          return;
        }
        (void)state->callback_gate_.run([&state, &message]() { state->push(*message); });
      });
  }

  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_;
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph_;
  const SubscriptionQosConfig * qos_config_;

  std::string ros_topic_;
  std::string interface_type_;
  std::string track_name_;

  std::shared_ptr<State> state_;
  std::shared_ptr<rclcpp::GenericSubscription> subscription_;
};

DataTrackPublisher::DataTrackPublisher(
  std::string ros_topic,
  std::string interface_type,
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
  RoomConnection & room_connection,
  const SubscriptionQosConfig * qos_config,
  std::shared_ptr<TrackLanes> track_lanes)
: topics_(std::move(topics))
, graph_(std::move(graph))
, room_connection_(room_connection)
, qos_config_(qos_config)
, track_lanes_(std::move(track_lanes))
, ros_topic_(std::move(ros_topic))
, interface_type_(std::move(interface_type))
, track_name_(makeTrackName(ros_topic_))
{}

DataTrackPublisher::~DataTrackPublisher() = default;

std::shared_ptr<PublishProbe> DataTrackPublisher::publish()
{
  if (publication_ == nullptr) {
    try {
      publication_ = std::make_unique<Publication>(
        ros_topic_,
        interface_type_,
        track_name_,
        interval_ms_,
        topics_,
        graph_,
        room_connection_,
        qos_config_,
        track_lanes_);
    } catch (...) {
      // Publish failures are logged at their owning boundary; later publish() calls retry.
      return nullptr;
    }
  }

  return publication_->ensureTrack();
}

int DataTrackPublisher::intervalMs() const
{
  return interval_ms_;
}

bool DataTrackPublisher::isPublished() const
{
  return publication_ != nullptr && publication_->isPublished();
}

SubscriptionQos DataTrackPublisher::qos() const
{
  const bool is_transient_local = publication_ != nullptr && publication_->isTransientLocal();
  return SubscriptionQos{is_transient_local ? "transient_local" : "volatile"};
}

void DataTrackPublisher::setIntervalMs(int interval_ms)
{
  interval_ms_ = interval_ms;
  if (publication_ == nullptr) {
    return;
  }

  publication_->setIntervalMs(interval_ms);
}

const std::string & DataTrackPublisher::trackName() const
{
  return track_name_;
}

std::optional<CachedMessage> DataTrackPublisher::cachedMessage() const
{
  if (publication_ == nullptr) {
    return std::nullopt;
  }
  auto cdr = publication_->cachedCdr();
  if (cdr == nullptr) {
    return std::nullopt;
  }
  return CachedMessage{ros_topic_, std::move(cdr)};
}

}  // namespace livekit_ros2_bridge
