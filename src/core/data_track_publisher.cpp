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

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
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
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/serialized_message.hpp"
#include "ros_interfaces/topic_creation.hpp"
#include "utils/callback_gate.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"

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

class DataTrackPublisher::Publication final
{
public:
  // Gates callbacks and keeps the LiveKit track alive while ROS callbacks drain.
  class State final
  {
  public:
    State(
      std::string ros_topic,
      std::string track_name,
      int interval_ms,
      RoomConnection & room_connection,
      const ForwardingLease & lease)
    : room_connection_(room_connection)
    , lease_(lease)
    , ros_topic_(std::move(ros_topic))
    , track_name_(std::move(track_name))
    , track_(room_connection_.publishDataTrack(track_name_))
    {
      if (track_ == nullptr) {
        throw std::runtime_error("LiveKit returned a null data track.");
      }
      interval_ms_ = interval_ms;
    }

    State(const State &) = delete;
    State & operator=(const State &) = delete;
    State(State &&) = delete;
    State & operator=(State &&) = delete;

    CallbackGate callback_gate_;

    void setTransientLocal(bool transient_local)
    {
      is_transient_local_ = transient_local;
    }

    void setIntervalMs(int interval_ms)
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      interval_ms_ = interval_ms;
    }

    bool isTransientLocal() const
    {
      return is_transient_local_;
    }

    std::shared_ptr<const std::vector<std::uint8_t>> cachedCdr() const
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      return cached_cdr_;
    }

    void push(const rclcpp::SerializedMessage & message)
    {
      // Throttle by arrival time, even when copying the frame takes a significant part of the interval.
      const auto received_at = std::chrono::steady_clock::now();
      const auto & cdr = message.get_rcl_serialized_message();
      std::shared_ptr<const std::vector<std::uint8_t>> cached;
      if (is_transient_local_) {
        // Build the buffer once outside state_mutex_ and share it immutably; echo-once reads and
        // the byte-stream send then alias this buffer instead of deep-copying the CDR.
        cached = std::make_shared<const std::vector<std::uint8_t>>(cdr.buffer, cdr.buffer + message.size());
      }

      {
        std::lock_guard<std::mutex> lock(state_mutex_);

        if (cached != nullptr) {
          cached_cdr_ = std::move(cached);
        }

        // A renewal received on time may still be resolving this topic. Keep its latest
        // transient sample, but do not forward or advance the throttle until renewed.
        if (!canPushLocked(received_at)) {
          return;
        }
      }

      const livekit::DataTrackFrame frame{std::vector<std::uint8_t>(cdr.buffer, cdr.buffer + message.size())};
      {
        // The lease or interval can change while copying a large message.
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!canPushLocked(received_at)) {
          return;
        }
        if (interval_ms_ != 0) {
          last_push_at_ = received_at;
        }
      }

      const auto result = room_connection_.tryPushDataTrack(track_, frame);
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

    void unpublish()
    {
      if (track_ == nullptr) {
        return;
      }

      try {
        room_connection_.unpublishDataTrack(track_);
        track_.reset();
      } catch (...) {
        // RoomConnection logs SDK unpublish failures before propagating them.
      }
    }

  private:
    bool canPushLocked(std::chrono::steady_clock::time_point received_at) const
    {
      return !lease_.expired() && (interval_ms_ == 0 || !last_push_at_ ||
                                   received_at - *last_push_at_ >= std::chrono::milliseconds(interval_ms_));
    }

    RoomConnection & room_connection_;
    ForwardingLease lease_;
    std::string ros_topic_;
    std::string track_name_;
    std::shared_ptr<livekit::LocalDataTrack> track_;

    // Per publication, so a failing topic is counted on its own.
    EventThrottle push_failed_throttle_{kLogThrottle};
    // Set once before registering the ROS callback or exposing the publication.
    bool is_transient_local_ = false;

    mutable std::mutex state_mutex_;
    int interval_ms_ = 0;
    std::optional<std::chrono::steady_clock::time_point> last_push_at_;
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
    const ForwardingLease & lease)
  : topics_(std::move(topics))
  , graph_(std::move(graph))
  , qos_config_(qos_config)
  , ros_topic_(std::move(ros_topic))
  , interface_type_(std::move(interface_type))
  , track_name_(std::move(track_name))
  , state_(std::make_shared<State>(ros_topic_, track_name_, interval_ms, room_connection, lease))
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
      state_->unpublish();
      throw;
    }
  }

  ~Publication()
  {
    (void)state_->callback_gate_.closeAndWait();
    subscription_.reset();
    state_->unpublish();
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

    subscription_ = ros_interfaces::createGenericSubscription(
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
  const ForwardingLease & lease)
: topics_(std::move(topics))
, graph_(std::move(graph))
, room_connection_(room_connection)
, qos_config_(qos_config)
, lease_(lease)
, ros_topic_(std::move(ros_topic))
, interface_type_(std::move(interface_type))
, track_name_(makeTrackName(ros_topic_))
{}

DataTrackPublisher::~DataTrackPublisher() = default;

void DataTrackPublisher::publish()
{
  if (publication_ != nullptr) {
    return;
  }

  try {
    publication_ = std::make_unique<Publication>(
      ros_topic_, interface_type_, track_name_, interval_ms_, topics_, graph_, room_connection_, qos_config_, lease_);
  } catch (...) {
    // Publish failures are logged at their owning boundary; later publish() calls retry.
  }
}

int DataTrackPublisher::intervalMs() const
{
  return interval_ms_;
}

bool DataTrackPublisher::isPublished() const
{
  return publication_ != nullptr;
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
