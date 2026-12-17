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

#include "core/ros_topic_publisher.hpp"

#include <cstddef>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "protocol/topic_publish_json.hpp"
#include "protocol/validation_error.hpp"
#include "rclcpp/create_generic_publisher.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/serialized_message.hpp"
#include "ros_interfaces/graph_lookup.hpp"
#include "ros_interfaces/topic_creation.hpp"
#include "utils/log_event.hpp"

namespace livekit_ros2_bridge
{

namespace
{

constexpr std::size_t kPublisherDepth = 10U;
constexpr std::size_t kDefaultMaxTopics = 50U;
const auto kLogger = rclcpp::get_logger("livekit_ros2_bridge.ros_topic_publisher");

}  // namespace

RosTopicPublisher::RosTopicPublisher(
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
  AccessPolicy policy)
: RosTopicPublisher(std::move(topics), std::move(graph), std::move(policy), kDefaultMaxTopics)
{}

RosTopicPublisher::RosTopicPublisher(
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
  AccessPolicy policy,
  std::size_t max_topics,
  BeforePublishHook before_publish_hook)
: topics_(std::move(topics))
, graph_(std::move(graph))
, policy_(std::move(policy))
, max_topics_(max_topics)
, before_publish_hook_(std::move(before_publish_hook))
{}

RosTopicPublisher::~RosTopicPublisher()
{
  shutdown();
}

void RosTopicPublisher::handlePayload(const std::string & requester_identity, const std::vector<std::uint8_t> & payload)
{
  if (requester_identity.empty()) {
    if (const std::size_t pending = missing_requester_identity_throttle_.record(); pending > 0U) {
      LogEvent(kLogger, "livekit_packet_rejected")
        .field("reason", "missing_requester_identity")
        .field("count", pending)
        .warn();
    }
    return;
  }

  try {
    // Keep a later packet from overtaking this one while it is decoded.
    std::lock_guard<std::mutex> lock(mutex_);
    publishLocked(requester_identity, protocol::topic_publish::parse(payload));
  } catch (const std::exception & exc) {
    const std::size_t pending = invalid_publish_request_throttle_.record();
    if (pending == 0U) {
      return;
    }

    const auto * validation = dynamic_cast<const protocol::ValidationError *>(&exc);
    LogEvent(kLogger, "livekit_packet_rejected")
      .field("reason", "invalid_publish_request")
      .fieldOr("requester_identity", requester_identity)
      .fieldOr("request_field", validation == nullptr ? std::string_view{} : validation->field())
      .fieldQuoted("error", exc.what())
      .field("count", pending)
      .warn();
  }
}

void RosTopicPublisher::publish(const std::string & requester_identity, const RosPublishRequest & request)
{
  std::lock_guard<std::mutex> lock(mutex_);
  publishLocked(requester_identity, request);
}

void RosTopicPublisher::publishLocked(const std::string & requester_identity, const RosPublishRequest & request)
{
  if (is_shutdown_) {
    return;
  }

  std::string topic;
  try {
    topic = topics_->resolve_topic_name(request.ros_topic);
  } catch (const std::exception & exc) {
    if (const std::size_t pending = unresolvable_topic_throttle_.record(); pending > 0U) {
      LogEvent(kLogger, "topic_publish_request_rejected")
        .field("reason", "invalid_request")
        .fieldOr("topic", request.ros_topic)
        .fieldOr("requester_identity", requester_identity)
        .fieldQuoted("error", exc.what())
        .field("count", pending)
        .warn();
    }

    return;
  }

  if (!policy_.allows(AccessOperation::Publish, topic)) {
    if (const std::size_t pending = forbidden_throttle_.record(); pending > 0U) {
      LogEvent(kLogger, "topic_publish_request_rejected")
        .field("reason", "forbidden")
        .fieldOr("topic", topic)
        .fieldOr("requester_identity", requester_identity)
        .field("count", pending)
        .warn();
    }

    return;
  }

  const auto entry = publishers_.find(topic);
  const bool was_cached = entry != publishers_.end();
  if (!was_cached && publishers_.size() >= max_topics_) {
    if (const std::size_t pending = cache_full_throttle_.record(); pending > 0U) {
      LogEvent(kLogger, "topic_publish_request_rejected")
        .field("reason", "publisher_cache_full")
        .fieldOr("topic", topic)
        .fieldOr("requester_identity", requester_identity)
        .field("max_topics", max_topics_)
        .field("count", pending)
        .warn();
    }
    return;
  }

  std::string type;
  std::shared_ptr<rclcpp::GenericPublisher> publisher;

  try {
    if (was_cached) {
      type = entry->second.type;
      publisher = entry->second.publisher;
    } else {
      type = ros_interfaces::requireSingleType(graph_->get_topic_names_and_types(), topic, "topic");
    }

    if (type != request.interface_type) {
      throw std::invalid_argument("type mismatch expected=" + type + " got=" + request.interface_type);
    }
  } catch (const std::exception & exc) {
    if (const std::size_t pending = invalid_request_throttle_.record(); pending > 0U) {
      LogEvent(kLogger, "topic_publish_request_rejected")
        .field("reason", "invalid_request")
        .fieldOr("topic", topic)
        .fieldOr("requester_identity", requester_identity)
        .fieldOr("interface_type", request.interface_type)
        .fieldQuoted("error", exc.what())
        .field("count", pending)
        .warn();
    }

    return;
  }

  try {
    if (!was_cached) {
      const rclcpp::QoS qos(kPublisherDepth);
      std::lock_guard<std::mutex> creation_lock(ros_interfaces::topic_creation_mutex);
      publisher = rclcpp::create_generic_publisher(topics_, topic, type, qos);
    }

    if (before_publish_hook_) {
      before_publish_hook_(publisher);
    }
    publisher->publish(request.message);
    if (!was_cached) {
      publishers_.emplace(topic, Entry{type, std::move(publisher)});
    }
  } catch (const std::exception & exc) {
    LogEvent(kLogger, "topic_publish_request_failed")
      .fieldOr("topic", topic)
      .fieldOr("requester_identity", requester_identity)
      .fieldOr("interface_type", type)
      .fieldQuoted("error", exc.what())
      .error();
  }
}

void RosTopicPublisher::shutdown()
{
  std::size_t count = 0U;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_shutdown_) {
      return;
    }
    is_shutdown_ = true;
    count = publishers_.size();
    publishers_.clear();
  }

  if (count == 0U) {
    return;
  }

  LogEvent(kLogger, "topic_publisher_state_changed")
    .field("reason", "shutdown")
    .field("cached_publishers", count)
    .info();
}

}  // namespace livekit_ros2_bridge
