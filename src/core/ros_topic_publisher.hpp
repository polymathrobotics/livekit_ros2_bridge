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
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "core/access_policy.hpp"
#include "protocol/topic_publish.hpp"
#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "utils/event_throttle.hpp"

namespace livekit_ros2_bridge
{

class RosTopicPublisher final
{
public:
  using BeforePublishHook = std::function<void(const std::shared_ptr<rclcpp::GenericPublisher> &)>;

  RosTopicPublisher(
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    AccessPolicy policy);
  RosTopicPublisher(
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    AccessPolicy policy,
    std::size_t max_topics,
    BeforePublishHook before_publish_hook = {});
  ~RosTopicPublisher();

  // Invalid or denied requests, ROS publisher errors, and calls after shutdown
  // are dropped without throwing. `request.message` is serialized ROS CDR bytes
  // for `request.interface_type`; first publish pins the topic to its graph type.
  void publish(const std::string & requester_identity, const RosPublishRequest & request);

  // Malformed payloads and missing requester identities are logged and dropped.
  void handlePayload(const std::string & requester_identity, const std::vector<std::uint8_t> & payload);

  void shutdown();

private:
  struct Entry
  {
    std::string type;
    std::shared_ptr<rclcpp::GenericPublisher> publisher;
  };

  static constexpr auto kLogThrottle = std::chrono::seconds(5);

  void publishLocked(const std::string & requester_identity, const RosPublishRequest & request);

  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_;
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph_;
  AccessPolicy policy_;
  std::size_t max_topics_;

  // Serializes packet decoding through publication with shutdown.
  std::mutex mutex_;
  bool is_shutdown_ = false;
  std::unordered_map<std::string, Entry> publishers_;
  // Optional test hook invoked under the mutex before each publish.
  BeforePublishHook before_publish_hook_;

  // One throttle per rejection site, so a repeated reason is counted on its own and never hides another.
  EventThrottle missing_requester_identity_throttle_{kLogThrottle};
  EventThrottle invalid_publish_request_throttle_{kLogThrottle};
  EventThrottle unresolvable_topic_throttle_{kLogThrottle};
  EventThrottle forbidden_throttle_{kLogThrottle};
  EventThrottle cache_full_throttle_{kLogThrottle};
  EventThrottle invalid_request_throttle_{kLogThrottle};
};

}  // namespace livekit_ros2_bridge
