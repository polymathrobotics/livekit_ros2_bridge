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

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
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
  using Clock = std::chrono::steady_clock;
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
    BeforePublishHook before_publish_hook = {},
    std::function<Clock::time_point()> now = Clock::now);
  ~RosTopicPublisher();

  // Invalid or denied requests, ROS publisher errors, and calls after shutdown
  // are dropped without throwing. `request.message` is serialized ROS CDR bytes
  // for `request.interface_type`; first publish pins the topic to its graph type.
  void publish(const std::string & requester_identity, const RosPublishRequest & request);

  // Copy the packet for ordered processing off the LiveKit callback thread.
  void handlePayload(const std::string & requester_identity, const std::vector<std::uint8_t> & payload);

  // Stop accepting packets and discard pending work without waiting for DDS.
  void beginShutdown();
  // Also wait for in-flight publishes and release cached publishers.
  void shutdown();

private:
  struct Packet
  {
    Clock::time_point received_at;
    std::string requester_identity;
    std::vector<std::uint8_t> payload;
  };

  void processPackets();
  void processPayload(const std::string & requester_identity, const std::vector<std::uint8_t> & payload);

  struct Entry
  {
    std::string type;
    std::shared_ptr<rclcpp::GenericPublisher> publisher;
  };

  static constexpr auto kLogThrottle = std::chrono::seconds(5);

  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_;
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph_;
  AccessPolicy policy_;
  std::size_t max_topics_;
  std::function<Clock::time_point()> now_;

  // Keep the packet queue independent of the potentially blocking ROS calls.
  std::mutex queue_mutex_;
  std::condition_variable ready_;
  std::deque<Packet> packets_;
  std::atomic<bool> stopping_{false};
  std::once_flag shutdown_once_;

  std::mutex publish_mutex_;
  std::unordered_map<std::string, Entry> publishers_;
  // Optional test hook invoked under the mutex before each publish.
  BeforePublishHook before_publish_hook_;

  // One throttle per rejection site, so a repeated reason is counted on its own and never hides another.
  EventThrottle queue_full_throttle_{kLogThrottle};
  EventThrottle queue_expired_throttle_{kLogThrottle};
  EventThrottle missing_requester_identity_throttle_{kLogThrottle};
  EventThrottle invalid_publish_request_throttle_{kLogThrottle};
  EventThrottle unresolvable_topic_throttle_{kLogThrottle};
  EventThrottle forbidden_throttle_{kLogThrottle};
  EventThrottle cache_full_throttle_{kLogThrottle};
  EventThrottle invalid_request_throttle_{kLogThrottle};
  EventThrottle packet_handler_failed_throttle_{kLogThrottle};

  std::thread worker_;
};

}  // namespace livekit_ros2_bridge
