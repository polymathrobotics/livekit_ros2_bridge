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

#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <utility>

#include "rclcpp/create_generic_publisher.hpp"
#include "rclcpp/create_generic_subscription.hpp"
#include "rclcpp/create_publisher.hpp"
#include "rclcpp/create_subscription.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/version.h"
#include "ros_interfaces/entity_lifecycle.hpp"

namespace livekit_ros2_bridge::ros_interfaces
{

// Humble predates the node type cache and deferred event binding. Keep
// its standard factories and serialize creation for ROSIDL there.
#if RCLCPP_VERSION_GTE(28, 0, 0)
namespace detail
{

template <typename Base>
struct TopicEndpoint final : Base
{
  using Base::Base;

  void guardHandle()
  {
    if constexpr (std::is_base_of_v<rclcpp::SubscriptionBase, Base>) {
      guardFinalRelease(this->subscription_handle_);
    } else {
      guardFinalRelease(this->publisher_handle_);
    }
  }
};

template <typename Options, typename Factory>
auto makeEndpoint(Options options, Factory create)
{
  // Bind default events only after they can share the guarded RCL handle.
  options.use_default_callbacks = false;
  std::unique_lock<std::mutex> lock(entity_lifecycle_mutex);
  auto endpoint = create(options);
  endpoint->guardHandle();
  // Adding to the callback group takes its own mutex. The executor can
  // release the last handle while already holding that mutex.
  lock.unlock();
  endpoint->bind_event_callbacks({}, true);
  return endpoint;
}

}  // namespace detail
#endif

inline auto createGenericPublisher(
  const rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr & topics,
  const std::string & topic,
  const std::string & type,
  const rclcpp::QoS & qos)
{
#if RCLCPP_VERSION_GTE(28, 0, 0)
  auto publisher = detail::makeEndpoint(rclcpp::PublisherOptions{}, [&](const auto & options) {
    auto library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
    using Endpoint = detail::TopicEndpoint<rclcpp::GenericPublisher>;
    return std::make_shared<Endpoint>(topics->get_node_base_interface(), std::move(library), topic, type, qos, options);
  });
  topics->add_publisher(publisher, nullptr);
  return publisher;
#else
  std::lock_guard<std::mutex> lock(entity_lifecycle_mutex);
  return rclcpp::create_generic_publisher(topics, topic, type, qos);
#endif
}

template <typename Callback>
auto createGenericSubscription(
  const rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr & topics,
  const std::string & topic,
  const std::string & type,
  const rclcpp::QoS & qos,
  Callback callback)
{
#if RCLCPP_VERSION_GTE(28, 0, 0)
  rclcpp::AnySubscriptionCallback<rclcpp::SerializedMessage, std::allocator<void>> cb;
  cb.set(std::move(callback));
  auto subscription = detail::makeEndpoint(rclcpp::SubscriptionOptions{}, [&](const auto & options) {
    auto library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
    using Endpoint = detail::TopicEndpoint<rclcpp::GenericSubscription>;
    auto * base = topics->get_node_base_interface();
    return std::make_shared<Endpoint>(base, std::move(library), topic, type, qos, cb, options);
  });
  topics->add_subscription(subscription, nullptr);
  return subscription;
#else
  std::lock_guard<std::mutex> lock(entity_lifecycle_mutex);
  return rclcpp::create_generic_subscription(topics, topic, type, qos, std::move(callback));
#endif
}

template <typename Message, typename Interfaces>
auto createPublisher(Interfaces & interfaces, const std::string & topic, const rclcpp::QoS & qos)
{
#if RCLCPP_VERSION_GTE(28, 0, 0)
  auto topics = interfaces.get_node_topics_interface();
  auto * base = topics->get_node_base_interface();
  auto publisher = detail::makeEndpoint(rclcpp::PublisherOptions{}, [&](const auto & options) {
    return std::make_shared<detail::TopicEndpoint<rclcpp::Publisher<Message>>>(base, topic, qos, options);
  });
  publisher->post_init_setup(base, topic, qos, rclcpp::PublisherOptions{});
  topics->add_publisher(publisher, nullptr);
  return publisher;
#else
  std::lock_guard<std::mutex> lock(entity_lifecycle_mutex);
  return rclcpp::create_publisher<Message>(interfaces, topic, qos);
#endif
}

#if RCLCPP_VERSION_GTE(28, 0, 0) && !RCLCPP_VERSION_GTE(33, 2, 0)
namespace detail
{

// Match rclcpp's opt-in statistics for typed subscriptions. Its publisher
// registers a type on the same node, so it needs the same lifetime guard.
template <typename Interfaces>
auto subscriptionStatistics(Interfaces & interfaces)
{
  using Statistics = rclcpp::topic_statistics::SubscriptionTopicStatistics;
  auto topics = interfaces.get_node_topics_interface();
  auto * base = topics->get_node_base_interface();
  if (!base->get_enable_topic_statistics_default()) {
    return std::shared_ptr<Statistics>{};
  }
  const auto options = rclcpp::SubscriptionOptions{}.topic_stats_options;
  auto publisher =
    createPublisher<statistics_msgs::msg::MetricsMessage>(interfaces, options.publish_topic, options.qos);
  auto statistics = std::make_shared<Statistics>(base->get_name(), publisher);
  auto publish = [weak = std::weak_ptr<Statistics>(statistics)]() {
    if (auto stats = weak.lock()) {
      stats->publish_message_and_reset_measurements();
    }
  };
  statistics->set_publisher_timer(
    rclcpp::create_wall_timer(options.publish_period, publish, nullptr, base, topics->get_node_timers_interface()));
  return statistics;
}

}  // namespace detail
#endif

template <typename Message, typename Interfaces, typename Callback>
auto createSubscription(Interfaces & interfaces, const std::string & topic, const rclcpp::QoS & qos, Callback callback)
{
#if RCLCPP_VERSION_GTE(28, 0, 0)
  using Subscription = rclcpp::Subscription<Message>;
  auto topics = interfaces.get_node_topics_interface();
  auto * base = topics->get_node_base_interface();
  rclcpp::AnySubscriptionCallback<Message, std::allocator<void>> cb;
  cb.set(std::move(callback));
  auto memory = Subscription::MessageMemoryStrategyType::create_default();
  #if !RCLCPP_VERSION_GTE(33, 2, 0)
  auto statistics = detail::subscriptionStatistics(interfaces);
  #endif
  auto subscription = detail::makeEndpoint(rclcpp::SubscriptionOptions{}, [&](const auto & options) {
    using Endpoint = detail::TopicEndpoint<Subscription>;
    const auto & type = rclcpp::get_message_type_support_handle<Message>();
  #if RCLCPP_VERSION_GTE(33, 2, 0)
    return std::make_shared<Endpoint>(base, type, topic, qos, cb, options, memory);
  #else
    return std::make_shared<Endpoint>(base, type, topic, qos, cb, options, memory, statistics);
  #endif
  });
  subscription->post_init_setup(base, qos, rclcpp::SubscriptionOptions{});
  topics->add_subscription(subscription, nullptr);
  return subscription;
#else
  std::lock_guard<std::mutex> lock(entity_lifecycle_mutex);
  return rclcpp::create_subscription<Message>(interfaces, topic, qos, std::move(callback));
#endif
}

}  // namespace livekit_ros2_bridge::ros_interfaces
