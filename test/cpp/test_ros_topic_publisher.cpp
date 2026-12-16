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

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "core/ros_topic_publisher.hpp"
#include "gtest/gtest.h"
#include "nlohmann/json.hpp"
#include "protocol/cdr.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/serialization.hpp"
#include "rosidl_runtime_cpp/traits.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "support/scoped_log_capture.hpp"
#include "utils/scope_exit.hpp"

namespace livekit_ros2_bridge
{
namespace
{

template <typename MessageT>
rclcpp::SerializedMessage serializeMessage(const MessageT & message)
{
  rclcpp::Serialization<MessageT> serialization;
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&message, &serialized);
  return serialized;
}

std::vector<std::uint8_t> serializedMessageBytes(const rclcpp::SerializedMessage & serialized)
{
  const auto & rcl_msg = serialized.get_rcl_serialized_message();
  return std::vector<std::uint8_t>(rcl_msg.buffer, rcl_msg.buffer + rcl_msg.buffer_length);
}

RosPublishRequest makeRequest(
  const std::string & ros_topic, const std::string & interface_type, rclcpp::SerializedMessage message)
{
  RosPublishRequest request;
  request.ros_topic = ros_topic;
  request.interface_type = interface_type;
  request.message = std::move(message);
  return request;
}

template <typename MessageT>
RosPublishRequest makeRequest(const std::string & ros_topic, const MessageT & message)
{
  return makeRequest(ros_topic, rosidl_generator_traits::name<MessageT>(), serializeMessage(message));
}

std::vector<std::uint8_t> payloadBytes(const std::string & payload)
{
  return std::vector<std::uint8_t>(payload.begin(), payload.end());
}

std::vector<std::uint8_t> makePayload(
  const std::string & ros_topic, const std::string & interface_type, const rclcpp::SerializedMessage & message)
{
  const std::string payload =
    nlohmann::json{
      {"topic", ros_topic},
      {"interface_type", interface_type},
      {"message", protocol::cdr::serialize(serializedMessageBytes(message))},
    }
      .dump();
  return payloadBytes(payload);
}

template <typename MessageT>
std::vector<std::uint8_t> makePayload(const std::string & ros_topic, const MessageT & message)
{
  return makePayload(ros_topic, rosidl_generator_traits::name<MessageT>(), serializeMessage(message));
}

AccessPolicy makeAccessPolicy(std::vector<std::string> allow = {}, std::vector<std::string> deny = {})
{
  AccessPolicyConfig config;
  config.publish.allow = std::move(allow);
  config.publish.deny = std::move(deny);
  return AccessPolicy(config);
}

// Pauses the first publish call so tests can observe concurrent callers while it holds the lock.
class PublishPauseHook final : public std::enable_shared_from_this<PublishPauseHook>
{
public:
  std::function<void()> hook()
  {
    const auto self = shared_from_this();
    return [self]() { self->pauseFirstPublish(); };
  }

  bool waitUntilPaused(std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(lock, timeout, [this]() { return is_paused_; });
  }

  void release()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      is_released_ = true;
    }
    condition_.notify_all();
  }

private:
  void pauseFirstPublish()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    ++call_count_;
    if (call_count_ != 1U) {
      return;
    }
    is_paused_ = true;
    condition_.notify_all();
    condition_.wait_for(lock, std::chrono::seconds(5), [this]() { return is_released_; });
  }

  std::mutex mutex_;
  std::condition_variable condition_;
  std::size_t call_count_ = 0U;
  bool is_paused_ = false;
  bool is_released_ = false;
};

constexpr auto kHangTimeout = std::chrono::seconds(5);
constexpr auto kBlockedObservationWindow = std::chrono::milliseconds(200);

struct DetachedTask final
{
  std::future<void> started;
  std::future<void> completed;
};

// Runs a task on a detached thread with start and completion handshakes. Tasks own shared state so
// a bounded wait can abandon a stuck task without leaving it touching destroyed test state.
template <typename Task>
DetachedTask startDetachedTask(Task task)
{
  auto started = std::make_shared<std::promise<void>>();
  auto completed = std::make_shared<std::promise<void>>();
  DetachedTask handles{started->get_future(), completed->get_future()};
  std::thread([task = std::move(task), started, completed]() mutable {
    started->set_value();
    try {
      task();
    } catch (...) {
      completed->set_exception(std::current_exception());
      return;
    }
    completed->set_value();
  }).detach();
  return handles;
}

bool waitUntilReady(std::future<void> & future, std::chrono::milliseconds timeout)
{
  if (future.wait_for(timeout) != std::future_status::ready) {
    return false;
  }
  future.get();
  return true;
}

class RosTopicPublisherHarness final
{
public:
  RosTopicPublisherHarness()
  {
    observer_context_ = std::make_shared<rclcpp::Context>();
    observer_context_->init(0, nullptr);

    rclcpp::NodeOptions observer_options;
    observer_options.context(observer_context_);
    observer_node_ = std::make_shared<rclcpp::Node>(nextNodeName("topic_publisher_observer"), observer_options);

    rclcpp::ExecutorOptions observer_executor_options;
    observer_executor_options.context = observer_context_;
    observer_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(observer_executor_options);
    observer_executor_->add_node(observer_node_);

    resetPublisher("topic_publisher_node");
  }

  ~RosTopicPublisherHarness()
  {
    publisher_executor_.reset();
    publisher_node_.reset();
    if (publisher_context_ && publisher_context_->is_valid()) {
      publisher_context_->shutdown("topic publisher test teardown");
    }
    publisher_context_.reset();

    observer_executor_.reset();
    observer_node_.reset();
    if (observer_context_ && observer_context_->is_valid()) {
      observer_context_->shutdown("topic publisher test teardown");
    }
    observer_context_.reset();
  }

  void resetPublisher(const std::string & node_prefix, const std::string & node_namespace = "/")
  {
    publisher_executor_.reset();
    publisher_node_.reset();
    if (publisher_context_ && publisher_context_->is_valid()) {
      publisher_context_->shutdown("topic publisher test reset");
    }

    publisher_context_ = std::make_shared<rclcpp::Context>();
    publisher_context_->init(0, nullptr);

    rclcpp::NodeOptions publisher_options;
    publisher_options.context(publisher_context_);
    publisher_node_ = std::make_shared<rclcpp::Node>(nextNodeName(node_prefix), node_namespace, publisher_options);

    rclcpp::ExecutorOptions publisher_executor_options;
    publisher_executor_options.context = publisher_context_;
    publisher_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(publisher_executor_options);
    publisher_executor_->add_node(publisher_node_);
  }

  rclcpp::Node & publisherNode() const
  {
    return *publisher_node_;
  }

  rclcpp::Node & observerNode() const
  {
    return *observer_node_;
  }

  RosTopicPublisher makePublisher(AccessPolicy access_policy) const
  {
    return RosTopicPublisher(
      publisher_node_->get_node_topics_interface(),
      publisher_node_->get_node_graph_interface(),
      std::move(access_policy));
  }

  RosTopicPublisher makePublisher(AccessPolicy access_policy, std::size_t max_topics) const
  {
    return RosTopicPublisher(
      publisher_node_->get_node_topics_interface(),
      publisher_node_->get_node_graph_interface(),
      std::move(access_policy),
      max_topics);
  }

  RosTopicPublisher makePublisher(
    AccessPolicy access_policy, std::size_t max_topics, std::function<void()> before_publish_hook) const
  {
    return RosTopicPublisher(
      publisher_node_->get_node_topics_interface(),
      publisher_node_->get_node_graph_interface(),
      std::move(access_policy),
      max_topics,
      std::move(before_publish_hook));
  }

  std::shared_ptr<RosTopicPublisher> makeSharedPublisher(
    AccessPolicy access_policy, std::size_t max_topics, std::function<void()> before_publish_hook) const
  {
    return std::make_shared<RosTopicPublisher>(
      publisher_node_->get_node_topics_interface(),
      publisher_node_->get_node_graph_interface(),
      std::move(access_policy),
      max_topics,
      std::move(before_publish_hook));
  }

  bool spinUntil(const std::function<bool()> & predicate, std::chrono::milliseconds timeout = std::chrono::seconds(2))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      spinSome();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    spinSome();
    return predicate();
  }

  std::size_t countPublishers(const std::string & topic)
  {
    spinSome();
    return observer_node_->count_publishers(topic);
  }

  bool waitForPublisherSubscriberMatch(
    const std::string & topic, std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    return spinUntil(
      [&]() {
        return publisher_node_->count_subscribers(topic) != 0U && observer_node_->count_publishers(topic) != 0U;
      },
      timeout);
  }

  bool waitForTopicType(
    const std::string & topic,
    const std::string & interface_type,
    std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    return spinUntil(
      [&]() {
        const auto topics = publisher_node_->get_node_graph_interface()->get_topic_names_and_types();
        const auto found = topics.find(topic);
        return found != topics.end() && found->second.size() == 1U && found->second.front() == interface_type;
      },
      timeout);
  }

  template <typename MessageT>
  bool waitForTopicType(const std::string & topic, std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    return waitForTopicType(topic, rosidl_generator_traits::name<MessageT>(), timeout);
  }

private:
  static std::string nextNodeName(const std::string & prefix)
  {
    static std::atomic<std::size_t> counter{0U};
    return prefix + "_" + std::to_string(counter.fetch_add(1U));
  }

  void spinSome()
  {
    if (publisher_executor_ && publisher_context_ && publisher_context_->is_valid()) {
      publisher_executor_->spin_some();
    }
    if (observer_executor_ && observer_context_ && observer_context_->is_valid()) {
      observer_executor_->spin_some();
    }
  }

  std::shared_ptr<rclcpp::Context> publisher_context_;
  std::shared_ptr<rclcpp::Context> observer_context_;
  std::shared_ptr<rclcpp::Node> publisher_node_;
  std::shared_ptr<rclcpp::Node> observer_node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> publisher_executor_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> observer_executor_;
};

void expectTopicNotPublished(
  RosTopicPublisherHarness & harness,
  const std::string & topic,
  const std::optional<sensor_msgs::msg::BatteryState> & received_message)
{
  EXPECT_FALSE(harness.spinUntil([&]() { return received_message.has_value(); }, std::chrono::milliseconds(200)));
  EXPECT_EQ(harness.countPublishers(topic), 0U);
}

TEST(TopicPublisherTest, PublishesMessagesToRequestedTopic)
{
  RosTopicPublisherHarness harness;
  const std::string topic = "/battery/cmd";

  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  auto publisher = harness.makePublisher(makeAccessPolicy({topic}));
  ASSERT_TRUE(harness.waitForTopicType<sensor_msgs::msg::BatteryState>(topic));
  sensor_msgs::msg::BatteryState message;
  message.voltage = 48.5F;
  message.percentage = 0.75F;

  publisher.publish("alice", makeRequest(topic, message));
  ASSERT_TRUE(harness.waitForPublisherSubscriberMatch(topic));
  received_message.reset();
  publisher.publish("alice", makeRequest(topic, message));

  ASSERT_TRUE(harness.spinUntil([&]() { return received_message.has_value(); }));
  EXPECT_NEAR(received_message->voltage, 48.5F, 1e-6F);
  EXPECT_NEAR(received_message->percentage, 0.75F, 1e-6F);
}

TEST(TopicPublisherTest, PayloadParsesAndPublishesMessageToRequestedTopic)
{
  RosTopicPublisherHarness harness;
  const std::string topic = "/battery/payload_cmd";

  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  auto publisher = harness.makePublisher(makeAccessPolicy({topic}));
  ASSERT_TRUE(harness.waitForTopicType<sensor_msgs::msg::BatteryState>(topic));
  sensor_msgs::msg::BatteryState message;
  message.voltage = 48.5F;
  message.percentage = 0.75F;

  const std::vector<std::uint8_t> payload = makePayload(topic, message);
  publisher.handlePayload("alice", payload);
  ASSERT_TRUE(harness.waitForPublisherSubscriberMatch(topic));
  received_message.reset();
  publisher.handlePayload("alice", payload);

  ASSERT_TRUE(harness.spinUntil([&]() { return received_message.has_value(); }));
  EXPECT_NEAR(received_message->voltage, 48.5F, 1e-6F);
  EXPECT_NEAR(received_message->percentage, 0.75F, 1e-6F);
}

TEST(TopicPublisherTest, PayloadResolvesTopicWithPublisherNodeContext)
{
  RosTopicPublisherHarness harness;
  harness.resetPublisher("topic_publisher_node", "/robot");
  const std::string request_topic = "battery/namespaced_cmd";
  const std::string resolved_topic =
    harness.publisherNode().get_node_topics_interface()->resolve_topic_name(request_topic);

  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    resolved_topic, rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  auto publisher = harness.makePublisher(makeAccessPolicy({resolved_topic}));
  ASSERT_TRUE(harness.waitForTopicType<sensor_msgs::msg::BatteryState>(resolved_topic));
  sensor_msgs::msg::BatteryState message;
  message.voltage = 24.5F;

  const std::vector<std::uint8_t> payload = makePayload(request_topic, message);
  publisher.handlePayload("alice", payload);
  ASSERT_TRUE(harness.waitForPublisherSubscriberMatch(resolved_topic));
  received_message.reset();
  publisher.handlePayload("alice", payload);

  ASSERT_TRUE(harness.spinUntil([&]() { return received_message.has_value(); }));
  EXPECT_NEAR(received_message->voltage, 24.5F, 1e-6F);
}

TEST(TopicPublisherTest, InvalidPayloadIsDroppedWithoutPublishing)
{
  RosTopicPublisherHarness harness;
  const std::string topic = "/battery/invalid_payload";

  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  auto publisher = harness.makePublisher(makeAccessPolicy({topic}));

  EXPECT_NO_THROW(publisher.handlePayload("alice", payloadBytes("{")));

  expectTopicNotPublished(harness, topic, received_message);
}

TEST(TopicPublisherTest, PayloadWithoutRequesterIdentityIsDropped)
{
  RosTopicPublisherHarness harness;
  const std::string topic = "/battery/anonymous_payload";

  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  auto publisher = harness.makePublisher(makeAccessPolicy({topic}));
  sensor_msgs::msg::BatteryState message;

  publisher.handlePayload("", makePayload(topic, message));

  expectTopicNotPublished(harness, topic, received_message);
}

TEST(TopicPublisherTest, RejectsDeniedPublishRequests)
{
  RosTopicPublisherHarness harness;
  const std::string topic = "/battery/blocked";

  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  auto publisher = harness.makePublisher(makeAccessPolicy({"/battery/allowed"}));

  sensor_msgs::msg::BatteryState message;

  publisher.publish("alice", makeRequest(topic, message));

  expectTopicNotPublished(harness, topic, received_message);
}

TEST(TopicPublisherTest, CacheSizeOneRejectsNewTopicAndKeepsExistingPublisher)
{
  RosTopicPublisherHarness harness;
  const std::string first_topic = "/battery/first";
  const std::string second_topic = "/battery/second";

  std::vector<float> first_topic_voltages;
  std::vector<float> second_topic_voltages;
  [[maybe_unused]] const auto first_subscription =
    harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
      first_topic, rclcpp::QoS(10), [&first_topic_voltages](const sensor_msgs::msg::BatteryState & message) {
        first_topic_voltages.push_back(message.voltage);
      });
  [[maybe_unused]] const auto second_subscription =
    harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
      second_topic, rclcpp::QoS(10), [&second_topic_voltages](const sensor_msgs::msg::BatteryState & message) {
        second_topic_voltages.push_back(message.voltage);
      });

  auto publisher = harness.makePublisher(makeAccessPolicy({"/battery/*"}), 1U);
  ASSERT_TRUE(harness.waitForTopicType<sensor_msgs::msg::BatteryState>(first_topic));
  ASSERT_TRUE(harness.waitForTopicType<sensor_msgs::msg::BatteryState>(second_topic));

  sensor_msgs::msg::BatteryState message;
  message.voltage = 48.5F;
  publisher.publish("alice", makeRequest(first_topic, message));
  ASSERT_TRUE(harness.waitForPublisherSubscriberMatch(first_topic));
  const auto first_topic_deliveries_before_confirmed_publish = first_topic_voltages.size();
  publisher.publish("alice", makeRequest(first_topic, message));

  ASSERT_TRUE(
    harness.spinUntil([&]() { return first_topic_voltages.size() > first_topic_deliveries_before_confirmed_publish; }));
  EXPECT_NEAR(first_topic_voltages.back(), 48.5F, 1e-6F);
  EXPECT_EQ(harness.countPublishers(first_topic), 1U);

  message.voltage = 47.0F;
  publisher.publish("alice", makeRequest(second_topic, message));

  EXPECT_FALSE(harness.spinUntil([&]() { return second_topic_voltages.size() == 1U; }, std::chrono::milliseconds(200)));
  EXPECT_EQ(harness.countPublishers(first_topic), 1U);
  EXPECT_EQ(harness.countPublishers(second_topic), 0U);

  const auto first_topic_deliveries_before_final_publish = first_topic_voltages.size();
  message.voltage = 50.0F;
  publisher.publish("alice", makeRequest(first_topic, message));

  ASSERT_TRUE(
    harness.spinUntil([&]() { return first_topic_voltages.size() > first_topic_deliveries_before_final_publish; }));
  EXPECT_NEAR(first_topic_voltages.back(), 50.0F, 1e-6F);
  EXPECT_EQ(harness.countPublishers(first_topic), 1U);
  EXPECT_EQ(harness.countPublishers(second_topic), 0U);
}

TEST(TopicPublisherTest, CachedPublisherPinsTypeOnCacheHits)
{
  RosTopicPublisherHarness harness;
  const std::string topic = "/battery/cached_type";

  std::vector<float> received_voltages;
  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(10), [&received_voltages](const sensor_msgs::msg::BatteryState & message) {
      received_voltages.push_back(message.voltage);
    });

  auto publisher = harness.makePublisher(makeAccessPolicy({topic}));
  ASSERT_TRUE(harness.waitForTopicType<sensor_msgs::msg::BatteryState>(topic));

  sensor_msgs::msg::BatteryState first_message;
  first_message.voltage = 48.5F;
  publisher.publish("alice", makeRequest(topic, first_message));
  ASSERT_TRUE(harness.waitForPublisherSubscriberMatch(topic));

  sensor_msgs::msg::BatteryState second_message;
  second_message.voltage = 49.0F;
  publisher.publish("alice", makeRequest(topic, second_message));

  // Discovery can complete before the first publication reaches the subscription.
  ASSERT_TRUE(harness.spinUntil(
    [&]() { return !received_voltages.empty() && received_voltages.back() == second_message.voltage; }));
  EXPECT_NEAR(received_voltages.back(), 49.0F, 1e-6F);

  const auto deliveries_after_second_publish = received_voltages.size();
  std_msgs::msg::String wrong_message;
  wrong_message.data = "wrong type";
  publisher.publish("alice", makeRequest(topic, wrong_message));

  EXPECT_FALSE(harness.spinUntil(
    [&]() { return received_voltages.size() > deliveries_after_second_publish; }, std::chrono::milliseconds(200)));
  EXPECT_EQ(harness.countPublishers(topic), 1U);
}

TEST(TopicPublisherTest, RejectsRequestsWhoseDeclaredTypeDoesNotMatchTheGraph)
{
  RosTopicPublisherHarness harness;
  const std::string topic = "/battery/invalid";

  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  auto publisher = harness.makePublisher(makeAccessPolicy({topic}));
  ASSERT_TRUE(harness.waitForTopicType<sensor_msgs::msg::BatteryState>(topic));

  std_msgs::msg::String wrong_message;

  publisher.publish("alice", makeRequest(topic, wrong_message));

  expectTopicNotPublished(harness, topic, received_message);
}

TEST(TopicPublisherTest, RejectsRequestsForTopicsMissingFromTheGraph)
{
  RosTopicPublisherHarness harness;
  const std::string topic = "/battery/missing";

  auto publisher = harness.makePublisher(makeAccessPolicy({topic}));

  sensor_msgs::msg::BatteryState message;

  publisher.publish("alice", makeRequest(topic, message));

  EXPECT_FALSE(harness.spinUntil(
    [&]() { return harness.observerNode().count_publishers(topic) != 0U; }, std::chrono::milliseconds(200)));
}

// Each rejection site owns its throttle window, so a different site logging the same event and
// reason in the same window must still log, while a repeat of one site is folded away.
TEST(TopicPublisherTest, RejectionSitesThrottleIndependentlyWithinOneWindow)
{
  RosTopicPublisherHarness harness;
  test_support::ScopedLogCapture logs;
  const std::string unresolvable_topic = "/invalid!topic";
  const std::string missing_topic = "/battery/throttle_missing";
  const std::string blocked_topic = "/battery/throttle_blocked";
  auto publisher = harness.makePublisher(makeAccessPolicy({"/battery/*"}, {blocked_topic}));
  sensor_msgs::msg::BatteryState message;

  for (int repeat = 0; repeat < 2; ++repeat) {
    publisher.publish("alice", makeRequest(unresolvable_topic, message));
    publisher.publish("alice", makeRequest(missing_topic, message));
    publisher.publish("alice", makeRequest(blocked_topic, message));
  }

  // Exactly one line per site, so each repeat was folded and none was hidden by another site.
  const std::vector<std::string> single_line_count{"1"};
  EXPECT_EQ(
    logs.fieldValues({"topic_publish_request_rejected", "reason=invalid_request", "topic=/invalid!topic"}, "count"),
    single_line_count);
  EXPECT_EQ(
    logs.fieldValues(
      {"topic_publish_request_rejected", "reason=invalid_request", "topic=/battery/throttle_missing"}, "count"),
    single_line_count);
  EXPECT_EQ(
    logs.fieldValues(
      {"topic_publish_request_rejected", "reason=forbidden", "topic=/battery/throttle_blocked"}, "count"),
    single_line_count);
}

TEST(TopicPublisherTest, CacheFullAndTypeMismatchRejectionsThrottleSeparately)
{
  RosTopicPublisherHarness harness;
  const std::string cached_topic = "/battery/throttle_cached";
  const std::string rejected_topic = "/battery/throttle_rejected";

  [[maybe_unused]] const auto subscription = harness.observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
    cached_topic, rclcpp::QoS(10), [](const sensor_msgs::msg::BatteryState &) {});
  auto publisher = harness.makePublisher(makeAccessPolicy({"/battery/*"}), 1U);
  ASSERT_TRUE(harness.waitForTopicType<sensor_msgs::msg::BatteryState>(cached_topic));

  sensor_msgs::msg::BatteryState message;
  publisher.publish("alice", makeRequest(cached_topic, message));

  test_support::ScopedLogCapture logs;
  publisher.publish("alice", makeRequest(rejected_topic, message));
  publisher.publish("alice", makeRequest(rejected_topic, message));

  EXPECT_EQ(
    logs.fieldValues({"topic_publish_request_rejected", "reason=publisher_cache_full"}, "count"),
    std::vector<std::string>{"1"});

  // A type mismatch on the cached topic reaches the invalid_request site, a different throttle.
  publisher.publish("alice", makeRequest(cached_topic, std_msgs::msg::String{}));

  EXPECT_EQ(
    logs.fieldValues({"topic_publish_request_rejected", "reason=invalid_request"}, "count"),
    std::vector<std::string>{"1"});
}

TEST(TopicPublisherTest, RejectedPayloadsAreLoggedOncePerReasonWithCount)
{
  RosTopicPublisherHarness harness;
  test_support::ScopedLogCapture logs;
  auto publisher = harness.makePublisher(makeAccessPolicy({"/battery/*"}));
  const auto valid_payload = makePayload("/battery/throttle_payload", sensor_msgs::msg::BatteryState{});

  publisher.handlePayload("alice", payloadBytes("{"));
  publisher.handlePayload("", valid_payload);
  publisher.handlePayload("alice", payloadBytes("{"));
  publisher.handlePayload("", valid_payload);

  EXPECT_EQ(
    logs.fieldValues({"livekit_packet_rejected", "reason=invalid_publish_request"}, "count"),
    std::vector<std::string>{"1"});
  EXPECT_EQ(
    logs.fieldValues({"livekit_packet_rejected", "reason=missing_requester_identity"}, "count"),
    std::vector<std::string>{"1"});
}

struct ConcurrentFirstPublishState final
{
  explicit ConcurrentFirstPublishState(const std::string & topic)
  {
    auto voltages = received_voltages;
    subscription = harness->observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
      topic, rclcpp::QoS(10), [voltages](const sensor_msgs::msg::BatteryState & message) {
        voltages->push_back(message.voltage);
      });
    publisher = harness->makeSharedPublisher(makeAccessPolicy({topic}), 50U, pause_hook->hook());
  }

  std::shared_ptr<RosTopicPublisherHarness> harness = std::make_shared<RosTopicPublisherHarness>();
  std::shared_ptr<PublishPauseHook> pause_hook = std::make_shared<PublishPauseHook>();
  std::shared_ptr<std::vector<float>> received_voltages = std::make_shared<std::vector<float>>();
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr subscription;
  std::shared_ptr<RosTopicPublisher> publisher;
};

TEST(TopicPublisherTest, ConcurrentFirstPublishesCreateOnePublisherAndPreserveOrder)
{
  const std::string topic = "/battery/concurrent_first";
  auto state = std::make_shared<ConcurrentFirstPublishState>(topic);
  ASSERT_TRUE(state->harness->waitForTopicType<sensor_msgs::msg::BatteryState>(topic));

  sensor_msgs::msg::BatteryState first_message;
  first_message.voltage = 48.5F;
  sensor_msgs::msg::BatteryState second_message;
  second_message.voltage = 49.5F;
  const RosPublishRequest first_request = makeRequest(topic, first_message);
  const RosPublishRequest second_request = makeRequest(topic, second_message);
  const ScopeExit release_pause_hook([state]() { state->pause_hook->release(); });

  auto first_task = startDetachedTask([state, first_request]() { state->publisher->publish("alice", first_request); });
  ASSERT_TRUE(waitUntilReady(first_task.started, kHangTimeout)) << "first publish task did not start";
  ASSERT_TRUE(state->pause_hook->waitUntilPaused(kHangTimeout)) << "first publish did not reach the pause hook";
  ASSERT_TRUE(state->harness->waitForPublisherSubscriberMatch(topic))
    << "publisher did not match the observer subscription";

  auto second_task =
    startDetachedTask([state, second_request]() { state->publisher->publish("alice", second_request); });
  ASSERT_TRUE(waitUntilReady(second_task.started, kHangTimeout)) << "second publish task did not start";
  EXPECT_EQ(second_task.completed.wait_for(kBlockedObservationWindow), std::future_status::timeout)
    << "second publish finished while the first publish was paused";

  state->pause_hook->release();
  ASSERT_TRUE(waitUntilReady(first_task.completed, kHangTimeout)) << "first publish did not finish";
  ASSERT_TRUE(waitUntilReady(second_task.completed, kHangTimeout)) << "second publish did not finish";

  ASSERT_TRUE(state->harness->spinUntil([&]() { return state->received_voltages->size() >= 2U; }));
  EXPECT_EQ(*state->received_voltages, (std::vector<float>{48.5F, 49.5F}));
  EXPECT_EQ(state->harness->countPublishers(topic), 1U);
}

struct ShutdownRaceState final
{
  explicit ShutdownRaceState(const std::string & topic)
  {
    auto message = received_message;
    subscription = harness->observerNode().create_subscription<sensor_msgs::msg::BatteryState>(
      topic, rclcpp::QoS(10), [message](const sensor_msgs::msg::BatteryState & update) { *message = update; });
    publisher = harness->makeSharedPublisher(makeAccessPolicy({topic}), 50U, pause_hook->hook());
  }

  std::shared_ptr<RosTopicPublisherHarness> harness = std::make_shared<RosTopicPublisherHarness>();
  std::shared_ptr<PublishPauseHook> pause_hook = std::make_shared<PublishPauseHook>();
  std::shared_ptr<std::optional<sensor_msgs::msg::BatteryState>> received_message =
    std::make_shared<std::optional<sensor_msgs::msg::BatteryState>>();
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr subscription;
  std::shared_ptr<RosTopicPublisher> publisher;
};

TEST(TopicPublisherTest, ShutdownWaitsForInFlightPublishAndBlocksLaterPublishes)
{
  const std::string topic = "/battery/shutdown_race";
  auto state = std::make_shared<ShutdownRaceState>(topic);
  ASSERT_TRUE(state->harness->waitForTopicType<sensor_msgs::msg::BatteryState>(topic));

  sensor_msgs::msg::BatteryState message;
  const RosPublishRequest request = makeRequest(topic, message);
  const ScopeExit release_pause_hook([state]() { state->pause_hook->release(); });

  auto publish_task = startDetachedTask([state, request]() { state->publisher->publish("alice", request); });
  ASSERT_TRUE(waitUntilReady(publish_task.started, kHangTimeout)) << "publish task did not start";
  ASSERT_TRUE(state->pause_hook->waitUntilPaused(kHangTimeout)) << "publish did not reach the pause hook";

  auto shutdown_task = startDetachedTask([state]() { state->publisher->shutdown(); });
  ASSERT_TRUE(waitUntilReady(shutdown_task.started, kHangTimeout)) << "shutdown task did not start";
  EXPECT_EQ(shutdown_task.completed.wait_for(kBlockedObservationWindow), std::future_status::timeout)
    << "shutdown finished while the in-flight publish was paused";

  state->pause_hook->release();
  ASSERT_TRUE(waitUntilReady(publish_task.completed, kHangTimeout)) << "in-flight publish did not finish";
  ASSERT_TRUE(waitUntilReady(shutdown_task.completed, kHangTimeout)) << "shutdown did not finish";
  ASSERT_TRUE(state->harness->spinUntil([&]() { return state->harness->countPublishers(topic) == 0U; }));
  EXPECT_NO_THROW(state->publisher->shutdown());

  state->received_message->reset();
  sensor_msgs::msg::BatteryState late_message;
  state->publisher->publish("alice", makeRequest(topic, late_message));

  EXPECT_FALSE(
    state->harness->spinUntil([&]() { return state->received_message->has_value(); }, std::chrono::milliseconds(200)));
  EXPECT_EQ(state->harness->countPublishers(topic), 0U);
}

}  // namespace
}  // namespace livekit_ros2_bridge
