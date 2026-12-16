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
#include <cstddef>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "core/data_track_publisher.hpp"
#include "gtest/gtest.h"
#include "rclcpp/logging.hpp"
#include "rosidl_runtime_cpp/traits.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "support/detached_task.hpp"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/zombie_test_support.hpp"

namespace livekit_ros2_bridge
{
namespace
{

using test_support::finishesWithin;
using test_support::ScopedRclcppInit;
using test_support::waitForTopicType;
using test_support::waitUntil;

// Positive waits return as soon as the event happens, so a generous bound only costs time on failure.
constexpr auto kPositiveWait = test_support::Gate::kDefaultWait;

sensor_msgs::msg::BatteryState makeBatteryState()
{
  sensor_msgs::msg::BatteryState message;
  message.header.stamp.sec = 3;
  message.header.stamp.nanosec = 4000;
  message.voltage = 48.5F;
  message.temperature = 22.25F;
  message.current = -1.5F;
  message.charge = 18.0F;
  message.capacity = 20.0F;
  message.design_capacity = 21.0F;
  message.percentage = 0.9F;
  message.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
  message.cell_voltage = {4.1F, 4.0F};
  return message;
}

const char * batteryStateInterfaceType()
{
  return rosidl_generator_traits::name<sensor_msgs::msg::BatteryState>();
}

std::shared_ptr<DataTrackPublisher> createDataTrackPublisher(
  rclcpp::Node & node,
  FakeRoomConnection & room_connection,
  const std::string & ros_topic,
  std::shared_ptr<TrackLanes> track_lanes = nullptr)
{
  if (track_lanes == nullptr) {
    track_lanes = std::make_shared<TrackLanes>(room_connection.blockingCalls());
  }
  return std::make_shared<DataTrackPublisher>(
    ros_topic,
    batteryStateInterfaceType(),
    node.get_node_topics_interface(),
    node.get_node_graph_interface(),
    room_connection,
    nullptr,
    std::move(track_lanes));
}

template <typename PublisherT, typename MessageT>
bool publishUntil(
  rclcpp::executors::SingleThreadedExecutor & executor,
  const std::shared_ptr<PublisherT> & publisher,
  const MessageT & message,
  const std::function<bool()> & predicate,
  std::chrono::milliseconds timeout = kPositiveWait)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    publisher->publish(message);
    executor.spin_some();
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return predicate();
}

template <typename PublisherT, typename MessageT>
bool publishUntilFrameCount(
  rclcpp::executors::SingleThreadedExecutor & executor,
  const std::shared_ptr<PublisherT> & publisher,
  const MessageT & message,
  const FakeRoomConnection & room_connection,
  std::size_t expected_count,
  std::chrono::milliseconds timeout = kPositiveWait)
{
  return publishUntil(
    executor,
    publisher,
    message,
    [&]() { return room_connection.state->pushed_data_track_frames.size() == expected_count; },
    timeout);
}

template <typename PublisherT, typename MessageT>
void publishAndDrain(
  rclcpp::executors::SingleThreadedExecutor & executor,
  const std::shared_ptr<PublisherT> & publisher,
  const MessageT & message,
  std::chrono::milliseconds settle_time)
{
  publisher->publish(message);
  executor.spin_some();
  std::this_thread::sleep_for(settle_time);
  executor.spin_some();
}

TEST(DataTrackPublisherTest, SuppressesMessagesAccordingToAppliedInterval)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_interval_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/per_track_interval";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  track_publisher->setIntervalMs(150);
  track_publisher->publish();
  const auto message = makeBatteryState();

  ASSERT_TRUE(publishUntilFrameCount(executor, publisher, message, room_connection, 1U));

  publishAndDrain(executor, publisher, message, std::chrono::milliseconds(60));
  EXPECT_EQ(room_connection.state->pushed_data_track_frames.size(), 1U);

  std::this_thread::sleep_for(std::chrono::milliseconds(160));
  ASSERT_TRUE(publishUntilFrameCount(executor, publisher, message, room_connection, 2U));
}

// Each publication owns its throttle, so one failing topic cannot hide another's push failure.
TEST(DataTrackPublisherTest, PushFailureIsLoggedOncePerPublicationWithCount)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_push_failure_log_test");
  FakeRoomConnection room_connection;
  const std::string first_topic = "/battery/push_failure_first";
  const std::string second_topic = "/battery/push_failure_second";
  auto first_ros_publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(first_topic, rclcpp::QoS(10));
  auto second_ros_publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(second_topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, first_topic, batteryStateInterfaceType()));
  ASSERT_TRUE(waitForTopicType(executor, node, second_topic, batteryStateInterfaceType()));

  auto first_track_publisher = createDataTrackPublisher(*node, room_connection, first_topic);
  auto second_track_publisher = createDataTrackPublisher(*node, room_connection, second_topic);
  const std::string first_track_name = first_track_publisher->trackName();
  std::atomic<int> first_topic_push_attempts{0};
  room_connection.state->try_push_data_track_handler =
    [&first_topic_push_attempts, &first_track_name](const std::string & track_name, const livekit::DataTrackFrame &) {
      if (track_name == first_track_name) {
        first_topic_push_attempts++;
      }
      return livekit::Result<void, livekit::LocalDataTrackTryPushError>::failure(
        livekit::LocalDataTrackTryPushError{livekit::LocalDataTrackTryPushErrorCode::QUEUE_FULL, "queue full"});
    };
  first_track_publisher->publish();
  second_track_publisher->publish();
  const auto message = makeBatteryState();

  test_support::ScopedLogCapture logs;
  const std::string first_resource = "resource=" + first_topic;
  const std::string second_resource = "resource=" + second_topic;
  ASSERT_TRUE(publishUntil(executor, first_ros_publisher, message, [&]() {
    return logs.countLines({"data_track_push_failed", first_resource.c_str()}) == 1U;
  }));
  ASSERT_TRUE(publishUntil(executor, second_ros_publisher, message, [&]() {
    return logs.countLines({"data_track_push_failed", second_resource.c_str()}) == 1U;
  }));
  EXPECT_EQ(
    logs.fieldValues({"data_track_push_failed", first_resource.c_str()}, "count"), std::vector<std::string>{"1"});
  EXPECT_EQ(
    logs.fieldValues({"data_track_push_failed", second_resource.c_str()}, "count"), std::vector<std::string>{"1"});

  const int attempts_before_repeat = first_topic_push_attempts.load();
  ASSERT_TRUE(publishUntil(executor, first_ros_publisher, message, [&]() {
    return first_topic_push_attempts.load() > attempts_before_repeat;
  }));
  EXPECT_EQ(logs.countLines({"data_track_push_failed", first_resource.c_str()}), 1U);
}

TEST(DataTrackPublisherTest, ReentrantPublishDoesNotStartSuppressionWindow)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_pending_publish_interval_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/per_track_pending_publish";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  const auto message = makeBatteryState();
  room_connection.state->publish_data_track_handler =
    [&executor, &publisher, &message, &room_connection](
      const std::string &) -> std::shared_ptr<livekit::LocalDataTrack> {
    publisher->publish(message);
    executor.spin_some();

    return room_connection.makeSyntheticDataTrack();
  };

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  track_publisher->setIntervalMs(1000);
  track_publisher->publish();

  EXPECT_TRUE(room_connection.state->pushed_data_track_frames.empty());

  ASSERT_TRUE(
    publishUntilFrameCount(executor, publisher, message, room_connection, 1U, std::chrono::milliseconds(300)));
}

TEST(DataTrackPublisherTest, DestructionAllowsSameTopicToBeRepublishedWithSameTrackName)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_recreate_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/per_track_recreate";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  auto first = createDataTrackPublisher(*node, room_connection, topic);
  first->publish();
  const std::string track_name = first->trackName();

  first.reset();

  auto second = createDataTrackPublisher(*node, room_connection, topic);
  second->publish();
  EXPECT_EQ(second->trackName(), track_name);
  EXPECT_EQ(room_connection.state->published_data_track_names, (std::vector<std::string>{track_name, track_name}));
}

TEST(DataTrackPublisherTest, DestructionWaitsForActiveSerializedMessageCallback)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_shutdown_quiesce_test");
  // Heap-owned, so the destroying task can outlive this test on a timeout without touching freed objects.
  const auto room_connection_owner = std::make_shared<FakeRoomConnection>();
  FakeRoomConnection & room_connection = *room_connection_owner;
  const std::string topic = "/battery/per_track_shutdown_quiesce";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  auto push_entered = std::make_shared<std::promise<void>>();
  auto push_entered_future = push_entered->get_future();
  auto release_push = std::make_shared<std::promise<void>>();
  auto release_push_future = release_push->get_future().share();
  room_connection.state->try_push_data_track_handler = [push_entered, release_push_future](
                                                         const std::string &, const livekit::DataTrackFrame &) {
    push_entered->set_value();
    release_push_future.wait();
    return livekit::Result<void, livekit::LocalDataTrackTryPushError>::success();
  };

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  track_publisher->publish();
  const std::string track_name = track_publisher->trackName();

  std::thread spin_thread([&executor]() { executor.spin(); });

  publisher->publish(makeBatteryState());
  EXPECT_EQ(push_entered_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  auto destroyed = std::make_shared<std::atomic<bool>>(false);
  const bool destroyed_early = finishesWithin(
    std::chrono::milliseconds(50),
    [owned_publisher = std::move(track_publisher),
     owned_connection = room_connection_owner,
     node,
     destroyed]() mutable {
      owned_publisher.reset();
      destroyed->store(true);
    });
  EXPECT_FALSE(destroyed_early);

  release_push->set_value();

  EXPECT_TRUE(waitUntil([&destroyed]() { return destroyed->load(); }, kPositiveWait));
  EXPECT_EQ(room_connection.state->unpublished_data_track_names, std::vector<std::string>{track_name});

  executor.cancel();
  spin_thread.join();
}

TEST(DataTrackPublisherTest, DestructionUnpublishesPublishedTrackAndDropsSubscription)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_shutdown_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/per_track_shutdown";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  track_publisher->publish();
  const std::string track_name = track_publisher->trackName();
  const auto message = makeBatteryState();

  ASSERT_TRUE(publishUntilFrameCount(executor, publisher, message, room_connection, 1U));

  track_publisher.reset();

  EXPECT_EQ(room_connection.state->unpublished_data_track_names, std::vector<std::string>{track_name});

  publishAndDrain(executor, publisher, message, std::chrono::milliseconds(60));
  EXPECT_EQ(room_connection.state->pushed_data_track_frames.size(), 1U);
}

TEST(DataTrackPublisherTest, CachedMessageAbsentBeforePublish)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_snapshot_before_publish_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/snapshot_before_publish";

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  EXPECT_FALSE(track_publisher->cachedMessage().has_value());
}

TEST(DataTrackPublisherTest, CachedMessageAbsentForVolatileTopic)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_volatile_snapshot_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/volatile_snapshot";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  track_publisher->publish();
  const auto message = makeBatteryState();

  ASSERT_TRUE(publishUntilFrameCount(executor, publisher, message, room_connection, 1U));

  EXPECT_FALSE(track_publisher->cachedMessage().has_value());
}

TEST(DataTrackPublisherTest, CachedMessagePopulatedForTransientLocalTopic)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_transient_local_snapshot_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/transient_local_snapshot";

  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  track_publisher->publish();
  const auto message = makeBatteryState();

  ASSERT_TRUE(
    publishUntil(executor, publisher, message, [&]() { return track_publisher->cachedMessage().has_value(); }));

  const auto snapshot = track_publisher->cachedMessage();
  ASSERT_TRUE(snapshot.has_value());
  EXPECT_EQ(snapshot->name, topic);
  ASSERT_NE(snapshot->cdr, nullptr);
  EXPECT_FALSE(snapshot->cdr->empty());
}

TEST(DataTrackPublisherTest, ThrottledMessageStillUpdatesCacheForTransientLocalTopic)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_transient_local_throttle_cache_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/transient_local_throttle_cache";

  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  track_publisher->setIntervalMs(500);
  track_publisher->publish();

  auto msg1 = makeBatteryState();
  msg1.voltage = 12.0F;

  ASSERT_TRUE(publishUntil(executor, publisher, msg1, [&]() {
    return track_publisher->cachedMessage().has_value() && room_connection.state->pushed_data_track_frames.size() == 1U;
  }));

  const auto snapshot_after_msg1 = track_publisher->cachedMessage();
  ASSERT_TRUE(snapshot_after_msg1.has_value());

  auto msg2 = makeBatteryState();
  msg2.voltage = 24.0F;
  publishAndDrain(executor, publisher, msg2, std::chrono::milliseconds(40));

  EXPECT_EQ(room_connection.state->pushed_data_track_frames.size(), 1U);

  const auto snapshot_after_msg2 = track_publisher->cachedMessage();
  ASSERT_TRUE(snapshot_after_msg2.has_value());
  ASSERT_NE(snapshot_after_msg1->cdr, nullptr);
  ASSERT_NE(snapshot_after_msg2->cdr, nullptr);
  EXPECT_NE(*snapshot_after_msg2->cdr, *snapshot_after_msg1->cdr);
}

TEST(DataTrackPublisherTest, DestructionSwallowsUnpublishFailure)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("data_track_publisher_unpublish_failure_test");
  FakeRoomConnection room_connection;
  const std::string topic = "/battery/per_track_unpublish_failure";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopicType(executor, node, topic, batteryStateInterfaceType()));

  auto track_publisher = createDataTrackPublisher(*node, room_connection, topic);
  track_publisher->publish();
  const std::string track_name = track_publisher->trackName();
  room_connection.state->unpublish_rejected_data_track_names.push_back(track_name);

  ASSERT_TRUE(publishUntilFrameCount(executor, publisher, makeBatteryState(), room_connection, 1U));

  track_publisher.reset();

  EXPECT_EQ(room_connection.state->unpublish_attempted_data_track_names, std::vector<std::string>{track_name});
}

// The create and unpublish calls run on runner threads here, so a gate can hold each one.
class DataTrackPublisherAsyncTest : public test_support::ZombieSafeFixture
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("data_track_publisher_async_test");
    executor_.add_node(node_);
  }

  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::BatteryState>> advertise(
    const std::string & topic, bool transient_local = false)
  {
    rclcpp::QoS qos(10);
    if (transient_local) {
      qos = rclcpp::QoS(1).transient_local();
    }
    auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, qos);
    EXPECT_TRUE(waitForTopicType(executor_, node_, topic, batteryStateInterfaceType(), kPositiveWait));
    return publisher;
  }

  // Counts what the topic delivers, so a test knows messages reached the executor.
  std::shared_ptr<std::atomic<int>> countDeliveries(const std::string & topic)
  {
    auto count = std::make_shared<std::atomic<int>>(0);
    delivery_subscriptions_.push_back(node_->create_subscription<sensor_msgs::msg::BatteryState>(
      topic, rclcpp::QoS(10), [count](sensor_msgs::msg::BatteryState::ConstSharedPtr) { count->fetch_add(1); }));
    return count;
  }

  // Counts calls through a connection hook.
  static std::shared_ptr<std::atomic<int>> countCalls(std::function<void(const std::string &)> & hook)
  {
    auto count = std::make_shared<std::atomic<int>>(0);
    hook = [count](const std::string &) { count->fetch_add(1); };
    return count;
  }

  // Counts calls through a connection hook and holds each one at the gate.
  static std::shared_ptr<std::atomic<int>> countCalls(
    std::function<void(const std::string &)> & hook, const test_support::Gate & gate)
  {
    auto count = std::make_shared<std::atomic<int>>(0);
    hook = [count, gate](const std::string &) {
      count->fetch_add(1);
      gate.pass();
    };
    return count;
  }

  static std::chrono::steady_clock::time_point deadlineIn(std::chrono::milliseconds wait)
  {
    return std::chrono::steady_clock::now() + wait;
  }

  test_support::ScopedRclcppInit rclcpp_init_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr> delivery_subscriptions_;
};

TEST_F(DataTrackPublisherAsyncTest, PublishReturnsWhileTheCreateCallIsHeld)
{
  const auto connection = makeConnection();
  const std::string topic = "/battery/async_create_held";
  auto ros_publisher = advertise(topic);
  const auto create_gate = makeGate();
  const auto create_calls = countCalls(connection->state->publish_data_track_hook, create_gate);

  const auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  const auto probe_box = std::make_shared<std::shared_ptr<PublishProbe>>();
  ASSERT_TRUE(finishesWithin(kPositiveWait, [owned_connection = connection, track_publisher, probe_box]() {
    *probe_box = track_publisher->publish();
  }));

  ASSERT_NE(*probe_box, nullptr);
  ASSERT_TRUE(create_gate.waitEntered());
  EXPECT_FALSE(track_publisher->isPublished());

  create_gate.open();
  const auto qos = (*probe_box)->waitSettled(deadlineIn(kPositiveWait));
  ASSERT_TRUE(qos.has_value());
  EXPECT_EQ(qos->durability, "volatile");
  EXPECT_TRUE(track_publisher->isPublished());
  EXPECT_EQ(create_calls->load(), 1);
}

TEST_F(DataTrackPublisherAsyncTest, PublishCallsDuringOneCreateShareTheProbeAndCreateOnce)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  const std::string topic = "/battery/async_shared_probe";
  auto ros_publisher = advertise(topic);
  const auto create_calls = countCalls(connection->state->publish_data_track_hook);

  const auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  const auto first_probe = track_publisher->publish();
  const auto second_probe = track_publisher->publish();

  ASSERT_NE(first_probe, nullptr);
  EXPECT_EQ(first_probe, second_probe);
  EXPECT_EQ(connection->pendingJobCount(), 1U);

  connection->runAll();

  EXPECT_EQ(create_calls->load(), 1);
  EXPECT_TRUE(track_publisher->isPublished());
  EXPECT_EQ(track_publisher->publish(), nullptr);
  EXPECT_EQ(create_calls->load(), 1);
}

// The first message after the track exists must be sent, however many arrived while it did not.
TEST_F(DataTrackPublisherAsyncTest, MessagesBeforeTheTrackExistsDoNotStartTheSuppressionWindow)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  const std::string topic = "/battery/async_suppression_window";
  auto ros_publisher = advertise(topic, true);
  const auto deliveries = countDeliveries(topic);

  const auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  track_publisher->setIntervalMs(60000);
  ASSERT_NE(track_publisher->publish(), nullptr);

  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, ros_publisher, message, [&]() { return deliveries->load() >= 3; }));
  EXPECT_TRUE(connection->state->pushed_data_track_frames.empty());

  connection->runAll();

  // The cache holds a message only if the publisher's own subscription received one before the track.
  ASSERT_TRUE(track_publisher->cachedMessage().has_value());
  ASSERT_TRUE(publishUntilFrameCount(executor_, ros_publisher, message, *connection, 1U));
}

TEST_F(DataTrackPublisherAsyncTest, CachedMessageIsHiddenUntilTheTrackIsPublished)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  const std::string topic = "/battery/async_cache_needs_track";
  auto ros_publisher = advertise(topic, true);
  const auto deliveries = countDeliveries(topic);

  const auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  ASSERT_NE(track_publisher->publish(), nullptr);

  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, ros_publisher, message, [&]() { return deliveries->load() >= 3; }));
  EXPECT_FALSE(track_publisher->cachedMessage().has_value());

  connection->runAll();

  // Nothing is published after the track exists, so the cache can only hold a message from before it.
  EXPECT_TRUE(track_publisher->cachedMessage().has_value());
}

TEST_F(DataTrackPublisherAsyncTest, FailedCreateKeepsTheSubscriptionAndRetriesOnTheNextPublish)
{
  const auto connection = makeConnection(FakeSpawnMode::Inline);
  const std::string topic = "/battery/async_failed_keeps_subscription";
  auto ros_publisher = advertise(topic);
  auto attempts = std::make_shared<std::atomic<int>>(0);
  connection->state->publish_data_track_handler =
    [attempts, raw_connection = connection.get()](const std::string &) -> std::shared_ptr<livekit::LocalDataTrack> {
    if (attempts->fetch_add(1) == 0) {
      throw std::runtime_error("simulated publish failure");
    }
    return raw_connection->makeSyntheticDataTrack();
  };

  const auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  track_publisher->setIntervalMs(60000);
  EXPECT_EQ(track_publisher->publish(), nullptr);

  EXPECT_FALSE(track_publisher->isPublished());
  EXPECT_FALSE(track_publisher->cachedMessage().has_value());
  EXPECT_TRUE(test_support::spinUntil(executor_, [&]() { return ros_publisher->get_subscription_count() == 1U; }));

  // Messages that arrive while the create has failed must not start the suppression window.
  const auto deliveries = countDeliveries(topic);
  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, ros_publisher, message, [&]() { return deliveries->load() >= 3; }));
  EXPECT_TRUE(connection->state->pushed_data_track_frames.empty());

  EXPECT_EQ(track_publisher->publish(), nullptr);
  EXPECT_TRUE(track_publisher->isPublished());
  EXPECT_EQ(attempts->load(), 2);
  ASSERT_TRUE(publishUntilFrameCount(executor_, ros_publisher, message, *connection, 1U));
}

TEST_F(DataTrackPublisherAsyncTest, CreateRefusedByTheRunnerSettlesAsFailedAndRetriesLater)
{
  utils::BlockingCallRunner::Options options;
  options.max_alive = 1U;
  options.required_headroom = 0U;
  const auto connection = makeConnection(FakeSpawnMode::Manual, options);
  const std::string first_topic = "/battery/async_refused_first";
  const std::string second_topic = "/battery/async_refused_second";
  auto first_ros_publisher = advertise(first_topic);
  auto second_ros_publisher = advertise(second_topic);

  const auto first_publisher = createDataTrackPublisher(*node_, *connection, first_topic);
  const auto second_publisher = createDataTrackPublisher(*node_, *connection, second_topic);
  ASSERT_NE(first_publisher->publish(), nullptr);

  EXPECT_EQ(second_publisher->publish(), nullptr);
  EXPECT_FALSE(second_publisher->isPublished());

  connection->runAll();
  EXPECT_TRUE(first_publisher->isPublished());

  ASSERT_NE(second_publisher->publish(), nullptr);
  connection->runAll();
  EXPECT_TRUE(second_publisher->isPublished());
}

TEST_F(DataTrackPublisherAsyncTest, PruneIdleForgetsOnlyLanesWithNothingQueuedOrRunning)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  TrackLanes track_lanes(connection->blockingCalls());
  auto ran = std::make_shared<std::atomic<int>>(0);

  ASSERT_TRUE(track_lanes.post("lane.idle", [ran]() { ran->fetch_add(1); }));
  ASSERT_TRUE(track_lanes.post("lane.busy", [ran]() { ran->fetch_add(1); }));
  EXPECT_EQ(connection->runNext(), true);
  ASSERT_EQ(track_lanes.laneCount(), 2U);

  track_lanes.pruneIdle();

  // The lane that ran is idle and forgotten; the one still queued stays.
  EXPECT_EQ(track_lanes.laneCount(), 1U);
  connection->runAll();
  track_lanes.pruneIdle();
  EXPECT_EQ(track_lanes.laneCount(), 0U);
  EXPECT_EQ(ran->load(), 2);
}

TEST_F(DataTrackPublisherAsyncTest, DestroyingDuringTheCreateCallUnpublishesTheLateTrackOnce)
{
  const auto connection = makeConnection();
  const std::string topic = "/battery/async_destroy_while_creating";
  auto ros_publisher = advertise(topic);
  const auto create_gate = makeGate();
  const auto create_calls = countCalls(connection->state->publish_data_track_hook, create_gate);
  const auto unpublish_calls = countCalls(connection->state->unpublish_data_track_hook);

  auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  const std::string track_name = track_publisher->trackName();
  const auto probe = track_publisher->publish();
  ASSERT_NE(probe, nullptr);
  ASSERT_TRUE(create_gate.waitEntered());

  ASSERT_TRUE(finishesWithin(
    kPositiveWait, [owned_connection = connection, owned = std::move(track_publisher)]() mutable { owned.reset(); }));
  EXPECT_EQ(unpublish_calls->load(), 0);

  create_gate.open();
  ASSERT_TRUE(waitUntil([&]() { return unpublish_calls->load() == 1; }, kPositiveWait));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));

  EXPECT_EQ(create_calls->load(), 1);
  EXPECT_EQ(unpublish_calls->load(), 1);
  EXPECT_EQ(connection->state->unpublished_data_track_names, std::vector<std::string>{track_name});
}

TEST_F(DataTrackPublisherAsyncTest, DestroyingAPublishedTrackReturnsWhileTheUnpublishCallIsHeld)
{
  const auto connection = makeConnection();
  const std::string topic = "/battery/async_unpublish_held";
  auto ros_publisher = advertise(topic);
  const auto unpublish_gate = makeGate();
  const auto unpublish_calls = countCalls(connection->state->unpublish_data_track_hook, unpublish_gate);

  auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  track_publisher->publish();
  ASSERT_TRUE(waitUntil([&]() { return track_publisher->isPublished(); }, kPositiveWait));

  ASSERT_TRUE(finishesWithin(
    kPositiveWait, [owned_connection = connection, owned = std::move(track_publisher)]() mutable { owned.reset(); }));
  ASSERT_TRUE(unpublish_gate.waitEntered());
  EXPECT_EQ(unpublish_calls->load(), 1);
}

TEST_F(DataTrackPublisherAsyncTest, UnpublishRefusedByTheRunnerIsLoggedAndDropped)
{
  const auto connection = makeConnection(FakeSpawnMode::Inline);
  const std::string topic = "/battery/async_unpublish_refused";
  auto ros_publisher = advertise(topic);
  (void)ros_publisher;

  auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  const std::string track_name = track_publisher->trackName();
  track_publisher->publish();
  ASSERT_TRUE(track_publisher->isPublished());
  connection->blockingCalls()->close();

  test_support::ScopedLogCapture logs;
  track_publisher.reset();

  EXPECT_TRUE(connection->state->unpublish_attempted_data_track_names.empty());
  EXPECT_TRUE(connection->state->unpublished_data_track_names.empty());
  const std::string expected_track_name = "track_name=" + track_name;
  EXPECT_EQ(logs.countLines({"event=data_track_unpublish_dropped", expected_track_name.c_str(), "reason=refused"}), 1U);
  EXPECT_EQ(logs.fieldValues({"event=data_track_unpublish_dropped"}, "count"), std::vector<std::string>{"1"});
}

// The same track name must not be published while its previous track is still being unpublished.
TEST_F(DataTrackPublisherAsyncTest, RepublishingAfterDestructionWaitsForTheHeldUnpublish)
{
  const auto connection = makeConnection();
  const std::string topic = "/battery/async_republish_lane";
  auto ros_publisher = advertise(topic);
  const auto unpublish_gate = makeGate();
  (void)countCalls(connection->state->unpublish_data_track_hook, unpublish_gate);
  const auto create_calls = countCalls(connection->state->publish_data_track_hook);

  const auto track_lanes = std::make_shared<TrackLanes>(connection->blockingCalls());
  auto first = createDataTrackPublisher(*node_, *connection, topic, track_lanes);
  const std::string track_name = first->trackName();
  first->publish();
  ASSERT_TRUE(waitUntil([&]() { return first->isPublished(); }, kPositiveWait));
  first.reset();
  ASSERT_TRUE(unpublish_gate.waitEntered());

  const auto second = createDataTrackPublisher(*node_, *connection, topic, track_lanes);
  const auto second_probe = second->publish();
  ASSERT_NE(second_probe, nullptr);
  EXPECT_FALSE(second_probe->waitSettled(deadlineIn(std::chrono::milliseconds(50))).has_value());
  EXPECT_EQ(create_calls->load(), 1);

  unpublish_gate.open();
  ASSERT_TRUE(second_probe->waitSettled(deadlineIn(kPositiveWait)).has_value());
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));

  const std::string publish_event = "publish_data_track:" + track_name;
  EXPECT_EQ(
    connection->state->event_log, (std::vector<std::string>{publish_event, "unpublish_data_track", publish_event}));
}

// Creates are Droppable, so stuck ones fill only the Droppable share of the runner and never the
// headroom kept for unpublish jobs.
TEST_F(DataTrackPublisherAsyncTest, StuckCreatesForManyNamesNeverRefuseAnUnpublish)
{
  const utils::BlockingCallRunner::Options defaults;
  const auto connection = makeConnection();
  const auto create_gate = makeGate();
  const auto unpublish_calls = countCalls(connection->state->unpublish_data_track_hook);

  auto kept_publisher = createDataTrackPublisher(*node_, *connection, "/battery/stuck_creates_kept");
  kept_publisher->publish();
  ASSERT_TRUE(waitUntil([&]() { return kept_publisher->isPublished(); }, kPositiveWait));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));
  connection->state->publish_data_track_hook = [create_gate](const std::string &) { create_gate.pass(); };

  std::vector<std::shared_ptr<DataTrackPublisher>> stuck_publishers;
  for (std::size_t index = 0U; index < defaults.max_alive + defaults.required_headroom + 6U; ++index) {
    stuck_publishers.push_back(
      createDataTrackPublisher(*node_, *connection, "/battery/stuck_create_" + std::to_string(index)));
    stuck_publishers.back()->publish();
  }
  EXPECT_EQ(connection->blockingCalls()->aliveCount(), defaults.max_alive);

  ASSERT_TRUE(finishesWithin(
    kPositiveWait, [owned_connection = connection, owned = std::move(kept_publisher)]() mutable { owned.reset(); }));
  EXPECT_TRUE(waitUntil([&]() { return unpublish_calls->load() == 1; }, kPositiveWait));
}

// A full lane drops its oldest create first, so the unpublish queued ahead of the creates survives.
TEST_F(DataTrackPublisherAsyncTest, LaneOverflowDropsACreateBeforeAQueuedUnpublish)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  const std::string topic = "/battery/async_lane_overflow";
  const auto track_lanes = std::make_shared<TrackLanes>(connection->blockingCalls());
  const auto unpublish_calls = countCalls(connection->state->unpublish_data_track_hook);

  auto first_publisher = createDataTrackPublisher(*node_, *connection, topic, track_lanes);
  ASSERT_NE(first_publisher->publish(), nullptr);
  connection->runAll();
  ASSERT_TRUE(first_publisher->isPublished());
  first_publisher.reset();
  ASSERT_EQ(connection->pendingJobCount(), 1U);

  std::vector<std::shared_ptr<DataTrackPublisher>> creating_publishers;
  for (std::size_t index = 0U; index < TrackLanes::kLaneCapacity; ++index) {
    creating_publishers.push_back(createDataTrackPublisher(*node_, *connection, topic, track_lanes));
    creating_publishers.back()->publish();
  }
  connection->runAll();

  EXPECT_EQ(unpublish_calls->load(), 1);
  EXPECT_FALSE(creating_publishers.front()->isPublished());
  EXPECT_TRUE(creating_publishers.back()->isPublished());
}

// The real connection logs the failures it throws as runtime errors, so the publisher stays quiet.
TEST_F(DataTrackPublisherAsyncTest, FailedCreateLoggedByTheConnectionIsNotLoggedAgain)
{
  const auto connection = makeConnection(FakeSpawnMode::Inline);
  const std::string topic = "/battery/async_failure_logged_once";
  connection->state->publish_data_track_handler =
    [](const std::string & name) -> std::shared_ptr<livekit::LocalDataTrack> {
    RCLCPP_WARN(rclcpp::get_logger("test_connection"), "event=data_track_publish_failed track_name=%s", name.c_str());
    throw std::runtime_error("simulated publish failure");
  };
  test_support::ScopedLogCapture logs;

  const auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  EXPECT_EQ(track_publisher->publish(), nullptr);

  EXPECT_EQ(logs.countLines({"event=data_track_publish_failed"}), 1U);
}

// A failure the connection could not have logged is logged by the publisher, once per window.
TEST_F(DataTrackPublisherAsyncTest, FailedCreateOutsideTheConnectionLogIsLoggedOncePerWindow)
{
  const auto connection = makeConnection(FakeSpawnMode::Inline);
  const std::string topic = "/battery/async_failure_unlogged";
  connection->state->publish_data_track_handler = [](const std::string &) -> std::shared_ptr<livekit::LocalDataTrack> {
    throw std::logic_error("thrown before the connection logged anything");
  };
  test_support::ScopedLogCapture logs;

  const auto track_publisher = createDataTrackPublisher(*node_, *connection, topic);
  for (int attempt = 0; attempt < 3; ++attempt) {
    EXPECT_EQ(track_publisher->publish(), nullptr);
  }

  EXPECT_EQ(logs.countLines({"event=data_track_publish_failed", "thrown before the connection logged"}), 1U);
  EXPECT_EQ(logs.fieldValues({"event=data_track_publish_failed"}, "count"), std::vector<std::string>{"1"});
}

}  // namespace
}  // namespace livekit_ros2_bridge
