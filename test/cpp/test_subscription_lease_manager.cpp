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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "audio/stream_spec.hpp"
#include "core/access_policy.hpp"
#include "core/subscription_lease_manager.hpp"
#include "gtest/gtest.h"
#include "nlohmann/json.hpp"
#include "protocol/constants.hpp"
#include "rclcpp/serialization.hpp"
#include "rosidl_runtime_cpp/traits.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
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
using test_support::spinUntil;
using test_support::waitForTopicType;
using test_support::waitUntil;

// Positive waits return as soon as the event happens, so a generous bound only costs time on failure.
constexpr auto kPositiveWait = test_support::Gate::kDefaultWait;
// LiveKit 1.6.0+ requires livekit::initialize() before constructing livekit::VideoSource; see ScopedLiveKitInit.
const test_support::ScopedLiveKitInit kLiveKitInit;
constexpr auto kShortHeartbeatLeaseDuration = std::chrono::milliseconds(120);
constexpr auto kLeaseWaitBuffer = std::chrono::milliseconds(40);

template <typename MessageT>
bool waitForTopic(
  rclcpp::executors::SingleThreadedExecutor & executor,
  const std::shared_ptr<rclcpp::Node> & node,
  const std::string & topic,
  std::chrono::milliseconds timeout = test_support::kDefaultWaitTimeout)
{
  return waitForTopicType(executor, node, topic, rosidl_generator_traits::name<MessageT>(), timeout);
}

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

sensor_msgs::msg::Image makeRgbImage(std::uint32_t width = 2, std::uint32_t height = 2)
{
  sensor_msgs::msg::Image image;
  image.header.stamp.sec = 1;
  image.header.stamp.nanosec = 2000;
  image.width = width;
  image.height = height;
  image.encoding = "rgb8";
  image.step = width * 3U;
  image.data.resize(static_cast<std::size_t>(image.step) * height);
  for (std::size_t idx = 0; idx < image.data.size(); idx += 3U) {
    image.data[idx] = 255;
    if (idx + 1U < image.data.size()) {
      image.data[idx + 1U] = 255;
    }
    if (idx + 2U < image.data.size()) {
      image.data[idx + 2U] = 255;
    }
  }
  return image;
}

template <typename MessageT>
MessageT deserializeMessage(const std::vector<std::uint8_t> & payload)
{
  rclcpp::SerializedMessage serialized(payload.size());
  serialized.reserve(payload.size());
  auto & rcl_msg = serialized.get_rcl_serialized_message();
  std::copy(payload.begin(), payload.end(), rcl_msg.buffer);
  rcl_msg.buffer_length = payload.size();

  rclcpp::Serialization<MessageT> serialization;
  MessageT message;
  serialization.deserialize_message(&serialized, &message);
  return message;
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

video::StreamConfig makeOtherSourceConfig()
{
  video::StreamConfig config = video::makeDefaultConfig();
  video::OtherSource source;
  source.name = "/sources/front";
  source.source_fragment = "videotestsrc is-live=true pattern=black";
  config.other_sources.push_back(std::move(source));
  return config;
}

audio::StreamConfig makeOtherAudioSourceConfig()
{
  audio::StreamConfig config = audio::makeDefaultConfig();
  audio::OtherSource source;
  source.name = "/sources/cab_mic";
  source.source_fragment = "audiotestsrc is-live=true wave=sine";
  config.other_sources.push_back(std::move(source));
  return config;
}

SubscriptionLeaseManager makeLeaseManager(
  rclcpp::Node & node,
  FakeRoomConnection & session,
  AccessPolicy access_policy,
  const video::StreamConfig * video_config = nullptr,
  const audio::StreamConfig * audio_config = nullptr,
  SubscriptionLeaseManager::Clock::duration heartbeat_lease_duration = std::chrono::seconds(45))
{
  return SubscriptionLeaseManager(
    node.get_node_parameters_interface(),
    node.get_node_topics_interface(),
    node.get_node_graph_interface(),
    session,
    std::move(access_policy),
    nullptr,
    video_config,
    audio_config,
    heartbeat_lease_duration);
}

SubscriptionLeaseManager makeLeaseManager(
  rclcpp::Node & node,
  FakeRoomConnection & session,
  const video::StreamConfig * video_config = nullptr,
  const audio::StreamConfig * audio_config = nullptr,
  SubscriptionLeaseManager::Clock::duration heartbeat_lease_duration = std::chrono::seconds(45))
{
  AccessPolicyConfig access_policy_config;
  access_policy_config.subscribe.allow = {"*"};
  return makeLeaseManager(
    node, session, AccessPolicy(access_policy_config), video_config, audio_config, heartbeat_lease_duration);
}

SubscriptionDemand makeTopicDemand(const std::string & name, std::optional<int> interval_ms = std::nullopt)
{
  return SubscriptionDemand{SubscriptionTargetKind::Topic, name, interval_ms};
}

SubscriptionDemand makeOtherVideoDemand(const std::string & name, std::optional<int> interval_ms = std::nullopt)
{
  return SubscriptionDemand{SubscriptionTargetKind::OtherVideo, name, interval_ms};
}

SubscriptionDemand makeOtherAudioDemand(const std::string & name, std::optional<int> interval_ms = std::nullopt)
{
  return SubscriptionDemand{SubscriptionTargetKind::OtherAudio, name, interval_ms};
}

SubscriptionHeartbeat makeHeartbeat(
  std::vector<SubscriptionDemand> demands, std::optional<std::string> session_id = std::nullopt)
{
  SubscriptionHeartbeat heartbeat;
  heartbeat.session_id = std::move(session_id);
  heartbeat.demands = std::move(demands);
  return heartbeat;
}

SubscriptionHeartbeat makeHeartbeat(
  std::vector<SubscriptionDemand> demands,
  std::vector<UnsupportedSubscription> unsupported,
  std::optional<std::string> session_id = std::nullopt)
{
  SubscriptionHeartbeat heartbeat;
  heartbeat.session_id = std::move(session_id);
  heartbeat.demands = std::move(demands);
  heartbeat.unsupported = std::move(unsupported);
  return heartbeat;
}

std::vector<std::uint8_t> payloadBytes(const std::string & payload)
{
  return std::vector<std::uint8_t>(payload.begin(), payload.end());
}

std::vector<std::uint8_t> heartbeatPayloadBytes(const SubscriptionHeartbeat & heartbeat)
{
  nlohmann::json body = {
    {"subscriptions", nlohmann::json::array()},
  };
  if (heartbeat.session_id.has_value()) {
    body["session_id"] = *heartbeat.session_id;
  }

  for (const auto & demand : heartbeat.demands) {
    const char * kind = "topic";
    if (demand.kind == SubscriptionTargetKind::OtherVideo) {
      kind = "other_video";
    } else if (demand.kind == SubscriptionTargetKind::OtherAudio) {
      kind = "other_audio";
    }
    nlohmann::json entry = {
      {"kind", kind},
      {"name", demand.name},
    };
    if (demand.preferred_interval_ms.has_value()) {
      entry["delivery_preferences"] = {{"interval_ms", *demand.preferred_interval_ms}};
    }
    body["subscriptions"].push_back(std::move(entry));
  }

  for (const auto & unsupported : heartbeat.unsupported) {
    nlohmann::json entry = {{"kind", unsupported.kind}};
    if (unsupported.name.has_value()) {
      entry["name"] = *unsupported.name;
    }
    body["subscriptions"].push_back(std::move(entry));
  }

  return payloadBytes(body.dump());
}

AccessPolicy makeSubscribePolicy(std::vector<std::string> allow = {}, std::vector<std::string> deny = {})
{
  AccessPolicyConfig config;
  config.subscribe.allow = std::move(allow);
  config.subscribe.deny = std::move(deny);
  return AccessPolicy(config);
}

template <typename MessageT>
std::shared_ptr<rclcpp::Publisher<MessageT>> advertiseTopic(
  rclcpp::executors::SingleThreadedExecutor & executor,
  const std::shared_ptr<rclcpp::Node> & node,
  const std::string & topic)
{
  auto publisher = node->create_publisher<MessageT>(topic, 1);
  EXPECT_TRUE(waitForTopic<MessageT>(executor, node, topic, kPositiveWait));
  return publisher;
}

nlohmann::json extractPublishedStatusEnvelope(
  const FakeRoomConnectionState & state, const std::string & requester_identity)
{
  if (state.published_data_calls.size() != 1U) {
    ADD_FAILURE() << "Expected one published status response, got " << state.published_data_calls.size();
    return nlohmann::json::object();
  }

  const auto & packet = state.published_data_calls.front();
  EXPECT_EQ(packet.topic, protocol::kStatusTopic);

  if (packet.destination_identities.size() != 1U) {
    ADD_FAILURE() << "Expected one recipient identity, got " << packet.destination_identities.size();
    return nlohmann::json::object();
  }

  EXPECT_EQ(packet.destination_identities.front(), requester_identity);
  return nlohmann::json::parse(packet.payload.begin(), packet.payload.end());
}

nlohmann::json extractStatusEntry(const nlohmann::json & envelope)
{
  if (!envelope.contains("subscriptions") || envelope["subscriptions"].size() != 1U) {
    ADD_FAILURE() << "Expected one subscription status object in status response";
    return nlohmann::json::object();
  }

  return envelope["subscriptions"].front();
}

nlohmann::json extractPublishedStatusEntry(
  const FakeRoomConnectionState & state, const std::string & requester_identity)
{
  return extractStatusEntry(extractPublishedStatusEnvelope(state, requester_identity));
}

void sendHeartbeat(
  SubscriptionLeaseManager & manager,
  FakeRoomConnectionState & state,
  const std::string & requester_identity,
  const SubscriptionHeartbeat & heartbeat)
{
  state.published_data_calls.clear();
  manager.handleHeartbeatPayload(requester_identity, heartbeatPayloadBytes(heartbeat));
}

nlohmann::json sendHeartbeatAndExtractEnvelope(
  SubscriptionLeaseManager & manager,
  FakeRoomConnectionState & state,
  const std::string & requester_identity,
  const SubscriptionHeartbeat & heartbeat)
{
  sendHeartbeat(manager, state, requester_identity, heartbeat);
  return extractPublishedStatusEnvelope(state, requester_identity);
}

nlohmann::json sendHeartbeatAndExtractStatus(
  SubscriptionLeaseManager & manager,
  FakeRoomConnectionState & state,
  const std::string & requester_identity,
  const SubscriptionHeartbeat & heartbeat)
{
  return extractStatusEntry(sendHeartbeatAndExtractEnvelope(manager, state, requester_identity, heartbeat));
}

std::optional<nlohmann::json> findStatusEntry(const nlohmann::json & envelope, const char * kind, const char * name)
{
  if (!envelope.contains("subscriptions") || !envelope["subscriptions"].is_array()) {
    return std::nullopt;
  }

  for (const auto & status : envelope["subscriptions"]) {
    if (status.value("kind", std::string()) == kind && status.value("name", std::string()) == name) {
      return std::optional<nlohmann::json>{status};
    }
  }

  return std::nullopt;
}

void expectStatusEntry(const nlohmann::json & status, const char * kind, const char * name, const char * value)
{
  EXPECT_EQ(status["kind"], kind);
  EXPECT_EQ(status["name"], name);
  EXPECT_EQ(status["status"], value);
}

void expectPublishedError(
  const FakeRoomConnectionState & state,
  const std::string & requester_identity,
  const char * kind,
  const char * name,
  const char * reason,
  const char * message)
{
  const auto status = extractPublishedStatusEntry(state, requester_identity);
  expectStatusEntry(status, kind, name, "error");
  EXPECT_EQ(status["error"]["reason"], reason);
  EXPECT_EQ(status["error"]["message"], message);
}

class SubscriptionLeaseManagerHeartbeatTest : public test_support::RclcppTestSuite
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_hb_node");
    fake_room_connection_ = std::make_unique<FakeRoomConnection>();
    state_ = fake_room_connection_->state;
    access_policy_ = makeSubscribePolicy({"*"});
  }

  SubscriptionLeaseManager makeManager(
    AccessPolicy access_policy,
    const video::StreamConfig * video_config = nullptr,
    const audio::StreamConfig * audio_config = nullptr)
  {
    return makeLeaseManager(*node_, *fake_room_connection_, std::move(access_policy), video_config, audio_config);
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<FakeRoomConnection> fake_room_connection_;
  std::shared_ptr<FakeRoomConnectionState> state_;
  AccessPolicy access_policy_;
};

TEST_F(SubscriptionLeaseManagerHeartbeatTest, HeartbeatPayloadParsesAndHandlesSubscriptions)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);
  const auto payload = payloadBytes(
    R"({"session_id":"session-1","subscriptions":[{"kind":"topic","name":"/battery_state","delivery_preferences":{"interval_ms":125}}]})");

  EXPECT_NO_THROW(manager.handleHeartbeatPayload("requester-1", payload));

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  EXPECT_EQ(envelope["session_id"], "session-1");

  const auto status = extractStatusEntry(envelope);
  expectStatusEntry(status, "topic", "/battery_state", "active");
  EXPECT_EQ(status["delivery"]["interval_ms"], 125);
  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, InvalidHeartbeatPayloadIsDroppedWithoutDispatch)
{
  auto manager = makeManager(access_policy_);

  EXPECT_NO_THROW(manager.handleHeartbeatPayload("requester-1", payloadBytes("{")));

  EXPECT_EQ(state_->publish_data_call_count, 0);
  EXPECT_TRUE(state_->published_data_track_names.empty());
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, LogsHostileSessionIdAsQuotedEscapedValue)
{
  auto manager = makeManager(access_policy_);
  const auto bind_heartbeat = makeHeartbeat({}, std::string("bad\"id\nx"));
  sendHeartbeat(manager, *state_, "requester-1", bind_heartbeat);

  test_support::ScopedLogCapture logs;
  sendHeartbeat(manager, *state_, "requester-2", bind_heartbeat);

  EXPECT_EQ(logs.countLines({"event=heartbeat_client_session_conflict", " session_id=\"bad\\\"id\\nx\""}), 1U);
  EXPECT_EQ(logs.countLines({"bad\"id"}), 0U);
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, UnsupportedKindEntryIsAnsweredWithRemainingTargetsHandled)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);
  const auto payload = payloadBytes(
    R"({"session_id":"session-1","subscriptions":[
        {"kind":"topic","name":"/battery_state"},
        {"kind":"service","name":"/battery"}
      ]})");

  EXPECT_NO_THROW(manager.handleHeartbeatPayload("requester-1", payload));

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  EXPECT_EQ(envelope["session_id"], "session-1");
  ASSERT_EQ(envelope["subscriptions"].size(), 2U);

  const auto & status = envelope["subscriptions"].at(0);
  expectStatusEntry(status, "topic", "/battery_state", "active");

  const auto & unsupported = envelope["subscriptions"].at(1);
  EXPECT_EQ(unsupported["kind"], "service");
  EXPECT_EQ(unsupported["name"], "/battery");
  EXPECT_EQ(unsupported["status"], "error");
  EXPECT_EQ(unsupported["error"]["reason"], "unsupported_kind");
  EXPECT_EQ(unsupported["error"]["message"], "This bridge does not support subscription kind 'service'.");
  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, UnsupportedKindOnlyHeartbeatStillPublishesStatus)
{
  auto manager = makeManager(access_policy_);
  const auto payload = payloadBytes(R"({"session_id":"session-1","subscriptions":[{"kind":"service"}]})");

  EXPECT_NO_THROW(manager.handleHeartbeatPayload("requester-1", payload));

  const auto & unsupported = extractPublishedStatusEntry(*state_, "requester-1");
  EXPECT_EQ(unsupported["kind"], "service");
  EXPECT_FALSE(unsupported.contains("name"));
  EXPECT_EQ(unsupported["status"], "error");
  EXPECT_EQ(unsupported["error"]["reason"], "unsupported_kind");
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, UnsupportedKindBeforeRecognizedTargetIsAnsweredAfterIt)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);
  const auto payload = payloadBytes(
    R"({"session_id":"session-1","subscriptions":[
        {"kind":"service","name":"/battery"},
        {"kind":"topic","name":"/battery_state"}
      ]})");

  EXPECT_NO_THROW(manager.handleHeartbeatPayload("requester-1", payload));

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  ASSERT_EQ(envelope["subscriptions"].size(), 2U);
  // Wire order has the unsupported entry first; status order still answers recognized
  // targets first and appends the unsupported error afterward.
  EXPECT_EQ(envelope["subscriptions"].at(0)["kind"], "topic");
  expectStatusEntry(envelope["subscriptions"].at(0), "topic", "/battery_state", "active");
  EXPECT_EQ(envelope["subscriptions"].at(1)["kind"], "service");
  EXPECT_EQ(envelope["subscriptions"].at(1)["error"]["reason"], "unsupported_kind");
  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, MultipleUnsupportedKindsKeepFirstSeenOrderAndDedupe)
{
  auto manager = makeManager(access_policy_);
  const auto payload = payloadBytes(
    R"({"session_id":"session-1","subscriptions":[
        {"kind":"a:b","name":"x"},
        {"kind":"service","name":"/battery"},
        {"kind":"service","name":"/battery"},
        {"kind":"a","name":"b:x"},
        {"kind":"widget"},
        {"kind":"widget","name":""}
      ]})");

  EXPECT_NO_THROW(manager.handleHeartbeatPayload("requester-1", payload));

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  ASSERT_EQ(envelope["subscriptions"].size(), 5U);

  // First-seen order among unsupported entries, deduplicated by (kind, name) identity:
  // absent `name` and empty-string `name` are distinct, and ':' in either field cannot
  // make distinct entries collide.
  EXPECT_EQ(envelope["subscriptions"].at(0)["kind"], "a:b");
  EXPECT_EQ(envelope["subscriptions"].at(0)["name"], "x");
  EXPECT_EQ(envelope["subscriptions"].at(1)["kind"], "service");
  EXPECT_EQ(envelope["subscriptions"].at(1)["name"], "/battery");
  EXPECT_EQ(envelope["subscriptions"].at(2)["kind"], "a");
  EXPECT_EQ(envelope["subscriptions"].at(2)["name"], "b:x");
  EXPECT_EQ(envelope["subscriptions"].at(3)["kind"], "widget");
  EXPECT_FALSE(envelope["subscriptions"].at(3).contains("name"));
  EXPECT_EQ(envelope["subscriptions"].at(4)["kind"], "widget");
  EXPECT_EQ(envelope["subscriptions"].at(4)["name"], "");

  for (const auto & entry : envelope["subscriptions"]) {
    EXPECT_EQ(entry["status"], "error");
    EXPECT_EQ(entry["error"]["reason"], "unsupported_kind");
  }
}

TEST(SubscriptionLeaseManagerTest, HeartbeatReturnsDeterministicDataTrackForNonVideoTopics)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_data_track_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/state";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session);

  const auto first =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const auto second =
    sendHeartbeatAndExtractStatus(registry, *session.state, "bob", makeHeartbeat({makeTopicDemand(topic, 0)}));

  expectStatusEntry(first, "topic", topic.c_str(), "active");
  EXPECT_EQ(first["interface_type"], rosidl_generator_traits::name<sensor_msgs::msg::BatteryState>());
  EXPECT_EQ(first["delivery"]["kind"], "data");
  EXPECT_EQ(first["delivery"]["content_type"], protocol::kCdrContentType);
  EXPECT_EQ(first["delivery"]["interval_ms"], 0);
  EXPECT_EQ(first["delivery"]["track_name"], "lkros.data.battery.state");
  EXPECT_EQ(second["delivery"]["track_name"], first["delivery"]["track_name"]);
  EXPECT_EQ(
    session.state->published_data_track_names,
    (std::vector<std::string>{first["delivery"]["track_name"].get<std::string>()}));
  EXPECT_TRUE(session.state->unpublished_data_track_names.empty());
}

TEST(SubscriptionLeaseManagerTest, PushesRawCdrFramesForDataSubscriptions)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_cdr_delivery_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/send";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session);
  const auto status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  const auto message = makeBatteryState();
  ASSERT_TRUE(
    publishUntil(executor, publisher, message, [&]() { return session.state->pushed_data_track_frames.size() == 1U; }));

  EXPECT_EQ(session.state->pushed_data_track_frames[0].track_name, track_name);
  EXPECT_EQ(
    deserializeMessage<sensor_msgs::msg::BatteryState>(session.state->pushed_data_track_frames[0].frame.payload),
    message);
}

TEST(SubscriptionLeaseManagerTest, HeartbeatClampsNegativeRequestedIntervalToZero)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_interval_clamp_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/interval_clamped";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session);
  const auto status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, -25)}));

  EXPECT_EQ(status["delivery"]["interval_ms"], 0);
}

TEST(SubscriptionLeaseManagerTest, HeartbeatStatusOmitsTrackNameUntilFailedPublishRecovers)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_failed_publish_response_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/failed_publish_response";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  int publish_attempt_count = 0;
  session.state->publish_data_track_handler =
    [&publish_attempt_count](const std::string &) -> std::shared_ptr<livekit::LocalDataTrack> {
    publish_attempt_count++;
    if (publish_attempt_count == 1) {
      throw std::runtime_error("simulated publish failure");
    }

    auto owner = std::make_shared<int>(publish_attempt_count);
    return std::shared_ptr<livekit::LocalDataTrack>(owner, reinterpret_cast<livekit::LocalDataTrack *>(owner.get()));
  };

  auto registry = makeLeaseManager(*node, session);

  const auto failed =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 500)}));

  expectStatusEntry(failed, "topic", topic.c_str(), "active");
  EXPECT_EQ(failed["interface_type"], rosidl_generator_traits::name<sensor_msgs::msg::BatteryState>());
  EXPECT_EQ(failed["delivery"]["kind"], "data");
  EXPECT_EQ(failed["delivery"]["interval_ms"], 500);
  EXPECT_TRUE(failed["delivery"]["track_name"].get<std::string>().empty());

  const auto recovered =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 500)}));

  expectStatusEntry(recovered, "topic", topic.c_str(), "active");
  EXPECT_EQ(recovered["interface_type"], rosidl_generator_traits::name<sensor_msgs::msg::BatteryState>());
  EXPECT_EQ(recovered["delivery"]["kind"], "data");
  EXPECT_EQ(recovered["delivery"]["interval_ms"], 500);
  EXPECT_EQ(recovered["delivery"]["track_name"], "lkros.data.battery.failed_publish_response");
  EXPECT_EQ(publish_attempt_count, 2);
}

TEST(SubscriptionLeaseManagerTest, PruneExpiredLeasesKeepsSubscriptionAndRecomputesInterval)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_prune_shared_interval_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/prune_shared_interval";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session, nullptr, nullptr, kShortHeartbeatLeaseDuration);

  sendHeartbeat(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 50)}));
  std::this_thread::sleep_for(kShortHeartbeatLeaseDuration + kLeaseWaitBuffer);

  const auto shared =
    sendHeartbeatAndExtractStatus(registry, *session.state, "bob", makeHeartbeat({makeTopicDemand(topic, 300)}));
  ASSERT_EQ(shared["delivery"]["interval_ms"], 50);
  const auto unpublished_before_prune = session.state->unpublished_data_track_names;

  registry.pruneExpiredLeases();

  EXPECT_EQ(session.state->unpublished_data_track_names, unpublished_before_prune);

  const auto renewed =
    sendHeartbeatAndExtractStatus(registry, *session.state, "bob", makeHeartbeat({makeTopicDemand(topic, 300)}));
  EXPECT_EQ(renewed["delivery"]["interval_ms"], 300);
}

TEST(SubscriptionLeaseManagerTest, OmittedHeartbeatTargetExpiresWhileRenewedSiblingTargetStaysActive)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_omitted_target_expiry_test");
  FakeRoomConnection session;
  const std::string topic_a = "/battery/omitted_stays_alive";
  const std::string topic_b = "/battery/omitted_expires";
  auto publisher_a = node->create_publisher<sensor_msgs::msg::BatteryState>(topic_a, rclcpp::QoS(10));
  auto publisher_b = node->create_publisher<sensor_msgs::msg::BatteryState>(topic_b, rclcpp::QoS(10));
  (void)publisher_a;
  (void)publisher_b;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic_a));
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic_b));

  auto registry = makeLeaseManager(*node, session, nullptr, nullptr, kShortHeartbeatLeaseDuration);

  sendHeartbeat(
    registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic_a, 0), makeTopicDemand(topic_b, 0)}));

  const auto renew_delay = kShortHeartbeatLeaseDuration / 2;
  std::this_thread::sleep_for(renew_delay);

  const auto envelope =
    sendHeartbeatAndExtractEnvelope(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic_a, 0)}));
  ASSERT_TRUE(envelope.contains("subscriptions"));
  ASSERT_EQ(envelope["subscriptions"].size(), 1U);

  const auto battery_a_status = findStatusEntry(envelope, "topic", topic_a.c_str());
  ASSERT_TRUE(battery_a_status.has_value());
  expectStatusEntry(*battery_a_status, "topic", topic_a.c_str(), "active");
  EXPECT_FALSE(findStatusEntry(envelope, "topic", topic_b.c_str()).has_value());

  std::this_thread::sleep_for(renew_delay + kLeaseWaitBuffer);
  registry.pruneExpiredLeases();

  EXPECT_EQ(
    session.state->unpublished_data_track_names, std::vector<std::string>{"lkros.data.battery.omitted_expires"});

  const auto renewed_a =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic_a, 0)}));
  EXPECT_EQ(renewed_a["delivery"]["track_name"], "lkros.data.battery.omitted_stays_alive");
}

TEST(SubscriptionLeaseManagerTest, CreatesVideoSubscriptionsForRosTopicsAndOtherSources)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_video_test");
  FakeRoomConnection session;
  const video::StreamConfig video_config = makeOtherSourceConfig();
  const std::string video_topic = "/camera/front";
  auto publisher = node->create_publisher<sensor_msgs::msg::Image>(video_topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::Image>(executor, node, video_topic));

  auto registry = makeLeaseManager(*node, session, &video_config);

  const auto topic_status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(video_topic)}));
  const auto source_status = sendHeartbeatAndExtractStatus(
    registry, *session.state, "bob", makeHeartbeat({makeOtherVideoDemand("/sources/front")}));

  EXPECT_EQ(topic_status["delivery"]["kind"], "video");
  EXPECT_EQ(topic_status["delivery"]["track_name"], "lkros.video.camera.front");
  EXPECT_EQ(source_status["delivery"]["kind"], "video");
  EXPECT_FALSE(source_status["delivery"]["track_name"].get<std::string>().empty());
}

TEST(SubscriptionLeaseManagerTest, EquivalentRosVideoRequestsShareCanonicalSubscriptionAndTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_video_canonical_topic_test");
  FakeRoomConnection session;
  const std::string canonical_topic = "/camera/front/image";
  const std::string variant_topic = "  camera/front/image  ";
  auto publisher = node->create_publisher<sensor_msgs::msg::Image>(canonical_topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::Image>(executor, node, canonical_topic));

  auto registry = makeLeaseManager(*node, session);

  const auto first =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(canonical_topic)}));
  const auto second =
    sendHeartbeatAndExtractStatus(registry, *session.state, "bob", makeHeartbeat({makeTopicDemand(variant_topic)}));
  const std::string track_name = first["delivery"]["track_name"].get<std::string>();

  EXPECT_EQ(first["name"], canonical_topic);
  EXPECT_EQ(second["name"], canonical_topic);
  EXPECT_EQ(first["delivery"]["kind"], "video");
  EXPECT_EQ(second["delivery"]["track_name"], track_name);

  ASSERT_TRUE(spinUntil(executor, [&publisher]() { return publisher->get_subscription_count() == 1U; }));
  ASSERT_TRUE(publishUntil(
    executor, publisher, makeRgbImage(), [&]() { return session.state->publishedVideoTrackCount() == 1U; }));
  EXPECT_EQ(session.state->published_video_track_names, (std::vector<std::string>{track_name}));
}

TEST(SubscriptionLeaseManagerTest, EquivalentOtherVideoRequestsShareCanonicalSubscriptionAndTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_video_canonical_other_test");
  FakeRoomConnection session;
  const video::StreamConfig video_config = makeOtherSourceConfig();
  const std::string canonical_source = "/sources/front";
  const std::string variant_source = "  /sources/front  ";

  auto registry = makeLeaseManager(*node, session, &video_config);

  const auto first = sendHeartbeatAndExtractStatus(
    registry, *session.state, "alice", makeHeartbeat({makeOtherVideoDemand(canonical_source)}));
  const std::string track_name = first["delivery"]["track_name"].get<std::string>();
  ASSERT_TRUE(waitUntil([&session]() { return session.state->publishedVideoTrackCount() == 1U; }));

  const auto second = sendHeartbeatAndExtractStatus(
    registry, *session.state, "bob", makeHeartbeat({makeOtherVideoDemand(variant_source)}));

  EXPECT_EQ(first["name"], canonical_source);
  EXPECT_EQ(second["name"], canonical_source);
  EXPECT_EQ(first["delivery"]["kind"], "video");
  EXPECT_EQ(second["delivery"]["track_name"], track_name);

  EXPECT_EQ(session.state->published_video_track_names, (std::vector<std::string>{track_name}));
}

TEST(SubscriptionLeaseManagerTest, VideoLeaseExpiryBeforeFirstFrameAllowsLaterRecreation)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_video_restart_before_first_frame_test");
  FakeRoomConnection session;
  const std::string topic = "/camera/restart_before_first_frame";
  auto publisher = node->create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::Image>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session, nullptr, nullptr, kShortHeartbeatLeaseDuration);
  const auto first =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = first["delivery"]["track_name"].get<std::string>();

  ASSERT_TRUE(spinUntil(executor, [&publisher]() { return publisher->get_subscription_count() == 1U; }));

  std::this_thread::sleep_for(kShortHeartbeatLeaseDuration + kLeaseWaitBuffer);
  registry.pruneExpiredLeases();

  EXPECT_TRUE(session.state->unpublished_video_track_names.empty());
  ASSERT_TRUE(spinUntil(executor, [&publisher]() { return publisher->get_subscription_count() == 0U; }));

  const auto recreated =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  EXPECT_EQ(recreated["delivery"]["track_name"], track_name);
  ASSERT_TRUE(spinUntil(executor, [&publisher]() { return publisher->get_subscription_count() == 1U; }));

  ASSERT_TRUE(publishUntil(
    executor, publisher, makeRgbImage(), [&]() { return session.state->publishedVideoTrackCount() == 1U; }));
  EXPECT_EQ(session.state->published_video_track_names, (std::vector<std::string>{track_name}));
}

TEST(SubscriptionLeaseManagerTest, PerStreamPublishOptionsAreAppliedToEachPublishedVideoTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_video_publish_config_test");
  FakeRoomConnection session;
  const std::string first_topic = "/camera/publish_config/one";
  const std::string second_topic = "/camera/publish_config/two";
  livekit::TrackPublishOptions first_publish_options;
  first_publish_options.video_codec = static_cast<livekit::VideoCodec>(1);
  first_publish_options.video_encoding = livekit::VideoEncodingOptions{900000, 24.0};
  first_publish_options.simulcast = true;
  livekit::TrackPublishOptions second_publish_options;
  second_publish_options.video_codec = static_cast<livekit::VideoCodec>(3);
  second_publish_options.video_encoding = livekit::VideoEncodingOptions{250000, 12.0};
  second_publish_options.simulcast = false;

  video::StreamConfig config = video::makeDefaultConfig();
  config.ros_topic_rules.push_back(
    {RosResourcePattern::fromCanonical(first_topic), "first_publish_config", "", first_publish_options});
  config.ros_topic_rules.push_back(
    {RosResourcePattern::fromCanonical(second_topic), "second_publish_config", "", second_publish_options});

  auto first_publisher = node->create_publisher<sensor_msgs::msg::Image>(first_topic, rclcpp::QoS(10));
  auto second_publisher = node->create_publisher<sensor_msgs::msg::Image>(second_topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::Image>(executor, node, first_topic));
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::Image>(executor, node, second_topic));

  auto registry = makeLeaseManager(*node, session, &config);
  const auto first_status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(first_topic)}));
  const auto second_status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "bob", makeHeartbeat({makeTopicDemand(second_topic)}));

  ASSERT_TRUE(spinUntil(executor, [&first_publisher]() { return first_publisher->get_subscription_count() == 1U; }));
  ASSERT_TRUE(spinUntil(executor, [&second_publisher]() { return second_publisher->get_subscription_count() == 1U; }));

  ASSERT_TRUE(publishUntil(
    executor, first_publisher, makeRgbImage(2, 2), [&]() { return session.state->publishedVideoTrackCount() == 1U; }));
  ASSERT_TRUE(publishUntil(
    executor, second_publisher, makeRgbImage(4, 4), [&]() { return session.state->publishedVideoTrackCount() == 2U; }));

  EXPECT_EQ(
    session.state->published_video_track_names,
    (std::vector<std::string>{
      first_status["delivery"]["track_name"].get<std::string>(),
      second_status["delivery"]["track_name"].get<std::string>(),
    }));

  ASSERT_EQ(session.state->published_video_options.size(), 2U);
  const auto & first_options = session.state->published_video_options[0];
  const auto & second_options = session.state->published_video_options[1];
  EXPECT_EQ(first_options.video_codec, first_publish_options.video_codec);
  ASSERT_TRUE(first_options.video_encoding.has_value());
  ASSERT_TRUE(first_publish_options.video_encoding.has_value());
  EXPECT_EQ(first_options.video_encoding->max_bitrate, first_publish_options.video_encoding->max_bitrate);
  EXPECT_DOUBLE_EQ(first_options.video_encoding->max_framerate, first_publish_options.video_encoding->max_framerate);
  EXPECT_EQ(first_options.simulcast, first_publish_options.simulcast);
  EXPECT_EQ(second_options.video_codec, second_publish_options.video_codec);
  ASSERT_TRUE(second_options.video_encoding.has_value());
  ASSERT_TRUE(second_publish_options.video_encoding.has_value());
  EXPECT_EQ(second_options.video_encoding->max_bitrate, second_publish_options.video_encoding->max_bitrate);
  EXPECT_DOUBLE_EQ(second_options.video_encoding->max_framerate, second_publish_options.video_encoding->max_framerate);
  EXPECT_EQ(second_options.simulcast, second_publish_options.simulcast);
}

TEST(SubscriptionLeaseManagerTest, RepeatedRequesterHeartbeatReusesPublishedDataTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_refresh_reuse_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/refresh_reuse";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session);
  const auto first =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 1000)}));
  const std::string track_name = first["delivery"]["track_name"].get<std::string>();

  const auto renewed =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 1000)}));

  EXPECT_EQ(renewed["delivery"]["track_name"], track_name);
  EXPECT_TRUE(session.state->unpublished_data_track_names.empty());
  EXPECT_EQ(session.state->published_data_track_names, std::vector<std::string>{track_name});
}

TEST(SubscriptionLeaseManagerTest, NewRequesterHeartbeatReusesAlreadyPublishedDataTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_new_requester_reuse_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/new_requester";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session);
  const auto first =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 1000)}));
  const std::string track_name = first["delivery"]["track_name"].get<std::string>();
  const auto second =
    sendHeartbeatAndExtractStatus(registry, *session.state, "bob", makeHeartbeat({makeTopicDemand(topic, 250)}));

  EXPECT_EQ(second["delivery"]["track_name"], track_name);
  EXPECT_TRUE(session.state->unpublished_data_track_names.empty());
  EXPECT_EQ(session.state->published_data_track_names, std::vector<std::string>{track_name});
}

TEST(SubscriptionLeaseManagerTest, PruneExpiredLeasesUnpublishesPublishedTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_prune_unpublish_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/prune_expired";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session, nullptr, nullptr, kShortHeartbeatLeaseDuration);
  const auto status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  std::this_thread::sleep_for(kShortHeartbeatLeaseDuration + kLeaseWaitBuffer);
  registry.pruneExpiredLeases();

  EXPECT_EQ(session.state->unpublished_data_track_names, std::vector<std::string>{track_name});
}

TEST(SubscriptionLeaseManagerTest, PruneExpiredLeasesUnpublishesPublishedVideoTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_prune_video_unpublish_test");
  FakeRoomConnection session;
  const std::string topic = "/camera/prune_expired";
  auto publisher = node->create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::Image>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session, nullptr, nullptr, kShortHeartbeatLeaseDuration);
  const auto status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  ASSERT_TRUE(publishUntil(
    executor, publisher, makeRgbImage(), [&]() { return session.state->publishedVideoTrackCount() == 1U; }));
  EXPECT_EQ(session.state->published_video_track_names, std::vector<std::string>{track_name});

  std::this_thread::sleep_for(kShortHeartbeatLeaseDuration + kLeaseWaitBuffer);
  registry.pruneExpiredLeases();

  EXPECT_EQ(session.state->unpublished_video_track_names, std::vector<std::string>{track_name});
}

TEST(SubscriptionLeaseManagerTest, ShutdownWaitsForActiveSerializedMessageCallback)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_shutdown_quiesce_test");
  // Heap-owned, so the shutdown task can outlive this test on a timeout without touching freed objects.
  const auto session_owner = std::make_shared<FakeRoomConnection>();
  FakeRoomConnection & session = *session_owner;
  const std::string topic = "/battery/shutdown_quiesce";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto push_entered = std::make_shared<std::promise<void>>();
  auto push_entered_future = push_entered->get_future();
  auto release_push = std::make_shared<std::promise<void>>();
  auto release_push_future = release_push->get_future().share();
  auto push_call_count = std::make_shared<std::atomic<int>>(0);
  session.state->try_push_data_track_handler = [push_entered, release_push_future, push_call_count](
                                                 const std::string &, const livekit::DataTrackFrame &) {
    const int call_number = push_call_count->fetch_add(1) + 1;
    if (call_number == 1) {
      push_entered->set_value();
      release_push_future.wait();
    }
    return livekit::Result<void, livekit::LocalDataTrackTryPushError>::success();
  };

  const auto registry_owner =
    std::shared_ptr<SubscriptionLeaseManager>(new SubscriptionLeaseManager(makeLeaseManager(*node, session)));
  auto & registry = *registry_owner;
  const auto status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  std::thread spin_thread([&executor]() { executor.spin(); });

  publisher->publish(makeBatteryState());
  EXPECT_EQ(push_entered_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  auto shutdown_done = std::make_shared<std::atomic<bool>>(false);
  const bool shutdown_early =
    finishesWithin(std::chrono::milliseconds(50), [registry_owner, session_owner, node, shutdown_done]() {
      registry_owner->shutdown();
      shutdown_done->store(true);
    });
  EXPECT_FALSE(shutdown_early);

  release_push->set_value();

  EXPECT_TRUE(waitUntil([&shutdown_done]() { return shutdown_done->load(); }, kPositiveWait));
  EXPECT_EQ(push_call_count->load(), 1);
  EXPECT_EQ(session.state->unpublished_data_track_names, std::vector<std::string>{track_name});

  executor.cancel();
  spin_thread.join();
}

TEST(SubscriptionLeaseManagerTest, ShutdownAllowsFreshManagerToRecreateSameDataTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_shutdown_reuse_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/shutdown_reuse";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session);
  const auto active =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = active["delivery"]["track_name"].get<std::string>();

  registry.shutdown();

  auto reopened = makeLeaseManager(*node, session);
  const auto reopened_status =
    sendHeartbeatAndExtractStatus(reopened, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  EXPECT_EQ(reopened_status["delivery"]["track_name"], track_name);
  EXPECT_EQ(session.state->published_data_track_names, (std::vector<std::string>{track_name, track_name}));
}

TEST(SubscriptionLeaseManagerTest, QueueFullPushLeavesSubscriptionActive)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_queue_full_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/queue_full";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  std::atomic<int> push_attempt_count{0};
  session.state->try_push_data_track_handler = [&push_attempt_count](
                                                 const std::string &, const livekit::DataTrackFrame &) {
    push_attempt_count.fetch_add(1);
    return livekit::Result<void, livekit::LocalDataTrackTryPushError>::failure(
      livekit::LocalDataTrackTryPushError{livekit::LocalDataTrackTryPushErrorCode::QUEUE_FULL, "queue full"});
  };

  auto registry = makeLeaseManager(*node, session);
  sendHeartbeat(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));

  ASSERT_TRUE(publishUntil(executor, publisher, makeBatteryState(), [&]() { return push_attempt_count.load() >= 1; }));
  const auto status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  expectStatusEntry(status, "topic", topic.c_str(), "active");
}

TEST(SubscriptionLeaseManagerTest, ShutdownRefusesFurtherStatusesAndFurtherLifecycleCallsAreNoOps)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_shutdown_rejection_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/shutdown_rejection";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto registry = makeLeaseManager(*node, session);
  const auto active = sendHeartbeatAndExtractStatus(
    registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}, std::string("bound-session")));
  const std::string track_name = active["delivery"]["track_name"].get<std::string>();

  registry.shutdown();
  const auto published_tracks_after_shutdown = session.state->published_data_track_names;
  test_support::ScopedLogCapture logs;

  // Late heartbeats must not resolve identities, mutate session leases, or log anything.
  sendHeartbeat(registry, *session.state, "", makeHeartbeat({makeTopicDemand(topic, 0)}, std::string("bound-session")));
  sendHeartbeat(
    registry,
    *session.state,
    "alice",
    makeHeartbeat(
      {makeTopicDemand(topic, 0)}, {UnsupportedSubscription{"service", std::nullopt}}, std::string("late-session")));
  sendHeartbeat(
    registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}, std::string("late-session")));
  registry.handleHeartbeatPayload("alice", payloadBytes("{"));
  EXPECT_TRUE(session.state->published_data_calls.empty());
  EXPECT_EQ(logs.countLines({"event=heartbeat_dropped"}), 0U);
  EXPECT_EQ(logs.countLines({"event=unsupported_heartbeat_kind"}), 0U);
  EXPECT_EQ(logs.countLines({"event=livekit_packet_rejected"}), 0U);

  registry.pruneExpiredLeases();

  EXPECT_EQ(session.state->published_data_track_names, published_tracks_after_shutdown);
  EXPECT_EQ(session.state->unpublished_data_track_names, std::vector<std::string>{track_name});
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ForbiddenTopicReturnsError)
{
  const AccessPolicy deny_all = makeSubscribePolicy({}, {"*"});

  auto manager = makeManager(deny_all);

  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeTopicDemand("/battery_state", 100)}));

  expectPublishedError(
    *state_, "requester-1", "topic", "/battery_state", "forbidden", "ROS topic '/battery_state' not permitted.");
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, OtherVideoBypassesRosAccessPolicyAndReturnsVideoStatus)
{
  const AccessPolicy deny_all = makeSubscribePolicy({}, {"*"});
  const video::StreamConfig video_config = makeOtherSourceConfig();

  auto manager = makeManager(deny_all, &video_config);

  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeOtherVideoDemand("/sources/front")}));

  const auto status = extractPublishedStatusEntry(*state_, "requester-1");
  expectStatusEntry(status, "other_video", "/sources/front", "active");
  const auto & delivery = status["delivery"];
  EXPECT_EQ(delivery["kind"], "video");
  EXPECT_FALSE(delivery["track_name"].get<std::string>().empty());
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, MissingOtherVideoReturnsErrorOnSourceIdField)
{
  const video::StreamConfig video_config = makeOtherSourceConfig();

  auto manager = makeManager(access_policy_, &video_config);

  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeOtherVideoDemand("/sources/missing")}));

  expectPublishedError(
    *state_,
    "requester-1",
    "other_video",
    "/sources/missing",
    "not_found",
    "Unknown other video source '/sources/missing'.");
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, OtherAudioBypassesRosAccessPolicyAndReturnsAudioStatus)
{
  const AccessPolicy deny_all = makeSubscribePolicy({}, {"*"});
  const audio::StreamConfig audio_config = makeOtherAudioSourceConfig();

  auto manager = makeManager(deny_all, nullptr, &audio_config);

  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeOtherAudioDemand("/sources/cab_mic")}));

  const auto status = extractPublishedStatusEntry(*state_, "requester-1");
  expectStatusEntry(status, "other_audio", "/sources/cab_mic", "active");
  const auto & delivery = status["delivery"];
  EXPECT_EQ(delivery["kind"], "audio");
  EXPECT_EQ(delivery["track_name"], "lkros.audio.other.%2Fsources%2Fcab_mic");
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, MissingOtherAudioReturnsErrorOnSourceIdField)
{
  const audio::StreamConfig audio_config = makeOtherAudioSourceConfig();

  auto manager = makeManager(access_policy_, nullptr, &audio_config);

  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeOtherAudioDemand("/sources/missing")}));

  expectPublishedError(
    *state_,
    "requester-1",
    "other_audio",
    "/sources/missing",
    "not_found",
    "Unknown other audio source '/sources/missing'.");
}

TEST(SubscriptionLeaseManagerTest, HealthyAudioFlowLeavesDegradedReasonAbsent)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_audio_healthy_status_test");
  FakeRoomConnection session;
  const audio::StreamConfig audio_config = makeOtherAudioSourceConfig();

  auto registry = makeLeaseManager(*node, session, nullptr, &audio_config);

  const auto first = sendHeartbeatAndExtractStatus(
    registry, *session.state, "alice", makeHeartbeat({makeOtherAudioDemand("/sources/cab_mic")}));
  ASSERT_TRUE(waitUntil([&session]() { return !session.state->published_audio_track_names.empty(); }));

  // Audio status never carries degraded_reason.
  const auto second = sendHeartbeatAndExtractStatus(
    registry, *session.state, "alice", makeHeartbeat({makeOtherAudioDemand("/sources/cab_mic")}));

  expectStatusEntry(first, "other_audio", "/sources/cab_mic", "active");
  expectStatusEntry(second, "other_audio", "/sources/cab_mic", "active");
  EXPECT_FALSE(first.contains("degraded_reason"));
  EXPECT_FALSE(second.contains("degraded_reason"));
}

TEST(SubscriptionLeaseManagerTest, EquivalentOtherAudioRequestsShareCanonicalSubscriptionAndTrack)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_audio_canonical_other_test");
  FakeRoomConnection session;
  const audio::StreamConfig audio_config = makeOtherAudioSourceConfig();
  const std::string canonical_source = "/sources/cab_mic";
  const std::string variant_source = "  /sources/cab_mic  ";

  auto registry = makeLeaseManager(*node, session, nullptr, &audio_config);

  const auto first = sendHeartbeatAndExtractStatus(
    registry, *session.state, "alice", makeHeartbeat({makeOtherAudioDemand(canonical_source)}));
  const std::string track_name = first["delivery"]["track_name"].get<std::string>();
  ASSERT_TRUE(waitUntil([&session]() { return !session.state->published_audio_track_names.empty(); }));

  const auto second = sendHeartbeatAndExtractStatus(
    registry, *session.state, "bob", makeHeartbeat({makeOtherAudioDemand(variant_source)}));

  EXPECT_EQ(first["name"], canonical_source);
  EXPECT_EQ(second["name"], canonical_source);
  EXPECT_EQ(first["delivery"]["kind"], "audio");
  EXPECT_EQ(second["delivery"]["track_name"], track_name);

  EXPECT_EQ(session.state->published_audio_track_names, (std::vector<std::string>{track_name}));
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ActiveSubscriptionPublishesSubscriptionStatusEnvelope)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);

  sendHeartbeat(
    manager, *state_, "requester-1", makeHeartbeat({makeTopicDemand("/battery_state", 100)}, std::string("session-1")));

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  EXPECT_EQ(envelope["v"], protocol::kProtocolVersion);
  EXPECT_EQ(envelope["type"], protocol::kStatusTopic);
  EXPECT_EQ(envelope["session_id"], "session-1");
  ASSERT_TRUE(envelope["lease_expires_in_ms"].is_number_integer());
  EXPECT_GT(envelope["lease_expires_in_ms"].get<std::int64_t>(), 0);

  const auto status = extractStatusEntry(envelope);
  const auto & delivery = status["delivery"];
  expectStatusEntry(status, "topic", "/battery_state", "active");
  EXPECT_EQ(status["interface_type"], rosidl_generator_traits::name<sensor_msgs::msg::BatteryState>());
  EXPECT_EQ(delivery["track_name"], "lkros.data.battery_state");
  EXPECT_EQ(delivery["interval_ms"], 100);
  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, OmittedHeartbeatTargetRemainsActiveUntilItsOriginalLeaseExpires)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto battery_a = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_a");
  auto battery_b = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_b");

  auto manager = makeManager(access_policy_);

  sendHeartbeat(
    manager,
    *state_,
    "requester-1",
    makeHeartbeat({makeTopicDemand("/battery_a", 100), makeTopicDemand("/battery_b", 200)}));
  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeTopicDemand("/battery_a", 100)}));

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  ASSERT_TRUE(envelope.contains("subscriptions"));
  ASSERT_EQ(envelope["subscriptions"].size(), 1U);

  const auto battery_a_status = findStatusEntry(envelope, "topic", "/battery_a");
  ASSERT_TRUE(battery_a_status.has_value());
  expectStatusEntry(*battery_a_status, "topic", "/battery_a", "active");
  EXPECT_FALSE(findStatusEntry(envelope, "topic", "/battery_b").has_value());

  EXPECT_TRUE(state_->unpublished_data_track_names.empty());

  (void)battery_a;
  (void)battery_b;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, AnonymousHeartbeatRenewsKnownClientSession)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);

  const auto heartbeat = makeHeartbeat({makeTopicDemand("/battery_state", 100)}, std::string("session-1"));
  sendHeartbeat(manager, *state_, "requester-1", heartbeat);
  sendHeartbeat(manager, *state_, "", heartbeat);

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  EXPECT_EQ(envelope["session_id"], "session-1");

  const auto status = extractStatusEntry(envelope);
  expectStatusEntry(status, "topic", "/battery_state", "active");
  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, AnonymousHeartbeatWithoutResolvableClientSessionIsDropped)
{
  auto manager = makeManager(access_policy_);

  sendHeartbeat(
    manager, *state_, "", makeHeartbeat({makeTopicDemand("/battery_state", 100)}, std::string("unknown-session")));
  sendHeartbeat(manager, *state_, "", makeHeartbeat({makeTopicDemand("/battery_state", 100)}));

  EXPECT_EQ(state_->publish_data_call_count, 0);
}

TEST_F(
  SubscriptionLeaseManagerHeartbeatTest,
  EmptyHeartbeatBindsClientSessionLeaseThatAnonymousHeartbeatCanStillUseAfterConflict)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);

  const auto bind_heartbeat = makeHeartbeat({}, std::string("session-1"));
  sendHeartbeat(manager, *state_, "requester-1", bind_heartbeat);
  sendHeartbeat(manager, *state_, "requester-2", bind_heartbeat);

  EXPECT_EQ(state_->publish_data_call_count, 0);

  sendHeartbeat(
    manager, *state_, "", makeHeartbeat({makeTopicDemand("/battery_state", 100)}, std::string("session-1")));

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  EXPECT_EQ(envelope["session_id"], "session-1");

  const auto status = extractStatusEntry(envelope);
  expectStatusEntry(status, "topic", "/battery_state", "active");
  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, CopiesAccessPolicyAtConstruction)
{
  AccessPolicy policy = makeSubscribePolicy({}, {"*"});

  auto manager = makeManager(policy);

  policy = makeSubscribePolicy({"*"});

  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeTopicDemand("/battery_state", 100)}));

  expectPublishedError(
    *state_, "requester-1", "topic", "/battery_state", "forbidden", "ROS topic '/battery_state' not permitted.");
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, PublishControlPacketFailureIsHandledGracefully)
{
  state_->throw_on_publish_data = true;

  auto manager = makeManager(access_policy_);

  EXPECT_NO_THROW(manager.handleHeartbeatPayload(
    "requester-1", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/nonexistent_topic", 100)}))));
  EXPECT_EQ(state_->publish_data_call_count, 1);
}

// Every warning site has its own throttle window: a repeat of one site is folded away while the
// other sites still log their first line with count=1 in the same window.
TEST_F(SubscriptionLeaseManagerHeartbeatTest, WarningSitesThrottleIndependentlyWithinOneWindow)
{
  test_support::ScopedLogCapture logs;
  auto manager = makeManager(access_policy_);
  const auto anonymous_heartbeat = makeHeartbeat({makeTopicDemand("/battery_state", 100)});
  const auto bind_heartbeat = makeHeartbeat({}, std::string("session-1"));
  const std::vector<std::string> first_line_count{"1"};

  sendHeartbeat(manager, *state_, "", anonymous_heartbeat);
  sendHeartbeat(manager, *state_, "", anonymous_heartbeat);
  EXPECT_EQ(logs.fieldValues({"heartbeat_dropped"}, "count"), first_line_count);

  manager.handleHeartbeatPayload("requester-1", payloadBytes("{"));
  manager.handleHeartbeatPayload("requester-1", payloadBytes("{"));
  EXPECT_EQ(logs.fieldValues({"livekit_packet_rejected", "reason=invalid_heartbeat"}, "count"), first_line_count);

  sendHeartbeat(manager, *state_, "requester-1", bind_heartbeat);
  sendHeartbeat(manager, *state_, "requester-2", bind_heartbeat);
  sendHeartbeat(manager, *state_, "requester-2", bind_heartbeat);
  EXPECT_EQ(logs.fieldValues({"heartbeat_client_session_conflict"}, "count"), first_line_count);

  const auto unsupported_kind_payload =
    payloadBytes(R"({"session_id":"session-1","subscriptions":[{"kind":"service"}]})");
  manager.handleHeartbeatPayload("requester-1", unsupported_kind_payload);
  manager.handleHeartbeatPayload("requester-1", unsupported_kind_payload);
  EXPECT_EQ(logs.fieldValues({"event=unsupported_heartbeat_kind"}, "count"), first_line_count);

  state_->throw_on_publish_data = true;
  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeTopicDemand("/nonexistent_topic", 100)}));
  sendHeartbeat(manager, *state_, "requester-1", makeHeartbeat({makeTopicDemand("/nonexistent_topic", 100)}));
  EXPECT_EQ(logs.fieldValues({"subscription_status_publish_failed"}, "count"), first_line_count);
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, MixedSubscriptionResultsArePublishedInOneEnvelope)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);

  sendHeartbeat(
    manager,
    *state_,
    "requester-1",
    makeHeartbeat(
      {makeTopicDemand("/battery_state", 100), makeTopicDemand("/nonexistent_topic", 100)},
      {UnsupportedSubscription{"hologram_feed", std::optional<std::string>{"deck_left"}}}));

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  ASSERT_TRUE(envelope.contains("subscriptions"));
  ASSERT_EQ(envelope["subscriptions"].size(), 3U);
  // Unrecognized-kind errors answer after recognized targets, in first-seen order.
  EXPECT_EQ(envelope["subscriptions"].at(2)["kind"], "hologram_feed");

  const auto unsupported_status = findStatusEntry(envelope, "hologram_feed", "deck_left");
  ASSERT_TRUE(unsupported_status.has_value());
  EXPECT_EQ((*unsupported_status)["status"], "error");
  EXPECT_EQ((*unsupported_status)["error"]["reason"], "unsupported_kind");

  const auto active_status = findStatusEntry(envelope, "topic", "/battery_state");
  ASSERT_TRUE(active_status.has_value());
  expectStatusEntry(*active_status, "topic", "/battery_state", "active");

  const auto missing_status = findStatusEntry(envelope, "topic", "/nonexistent_topic");
  ASSERT_TRUE(missing_status.has_value());
  EXPECT_EQ(
    *missing_status,
    nlohmann::json(
      {{"kind", "topic"},
       {"name", "/nonexistent_topic"},
       {"status", "error"},
       {"error", {{"reason", "not_found"}, {"message", "No ROS types found for topic '/nonexistent_topic'."}}}}));
  (void)publisher;
}

// ---- Echo-once dispatch tests ----

class SubscriptionLeaseManagerEchoOnceTest : public test_support::RclcppTestSuite
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_echo_once_node");
    executor_.add_node(node_);
    fake_room_connection_ = std::make_unique<FakeRoomConnection>();
    state_ = fake_room_connection_->state;
  }

  SubscriptionLeaseManager makeManager(
    AccessPolicy access_policy = makeSubscribePolicy({"*"}),
    SubscriptionLeaseManager::Clock::duration heartbeat_lease_duration = std::chrono::seconds(45))
  {
    return makeLeaseManager(
      *node_, *fake_room_connection_, std::move(access_policy), nullptr, nullptr, heartbeat_lease_duration);
  }

  // Sends a heartbeat and clears the published_data_calls so the next call starts fresh.
  void sendHeartbeatAndClear(
    SubscriptionLeaseManager & manager, const std::string & identity, const SubscriptionHeartbeat & heartbeat)
  {
    manager.handleHeartbeatPayload(identity, heartbeatPayloadBytes(heartbeat));
    state_->published_data_calls.clear();
    state_->sent_byte_streams.clear();
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<FakeRoomConnection> fake_room_connection_;
  std::shared_ptr<FakeRoomConnectionState> state_;
};

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchOnTransientLocalTopicWithCacheSendsStreamAndReturnsSent)
{
  const std::string topic = "/battery/echo_once_transient_local";
  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));

  auto manager = makeManager();

  // Subscribing is what makes the bridge cache the transient_local sample.
  sendHeartbeatAndClear(manager, "requester-1", makeHeartbeat({makeTopicDemand(topic)}));

  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, publisher, message, [&]() { return !state_->pushed_data_track_frames.empty(); }));

  const auto result = manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1");
  EXPECT_EQ(result, EchoOnceResult::Sent);

  ASSERT_EQ(state_->sent_byte_streams.size(), 1U);
  const auto & stream = state_->sent_byte_streams[0];
  EXPECT_EQ(stream.topic, protocol::kEchoOnceTopic);
  EXPECT_EQ(stream.name, topic);
  EXPECT_EQ(stream.content_type, protocol::kCdrContentType);
  EXPECT_EQ(stream.destination_identity, "requester-1");
  EXPECT_FALSE(stream.payload.empty());

  const auto decoded = deserializeMessage<sensor_msgs::msg::BatteryState>(stream.payload);
  EXPECT_FLOAT_EQ(decoded.voltage, message.voltage);
}

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchWithEmptyCacheReturnsNoneAndNoStream)
{
  const std::string topic = "/battery/echo_once_empty_cache";
  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));

  auto manager = makeManager();

  // Subscribe (creating the publisher) but publish nothing — the cache stays empty.
  sendHeartbeatAndClear(manager, "requester-1", makeHeartbeat({makeTopicDemand(topic)}));

  const auto result = manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1");
  EXPECT_EQ(result, EchoOnceResult::None);
  EXPECT_TRUE(state_->sent_byte_streams.empty());

  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchOnVolatileTopicReturnsNoneAndNoStream)
{
  const std::string topic = "/battery/echo_once_volatile";
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic);

  auto manager = makeManager();
  sendHeartbeatAndClear(manager, "requester-1", makeHeartbeat({makeTopicDemand(topic)}));

  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, publisher, message, [&]() { return !state_->pushed_data_track_frames.empty(); }));

  // A volatile topic is never cached, even after a live frame has been delivered.
  const auto result = manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1");
  EXPECT_EQ(result, EchoOnceResult::None);
  EXPECT_TRUE(state_->sent_byte_streams.empty());
}

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchForUnsubscribedTopicReturnsNoneAndNoStream)
{
  const std::string topic = "/battery/echo_once_absent";
  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));

  auto manager = makeManager();

  // No subscription exists for this topic, so the bridge has nothing cached to dispatch.
  const auto result = manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1");
  EXPECT_EQ(result, EchoOnceResult::None);
  EXPECT_TRUE(state_->sent_byte_streams.empty());

  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchOnlyTargetsRequesterNotExistingViewers)
{
  const std::string topic = "/battery/echo_once_targeted";
  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));

  auto manager = makeManager();

  // Viewer A subscribes and receives live frames; it must NOT receive the echo-once stream.
  sendHeartbeatAndClear(manager, "viewer-a", makeHeartbeat({makeTopicDemand(topic)}));

  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, publisher, message, [&]() { return !state_->pushed_data_track_frames.empty(); }));

  // Viewer B requests the last message: caches are shared per topic, but the delivery is targeted.
  const auto result = manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "viewer-b");
  EXPECT_EQ(result, EchoOnceResult::Sent);

  ASSERT_EQ(state_->sent_byte_streams.size(), 1U);
  EXPECT_EQ(state_->sent_byte_streams[0].destination_identity, "viewer-b");
}

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchOnVideoTopicReturnsNoneAndNoStream)
{
  const std::string topic = "/camera/echo_once_video";
  auto publisher = node_->create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::QoS(10));
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::Image>(executor_, node_, topic));

  auto manager = makeManager();

  // Subscribe so a (video) runtime exists; video deliveries are not data-cached.
  sendHeartbeatAndClear(manager, "requester-1", makeHeartbeat({makeTopicDemand(topic)}));

  const auto result = manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1");
  EXPECT_EQ(result, EchoOnceResult::None);
  EXPECT_TRUE(state_->sent_byte_streams.empty());

  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchAfterTeardownReturnsNoneAndNoStream)
{
  const std::string topic = "/battery/echo_once_teardown_evicts";
  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));

  auto manager = makeManager(makeSubscribePolicy({"*"}), kShortHeartbeatLeaseDuration);
  sendHeartbeatAndClear(manager, "requester-1", makeHeartbeat({makeTopicDemand(topic)}));

  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, publisher, message, [&]() { return !state_->pushed_data_track_frames.empty(); }));

  // The cache is populated.
  EXPECT_EQ(manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1"), EchoOnceResult::Sent);
  state_->sent_byte_streams.clear();

  // Let the lease expire and prune: the subscription teardown evicts the cache.
  std::this_thread::sleep_for(kShortHeartbeatLeaseDuration + kLeaseWaitBuffer);
  manager.pruneExpiredLeases();
  ASSERT_FALSE(state_->unpublished_data_track_names.empty());

  // With the subscription gone, the request finds nothing.
  const auto result = manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1");
  EXPECT_EQ(result, EchoOnceResult::None);
  EXPECT_TRUE(state_->sent_byte_streams.empty());
}

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchReturnsNoneWhenSendFailsSynchronously)
{
  const std::string topic = "/battery/echo_once_send_failure";
  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));

  auto manager = makeManager();
  sendHeartbeatAndClear(manager, "requester-1", makeHeartbeat({makeTopicDemand(topic)}));

  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, publisher, message, [&]() { return !state_->pushed_data_track_frames.empty(); }));

  // A synchronous dispatch failure is reported as None so the client's retry loop tries again,
  // rather than as Sent — which would wrongly silence retries for a delivery that never left.
  state_->throw_on_send_byte_stream = true;
  test_support::ScopedLogCapture logs;
  const auto result = manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1");
  EXPECT_EQ(result, EchoOnceResult::None);
  EXPECT_EQ(manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1"), EchoOnceResult::None);
  EXPECT_TRUE(state_->sent_byte_streams.empty());

  // Both failures are real, but only the first inside the window is logged.
  EXPECT_EQ(logs.fieldValues({"echo_once_send_failed"}, "count"), std::vector<std::string>{"1"});
}

// Runs the fake's blocking calls on runner threads, so a gate can hold any of them.
class SubscriptionLeaseManagerAsyncTest : public test_support::ZombieSafeFixture
{
protected:
  // Collects the status packets handed to publishData, optionally holding the ones that match.
  struct StatusRecorder
  {
    std::mutex mutex;
    std::vector<nlohmann::json> envelopes;
    std::string held_session_id;
    test_support::Gate held_gate;

    void record(const std::vector<std::uint8_t> & payload)
    {
      auto envelope = nlohmann::json::parse(payload.begin(), payload.end());
      const std::string session_id = envelope.value("session_id", std::string());
      {
        const std::lock_guard<std::mutex> lock(mutex);
        envelopes.push_back(std::move(envelope));
      }
      if (!held_session_id.empty() && session_id == held_session_id) {
        held_gate.pass();
      }
    }

    std::size_t count()
    {
      const std::lock_guard<std::mutex> lock(mutex);
      return envelopes.size();
    }

    nlohmann::json at(std::size_t index)
    {
      const std::lock_guard<std::mutex> lock(mutex);
      return index < envelopes.size() ? envelopes[index] : nlohmann::json::object();
    }
  };

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("subscription_lease_manager_async_test");
    executor_.add_node(node_);
  }

  std::shared_ptr<FakeRoomConnection> connect(
    FakeSpawnMode mode = FakeSpawnMode::Thread,
    utils::BlockingCallRunner::Options options = {},
    utils::BlockingCallRunner::Now now = {})
  {
    const auto connection = makeConnection(mode, options, std::move(now));
    recorder_ = std::make_shared<StatusRecorder>();
    connection->state->publish_data_hook = [recorder = recorder_](
                                             const std::vector<std::uint8_t> & payload, const std::string &) {
      recorder->record(payload);
    };
    return connection;
  }

  std::shared_ptr<SubscriptionLeaseManager> makeManager(
    FakeRoomConnection & connection,
    SubscriptionLeaseManager::Clock::duration lease_duration = std::chrono::seconds(45),
    SubscriptionLeaseManager::Clock::duration create_wait = std::chrono::seconds(3),
    SubscriptionLeaseManager::StatusSendStartHook on_status_send_start = {})
  {
    AccessPolicyConfig access_policy_config;
    access_policy_config.subscribe.allow = {"*"};
    return std::make_shared<SubscriptionLeaseManager>(
      node_->get_node_parameters_interface(),
      node_->get_node_topics_interface(),
      node_->get_node_graph_interface(),
      connection,
      AccessPolicy(access_policy_config),
      nullptr,
      nullptr,
      nullptr,
      lease_duration,
      create_wait,
      std::move(on_status_send_start));
  }

  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::BatteryState>> advertiseBattery(const std::string & topic)
  {
    return advertiseTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic);
  }

  // The kind is echoed back in the status entry, so it tells reports of one session apart.
  static std::vector<std::uint8_t> unsupportedHeartbeat(
    const std::string & session_id, const std::string & kind = "service")
  {
    return payloadBytes(R"({"session_id":")" + session_id + R"(","subscriptions":[{"kind":")" + kind + R"("}]})");
  }

  static std::vector<std::uint8_t> topicHeartbeat(const std::string & topic)
  {
    return heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 0)}));
  }

  static std::chrono::steady_clock::time_point deadlineIn(std::chrono::milliseconds wait)
  {
    return std::chrono::steady_clock::now() + wait;
  }

  // Runs one call into the manager on a task that owns the manager and the connection it borrows, so a
  // call that waits on a held SDK call fails the test instead of hanging it or outliving its objects.
  template <typename Call>
  static bool runBounded(
    const std::shared_ptr<FakeRoomConnection> & connection,
    const std::shared_ptr<SubscriptionLeaseManager> & manager,
    Call call)
  {
    return finishesWithin(kPositiveWait, [connection, manager, call = std::move(call)]() { call(*manager); });
  }

  static bool handleHeartbeatBounded(
    const std::shared_ptr<FakeRoomConnection> & connection,
    const std::shared_ptr<SubscriptionLeaseManager> & manager,
    const std::string & requester_identity,
    std::vector<std::uint8_t> payload)
  {
    return runBounded(
      connection,
      manager,
      [requester_identity, payload = std::move(payload)](SubscriptionLeaseManager & lease_manager) {
        lease_manager.handleHeartbeatPayload(requester_identity, payload);
      });
  }

  static bool pruneBounded(
    const std::shared_ptr<FakeRoomConnection> & connection, const std::shared_ptr<SubscriptionLeaseManager> & manager)
  {
    return runBounded(
      connection, manager, [](SubscriptionLeaseManager & lease_manager) { lease_manager.pruneExpiredLeases(); });
  }

  // Prunes until the one subscription's pruning is logged, polling the log from the test thread. False
  // when a prune does not return in time or the log never appears.
  static bool pruneUntilPruned(
    const std::shared_ptr<FakeRoomConnection> & connection,
    const std::shared_ptr<SubscriptionLeaseManager> & manager,
    const test_support::ScopedLogCapture & logs)
  {
    bool prune_stalled = false;
    const bool pruned = waitUntil(
      [&]() {
        if (!pruneBounded(connection, manager)) {
          prune_stalled = true;
          return true;
        }
        return logs.countLines({"event=subscription_pruned"}) == 1U;
      },
      kPositiveWait);
    return pruned && !prune_stalled;
  }

  test_support::ScopedRclcppInit rclcpp_init_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<StatusRecorder> recorder_;
};

TEST_F(SubscriptionLeaseManagerAsyncTest, HeartbeatReturnsWhileThePublishDataCallIsHeld)
{
  const auto connection = connect();
  recorder_->held_session_id = "held";
  recorder_->held_gate = makeGate();
  const auto manager = makeManager(*connection);

  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("held")));
  ASSERT_TRUE(recorder_->held_gate.waitEntered());

  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("next")));
  ASSERT_TRUE(pruneBounded(connection, manager));
}

TEST_F(SubscriptionLeaseManagerAsyncTest, HeartbeatsDuringAHeldSendKeepOneInFlightAndTheLatestPending)
{
  const auto connection = connect();
  recorder_->held_session_id = "tab";
  recorder_->held_gate = makeGate();
  const auto manager = makeManager(*connection);

  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab", "first")));
  ASSERT_TRUE(recorder_->held_gate.waitEntered());
  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab", "second")));
  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab", "third")));
  EXPECT_EQ(recorder_->count(), 1U);

  recorder_->held_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));

  ASSERT_EQ(recorder_->count(), 2U);
  EXPECT_EQ(extractStatusEntry(recorder_->at(0))["kind"], "first");
  EXPECT_EQ(extractStatusEntry(recorder_->at(1))["kind"], "third");
}

TEST_F(SubscriptionLeaseManagerAsyncTest, StatusSendRefusedByTheRunnerLogsAThrottledWarning)
{
  utils::BlockingCallRunner::Options options;
  options.max_alive = 1U;
  options.required_headroom = 0U;
  const auto connection = connect(FakeSpawnMode::Manual, options);
  const auto manager = makeManager(*connection);
  test_support::ScopedLogCapture logs;

  manager->handleHeartbeatPayload("alice", unsupportedHeartbeat("alice-session"));
  manager->handleHeartbeatPayload("bob", unsupportedHeartbeat("bob-session"));
  manager->handleHeartbeatPayload("carol", unsupportedHeartbeat("carol-session"));

  EXPECT_EQ(logs.fieldValues({"event=status_send_dropped"}, "count"), std::vector<std::string>{"1"});
  EXPECT_EQ(logs.countLines({"event=status_send_dropped", "requester_identity=bob"}), 1U);

  connection->runAll();
  EXPECT_EQ(recorder_->count(), 1U);
}

TEST_F(SubscriptionLeaseManagerAsyncTest, StatusPostRacingCloseDoesNotLogADrop)
{
  // Closing the outbox from runner.run simulates close() racing a post before its worker was closed.
  const auto manager_box = std::make_shared<std::shared_ptr<SubscriptionLeaseManager>>();
  const auto shutdown_finished = std::make_shared<std::atomic<bool>>(false);
  const auto connection = connect(
    FakeSpawnMode::Manual, {}, [manager_box, shutdown_finished]() -> SubscriptionLeaseManager::Clock::time_point {
      const auto manager_to_close = *manager_box;
      if (manager_to_close != nullptr) {
        shutdown_finished->store(finishesWithin(kPositiveWait, [manager_to_close]() { manager_to_close->shutdown(); }));
      }
      throw std::runtime_error("simulated runner refusal");
    });
  const auto manager = makeManager(*connection);
  *manager_box = manager;
  test_support::ScopedLogCapture logs;

  ASSERT_NO_THROW(manager->handleHeartbeatPayload("alice", unsupportedHeartbeat("alice-session")));

  ASSERT_TRUE(shutdown_finished->load());
  EXPECT_EQ(logs.countLines({"event=status_send_dropped"}), 0U);
  EXPECT_EQ(recorder_->count(), 0U);
}

TEST_F(SubscriptionLeaseManagerAsyncTest, ShutdownFromInsideInlineStatusSendDoesNotDeadlock)
{
  const auto connection = connect(FakeSpawnMode::Inline);
  const auto manager_box = std::make_shared<std::shared_ptr<SubscriptionLeaseManager>>();
  connection->state->publish_data_hook = [recorder = recorder_, manager_box](
                                           const std::vector<std::uint8_t> & payload, const std::string &) {
    recorder->record(payload);
    if (*manager_box != nullptr) {
      (*manager_box)->shutdown();
    }
  };
  const auto manager = makeManager(*connection);
  *manager_box = manager;
  test_support::ScopedLogCapture logs;

  ASSERT_TRUE(finishesWithin(kPositiveWait, [connection, manager]() {
    manager->handleHeartbeatPayload("alice", unsupportedHeartbeat("alice-session"));
  }));
  EXPECT_EQ(recorder_->count(), 1U);
  EXPECT_EQ(logs.countLines({"event=status_send_dropped"}), 0U);
}

TEST_F(SubscriptionLeaseManagerAsyncTest, HeartbeatsDuringOneHeldCreateCallPublishTheTrackOnce)
{
  const auto connection = connect();
  const std::string topic = "/battery/async_one_create";
  auto ros_publisher = advertiseBattery(topic);
  const auto create_gate = makeGate();
  auto create_calls = std::make_shared<std::atomic<int>>(0);
  connection->state->publish_data_track_hook = [create_calls, create_gate](const std::string &) {
    create_calls->fetch_add(1);
    create_gate.pass();
  };
  const auto manager = makeManager(*connection);

  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", topicHeartbeat(topic)));
  ASSERT_TRUE(create_gate.waitEntered());
  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "bob", topicHeartbeat(topic)));
  EXPECT_EQ(recorder_->count(), 0U);

  create_gate.open();

  ASSERT_TRUE(test_support::waitUntil([&]() { return recorder_->count() == 2U; }, kPositiveWait));
  EXPECT_EQ(create_calls->load(), 1);
  for (std::size_t index = 0U; index < 2U; ++index) {
    const auto status = extractStatusEntry(recorder_->at(index));
    EXPECT_EQ(status["delivery"]["track_name"], "lkros.data.battery.async_one_create");
    EXPECT_EQ(status["qos"]["durability"], "volatile");
  }
}

TEST_F(SubscriptionLeaseManagerAsyncTest, StatusAfterTheCreateWaitIsThePlaceholderAndTheNextOneNamesTheTrack)
{
  const auto connection = connect();
  const std::string topic = "/battery/async_create_wait";
  auto ros_publisher = advertiseBattery(topic);
  const auto create_gate = makeGate();
  connection->state->publish_data_track_hook = [create_gate](const std::string &) { create_gate.pass(); };
  const auto manager = makeManager(*connection, std::chrono::seconds(45), std::chrono::milliseconds(50));

  manager->handleHeartbeatPayload("alice", topicHeartbeat(topic));
  ASSERT_TRUE(create_gate.waitEntered());

  ASSERT_TRUE(test_support::waitUntil([&]() { return recorder_->count() == 1U; }, kPositiveWait));
  const auto placeholder = extractStatusEntry(recorder_->at(0));
  EXPECT_EQ(placeholder["status"], "active");
  EXPECT_TRUE(placeholder["delivery"]["track_name"].get<std::string>().empty());
  EXPECT_FALSE(placeholder.contains("qos"));

  create_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));
  manager->handleHeartbeatPayload("alice", topicHeartbeat(topic));

  ASSERT_TRUE(test_support::waitUntil([&]() { return recorder_->count() == 2U; }, kPositiveWait));
  const auto named = extractStatusEntry(recorder_->at(1));
  EXPECT_EQ(named["delivery"]["track_name"], "lkros.data.battery.async_create_wait");
  EXPECT_EQ(named["qos"]["durability"], "volatile");
}

// A status queued before the publication retires must not advertise the retired track.
TEST_F(SubscriptionLeaseManagerAsyncTest, StatusQueuedBeforeRetireDoesNotAdvertiseTheRetiredTrack)
{
  const auto connection = connect(FakeSpawnMode::Manual);
  const std::string topic = "/battery/async_retired_before_status";
  auto ros_publisher = advertiseBattery(topic);
  (void)ros_publisher;
  const auto manager = makeManager(*connection, std::chrono::milliseconds(0));

  manager->handleHeartbeatPayload("alice", topicHeartbeat(topic));
  ASSERT_EQ(connection->pendingJobCount(), 2U);
  ASSERT_TRUE(connection->runNext());
  ASSERT_EQ(connection->state->published_data_track_names.size(), 1U);
  const std::string track_name = connection->state->published_data_track_names.front();

  manager->pruneExpiredLeases();
  ASSERT_TRUE(connection->runNext());

  ASSERT_EQ(recorder_->count(), 1U);
  const auto status = extractStatusEntry(recorder_->at(0));
  EXPECT_TRUE(status["delivery"]["track_name"].get<std::string>().empty());
  EXPECT_FALSE(status.contains("qos"));

  connection->runAll();
  EXPECT_EQ(connection->state->unpublished_data_track_names, std::vector<std::string>{track_name});
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));
}

// The same data-track name must not be published again while its previous track is being unpublished.
TEST_F(SubscriptionLeaseManagerAsyncTest, ResubscribeAfterPruneWaitsForTheHeldUnpublish)
{
  const auto connection = connect();
  const std::string topic = "/battery/async_resubscribe_lane";
  auto ros_publisher = advertiseBattery(topic);
  const auto unpublish_gate = makeGate();
  auto create_calls = std::make_shared<std::atomic<int>>(0);
  connection->state->publish_data_track_hook = [create_calls](const std::string &) { create_calls->fetch_add(1); };
  connection->state->unpublish_data_track_hook = [unpublish_gate](const std::string &) { unpublish_gate.pass(); };
  const auto manager = makeManager(*connection, std::chrono::milliseconds(1));
  test_support::ScopedLogCapture logs;

  manager->handleHeartbeatPayload("alice", topicHeartbeat(topic));
  ASSERT_TRUE(test_support::waitUntil([&]() { return recorder_->count() == 1U; }, kPositiveWait));
  ASSERT_TRUE(pruneUntilPruned(connection, manager, logs)) << "a prune stalled or the subscription was never pruned";
  ASSERT_TRUE(unpublish_gate.waitEntered());

  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", topicHeartbeat(topic)));
  EXPECT_EQ(create_calls->load(), 1);

  unpublish_gate.open();
  ASSERT_TRUE(test_support::waitUntil([&]() { return recorder_->count() == 2U; }, kPositiveWait));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));

  std::vector<std::string> track_events;
  for (const auto & event : connection->state->event_log) {
    if (event.rfind("publish_data_track:", 0) == 0 || event == "unpublish_data_track") {
      track_events.push_back(event);
    }
  }
  const std::string publish_event = "publish_data_track:lkros.data.battery.async_resubscribe_lane";
  EXPECT_EQ(track_events, (std::vector<std::string>{publish_event, "unpublish_data_track", publish_event}));
}

// Two sessions of one identity are two clients' reports, so neither may replace the other's, and
// another identity's report is not held up behind a held send either.
TEST_F(SubscriptionLeaseManagerAsyncTest, SessionsAndIdentitiesAreSentIndependentlyOfAHeldSend)
{
  const auto connection = connect();
  recorder_->held_session_id = "tab-one";
  recorder_->held_gate = makeGate();
  const auto manager = makeManager(*connection);

  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab-one")));
  ASSERT_TRUE(recorder_->held_gate.waitEntered());
  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab-two")));
  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab-three")));
  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "bob", unsupportedHeartbeat("bob-session")));

  EXPECT_TRUE(test_support::waitUntil([&]() { return recorder_->count() == 4U; }, kPositiveWait));
  std::set<std::string> sessions;
  for (std::size_t index = 0U; index < recorder_->count(); ++index) {
    sessions.insert(recorder_->at(index)["session_id"].get<std::string>());
  }
  EXPECT_EQ(sessions, (std::set<std::string>{"tab-one", "tab-two", "tab-three", "bob-session"}));
}

// A queued report is refused at shutdown and a send already running is left to finish.
TEST_F(SubscriptionLeaseManagerAsyncTest, ShutdownRefusesQueuedStatusesAndLetsTheRunningSendFinish)
{
  const auto connection = connect();
  recorder_->held_session_id = "tab";
  recorder_->held_gate = makeGate();
  const auto manager = makeManager(*connection);

  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab", "running")));
  ASSERT_TRUE(recorder_->held_gate.waitEntered());
  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab", "queued")));

  ASSERT_TRUE(
    runBounded(connection, manager, [](SubscriptionLeaseManager & lease_manager) { lease_manager.shutdown(); }));
  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", unsupportedHeartbeat("tab", "late")));
  recorder_->held_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));

  ASSERT_EQ(connection->state->published_data_calls.size(), 1U);
  ASSERT_EQ(recorder_->count(), 1U);
  EXPECT_EQ(extractStatusEntry(recorder_->at(0))["kind"], "running");
}

// The hold runs from the heartbeat's arrival, so a report queued behind a slow one does not wait again.
TEST_F(SubscriptionLeaseManagerAsyncTest, StatusQueuedBehindASlowOneKeepsItsArrivalDeadline)
{
  constexpr auto kCreateWait = std::chrono::seconds(30);
  const auto connection = connect();
  const std::string first_topic = "/battery/async_arrival_first";
  const std::string second_topic = "/battery/async_arrival_second";
  auto first_ros_publisher = advertiseBattery(first_topic);
  auto second_ros_publisher = advertiseBattery(second_topic);
  (void)first_ros_publisher;
  (void)second_ros_publisher;
  const auto create_gate = makeGate();
  connection->state->publish_data_track_hook = [create_gate](const std::string &) { create_gate.pass(); };

  auto deadlines = std::make_shared<std::vector<SubscriptionLeaseManager::Clock::time_point>>();
  auto deadlines_mutex = std::make_shared<std::mutex>();
  const auto manager = makeManager(
    *connection,
    std::chrono::seconds(45),
    kCreateWait,
    [deadlines, deadlines_mutex](SubscriptionLeaseManager::Clock::time_point deadline) {
      const std::lock_guard<std::mutex> lock(*deadlines_mutex);
      deadlines->push_back(deadline);
    });
  const auto deadlineCount = [&]() {
    const std::lock_guard<std::mutex> lock(*deadlines_mutex);
    return deadlines->size();
  };
  const auto recordedDeadline = [&](std::size_t index) {
    const std::lock_guard<std::mutex> lock(*deadlines_mutex);
    return deadlines->at(index);
  };

  const auto before_first = SubscriptionLeaseManager::Clock::now();
  manager->handleHeartbeatPayload("alice", topicHeartbeat(first_topic));
  const auto after_first = SubscriptionLeaseManager::Clock::now();
  ASSERT_TRUE(test_support::waitUntil([&]() { return deadlineCount() == 1U; }, kPositiveWait));
  const auto first_deadline = recordedDeadline(0U);

  const auto before_second = SubscriptionLeaseManager::Clock::now();
  manager->handleHeartbeatPayload("alice", topicHeartbeat(second_topic));
  const auto after_second = SubscriptionLeaseManager::Clock::now();
  create_gate.open();
  ASSERT_TRUE(test_support::waitUntil([&]() { return deadlineCount() == 2U; }, kPositiveWait));
  const auto second_deadline = recordedDeadline(1U);

  EXPECT_GE(first_deadline, before_first + kCreateWait);
  EXPECT_LE(first_deadline, after_first + kCreateWait);
  EXPECT_GE(second_deadline, before_second + kCreateWait);
  EXPECT_LE(second_deadline, after_second + kCreateWait);

  ASSERT_TRUE(test_support::waitUntil([&]() { return recorder_->count() == 2U; }, kPositiveWait));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));
}

// Retiring a publication settles its probe, so the status waiting on it is sent before the hold ends,
// and the track whose create call is still held is unpublished once that call returns.
TEST_F(
  SubscriptionLeaseManagerAsyncTest, PruneDuringTheCreateCallReleasesTheWaitingStatusAndUnpublishesTheLateTrackOnce)
{
  const auto connection = connect();
  const std::string topic = "/battery/async_prune_releases_wait";
  auto ros_publisher = advertiseBattery(topic);
  const auto create_gate = makeGate();
  auto unpublish_calls = std::make_shared<std::atomic<int>>(0);
  connection->state->publish_data_track_hook = [create_gate](const std::string &) { create_gate.pass(); };
  connection->state->unpublish_data_track_hook = [unpublish_calls](const std::string &) {
    unpublish_calls->fetch_add(1);
  };
  const auto manager = makeManager(*connection, std::chrono::milliseconds(1), std::chrono::seconds(30));
  test_support::ScopedLogCapture logs;

  ASSERT_TRUE(handleHeartbeatBounded(connection, manager, "alice", topicHeartbeat(topic)));
  ASSERT_TRUE(create_gate.waitEntered());
  EXPECT_EQ(recorder_->count(), 0U);
  ASSERT_TRUE(pruneUntilPruned(connection, manager, logs)) << "a prune stalled or the subscription was never pruned";

  ASSERT_TRUE(test_support::waitUntil([&]() { return recorder_->count() == 1U; }, kPositiveWait));
  EXPECT_TRUE(extractStatusEntry(recorder_->at(0))["delivery"]["track_name"].get<std::string>().empty());
  EXPECT_EQ(unpublish_calls->load(), 0);

  create_gate.open();
  ASSERT_TRUE(test_support::waitUntil([&]() { return unpublish_calls->load() == 1; }, kPositiveWait));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));

  EXPECT_EQ(unpublish_calls->load(), 1);
  EXPECT_EQ(connection->state->unpublished_data_track_names.size(), 1U);
}

}  // namespace
}  // namespace livekit_ros2_bridge
