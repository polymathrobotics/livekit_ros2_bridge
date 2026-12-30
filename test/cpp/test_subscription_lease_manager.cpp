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
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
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
#include "rclcpp/message_info.hpp"
#include "rclcpp/node_interfaces/node_topics.hpp"
#include "rclcpp/serialization.hpp"
#include "rosidl_runtime_cpp/traits.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "support/detached_task.hpp"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "utils/scope_exit.hpp"

namespace livekit_ros2_bridge
{
namespace
{

using test_support::DetachedTask;
using test_support::ScopedRclcppInit;
using test_support::spinUntil;
using test_support::waitForTopicType;
using test_support::waitUntil;
// LiveKit 1.6.0+ requires livekit::initialize() before constructing livekit::VideoSource; see ScopedLiveKitInit.
const test_support::ScopedLiveKitInit kLiveKitInit;
constexpr auto kShortHeartbeatLeaseDuration = std::chrono::milliseconds(120);
constexpr auto kLeaseWaitBuffer = std::chrono::milliseconds(40);
constexpr auto kConcurrencyTimeout = std::chrono::milliseconds(2000);
constexpr auto kBlockedObservationWindow = std::chrono::milliseconds(200);

// Only the first publication pauses. Other keys must remain usable while it waits.
// On early test exit, destroying release_ also unblocks the detached callback.
class BlockFirstPublication
{
public:
  explicit BlockFirstPublication(FakeRoomConnection & session)
  {
    auto entered = std::make_shared<std::promise<void>>();
    entered_ = entered->get_future();
    session.state->publish_data_track_handler = [&session,
                                                 first = std::make_shared<std::atomic<bool>>(true),
                                                 entered,
                                                 released = release_.get_future().share()](const std::string &) {
      if (first->exchange(false)) {
        entered->set_value();
        released.wait();
      }
      return session.makeSyntheticDataTrack();
    };
  }

  bool waitForEntry()
  {
    return entered_.wait_for(kConcurrencyTimeout) == std::future_status::ready;
  }

  void release()
  {
    release_.set_value();
  }

private:
  std::future<void> entered_;
  std::promise<void> release_;
};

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

auto findSubscription(const std::shared_ptr<rclcpp::Node> & node, const std::string & topic)
{
  auto group = node->get_node_base_interface()->get_default_callback_group();
  return group->find_subscription_ptrs_if([&](const auto & candidate) { return candidate->get_topic_name() == topic; });
}

// Run the real callback synchronously so a missed ROS delivery cannot pass a no-forwarding check.
void deliverBatteryState(
  const std::shared_ptr<rclcpp::Node> & node, const std::string & topic, const sensor_msgs::msg::BatteryState & sample)
{
  auto subscription = findSubscription(node, topic);
  ASSERT_NE(subscription, nullptr) << topic;
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  rclcpp::Serialization<sensor_msgs::msg::BatteryState> serialization;
  serialization.serialize_message(&sample, serialized.get());
  subscription->handle_serialized_message(serialized, rclcpp::MessageInfo{});
}

template <typename PublisherT, typename MessageT>
bool publishUntil(
  rclcpp::executors::SingleThreadedExecutor & executor,
  const std::shared_ptr<PublisherT> & publisher,
  const MessageT & message,
  const std::function<bool()> & predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + test_support::kDefaultWaitTimeout;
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
  EXPECT_TRUE(waitForTopic<MessageT>(executor, node, topic));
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

  SubscriptionLeaseManager makeManagerWithFailingTopics();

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

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ExternalSubscriberStillProvidesTheTopicType)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  const std::string topic = "/battery/subscriber_only";
  rclcpp::Node observer(node_->get_name(), "/other");
  const auto listener = observer.create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(1), [](const sensor_msgs::msg::BatteryState &) {});
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node_, topic));

  auto manager = makeManager(access_policy_);
  const auto status =
    sendHeartbeatAndExtractStatus(manager, *state_, "requester-1", makeHeartbeat({makeTopicDemand(topic)}));
  expectStatusEntry(status, "topic", topic.c_str(), "active");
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

// A detached task can outlive a failed assertion. Keep the manager and everything it uses together.
struct ConcurrentLeases
{
  explicit ConcurrentLeases(
    SubscriptionLeaseManager::Clock::duration lease = SubscriptionLeaseManager::kDefaultLeaseDuration)
  : manager(makeLeaseManager(*node, session, nullptr, nullptr, lease))
  {
    executor.add_node(node);
  }

  auto advertise(const std::string & topic, const rclcpp::QoS & qos = rclcpp::QoS(1))
  {
    auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, qos);
    EXPECT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));
    publishers.push_back(publisher);
    return publisher;
  }

  bool publishUntilForwarded(
    const rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr & publisher,
    const std::string & identity,
    const std::vector<std::uint8_t> & payload)
  {
    const auto frame_count = state.pushed_data_track_frames.size();
    return publishUntil(executor, publisher, makeBatteryState(), [&]() {
      manager.handleHeartbeatPayload(identity, payload);
      return state.pushed_data_track_frames.size() > frame_count;
    });
  }

  ScopedRclcppInit init;
  std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("subscription_concurrency_test");
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr> publishers;
  FakeRoomConnection session;
  FakeRoomConnectionState & state = *session.state;
  SubscriptionLeaseManager manager;
};

auto heartbeatTask(
  const std::shared_ptr<ConcurrentLeases> & leases,
  const std::string & identity,
  std::vector<SubscriptionDemand> demands,
  std::optional<std::string> session_id = std::nullopt)
{
  const auto payload = heartbeatPayloadBytes(makeHeartbeat(std::move(demands), std::move(session_id)));
  return [leases, identity, payload]() { leases->manager.handleHeartbeatPayload(identity, payload); };
}

TEST(SubscriptionLeaseManagerTest, ConcurrentHeartbeatsForOneNewTopicCreateOneSubscription)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  const std::string topic = "/battery/concurrent_create";
  auto publisher = leases->advertise(topic);
  BlockFirstPublication blocked(leases->session);
  DetachedTask alice(heartbeatTask(leases, "alice", {makeTopicDemand(topic, 100)}));
  ASSERT_TRUE(blocked.waitForEntry());
  DetachedTask bob(heartbeatTask(leases, "bob", {makeTopicDemand(topic, 50)}));
  ASSERT_TRUE(bob.waitForStart(kConcurrencyTimeout));
  EXPECT_FALSE(bob.waitFor(kBlockedObservationWindow));

  blocked.release();
  ASSERT_TRUE(alice.waitFor(kConcurrencyTimeout)) << "Alice heartbeat did not return";
  ASSERT_TRUE(bob.waitFor(kConcurrencyTimeout)) << "Bob heartbeat did not return";
  alice.get();
  bob.get();
  ASSERT_TRUE(spinUntil(leases->executor, [&]() { return publisher->get_subscription_count() == 1U; }));

  const auto renewed = sendHeartbeatAndExtractStatus(
    leases->manager, leases->state, "alice", makeHeartbeat({makeTopicDemand(topic, 100)}));
  expectStatusEntry(renewed, "topic", topic.c_str(), "active");
  EXPECT_EQ(renewed["delivery"]["interval_ms"], 50);
  EXPECT_EQ(leases->state.published_data_track_names.size(), 1U);
  EXPECT_TRUE(leases->state.unpublished_data_track_names.empty());
}

TEST(SubscriptionLeaseManagerTest, SameKeyWaiterExpiresWithoutPruneOrPublicationCompleting)
{
  auto leases = std::make_shared<ConcurrentLeases>(std::chrono::milliseconds(500));
  leases->advertise("/slow");
  BlockFirstPublication blocked(leases->session);
  const auto renew = heartbeatTask(leases, "alice", {makeTopicDemand("/slow")});
  DetachedTask creator(renew);
  ASSERT_TRUE(blocked.waitForEntry());
  DetachedTask waiter(renew);
  const bool expired = waiter.waitFor(kConcurrencyTimeout);
  blocked.release();
  ASSERT_TRUE(creator.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(waiter.waitFor(kConcurrencyTimeout));
  creator.get();
  waiter.get();
  EXPECT_TRUE(expired) << "A waiter for an expired heartbeat still held a worker slot";
  EXPECT_TRUE(leases->state.published_data_calls.empty());
}

TEST(SubscriptionLeaseManagerTest, PruneKeepsRenewedTargetWhileEarlierPublicationIsBlocked)
{
  constexpr auto lease = std::chrono::milliseconds(500);
  auto leases = std::make_shared<ConcurrentLeases>(lease);
  leases->advertise("/slow");
  leases->advertise("/keep");
  leases->advertise("/omit");
  sendHeartbeat(
    leases->manager,
    leases->state,
    "alice",
    makeHeartbeat({makeTopicDemand("/keep"), makeTopicDemand("/omit")}, "tab"));
  const auto seeded = SubscriptionLeaseManager::Clock::now();

  BlockFirstPublication blocked(leases->session);
  const auto renewal = heartbeatTask(leases, "", {makeTopicDemand("/slow"), makeTopicDemand("/keep")}, "tab");
  std::this_thread::sleep_until(seeded + lease / 2);
  DetachedTask delayed(renewal);
  ASSERT_TRUE(blocked.waitForEntry());
  std::this_thread::sleep_until(seeded + lease);
  ASSERT_TRUE(test_support::finishesWithin(kConcurrencyTimeout, [leases]() { leases->manager.pruneExpiredLeases(); }))
    << "Prune blocked on the in-flight publication";
  EXPECT_EQ(leases->state.unpublished_data_track_names, std::vector<std::string>{"lkros.data.omit"});

  blocked.release();
  ASSERT_TRUE(delayed.waitFor(kConcurrencyTimeout));
  delayed.get();
  EXPECT_EQ(leases->state.published_data_track_names.size(), 3U);
}

TEST(SubscriptionLeaseManagerTest, PruneDiscardsInFlightPublicationAndSkipsRemainingExpiredTargets)
{
  auto leases = std::make_shared<ConcurrentLeases>(std::chrono::seconds(0));
  leases->advertise("/slow");
  leases->advertise("/other");
  BlockFirstPublication blocked(leases->session);
  DetachedTask delayed(heartbeatTask(leases, "alice", {makeTopicDemand("/slow"), makeTopicDemand("/other")}));
  ASSERT_TRUE(blocked.waitForEntry());
  ASSERT_TRUE(test_support::finishesWithin(kConcurrencyTimeout, [leases]() { leases->manager.pruneExpiredLeases(); }))
    << "Prune blocked on the in-flight publication";
  auto next = std::make_shared<std::optional<SubscriptionLeaseManager::AcceptedHeartbeat>>();
  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout,
    [leases, next]() {
      *next = leases->manager.acceptHeartbeat("bob", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/slow")})));
    }))
    << "Admission blocked on the in-flight publication";
  ASSERT_TRUE(next->has_value());
  blocked.release();
  ASSERT_TRUE(delayed.waitFor(kConcurrencyTimeout));
  delayed.get();

  EXPECT_EQ(leases->state.published_data_track_names, std::vector<std::string>{"lkros.data.slow"});
  EXPECT_EQ(leases->state.unpublished_data_track_names, std::vector<std::string>{"lkros.data.slow"});
  EXPECT_TRUE(leases->state.published_data_calls.empty());

  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout, [leases, next]() { leases->manager.completeHeartbeat(std::move(next->value())); }))
    << "Completion blocked after the expired publication was discarded";
  const auto bob_status = extractPublishedStatusEntry(leases->state, "bob");
  EXPECT_EQ(bob_status["status"], "active");
  EXPECT_EQ(bob_status["delivery"]["track_name"], "lkros.data.slow");
  EXPECT_EQ(leases->state.published_data_track_names.size(), 2U);
}

TEST(SubscriptionLeaseManagerTest, InFlightPublicationExpiresAcrossLeaseGapWithoutExplicitPrune)
{
  auto leases = std::make_shared<ConcurrentLeases>(std::chrono::milliseconds(500));
  leases->advertise("/slow");
  BlockFirstPublication blocked(leases->session);
  const auto payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/slow")}));
  auto alice = leases->manager.acceptHeartbeat("alice", payload);
  ASSERT_TRUE(alice);
  const auto alice_expiry = alice->expiry;
  DetachedTask delayed(
    [leases, accepted = std::move(*alice)]() mutable { leases->manager.completeHeartbeat(std::move(accepted)); });
  ASSERT_TRUE(blocked.waitForEntry());

  std::this_thread::sleep_until(alice_expiry);
  auto next = std::make_shared<std::optional<SubscriptionLeaseManager::AcceptedHeartbeat>>();
  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout, [leases, next, payload]() { *next = leases->manager.acceptHeartbeat("bob", payload); }))
    << "Admission blocked on the in-flight publication";
  ASSERT_TRUE(next->has_value());

  blocked.release();
  ASSERT_TRUE(delayed.waitFor(kConcurrencyTimeout));
  delayed.get();

  EXPECT_EQ(leases->state.published_data_track_names, std::vector<std::string>{"lkros.data.slow"});
  EXPECT_EQ(leases->state.unpublished_data_track_names, std::vector<std::string>{"lkros.data.slow"});
  EXPECT_TRUE(leases->state.published_data_calls.empty());

  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout, [leases, next]() { leases->manager.completeHeartbeat(std::move(next->value())); }))
    << "Completion blocked after the expired publication was discarded";
  const auto bob_status = extractPublishedStatusEntry(leases->state, "bob");
  EXPECT_EQ(bob_status["status"], "active");
  EXPECT_EQ(bob_status["delivery"]["track_name"], "lkros.data.slow");
  EXPECT_EQ(leases->state.published_data_track_names.size(), 2U);
}

TEST(SubscriptionLeaseManagerTest, DelayedHeartbeatCannotOverwriteANewerLeaseForTheSameRequester)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  leases->advertise("/slow");
  leases->advertise("/battery");
  BlockFirstPublication blocked(leases->session);
  DetachedTask delayed(heartbeatTask(leases, "alice", {makeTopicDemand("/slow"), makeTopicDemand("/battery", 500)}));
  ASSERT_TRUE(blocked.waitForEntry());

  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout, heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 100)})))
    << "Unrelated publication prevented renewal";
  blocked.release();
  ASSERT_TRUE(delayed.waitFor(kConcurrencyTimeout));
  delayed.get();

  // A second requester sees Alice's newest interval even though the older heartbeat finished last.
  const auto status = sendHeartbeatAndExtractStatus(
    leases->manager, leases->state, "bob", makeHeartbeat({makeTopicDemand("/battery", 1000)}));
  EXPECT_EQ(status["delivery"]["interval_ms"], 100);
}

std::future<void> blockFirstStatus(FakeRoomConnectionState & state, std::promise<void> & release)
{
  auto entered = std::make_shared<std::promise<void>>();
  state.publish_data_hook =
    [first = std::make_shared<std::atomic<bool>>(true), entered, released = release.get_future().share()]() {
      if (first->exchange(false)) {
        entered->set_value();
        released.wait();
      }
    };
  return entered->get_future();
}

TEST(SubscriptionLeaseManagerTest, BlockedNotFoundStatusCannotOvertakeRecoveryForTheSameSession)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  std::promise<void> release;
  auto entered = blockFirstStatus(leases->state, release);
  DetachedTask missing(heartbeatTask(leases, "alice", {makeTopicDemand("/late")}, "tab"));
  ASSERT_EQ(entered.wait_for(kConcurrencyTimeout), std::future_status::ready);
  auto publisher = leases->advertise("/late");
  DetachedTask recovered(heartbeatTask(leases, "", {makeTopicDemand("/late", 500)}, "tab"));
  ASSERT_TRUE(spinUntil(leases->executor, [&]() { return publisher->get_subscription_count() == 1U; }));
  EXPECT_FALSE(recovered.ready());
  EXPECT_EQ(leases->session.publishedStatusCount(), 0U);
  // Only this tab's status publication should wait. Other tabs still get replies.
  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout, heartbeatTask(leases, "alice", {makeTopicDemand("/late", 100)}, "another-tab")));
  EXPECT_EQ(leases->session.publishedStatusCount(), 1U);

  release.set_value();
  ASSERT_TRUE(missing.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(recovered.waitFor(kConcurrencyTimeout));
  missing.get();
  recovered.get();
  const auto & calls = leases->state.published_data_calls;
  ASSERT_EQ(calls.size(), 3U);
  const auto latest = nlohmann::json::parse(calls.back().payload);
  EXPECT_EQ(latest.at("session_id"), "tab");
  const auto active = extractStatusEntry(latest);
  expectStatusEntry(active, "topic", "/late", "active");
  EXPECT_EQ(active.at("delivery").at("interval_ms"), 100);
  const auto error = extractStatusEntry(nlohmann::json::parse(calls[1].payload));
  ASSERT_EQ(error.at("status"), "error");
  EXPECT_EQ(error.at("error").at("reason"), "not_found");
}

TEST(SubscriptionLeaseManagerTest, StalledSenderAllowsOneWaiterAndStillProcessesOtherLeases)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  leases->advertise("/battery");
  leases->advertise("/other");
  test_support::ScopedLogCapture logs;
  std::promise<void> release;
  auto entered = blockFirstStatus(leases->state, release);
  DetachedTask sender(heartbeatTask(leases, "alice", {makeTopicDemand("/first")}));
  ASSERT_EQ(entered.wait_for(kConcurrencyTimeout), std::future_status::ready);

  // Either worker can be the waiter. Once one returns, both status slots are occupied.
  const auto renew = heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 500)});
  DetachedTask first(renew);
  DetachedTask second(renew);
  EXPECT_TRUE(waitUntil([&]() { return first.ready() || second.ready(); }, kConcurrencyTimeout));
  EXPECT_NE(first.ready(), second.ready());
  DetachedTask excess(heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 100), makeTopicDemand("/other")}));
  EXPECT_TRUE(excess.waitFor(kConcurrencyTimeout));
  EXPECT_EQ(leases->session.publishedStatusCount(), 0U);

  release.set_value();
  for (const auto * task : {&sender, &first, &second, &excess}) {
    ASSERT_TRUE(task->waitFor(kConcurrencyTimeout));
    task->get();
  }
  EXPECT_EQ(
    logs.countLines({"event=subscription_status_skipped", "reason=too_many_in_flight", "requester_identity=alice"}),
    1U);
  EXPECT_EQ(
    leases->state.published_data_track_names, (std::vector<std::string>{"lkros.data.battery", "lkros.data.other"}));
  const auto & calls = leases->state.published_data_calls;
  ASSERT_EQ(calls.size(), 2U);
  const auto waited = extractStatusEntry(nlohmann::json::parse(calls.back().payload));
  EXPECT_EQ(waited.at("delivery").at("interval_ms"), 100);

  const auto next =
    sendHeartbeatAndExtractStatus(leases->manager, leases->state, "alice", makeHeartbeat({makeTopicDemand("/other")}));
  expectStatusEntry(next, "topic", "/other", "active");
}

TEST(SubscriptionLeaseManagerTest, ExpiredStatusWaiterExitsAndFreesSlotForFreshHeartbeat)
{
  auto leases = std::make_shared<ConcurrentLeases>(std::chrono::milliseconds(500));
  leases->advertise("/battery");
  test_support::ScopedLogCapture logs;
  std::promise<void> release;
  auto entered = blockFirstStatus(leases->state, release);
  DetachedTask sender(heartbeatTask(leases, "alice", {makeTopicDemand("/first")}));
  ASSERT_EQ(entered.wait_for(kConcurrencyTimeout), std::future_status::ready);

  DetachedTask expired_waiter(heartbeatTask(leases, "alice", {makeTopicDemand("/wait_expired")}));
  ASSERT_TRUE(expired_waiter.waitForStart(kConcurrencyTimeout));
  EXPECT_FALSE(expired_waiter.waitFor(kBlockedObservationWindow));

  // The waiting status worker exits at lease expiry even while the active sender stays blocked.
  ASSERT_TRUE(expired_waiter.waitFor(kConcurrencyTimeout));
  expired_waiter.get();

  // Create /battery on Bob right before Alice's fresh heartbeat so Alice hits the fast path.
  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout, heartbeatTask(leases, "bob", {makeTopicDemand("/battery", 500)})));
  leases->state.published_data_calls.clear();
  DetachedTask fresh_waiter(heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 100)}));
  DetachedTask probe(heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 100)}));
  ASSERT_TRUE(waitUntil([&]() { return fresh_waiter.ready() || probe.ready(); }, kConcurrencyTimeout));
  EXPECT_NE(fresh_waiter.ready(), probe.ready());

  release.set_value();
  for (const auto * task : {&sender, &fresh_waiter, &probe}) {
    ASSERT_TRUE(task->waitFor(kConcurrencyTimeout));
    task->get();
  }

  EXPECT_EQ(logs.countLines({"event=subscription_status_skipped", "reason=too_many_in_flight"}), 1U);
  const auto & calls = leases->state.published_data_calls;
  ASSERT_EQ(calls.size(), 2U);
  const auto fresh = extractStatusEntry(nlohmann::json::parse(calls.back().payload));
  expectStatusEntry(fresh, "topic", "/battery", "active");
  EXPECT_EQ(fresh.at("delivery").at("interval_ms"), 100);
}

TEST(SubscriptionLeaseManagerTest, PruneWakesZeroDurationStatusWaiterAndFreesSlot)
{
  auto leases = std::make_shared<ConcurrentLeases>(std::chrono::seconds(0));
  leases->advertise("/battery");
  std::promise<void> release;
  auto entered = blockFirstStatus(leases->state, release);
  DetachedTask sender(heartbeatTask(leases, "alice", {makeTopicDemand("/first")}));
  ASSERT_EQ(entered.wait_for(kConcurrencyTimeout), std::future_status::ready);

  // Fill the waiter slot and verify an extra heartbeat skips immediately.
  const auto wait_task = heartbeatTask(leases, "alice", {makeTopicDemand("/wait_zero")});
  DetachedTask first(wait_task);
  DetachedTask second(wait_task);
  ASSERT_TRUE(waitUntil([&]() { return first.ready() || second.ready(); }, kConcurrencyTimeout));
  EXPECT_NE(first.ready(), second.ready());

  // Prune wakes the zero-duration status waiter even while the active sender stays blocked.
  ASSERT_TRUE(test_support::finishesWithin(kConcurrencyTimeout, [leases]() { leases->manager.pruneExpiredLeases(); }))
    << "Prune blocked on the in-flight status report";
  ASSERT_TRUE(first.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(second.waitFor(kConcurrencyTimeout));
  first.get();
  second.get();

  // A fresh heartbeat can now claim the freed waiter slot and deliver status once sender finishes.
  DetachedTask fresh(heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 100)}));
  DetachedTask probe(heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 100)}));
  ASSERT_TRUE(waitUntil([&]() { return fresh.ready() || probe.ready(); }, kConcurrencyTimeout));
  EXPECT_NE(fresh.ready(), probe.ready());

  release.set_value();
  for (const auto * task : {&sender, &fresh, &probe}) {
    ASSERT_TRUE(task->waitFor(kConcurrencyTimeout));
    task->get();
  }

  const auto & calls = leases->state.published_data_calls;
  ASSERT_EQ(calls.size(), 2U);
  const auto status = extractStatusEntry(nlohmann::json::parse(calls.back().payload));
  expectStatusEntry(status, "topic", "/battery", "active");
  EXPECT_EQ(status.at("delivery").at("interval_ms"), 100);
}

TEST(SubscriptionLeaseManagerTest, ShutdownWakesWaitingStatusWorkerWithoutPublishing)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  auto publisher = leases->advertise("/battery");
  std::promise<void> release;
  auto entered = blockFirstStatus(leases->state, release);
  DetachedTask sender(heartbeatTask(leases, "alice", {makeTopicDemand("/first")}));
  ASSERT_EQ(entered.wait_for(kConcurrencyTimeout), std::future_status::ready);

  const auto renew = heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 500)});
  DetachedTask first(renew);
  DetachedTask second(renew);
  ASSERT_TRUE(spinUntil(leases->executor, [&]() { return publisher->get_subscription_count() == 1U; }));
  ASSERT_TRUE(waitUntil([&]() { return first.ready() || second.ready(); }, kConcurrencyTimeout));
  EXPECT_NE(first.ready(), second.ready());

  ASSERT_TRUE(test_support::finishesWithin(kConcurrencyTimeout, [leases]() { leases->manager.beginShutdown(); }))
    << "beginShutdown blocked on the in-flight status report";
  ASSERT_TRUE(first.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(second.waitFor(kConcurrencyTimeout));
  first.get();
  second.get();

  release.set_value();
  ASSERT_TRUE(sender.waitFor(kConcurrencyTimeout));
  sender.get();

  EXPECT_EQ(leases->state.published_data_calls.size(), 1U);
}

TEST(SubscriptionLeaseManagerTest, SkippedRecoveryCorrectsInFlightErrorEvenWhenWaiterRequestsAnotherTopic)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  leases->advertise("/other");
  std::promise<void> release;
  auto entered = blockFirstStatus(leases->state, release);
  const auto request = heartbeatTask(leases, "alice", {makeTopicDemand("/late")}, "tab");
  DetachedTask missing(request);
  ASSERT_EQ(entered.wait_for(kConcurrencyTimeout), std::future_status::ready);

  // One /other reply must wait for the blocked error. The next one gets skipped.
  const auto other = heartbeatTask(leases, "alice", {makeTopicDemand("/other")}, "tab");
  DetachedTask first(other);
  DetachedTask second(other);
  ASSERT_TRUE(waitUntil([&]() { return first.ready() || second.ready(); }, kConcurrencyTimeout));
  ASSERT_NE(first.ready(), second.ready());
  leases->advertise("/late");
  ASSERT_TRUE(test_support::finishesWithin(kConcurrencyTimeout, request));

  release.set_value();
  for (const auto * task : {&missing, &first, &second}) {
    ASSERT_TRUE(task->waitFor(kConcurrencyTimeout));
    task->get();
  }
  const auto & calls = leases->state.published_data_calls;
  ASSERT_EQ(calls.size(), 3U);
  const auto entry = [&](size_t i) { return extractStatusEntry(nlohmann::json::parse(calls[i].payload)); };
  expectStatusEntry(entry(0), "topic", "/late", "error");
  expectStatusEntry(entry(1), "topic", "/late", "active");
  expectStatusEntry(entry(2), "topic", "/other", "active");
}

TEST(SubscriptionLeaseManagerTest, DelayedReportReflectsNewIntervalAndRecoveredTopic)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  leases->advertise("/battery");
  leases->advertise("/slow");
  sendHeartbeat(leases->manager, leases->state, "alice", makeHeartbeat({makeTopicDemand("/battery", 500)}));
  leases->state.published_data_calls.clear();

  BlockFirstPublication blocked(leases->session);
  DetachedTask delayed(heartbeatTask(
    leases,
    "alice",
    {makeTopicDemand("/battery", 500), makeTopicDemand("/late"), makeTopicDemand("/other"), makeTopicDemand("/slow")}));
  ASSERT_TRUE(blocked.waitForEntry());

  // The first report has already seen /battery at 500 ms and failed to find /late.
  leases->advertise("/late");
  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout, heartbeatTask(leases, "alice", {makeTopicDemand("/battery", 100), makeTopicDemand("/late")})));
  const auto current = extractPublishedStatusEnvelope(leases->state, "alice").at("subscriptions");
  ASSERT_EQ(current.at(0).at("delivery").at("interval_ms"), 100);
  ASSERT_EQ(current.at(1).at("status"), "active");

  // Only Bob recovered /other. Alice's report must keep her original error.
  leases->advertise("/other");
  leases->state.published_data_calls.clear();
  ASSERT_TRUE(
    test_support::finishesWithin(kConcurrencyTimeout, heartbeatTask(leases, "bob", {makeTopicDemand("/other")})));
  ASSERT_EQ(extractPublishedStatusEntry(leases->state, "bob")["status"], "active");
  leases->state.published_data_calls.clear();

  blocked.release();
  ASSERT_TRUE(delayed.waitFor(kConcurrencyTimeout));
  delayed.get();
  const auto statuses = extractPublishedStatusEnvelope(leases->state, "alice").at("subscriptions");
  ASSERT_EQ(statuses.size(), 4U);
  EXPECT_EQ(statuses[0], current[0]);
  EXPECT_EQ(statuses[1], current[1]);
  expectStatusEntry(statuses[2], "topic", "/other", "error");
  expectStatusEntry(statuses[3], "topic", "/slow", "active");
}

TEST(SubscriptionLeaseManagerTest, PruneDestroysOutsideLockAndBlocksOnlySameKeyRecreation)
{
  // A zero-duration lease is eligible for the first explicit prune.
  auto leases = std::make_shared<ConcurrentLeases>(std::chrono::seconds(0));
  const std::string topic = "/battery/prune_destroy_order";
  const std::string other_topic = "/battery/prune_other_topic";
  auto publisher = leases->advertise(topic, rclcpp::QoS(1).transient_local());
  leases->advertise(other_topic);
  const auto status =
    sendHeartbeatAndExtractStatus(leases->manager, leases->state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  leases->state.published_data_calls.clear();
  auto entered = std::make_shared<std::promise<void>>();
  std::promise<void> release;
  auto released = release.get_future().share();
  leases->state.try_push_data_track_handler = [entered, released](
                                                const std::string &, const livekit::DataTrackFrame &) {
    entered->set_value();
    released.wait();
    return livekit::Result<void, livekit::LocalDataTrackTryPushError>::success();
  };
  ASSERT_TRUE(spinUntil(leases->executor, [&]() { return publisher->get_subscription_count() == 1U; }));
  DetachedTask spin_task(
    [leases, released]() { leases->executor.spin_until_future_complete(released, kConcurrencyTimeout); });
  ScopeExit stop_spin([&]() {
    if (released.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
      release.set_value();
      leases->executor.cancel();
      EXPECT_TRUE(spin_task.waitFor(kConcurrencyTimeout));
    }
  });
  publisher->publish(makeBatteryState());
  ASSERT_EQ(entered->get_future().wait_for(kConcurrencyTimeout), std::future_status::ready);

  // The cache becomes unavailable as soon as prune reserves this key for destruction.
  const auto echo = [leases, topic]() {
    return leases->manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "alice");
  };
  ASSERT_TRUE(test_support::finishesWithin(kConcurrencyTimeout, [echo]() { EXPECT_EQ(echo(), EchoOnceResult::Sent); }));
  DetachedTask prune_task([leases]() { leases->manager.pruneExpiredLeases(); });
  ASSERT_TRUE(test_support::finishesWithin(
    2 * kConcurrencyTimeout, [echo]() { EXPECT_TRUE(waitUntil([&]() { return echo() == EchoOnceResult::None; })); }))
    << "Reading the cache blocked during destruction";

  ASSERT_TRUE(
    test_support::finishesWithin(kConcurrencyTimeout, heartbeatTask(leases, "bob", {makeTopicDemand(other_topic, 0)})))
    << "Unrelated heartbeat blocked on destruction";
  EXPECT_EQ(extractPublishedStatusEntry(leases->state, "bob")["status"], "active");

  DetachedTask recreate_task(heartbeatTask(leases, "alice", {makeTopicDemand(topic, 0)}));
  ASSERT_TRUE(recreate_task.waitForStart(kConcurrencyTimeout));
  EXPECT_FALSE(recreate_task.waitFor(kBlockedObservationWindow));

  release.set_value();
  ASSERT_TRUE(prune_task.waitFor(kConcurrencyTimeout)) << "Prune did not return";
  ASSERT_TRUE(recreate_task.waitFor(kConcurrencyTimeout)) << "Same-key recreation did not return";
  ASSERT_TRUE(spin_task.waitFor(kConcurrencyTimeout)) << "Executor spin did not stop";
  prune_task.get();
  recreate_task.get();
  spin_task.get();

  EXPECT_EQ(leases->state.unpublished_data_track_names, std::vector<std::string>{track_name});
  std::vector<std::string> same_topic_events;
  for (const auto & event : leases->state.event_log) {
    if (event == "publish_data_track:" + track_name || event == "unpublish_data_track") {
      same_topic_events.push_back(event);
    }
  }
  EXPECT_EQ(
    same_topic_events,
    (std::vector<std::string>{
      "publish_data_track:" + track_name, "unpublish_data_track", "publish_data_track:" + track_name}));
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

TEST(SubscriptionLeaseManagerTest, FailedLookupDoesNotContributeToSharedInterval)
{
  ConcurrentLeases leases;
  const auto request = makeHeartbeat({makeTopicDemand("/late", 1)});
  auto older = leases.manager.acceptHeartbeat("alice", heartbeatPayloadBytes(request));
  ASSERT_TRUE(older);
  const auto failed = sendHeartbeatAndExtractStatus(leases.manager, leases.state, "alice", request);
  ASSERT_EQ(failed["error"]["reason"], "not_found");

  leases.advertise("/late");
  const auto active =
    sendHeartbeatAndExtractStatus(leases.manager, leases.state, "bob", makeHeartbeat({makeTopicDemand("/late", 1000)}));
  EXPECT_EQ(active["delivery"]["interval_ms"], 1000);

  // An older worker cannot report Bob's subscription as Alice's after her lease was removed.
  leases.state.published_data_calls.clear();
  leases.manager.completeHeartbeat(std::move(*older));
  expectPublishedError(
    leases.state, "alice", "topic", "/late", "not_found", "Subscription request was superseded after a failed setup.");
}

TEST(SubscriptionLeaseManagerTest, RolledBackLeaseDoesNotWaitForAnotherRequestersPublication)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  leases->advertise("/independent");
  const auto late = makeTopicDemand("/late");
  auto older = leases->manager.acceptHeartbeat(
    "alice", heartbeatPayloadBytes(makeHeartbeat({late, makeTopicDemand("/independent")})));
  ASSERT_TRUE(older);
  const auto failed = sendHeartbeatAndExtractStatus(leases->manager, leases->state, "alice", makeHeartbeat({late}));
  ASSERT_EQ(failed["error"]["reason"], "not_found");
  leases->state.published_data_calls.clear();

  leases->advertise("/late");
  BlockFirstPublication blocked(leases->session);
  DetachedTask bob(heartbeatTask(leases, "bob", {late}));
  ASSERT_TRUE(blocked.waitForEntry());

  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout,
    [leases, heartbeat = std::move(*older)]() mutable { leases->manager.completeHeartbeat(std::move(heartbeat)); }))
    << "Alice waited for Bob's publication after losing her /late lease";
  const auto statuses = extractPublishedStatusEnvelope(leases->state, "alice").at("subscriptions");
  ASSERT_EQ(statuses.size(), 2U);
  expectStatusEntry(statuses[0], "topic", "/late", "error");
  EXPECT_EQ(statuses[0]["error"]["reason"], "not_found");
  EXPECT_EQ(statuses[0]["error"]["message"], "Subscription request was superseded after a failed setup.");
  expectStatusEntry(statuses[1], "topic", "/independent", "active");

  blocked.release();
  ASSERT_TRUE(bob.waitFor(kConcurrencyTimeout));
  bob.get();
}

TEST(SubscriptionLeaseManagerTest, FailedLookupKeepsNewerLeaseForSameRequester)
{
  ConcurrentLeases leases;
  const auto admit = [&](const std::string & topic, int interval) {
    return leases.manager.acceptHeartbeat(
      "alice", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, interval)})));
  };
  auto first = admit("/late", 1);
  ASSERT_TRUE(first);
  auto second = admit("/late", 200);
  ASSERT_TRUE(second);
  leases.manager.completeHeartbeat(std::move(*first));
  expectPublishedError(leases.state, "alice", "topic", "/late", "not_found", "No ROS types found for topic '/late'.");

  leases.advertise("/late");
  const auto shared =
    sendHeartbeatAndExtractStatus(leases.manager, leases.state, "bob", makeHeartbeat({makeTopicDemand("/late", 1000)}));
  EXPECT_EQ(shared["delivery"]["interval_ms"], 200);

  // When the newer admission itself fails against an unadvertised topic, its lease is rolled back.
  auto first_unadvertised = admit("/still_late", 1);
  ASSERT_TRUE(first_unadvertised);
  auto second_unadvertised = admit("/still_late", 200);
  ASSERT_TRUE(second_unadvertised);
  leases.state.published_data_calls.clear();
  leases.manager.completeHeartbeat(std::move(*first_unadvertised));
  expectPublishedError(
    leases.state, "alice", "topic", "/still_late", "not_found", "No ROS types found for topic '/still_late'.");
  leases.state.published_data_calls.clear();
  leases.manager.completeHeartbeat(std::move(*second_unadvertised));
  expectPublishedError(
    leases.state, "alice", "topic", "/still_late", "not_found", "No ROS types found for topic '/still_late'.");

  leases.advertise("/still_late");
  const auto bob_only = sendHeartbeatAndExtractStatus(
    leases.manager, leases.state, "bob", makeHeartbeat({makeTopicDemand("/still_late", 1000)}));
  EXPECT_EQ(bob_only["delivery"]["interval_ms"], 1000);
}

TEST(SubscriptionLeaseManagerTest, ConcurrentWaiterWakesAfterFailedSetupRollback)
{
  auto leases = std::make_shared<ConcurrentLeases>(std::chrono::milliseconds(1500));
  const std::string topic = "/late_concurrent_waiter";
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(leases->executor, leases->node, topic);
  auto seed =
    leases->manager.acceptHeartbeat("seed", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 500)})));
  ASSERT_TRUE(seed);
  const auto seed_expiry = seed->expiry;
  leases->manager.completeHeartbeat(std::move(*seed));

  std::this_thread::sleep_until(seed_expiry);
  publisher.reset();
  ASSERT_TRUE(spinUntil(leases->executor, [&]() { return leases->node->count_publishers(topic) == 0U; }));

  auto blocked_once = std::make_shared<std::atomic<bool>>(false);
  auto entered = std::make_shared<std::promise<void>>();
  std::promise<void> release;
  auto released = release.get_future().share();
  leases->state.unpublish_data_track_hook = [blocked_once, entered, released](const std::string &) {
    if (!blocked_once->exchange(true)) {
      entered->set_value();
      released.wait();
    }
  };

  leases->state.published_data_calls.clear();
  auto alice_hb =
    leases->manager.acceptHeartbeat("alice", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 1)})));
  ASSERT_TRUE(alice_hb);
  DetachedTask alice(
    [leases, accepted = std::move(*alice_hb)]() mutable { leases->manager.completeHeartbeat(std::move(accepted)); });
  ASSERT_EQ(entered->get_future().wait_for(kConcurrencyTimeout), std::future_status::ready);

  // Wait until the torn-down seed subscription disappears from the ROS graph before Alice resolves the topic.
  ASSERT_TRUE(
    spinUntil(leases->executor, [&]() { return leases->node->get_topic_names_and_types().count(topic) == 0U; }));

  auto bob_hb =
    leases->manager.acceptHeartbeat("bob", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 50)})));
  ASSERT_TRUE(bob_hb);
  DetachedTask bob(
    [leases, accepted = std::move(*bob_hb)]() mutable { leases->manager.completeHeartbeat(std::move(accepted)); });
  ASSERT_TRUE(bob.waitForStart(kConcurrencyTimeout));
  EXPECT_FALSE(bob.waitFor(kBlockedObservationWindow));

  release.set_value();
  ASSERT_TRUE(alice.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(bob.waitFor(kConcurrencyTimeout));
  alice.get();
  bob.get();
  leases->state.unpublish_data_track_hook = {};

  ASSERT_EQ(leases->state.published_data_calls.size(), 2U);
  std::map<std::string, nlohmann::json> status_by_requester;
  for (const auto & packet : leases->state.published_data_calls) {
    ASSERT_EQ(packet.topic, protocol::kStatusTopic);
    ASSERT_EQ(packet.destination_identities.size(), 1U);
    const auto envelope = nlohmann::json::parse(packet.payload.begin(), packet.payload.end());
    status_by_requester.emplace(packet.destination_identities.front(), extractStatusEntry(envelope));
  }
  for (const char * requester : {"alice", "bob"}) {
    ASSERT_EQ(status_by_requester.count(requester), 1U);
    const auto & entry = status_by_requester.at(requester);
    expectStatusEntry(entry, "topic", topic.c_str(), "error");
    EXPECT_EQ(entry["error"]["reason"], "not_found");
    EXPECT_EQ(entry["error"]["message"], "No ROS types found for topic '/late_concurrent_waiter'.");
  }

  leases->advertise(topic);
  const auto carol = sendHeartbeatAndExtractStatus(
    leases->manager, leases->state, "carol", makeHeartbeat({makeTopicDemand(topic, 1000)}));
  EXPECT_EQ(carol["status"], "active");
  EXPECT_EQ(carol["delivery"]["interval_ms"], 1000);
}

TEST(SubscriptionLeaseManagerTest, FailedVideoCreationRollsBackLease)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_lease_failed_video_create_test");
  FakeRoomConnection session;
  video::StreamConfig video_config = video::makeDefaultConfig();
  video::OtherSource broken_source;
  broken_source.name = "/sources/broken_cam";
  broken_source.source_fragment = "fakesrc name=bridge_video_sink";
  video_config.other_sources.push_back(std::move(broken_source));

  // A zero-duration lease immediately marks any un-rolled-back lease as needing prune.
  auto manager =
    makeLeaseManager(*node, session, makeSubscribePolicy({"*"}), &video_config, nullptr, std::chrono::seconds(0));
  const auto status = sendHeartbeatAndExtractStatus(
    manager, *session.state, "alice", makeHeartbeat({makeOtherVideoDemand("/sources/broken_cam")}));
  expectStatusEntry(status, "other_video", "/sources/broken_cam", "error");
  EXPECT_EQ(status["error"]["reason"], "not_found");
  EXPECT_FALSE(manager.needsPrune());
}

TEST(SubscriptionLeaseManagerTest, PruneExpiredLeasesKeepsSubscriptionAndRecomputesInterval)
{
  constexpr auto lease = std::chrono::milliseconds(500);
  ConcurrentLeases leases(lease);
  const std::string topic = "/battery/prune_shared_interval";
  auto publisher = leases.advertise(topic);
  const auto payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 50)}));
  // Establish delivery before measuring the overlap so discovery cannot consume Bob's lease.
  ASSERT_TRUE(leases.publishUntilForwarded(publisher, "alice", payload));
  auto alice = leases.manager.acceptHeartbeat("alice", payload);
  ASSERT_TRUE(alice);
  const auto expiry = alice->expiry;
  leases.manager.completeHeartbeat(std::move(*alice));

  std::this_thread::sleep_until(expiry - lease / 2);
  const auto bob = makeHeartbeat({makeTopicDemand(topic, 300)});
  const auto shared = sendHeartbeatAndExtractStatus(leases.manager, leases.state, "bob", bob);
  ASSERT_EQ(shared["delivery"]["interval_ms"], 50);

  // Admit before expiry so a new heartbeat cannot recompute the interval on behalf of prune.
  auto renewal = leases.manager.acceptHeartbeat("bob", heartbeatPayloadBytes(bob));
  ASSERT_TRUE(renewal);
  ASSERT_LT(renewal->expiry - lease, expiry);
  leases.state.published_data_calls.clear();
  std::this_thread::sleep_until(expiry);
  // Bob's lease keeps the shared track forwarding past Alice's deadline, even before prune.
  const auto frame_count = leases.state.pushed_data_track_frames.size();
  ASSERT_TRUE(publishUntil(leases.executor, publisher, makeBatteryState(), [&]() {
    return leases.state.pushed_data_track_frames.size() > frame_count;
  }));
  leases.manager.pruneExpiredLeases();
  leases.manager.completeHeartbeat(std::move(*renewal));

  EXPECT_TRUE(leases.state.unpublished_data_track_names.empty());
  EXPECT_EQ(extractPublishedStatusEntry(leases.state, "bob")["delivery"]["interval_ms"], 300);
}

TEST(SubscriptionLeaseManagerTest, PruneRetiresOldPublicationBeforeNewLeaseCompletes)
{
  ConcurrentLeases leases(std::chrono::milliseconds(500));
  const std::string topic = "/battery/prune_after_gap";
  auto publisher = leases.advertise(topic, rclcpp::QoS(1).transient_local());
  const auto payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic)}));
  ASSERT_TRUE(leases.publishUntilForwarded(publisher, "alice", payload));
  auto alice = leases.manager.acceptHeartbeat("alice", payload);
  ASSERT_TRUE(alice);
  const auto expiry = alice->expiry;
  leases.manager.completeHeartbeat(std::move(*alice));

  // Cleanup may be stuck on another track. Neither expiry nor a new admission can
  // leave the old publisher forwarding fresh samples.
  const auto frame_count = leases.state.pushed_data_track_frames.size();
  std::this_thread::sleep_until(expiry);
  deliverBatteryState(leases.node, topic, makeBatteryState());
  EXPECT_EQ(leases.state.pushed_data_track_frames.size(), frame_count);
  EXPECT_EQ(leases.manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "alice"), EchoOnceResult::None);
  EXPECT_TRUE(leases.state.sent_byte_streams.empty());
  auto bob = leases.manager.acceptHeartbeat("bob", payload);
  ASSERT_TRUE(bob);
  deliverBatteryState(leases.node, topic, makeBatteryState());
  EXPECT_EQ(leases.state.pushed_data_track_frames.size(), frame_count);
  EXPECT_TRUE(leases.manager.needsPrune());
  leases.manager.pruneExpiredLeases();
  EXPECT_FALSE(leases.manager.needsPrune());
  EXPECT_EQ(leases.state.unpublished_data_track_names, std::vector<std::string>{"lkros.data.battery.prune_after_gap"});
  EXPECT_EQ(leases.manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "bob"), EchoOnceResult::None);

  // Further prunes must leave the new lease available for a delayed worker.
  leases.manager.pruneExpiredLeases();
  leases.state.published_data_calls.clear();
  leases.manager.completeHeartbeat(std::move(*bob));
  EXPECT_EQ(extractPublishedStatusEntry(leases.state, "bob")["status"], "active");
  // The executor has not yet delivered a sample to the new subscription.
  EXPECT_EQ(leases.manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "bob"), EchoOnceResult::None);
  EXPECT_TRUE(leases.state.sent_byte_streams.empty());
  EXPECT_EQ(leases.state.published_data_track_names.size(), 2U);
  EXPECT_EQ(leases.state.unpublished_data_track_names.size(), 1U);
  EXPECT_TRUE(leases.publishUntilForwarded(publisher, "bob", payload));
  EXPECT_EQ(leases.state.published_data_track_names.size(), 2U);
}

TEST(SubscriptionLeaseManagerTest, BeginShutdownStopsForwardingBeforeTeardown)
{
  ConcurrentLeases leases;
  const std::string topic = "/battery/shutdown_stops_forwarding";
  auto publisher = leases.advertise(topic);
  const auto payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic)}));
  leases.manager.handleHeartbeatPayload("alice", payload);
  ASSERT_TRUE(publishUntil(
    leases.executor, publisher, makeBatteryState(), [&]() { return !leases.state.pushed_data_track_frames.empty(); }));

  const auto frame_count = leases.state.pushed_data_track_frames.size();
  leases.manager.beginShutdown();
  EXPECT_TRUE(leases.state.unpublished_data_track_names.empty());
  deliverBatteryState(leases.node, topic, makeBatteryState());
  EXPECT_EQ(leases.state.pushed_data_track_frames.size(), frame_count);
}

TEST(SubscriptionLeaseManagerTest, NewHeartbeatReplacesExpiredPublicationInPlaceBeforePrune)
{
  ConcurrentLeases leases(std::chrono::milliseconds(500));
  const std::string topic = "/battery/replace_in_place";
  const std::string track_name = "lkros.data.battery.replace_in_place";
  auto publisher = leases.advertise(topic, rclcpp::QoS(1).transient_local());
  const auto alice_payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 50)}));
  ASSERT_TRUE(leases.publishUntilForwarded(publisher, "alice", alice_payload));
  auto alice = leases.manager.acceptHeartbeat("alice", alice_payload);
  ASSERT_TRUE(alice);
  const auto expiry = alice->expiry;
  leases.manager.completeHeartbeat(std::move(*alice));

  // Bob arrives after Alice expires while the ROS publisher is still alive and prune has not run.
  std::this_thread::sleep_until(expiry);
  auto bob = leases.manager.acceptHeartbeat("bob", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 300)})));
  ASSERT_TRUE(bob);
  EXPECT_EQ(leases.manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "bob"), EchoOnceResult::None);

  leases.state.published_data_calls.clear();
  leases.state.event_log.clear();
  test_support::ScopedLogCapture logs;
  leases.manager.completeHeartbeat(std::move(*bob));

  std::vector<std::string> track_events;
  for (const auto & event : leases.state.event_log) {
    if (event == "publish_data_track:" + track_name || event == "unpublish_data_track") {
      track_events.push_back(event);
    }
  }
  EXPECT_EQ(track_events, (std::vector<std::string>{"unpublish_data_track", "publish_data_track:" + track_name}));
  EXPECT_EQ(logs.fieldValues({"subscription_pruned"}, "resource"), std::vector<std::string>{topic});
  EXPECT_EQ(logs.fieldValues({"subscription_pruned"}, "reason"), std::vector<std::string>{"lease_expired"});
  EXPECT_EQ(logs.fieldValues({"subscription_created"}, "resource"), std::vector<std::string>{topic});

  const auto bob_status = extractPublishedStatusEntry(leases.state, "bob");
  EXPECT_EQ(bob_status["status"], "active");
  EXPECT_EQ(bob_status["delivery"]["track_name"], track_name);
  EXPECT_EQ(bob_status["delivery"]["interval_ms"], 300);
  EXPECT_EQ(leases.manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "bob"), EchoOnceResult::None);
  EXPECT_TRUE(leases.state.sent_byte_streams.empty());
  EXPECT_EQ(leases.state.published_data_track_names.size(), 2U);
  EXPECT_EQ(leases.state.unpublished_data_track_names.size(), 1U);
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

  // A zero-duration lease expires only at explicit prune, independent of discovery time.
  auto registry = makeLeaseManager(*node, session, nullptr, nullptr, std::chrono::seconds(0));
  const auto first =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = first["delivery"]["track_name"].get<std::string>();

  ASSERT_TRUE(spinUntil(executor, [&publisher]() { return publisher->get_subscription_count() == 1U; }));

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

  // Let the pipeline start before expiring the lease at explicit prune.
  auto registry = makeLeaseManager(*node, session, nullptr, nullptr, std::chrono::seconds(0));
  const auto status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  ASSERT_TRUE(publishUntil(
    executor, publisher, makeRgbImage(), [&]() { return session.state->publishedVideoTrackCount() == 1U; }));
  EXPECT_EQ(session.state->published_video_track_names, std::vector<std::string>{track_name});

  registry.pruneExpiredLeases();

  EXPECT_EQ(session.state->unpublished_video_track_names, std::vector<std::string>{track_name});
}

TEST(SubscriptionLeaseManagerTest, ShutdownWaitsForActiveSerializedMessageCallback)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_shutdown_quiesce_test");
  FakeRoomConnection session;
  const std::string topic = "/battery/shutdown_quiesce";
  auto publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, topic));

  auto push_entered = std::make_shared<std::promise<void>>();
  auto push_entered_future = push_entered->get_future();
  auto release_push = std::make_shared<std::promise<void>>();
  auto release_push_future = release_push->get_future().share();
  std::atomic<int> push_call_count{0};
  session.state->try_push_data_track_handler = [push_entered, release_push_future, &push_call_count](
                                                 const std::string &, const livekit::DataTrackFrame &) {
    const int call_number = push_call_count.fetch_add(1) + 1;
    if (call_number == 1) {
      push_entered->set_value();
      release_push_future.wait();
    }
    return livekit::Result<void, livekit::LocalDataTrackTryPushError>::success();
  };

  auto registry = makeLeaseManager(*node, session);
  const auto status =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  std::thread spin_thread([&executor]() { executor.spin(); });

  publisher->publish(makeBatteryState());
  EXPECT_EQ(push_entered_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  auto shutdown_future = std::async(std::launch::async, [&registry]() { registry.shutdown(); });
  EXPECT_EQ(shutdown_future.wait_for(std::chrono::milliseconds(50)), std::future_status::timeout);

  release_push->set_value();

  EXPECT_EQ(shutdown_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  shutdown_future.get();
  EXPECT_EQ(push_call_count.load(), 1);
  EXPECT_EQ(session.state->unpublished_data_track_names, std::vector<std::string>{track_name});

  executor.cancel();
  spin_thread.join();
}

TEST(SubscriptionLeaseManagerTest, ShutdownRefusesConcurrentCallsAndWaitsForActiveHeartbeat)
{
  auto leases = std::make_shared<ConcurrentLeases>();
  const std::string topic = "/battery/shutdown_concurrent_calls";
  const std::string cached_topic = "/battery/shutdown_cached";
  leases->advertise(topic);
  auto cached = leases->advertise(cached_topic, rclcpp::QoS(1).transient_local());
  sendHeartbeat(leases->manager, leases->state, "bob", makeHeartbeat({makeTopicDemand(cached_topic)}));
  ASSERT_TRUE(publishUntil(
    leases->executor, cached, makeBatteryState(), [&]() { return !leases->state.pushed_data_track_frames.empty(); }));
  const auto echo = [leases, cached_topic]() {
    return leases->manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, cached_topic, "bob");
  };
  ASSERT_EQ(echo(), EchoOnceResult::Sent);
  leases->state.published_data_calls.clear();

  BlockFirstPublication blocked(leases->session);
  DetachedTask creator(heartbeatTask(leases, "alice", {makeTopicDemand(topic, 0)}));
  ASSERT_TRUE(blocked.waitForEntry());

  const auto shutdown = [leases]() { leases->manager.shutdown(); };
  DetachedTask first_shutdown(shutdown);
  ASSERT_TRUE(test_support::finishesWithin(
    2 * kConcurrencyTimeout,
    [echo]() {
      EXPECT_TRUE(waitUntil([&]() { return echo() == EchoOnceResult::None; })) << "Shutdown never refused echo";
    }))
    << "Echo blocked during shutdown";
  leases->state.sent_byte_streams.clear();

  DetachedTask second_shutdown(shutdown);
  ASSERT_TRUE(second_shutdown.waitForStart(kConcurrencyTimeout));
  const auto heartbeat = heartbeatTask(leases, "bob", {makeTopicDemand(topic, 0)});
  ASSERT_TRUE(test_support::finishesWithin(
    kConcurrencyTimeout,
    [heartbeat, echo]() {
      heartbeat();
      EXPECT_EQ(echo(), EchoOnceResult::None);
    }))
    << "Calls during shutdown should return immediately";
  EXPECT_TRUE(leases->state.published_data_calls.empty());
  EXPECT_TRUE(leases->state.sent_byte_streams.empty());
  EXPECT_FALSE(second_shutdown.waitFor(kBlockedObservationWindow));
  EXPECT_FALSE(first_shutdown.ready());
  EXPECT_TRUE(waitUntil([&]() { return cached->get_subscription_count() == 0U; }))
    << "A stalled publication kept an unrelated ROS subscription alive during shutdown";

  blocked.release();
  ASSERT_TRUE(creator.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(first_shutdown.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(second_shutdown.waitFor(kConcurrencyTimeout));
  creator.get();
  first_shutdown.get();
  second_shutdown.get();

  EXPECT_TRUE(leases->state.published_data_calls.empty());
  const auto & published = leases->state.published_data_track_names;
  const auto & unpublished = leases->state.unpublished_data_track_names;
  EXPECT_EQ(published.size(), 2U);
  EXPECT_TRUE(std::is_permutation(published.begin(), published.end(), unpublished.begin(), unpublished.end()));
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

TEST(SubscriptionLeaseManagerTest, ShutdownRejectsHeartbeatsAndReleasesEachTrackOnce)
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
  const auto active =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = active["delivery"]["track_name"].get<std::string>();

  registry.shutdown();

  sendHeartbeat(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  EXPECT_TRUE(session.state->published_data_calls.empty());
  registry.pruneExpiredLeases();
  registry.shutdown();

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

TEST_F(SubscriptionLeaseManagerHeartbeatTest, AdmissionBindsSessionAndRenewsNewTargetBeforeEitherWorkerRuns)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery");
  constexpr auto lease = std::chrono::milliseconds(500);
  auto manager = makeLeaseManager(*node_, *fake_room_connection_, access_policy_, nullptr, nullptr, lease);
  auto first =
    manager.acceptHeartbeat("alice", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery", 500)}, "tab")));
  ASSERT_TRUE(first);
  const auto first_expiry = first->expiry;
  std::this_thread::sleep_until(first_expiry - lease / 2);
  const auto renewal = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery", 100)}, "tab"));
  EXPECT_FALSE(manager.acceptHeartbeat("bob", renewal));
  auto second = manager.acceptHeartbeat("", renewal);
  ASSERT_TRUE(second);
  EXPECT_TRUE(state_->published_data_calls.empty());

  // The first worker must see the renewal even if the second worker never runs.
  manager.completeHeartbeat(std::move(*first));
  EXPECT_EQ(extractPublishedStatusEntry(*state_, "alice")["delivery"]["interval_ms"], 100);
  std::this_thread::sleep_until(first_expiry);
  manager.pruneExpiredLeases();
  EXPECT_TRUE(state_->unpublished_data_track_names.empty());
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ExpiredSessionCannotAuthenticateWhileWaitingForPrune)
{
  auto manager = makeLeaseManager(*node_, *fake_room_connection_, nullptr, nullptr, std::chrono::seconds(0));
  const auto heartbeat = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery")}, "tab"));
  EXPECT_FALSE(manager.acceptHeartbeat("alice", heartbeatPayloadBytes(makeHeartbeat({}, "tab"))));
  EXPECT_FALSE(manager.acceptHeartbeat("", heartbeat));
  EXPECT_TRUE(manager.acceptHeartbeat("bob", heartbeat));
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, CompletionAfterShutdownDoesNotSendAStatus)
{
  auto manager = makeManager(access_policy_);
  auto accepted = manager.acceptHeartbeat("alice", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery")})));
  ASSERT_TRUE(accepted);
  manager.beginShutdown();
  EXPECT_FALSE(manager.acceptHeartbeat("alice", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery")}))));
  manager.shutdown();
  manager.completeHeartbeat(std::move(*accepted));
  EXPECT_TRUE(state_->published_data_calls.empty());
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

SubscriptionLeaseManager SubscriptionLeaseManagerHeartbeatTest::makeManagerWithFailingTopics()
{
  class FailingTopics final : public rclcpp::node_interfaces::NodeTopics
  {
  public:
    using NodeTopics::NodeTopics;

    std::string resolve_topic_name(const std::string & name, bool only_expand) const override
    {
      if (name == "/broken") {
        if (!std::exchange(failed_, true)) {
          throw std::runtime_error("simulated resolution failure");
        }
        return "/recovered";
      }
      return NodeTopics::resolve_topic_name(name, only_expand);
    }

  private:
    mutable bool failed_ = false;
  };

  auto topics =
    std::make_shared<FailingTopics>(node_->get_node_base_interface().get(), node_->get_node_timers_interface().get());
  return SubscriptionLeaseManager(
    node_->get_node_parameters_interface(),
    topics,
    node_->get_node_graph_interface(),
    *fake_room_connection_,
    access_policy_);
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, LateResolutionFailureReflectsOnlyTheRequestersOwnRecovery)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/recovered");
  const auto heartbeat = makeHeartbeat({makeTopicDemand("/broken")});
  const std::pair<std::string, bool> cases[] = {{"alice", false}, {"bob", false}, {"bob", true}};
  for (const auto & [requester, older_alice_lease] : cases) {
    auto manager = makeManagerWithFailingTopics();
    if (older_alice_lease) {
      const auto prior =
        sendHeartbeatAndExtractStatus(manager, *state_, "alice", makeHeartbeat({makeTopicDemand("/recovered")}));
      expectStatusEntry(prior, "topic", "/recovered", "active");
    }
    auto delayed = manager.acceptHeartbeat("alice", heartbeatPayloadBytes(heartbeat));
    ASSERT_TRUE(delayed);
    const auto active = sendHeartbeatAndExtractStatus(manager, *state_, requester, heartbeat);
    expectStatusEntry(active, "topic", "/recovered", "active");
    state_->published_data_calls.clear();
    manager.completeHeartbeat(std::move(*delayed));
    const auto latest = extractPublishedStatusEntry(*state_, "alice");
    if (requester == "alice") {
      EXPECT_EQ(latest, active);
    } else {
      EXPECT_EQ(latest.at("error").at("reason"), "not_found");
    }
  }
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, TopicResolutionFailureIsReportedAlongsideValidTargets)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery");
  auto manager = makeManagerWithFailingTopics();
  const auto envelope = sendHeartbeatAndExtractEnvelope(
    manager, *state_, "alice", makeHeartbeat({makeTopicDemand("/broken"), makeTopicDemand("/battery")}));

  const auto & entries = envelope.at("subscriptions");
  ASSERT_EQ(entries.size(), 2U);
  expectStatusEntry(entries.at(0), "topic", "/broken", "error");
  EXPECT_EQ(entries.at(0).at("error").at("reason"), "not_found");
  EXPECT_EQ(entries.at(0).at("error").at("message"), "simulated resolution failure");
  expectStatusEntry(entries.at(1), "topic", "/battery", "active");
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

TEST_F(SubscriptionLeaseManagerEchoOnceTest, TimelyRenewalKeepsSampleReceivedWhileResolvingTopic)
{
  class InterleavedTopics final : public rclcpp::node_interfaces::NodeTopics
  {
  public:
    using NodeTopics::NodeTopics;
    std::function<void()> on_resolve;

    std::string resolve_topic_name(const std::string & name, bool only_expand) const override
    {
      if (on_resolve) {
        on_resolve();
      }
      return NodeTopics::resolve_topic_name(name, only_expand);
    }
  };

  const std::string topic = "/battery/renewal";
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, rclcpp::QoS(1).transient_local());
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));
  auto topics = std::make_shared<InterleavedTopics>(
    node_->get_node_base_interface().get(), node_->get_node_timers_interface().get());
  constexpr auto lease = std::chrono::milliseconds(500);
  SubscriptionLeaseManager manager(
    node_->get_node_parameters_interface(),
    topics,
    node_->get_node_graph_interface(),
    *fake_room_connection_,
    makeSubscribePolicy({"*"}),
    nullptr,
    nullptr,
    nullptr,
    lease);
  const auto payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic)}));
  auto sample = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, publisher, sample, [&]() {
    manager.handleHeartbeatPayload("alice", payload);
    return !state_->pushed_data_track_frames.empty();
  }));

  const auto first = manager.acceptHeartbeat("alice", payload);
  ASSERT_TRUE(first);
  const auto count = state_->pushed_data_track_frames.size();
  sample.voltage += 1.0F;
  // Receipt fixes the renewal time before name resolution updates the publisher's deadline.
  topics->on_resolve = [&]() {
    std::this_thread::sleep_until(first->expiry);
    deliverBatteryState(node_, topic, sample);
    EXPECT_EQ(state_->pushed_data_track_frames.size(), count);
  };
  std::this_thread::sleep_until(first->expiry - lease / 2);
  auto renewal = manager.acceptHeartbeat("alice", payload);
  topics->on_resolve = {};
  ASSERT_TRUE(renewal);
  ASSERT_LT(renewal->expiry - lease, first->expiry);
  manager.completeHeartbeat(std::move(*renewal));

  ASSERT_EQ(manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "alice"), EchoOnceResult::Sent);
  ASSERT_EQ(state_->sent_byte_streams.size(), 1U);
  const auto echoed = deserializeMessage<sensor_msgs::msg::BatteryState>(state_->sent_byte_streams.front().payload);
  EXPECT_FLOAT_EQ(echoed.voltage, sample.voltage);
}

TEST_F(SubscriptionLeaseManagerEchoOnceTest, DispatchStopsAtLeaseExpiryEvenBeforeTeardown)
{
  const std::string topic = "/battery/echo_once_teardown_evicts";
  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));

  auto manager = makeManager(makeSubscribePolicy({"*"}), std::chrono::milliseconds(500));
  const auto heartbeat = makeHeartbeat({makeTopicDemand(topic)});
  const auto payload = heartbeatPayloadBytes(heartbeat);
  // Renew through discovery until the current lease has a cached sample.
  SubscriptionLeaseManager::Clock::time_point expiry;
  ASSERT_TRUE(publishUntil(executor_, publisher, makeBatteryState(), [&]() {
    auto renewal = manager.acceptHeartbeat("requester-1", payload);
    if (!renewal) {
      return false;
    }
    expiry = renewal->expiry;
    manager.completeHeartbeat(std::move(*renewal));
    return manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1") == EchoOnceResult::Sent;
  }));
  state_->sent_byte_streams.clear();

  // A wait set can retain the old handle and keep the topic visible with no publisher.
  auto subscription = findSubscription(node_, topic);
  ASSERT_NE(subscription, nullptr);
  auto handle = subscription->get_subscription_handle();
  subscription.reset();
  publisher.reset();
  ASSERT_TRUE(spinUntil(executor_, [&]() { return node_->count_publishers(topic) == 0U; }));

  // Direct RPCs can arrive while the executor has yet to run the prune timer.
  const auto retired = state_->unpublished_data_track_names.size();
  std::this_thread::sleep_until(expiry);
  EXPECT_EQ(state_->unpublished_data_track_names.size(), retired);
  EXPECT_EQ(manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1"), EchoOnceResult::None);
  EXPECT_TRUE(state_->sent_byte_streams.empty());

  // A new lease in the gap before prune must not revive the old publisher's cache.
  auto next = manager.acceptHeartbeat("requester-2", payload);
  ASSERT_TRUE(next);
  EXPECT_EQ(manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-2"), EchoOnceResult::None);

  state_->published_data_calls.clear();
  test_support::ScopedLogCapture logs;
  manager.completeHeartbeat(std::move(*next));
  EXPECT_EQ(state_->unpublished_data_track_names.size(), retired + 1U);
  EXPECT_EQ(logs.fieldValues({"subscription_pruned"}, "resource"), std::vector<std::string>{topic});
  EXPECT_EQ(logs.fieldValues({"subscription_pruned"}, "reason"), std::vector<std::string>{"lease_expired"});
  const auto status = extractPublishedStatusEntry(*state_, "requester-2");
  expectStatusEntry(status, "topic", topic.c_str(), "error");
  EXPECT_EQ(status.at("error").at("reason"), "not_found");
  EXPECT_EQ(manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-2"), EchoOnceResult::None);
  EXPECT_TRUE(state_->sent_byte_streams.empty());

  // A retry while another subscriber is also listening still has no publisher to infer QoS from.
  rclcpp::Node observer("battery_observer");
  const auto listener = observer.create_subscription<sensor_msgs::msg::BatteryState>(
    topic, rclcpp::QoS(1), [](const sensor_msgs::msg::BatteryState &) {});
  ASSERT_TRUE(spinUntil(executor_, [&]() { return node_->count_subscribers(topic) == 2U; }));
  const auto retry = sendHeartbeatAndExtractStatus(manager, *state_, "requester-2", heartbeat);
  EXPECT_EQ(retry.at("status"), "error");

  // The returning publisher sends only once, before the next heartbeat.
  handle.reset();
  publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(spinUntil(executor_, [&]() { return node_->count_publishers(topic) == 1U; }));
  auto fresh = makeBatteryState();
  fresh.voltage = 27.0F;
  publisher->publish(fresh);
  const auto recovered = sendHeartbeatAndExtractStatus(manager, *state_, "requester-2", heartbeat);
  EXPECT_EQ(recovered.at("qos").at("durability"), "transient_local");
  ASSERT_TRUE(spinUntil(executor_, [&]() {
    return manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-2") == EchoOnceResult::Sent;
  }));
  const auto echoed = deserializeMessage<sensor_msgs::msg::BatteryState>(state_->sent_byte_streams.back().payload);
  EXPECT_FLOAT_EQ(echoed.voltage, fresh.voltage);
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

  // Both failures are real, but only the first inside the window is logged.
  EXPECT_EQ(logs.fieldValues({"echo_once_send_failed"}, "count"), std::vector<std::string>{"1"});
}

}  // namespace
}  // namespace livekit_ros2_bridge
