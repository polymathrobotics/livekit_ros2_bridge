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
#include <optional>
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
using Clock = SubscriptionLeaseManager::Clock;
// LiveKit 1.6.0+ requires livekit::initialize() before constructing livekit::VideoSource; see ScopedLiveKitInit.
const test_support::ScopedLiveKitInit kLiveKitInit;
constexpr auto kLeaseDuration = SubscriptionLeaseManager::kHeartbeatLeaseDuration;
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

// A single ROS sample holds the callback open until release is fulfilled or destroyed.
std::future<void> blockDataPush(FakeRoomConnection & session, std::promise<void> & release)
{
  auto entered = std::make_shared<std::promise<void>>();
  session.state->try_push_data_track_handler = [entered, released = release.get_future().share()](
                                                 const std::string &, const livekit::DataTrackFrame &) {
    entered->set_value();
    released.wait();
    return livekit::Result<void, livekit::LocalDataTrackTryPushError>::success();
  };
  return entered->get_future();
}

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
  std::chrono::milliseconds timeout = std::chrono::seconds(2))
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
  SubscriptionLeaseManager::NowProvider now = Clock::now)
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
    std::move(now));
}

SubscriptionLeaseManager makeLeaseManager(
  rclcpp::Node & node,
  FakeRoomConnection & session,
  const video::StreamConfig * video_config = nullptr,
  const audio::StreamConfig * audio_config = nullptr)
{
  AccessPolicyConfig access_policy_config;
  access_policy_config.subscribe.allow = {"*"};
  return makeLeaseManager(node, session, AccessPolicy(access_policy_config), video_config, audio_config);
}

std::shared_ptr<SubscriptionLeaseManager> makeSharedLeaseManager(rclcpp::Node & node, FakeRoomConnection & session)
{
  AccessPolicyConfig access_policy_config;
  access_policy_config.subscribe.allow = {"*"};
  return std::make_shared<SubscriptionLeaseManager>(
    node.get_node_parameters_interface(),
    node.get_node_topics_interface(),
    node.get_node_graph_interface(),
    session,
    AccessPolicy(access_policy_config));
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

SubscriptionLeaseManager makeLeaseManager(rclcpp::Node & node, FakeRoomConnection & session, Clock::time_point & now)
{
  return makeLeaseManager(node, session, makeSubscribePolicy({"*"}), nullptr, nullptr, [&now]() { return now; });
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
  const SubscriptionHeartbeat & heartbeat,
  Clock::time_point received_at = Clock::now())
{
  state.published_data_calls.clear();
  manager.handleHeartbeatPayload(requester_identity, heartbeatPayloadBytes(heartbeat), received_at);
}

nlohmann::json sendHeartbeatAndExtractEnvelope(
  SubscriptionLeaseManager & manager,
  FakeRoomConnectionState & state,
  const std::string & requester_identity,
  const SubscriptionHeartbeat & heartbeat,
  Clock::time_point received_at = Clock::now())
{
  sendHeartbeat(manager, state, requester_identity, heartbeat, received_at);
  return extractPublishedStatusEnvelope(state, requester_identity);
}

nlohmann::json sendHeartbeatAndExtractStatus(
  SubscriptionLeaseManager & manager,
  FakeRoomConnectionState & state,
  const std::string & requester_identity,
  const SubscriptionHeartbeat & heartbeat,
  Clock::time_point received_at = Clock::now())
{
  return extractStatusEntry(
    sendHeartbeatAndExtractEnvelope(manager, state, requester_identity, heartbeat, received_at));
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

  void finishPublicationAt(Clock::time_point & now, Clock::time_point completion)
  {
    state_->publish_data_track_handler = [this, &now, completion](const std::string &) {
      now = completion;
      return fake_room_connection_->makeSyntheticDataTrack();
    };
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<FakeRoomConnection> fake_room_connection_;
  std::shared_ptr<FakeRoomConnectionState> state_;
  AccessPolicy access_policy_;
};

TEST_F(SubscriptionLeaseManagerHeartbeatTest, InvalidHeartbeatPayloadIsDroppedWithoutDispatch)
{
  auto manager = makeManager(access_policy_);

  EXPECT_NO_THROW(manager.handleHeartbeatPayload("requester-1", payloadBytes("{")));

  EXPECT_EQ(state_->publish_data_call_count, 0);
  EXPECT_TRUE(state_->published_data_track_names.empty());
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ExpiryDuringPublicationReleasesTheTrackAndSkipsRemainingTargets)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto slow = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/slow");
  auto next = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/next");

  const auto received = Clock::now();
  auto now = received + kLeaseDuration - std::chrono::milliseconds(100);
  auto manager = makeLeaseManager(*node_, *fake_room_connection_, now);
  finishPublicationAt(now, received + kLeaseDuration);

  const auto heartbeat = makeHeartbeat({makeTopicDemand("/slow"), makeTopicDemand("/next")});
  sendHeartbeat(manager, *state_, "alice", heartbeat, received);

  EXPECT_EQ(state_->published_data_track_names, std::vector<std::string>{"lkros.data.slow"});
  EXPECT_EQ(state_->unpublished_data_track_names, state_->published_data_track_names);
  EXPECT_TRUE(state_->published_data_calls.empty());
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, QueuedRenewalPreservesTrackAcrossSlowPublicationAndRetry)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto battery = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery");
  const auto alice = makeHeartbeat({makeTopicDemand("/battery", 10)});
  const auto bob = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery", 500)}));

  for (bool retry : {false, true}) {
    SCOPED_TRACE(retry ? "retry" : "creation");
    ASSERT_TRUE(test_support::finishesWithin(
      kConcurrencyTimeout,
      [node = node_, alice, bob, retry]() {
        FakeRoomConnection session;
        const auto received = Clock::now();
        auto now = received;
        auto manager = makeLeaseManager(*node, session, now);
        if (retry) {
          session.state->publish_data_track_handler = [](const std::string &) { return nullptr; };
          sendHeartbeat(manager, *session.state, "alice", alice, received);
        }

        std::optional<SubscriptionLeaseManager::Heartbeat> queued;
        session.state->publish_data_track_handler = [&](const std::string &) {
          now = received + std::chrono::seconds(40);
          queued = manager.admitHeartbeat("bob", bob, now);
          now = received + std::chrono::seconds(46);
          return session.makeSyntheticDataTrack();
        };
        sendHeartbeat(manager, *session.state, "alice", alice, received);
        session.state->publish_data_track_handler = nullptr;
        ASSERT_TRUE(queued);
        EXPECT_TRUE(session.state->published_data_calls.empty());
        EXPECT_TRUE(session.state->unpublished_data_track_names.empty());

        manager.pruneExpiredLeases(now);
        manager.processHeartbeat(std::move(*queued));
        const auto status = extractPublishedStatusEntry(*session.state, "bob");
        EXPECT_EQ(status.at("delivery").at("interval_ms"), 500);
        EXPECT_EQ(status.at("delivery").at("track_name"), "lkros.data.battery");
        EXPECT_EQ(session.state->published_data_track_names.size(), retry ? 2U : 1U);
        EXPECT_TRUE(session.state->unpublished_data_track_names.empty());
      }))
      << "Heartbeat admission blocked during track publication";
  }
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, PruningHonorsQueuedRenewalUntilTheSharedDeadline)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto battery = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery");
  const auto received = Clock::now();
  auto now = received;
  auto manager = makeLeaseManager(*node_, *fake_room_connection_, now);
  const auto payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery")}));
  manager.handleHeartbeatPayload("alice", payload, now);
  now += std::chrono::seconds(40);
  auto queued = manager.admitHeartbeat("alice", payload, now);
  ASSERT_TRUE(queued);
  now = received + kLeaseDuration;
  manager.pruneExpiredLeases(now);
  EXPECT_TRUE(state_->unpublished_data_track_names.empty());

  // A request at the exact deadline starts a new lease and cannot protect the old track.
  now = queued->received_at + kLeaseDuration;
  auto next = manager.admitHeartbeat("alice", payload, now);
  ASSERT_TRUE(next);
  manager.pruneExpiredLeases(now);
  EXPECT_EQ(state_->unpublished_data_track_names, std::vector<std::string>{"lkros.data.battery"});
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ForwardingUsesLiveRequesterIntervalsWhileHeartbeatsAreQueued)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto battery = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery");
  const auto fast = makeTopicDemand("/battery", 10);
  const auto slow = makeTopicDemand("/battery", 60000);
  const auto first = Clock::now();
  auto now = first;
  bool callback_ran = false;
  auto manager = makeLeaseManager(*node_, *fake_room_connection_, access_policy_, nullptr, nullptr, [&]() {
    callback_ran = true;
    return now;
  });
  sendHeartbeat(manager, *state_, "alice", makeHeartbeat({makeTopicDemand("/battery", 5)}), now);
  now = first + std::chrono::seconds(30);
  sendHeartbeat(manager, *state_, "bob", makeHeartbeat({slow}), now);
  ASSERT_TRUE(spinUntil(executor, [&]() { return battery->get_subscription_count() == 1U; }));

  // Wait for the ROS callback to check its lease even when the sample is suppressed.
  const auto publish = [&]() {
    callback_ran = false;
    battery->publish(makeBatteryState());
    return spinUntil(executor, [&]() { return callback_ran; });
  };
  const auto & frames = state_->pushed_data_track_frames;
  now = first + std::chrono::seconds(44);
  ASSERT_TRUE(publish());
  ASSERT_EQ(frames.size(), 1U);

  // Alice relaxes her interval from 5 to 10 ms. Pruning runs before the worker processes her renewal.
  auto renewal =
    manager.admitHeartbeat("alice", heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/slow"), fast})), now);
  ASSERT_TRUE(renewal);
  now = first + std::chrono::seconds(50);
  manager.pruneExpiredLeases(now);
  ASSERT_TRUE(publish());
  ASSERT_EQ(frames.size(), 2U);

  // A late, older preference must not overwrite Alice's 10 ms renewal.
  const auto older = renewal->received_at - std::chrono::seconds(1);
  ASSERT_TRUE(manager.admitHeartbeat("alice", heartbeatPayloadBytes(makeHeartbeat({slow})), older));
  auto queued = manager.admitHeartbeat("bob", heartbeatPayloadBytes(makeHeartbeat({slow})), now);
  ASSERT_TRUE(queued);
  now += std::chrono::milliseconds(9);
  ASSERT_TRUE(publish());
  EXPECT_EQ(frames.size(), 2U);
  now += std::chrono::milliseconds(1);
  ASSERT_TRUE(publish());
  ASSERT_EQ(frames.size(), 3U);

  // Only Bob remains at Alice's renewed expiry, with no further prune or processing.
  now = renewal->received_at + kLeaseDuration;
  ASSERT_TRUE(publish());
  EXPECT_EQ(frames.size(), 3U);

  // An unthrottled newcomer takes effect immediately, even for two samples at the same instant.
  const auto unthrottled = makeHeartbeat({makeTopicDemand("/battery", 0)});
  auto newcomer = manager.admitHeartbeat("carol", heartbeatPayloadBytes(unthrottled), now);
  ASSERT_TRUE(newcomer);
  ASSERT_TRUE(publish());
  ASSERT_TRUE(publish());
  EXPECT_EQ(frames.size(), 5U);
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, FailedLookupCannotSetTheIntervalOfALaterPublication)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  const std::string topic = "/later_advertised";
  auto now = Clock::now();
  auto manager = makeLeaseManager(*node_, *fake_room_connection_, now);
  const auto admit = [&](const char * requester, int interval) {
    return manager.admitHeartbeat(
      requester, heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, interval)})), now);
  };
  auto first = admit("alice", 0);
  ASSERT_TRUE(first);
  now += std::chrono::seconds(1);
  auto retry = admit("bob", 10);
  ASSERT_TRUE(retry);
  // Separate admissions can share a timestamp. Only the one that failed should be withdrawn.
  auto next = admit("bob", 1000);
  ASSERT_TRUE(next);

  for (auto * request : {&*first, &*retry}) {
    const auto requester = request->requester;
    manager.processHeartbeat(std::move(*request));
    const auto failed = extractPublishedStatusEntry(*state_, requester);
    ASSERT_EQ(failed.at("error").at("reason"), "not_found");
    state_->published_data_calls.clear();
  }

  auto battery = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, topic);
  manager.processHeartbeat(std::move(*next));
  const auto active = extractPublishedStatusEntry(*state_, "bob");
  EXPECT_EQ(active.at("delivery").at("interval_ms"), 1000);
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, SlowProcessingCannotCarryAnExpiredIntervalIntoALiveStatus)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto battery = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery");
  const auto alice = makeHeartbeat({makeTopicDemand("/battery", 10)});
  auto slow = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/slow");
  enum class Delay
  {
    Queue,
    Retry,
    LaterTarget
  };
  for (const auto delay : {Delay::Queue, Delay::Retry, Delay::LaterTarget}) {
    SCOPED_TRACE(delay == Delay::Queue ? "queue" : (delay == Delay::Retry ? "retry" : "later target"));
    state_->published_data_track_names.clear();
    const auto received = Clock::now();
    auto now = received;
    auto manager = makeLeaseManager(*node_, *fake_room_connection_, now);
    if (delay == Delay::Retry) {
      state_->publish_data_track_handler = [](const std::string &) { return nullptr; };
    }
    sendHeartbeat(manager, *state_, "alice", alice, received);
    state_->published_data_calls.clear();
    now += std::chrono::seconds(40);
    auto bob = makeHeartbeat({makeTopicDemand("/battery", 500)});
    if (delay == Delay::LaterTarget) {
      bob.demands.push_back(makeTopicDemand("/slow"));
    }
    auto queued = manager.admitHeartbeat("bob", heartbeatPayloadBytes(bob), now);
    ASSERT_TRUE(queued);

    // Alice expires before Bob's delivery is reported, without a periodic prune in between.
    const auto completion = received + std::chrono::seconds(50);
    if (delay == Delay::Queue) {
      now = completion;
    } else {
      finishPublicationAt(now, completion);
    }
    manager.processHeartbeat(std::move(*queued));
    const auto report = extractPublishedStatusEnvelope(*state_, "bob");
    ASSERT_EQ(report.at("subscriptions").size(), bob.demands.size());
    if (delay == Delay::LaterTarget) {
      EXPECT_TRUE(findStatusEntry(report, "topic", "/slow"));
    }
    const auto status = findStatusEntry(report, "topic", "/battery");
    ASSERT_TRUE(status);
    EXPECT_EQ(status->at("delivery").at("interval_ms"), 500);
    EXPECT_EQ(state_->published_data_track_names.size(), delay == Delay::Queue ? 1U : 2U);
    state_->publish_data_track_handler = nullptr;
  }
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ExpiryDuringRetryKeepsOnlyTheLiveRequestersInterval)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  auto battery = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery");
  auto now = Clock::now();
  auto manager = makeLeaseManager(*node_, *fake_room_connection_, now);
  const auto bob = makeHeartbeat({makeTopicDemand("/battery", 500)});

  state_->publish_data_track_handler = [](const std::string &) { return nullptr; };
  sendHeartbeat(manager, *state_, "bob", bob, now);

  // Alice's delayed request retries the failed publication. Only Bob's lease survives the retry.
  const auto received = now - kLeaseDuration + std::chrono::milliseconds(100);
  finishPublicationAt(now, received + kLeaseDuration);
  sendHeartbeat(manager, *state_, "alice", makeHeartbeat({makeTopicDemand("/battery", 10)}), received);
  ASSERT_EQ(state_->published_data_track_names.size(), 2U);
  EXPECT_TRUE(state_->published_data_calls.empty());

  const auto status = sendHeartbeatAndExtractStatus(manager, *state_, "bob", bob, now);
  EXPECT_EQ(status.at("delivery").at("interval_ms"), 500);
  EXPECT_EQ(status.at("delivery").at("track_name"), "lkros.data.battery");
  EXPECT_EQ(state_->published_data_track_names.size(), 2U);
  EXPECT_TRUE(state_->unpublished_data_track_names.empty());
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

TEST(SubscriptionLeaseManagerTest, ConcurrentHeartbeatsForOneNewTopicCreateOneSubscription)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_concurrent_create_test");
  auto session = std::make_shared<FakeRoomConnection>();
  const std::string topic = "/battery/concurrent_create";
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node, topic);

  BlockFirstPublication blocked(*session);
  auto registry = makeSharedLeaseManager(*node, *session);
  const auto alice_payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 100)}));
  const auto bob_payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 50)}));
  DetachedTask alice(
    [node, session, registry, alice_payload]() { registry->handleHeartbeatPayload("alice", alice_payload); });
  ASSERT_TRUE(blocked.waitForEntry());
  DetachedTask bob([node, session, registry, bob_payload]() { registry->handleHeartbeatPayload("bob", bob_payload); });
  ASSERT_TRUE(bob.waitForStart(kConcurrencyTimeout));
  EXPECT_FALSE(bob.waitFor(kBlockedObservationWindow));

  blocked.release();
  ASSERT_TRUE(alice.waitFor(kConcurrencyTimeout)) << "Alice heartbeat did not return";
  ASSERT_TRUE(bob.waitFor(kConcurrencyTimeout)) << "Bob heartbeat did not return";
  alice.get();
  bob.get();

  const auto renewed =
    sendHeartbeatAndExtractStatus(*registry, *session->state, "alice", makeHeartbeat({makeTopicDemand(topic, 100)}));
  expectStatusEntry(renewed, "topic", topic.c_str(), "active");
  EXPECT_EQ(renewed["delivery"]["interval_ms"], 50);
  EXPECT_EQ(session->state->published_data_track_names.size(), 1U);
  EXPECT_TRUE(session->state->unpublished_data_track_names.empty());
}

TEST(SubscriptionLeaseManagerTest, DelayedHeartbeatCannotOverwriteANewerLeaseForTheSameRequester)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_delayed_heartbeat_test");
  auto session = std::make_shared<FakeRoomConnection>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto slow = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node, "/slow");
  auto battery = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node, "/battery");
  auto registry = makeSharedLeaseManager(*node, *session);

  BlockFirstPublication blocked(*session);
  const auto earlier =
    heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/slow"), makeTopicDemand("/battery", 500)}));
  DetachedTask delayed([node, session, registry, earlier]() { registry->handleHeartbeatPayload("alice", earlier); });
  ASSERT_TRUE(blocked.waitForEntry());

  const auto later = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery", 100)}));
  DetachedTask renewal([node, session, registry, later]() { registry->handleHeartbeatPayload("alice", later); });
  ASSERT_TRUE(renewal.waitFor(kConcurrencyTimeout)) << "Unrelated publication prevented renewal";
  renewal.get();
  blocked.release();
  ASSERT_TRUE(delayed.waitFor(kConcurrencyTimeout));
  delayed.get();

  // A second requester sees Alice's newest interval even though the older heartbeat finished last.
  const auto status = sendHeartbeatAndExtractStatus(
    *registry, *session->state, "bob", makeHeartbeat({makeTopicDemand("/battery", 1000)}));
  EXPECT_EQ(status["delivery"]["interval_ms"], 100);
}

TEST(SubscriptionLeaseManagerTest, PruneDestroysOutsideLockAndBlocksOnlySameKeyRecreation)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_prune_destroy_order_test");
  auto session = std::make_shared<FakeRoomConnection>();
  const std::string topic = "/battery/prune_destroy_order";
  const std::string other_topic = "/battery/prune_other_topic";
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(*executor, node, topic);
  auto other_publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(*executor, node, other_topic);

  auto registry = makeSharedLeaseManager(*node, *session);
  const auto received = Clock::now();
  const auto expiry = received + kLeaseDuration;
  const auto status = sendHeartbeatAndExtractStatus(
    *registry, *session->state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}), received);
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  session->state->published_data_calls.clear();
  std::promise<void> release;
  const auto entered = blockDataPush(*session, release);
  DetachedTask spin_task([executor, node, publisher, other_publisher]() { executor->spin(); });
  ScopeExit cancel([executor]() { executor->cancel(); });
  ASSERT_TRUE(waitUntil([&publisher]() { return publisher->get_subscription_count() >= 1U; }));
  publisher->publish(makeBatteryState());
  ASSERT_EQ(entered.wait_for(kConcurrencyTimeout), std::future_status::ready);

  test_support::ScopedLogCapture logs;
  DetachedTask prune_task([node, session, registry, expiry]() { registry->pruneExpiredLeases(expiry); });
  ASSERT_TRUE(waitUntil([&]() { return logs.countLines({"event=subscription_pruned", topic.c_str()}) > 0U; }));

  const auto other_payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(other_topic, 0)}));
  DetachedTask other_task([node, session, registry, other_payload, expiry]() {
    registry->handleHeartbeatPayload("bob", other_payload, expiry);
  });
  ASSERT_TRUE(other_task.waitFor(kConcurrencyTimeout)) << "Unrelated heartbeat blocked on destruction";
  other_task.get();
  EXPECT_EQ(extractPublishedStatusEntry(*session->state, "bob")["status"], "active");

  const auto recreate_payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 0)}));
  DetachedTask recreate_task([node, session, registry, recreate_payload, expiry]() {
    registry->handleHeartbeatPayload("alice", recreate_payload, expiry);
  });
  ASSERT_TRUE(recreate_task.waitForStart(kConcurrencyTimeout));
  EXPECT_FALSE(recreate_task.waitFor(kBlockedObservationWindow));

  release.set_value();
  ASSERT_TRUE(prune_task.waitFor(kConcurrencyTimeout)) << "Prune did not return";
  ASSERT_TRUE(recreate_task.waitFor(kConcurrencyTimeout)) << "Same-key recreation did not return";
  executor->cancel();
  ASSERT_TRUE(spin_task.waitFor(kConcurrencyTimeout)) << "Executor spin did not stop";
  prune_task.get();
  recreate_task.get();
  spin_task.get();

  EXPECT_EQ(session->state->unpublished_data_track_names, std::vector<std::string>{track_name});
  std::vector<std::string> same_topic_events;
  for (const auto & event : session->state->event_log) {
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
  session.state->publish_data_track_handler = [&session, &publish_attempt_count](const std::string &) {
    if (++publish_attempt_count == 1) {
      throw std::runtime_error("simulated publish failure");
    }

    return session.makeSyntheticDataTrack();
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

  auto registry = makeLeaseManager(*node, session);
  const auto received = Clock::now();
  const auto expiry = received + kLeaseDuration;
  sendHeartbeat(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 50)}), received);
  const auto bob = makeHeartbeat({makeTopicDemand(topic, 300)});
  const auto shared =
    sendHeartbeatAndExtractStatus(registry, *session.state, "bob", bob, expiry - std::chrono::milliseconds(1));
  ASSERT_EQ(shared["delivery"]["interval_ms"], 50);

  registry.pruneExpiredLeases(expiry);

  const auto renewed = sendHeartbeatAndExtractStatus(registry, *session.state, "bob", bob, expiry);
  EXPECT_EQ(renewed["delivery"]["interval_ms"], 300);
  EXPECT_TRUE(session.state->unpublished_data_track_names.empty());
  EXPECT_EQ(session.state->published_data_track_names.size(), 1U);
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

  auto registry = makeLeaseManager(*node, session);
  const auto received = Clock::now();
  const auto expiry = received + kLeaseDuration;

  sendHeartbeat(
    registry,
    *session.state,
    "alice",
    makeHeartbeat({makeTopicDemand(topic_a, 0), makeTopicDemand(topic_b, 0)}),
    received);

  const auto renewal = makeHeartbeat({makeTopicDemand(topic_a, 0)});
  const auto envelope =
    sendHeartbeatAndExtractEnvelope(registry, *session.state, "alice", renewal, received + kLeaseDuration / 2);
  expectStatusEntry(extractStatusEntry(envelope), "topic", topic_a.c_str(), "active");

  registry.pruneExpiredLeases(expiry - std::chrono::milliseconds(1));
  EXPECT_TRUE(session.state->unpublished_data_track_names.empty());
  registry.pruneExpiredLeases(expiry);

  EXPECT_EQ(
    session.state->unpublished_data_track_names, std::vector<std::string>{"lkros.data.battery.omitted_expires"});

  const auto renewed_a = sendHeartbeatAndExtractStatus(registry, *session.state, "alice", renewal, expiry);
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

  auto registry = makeLeaseManager(*node, session);
  const auto received = Clock::now();
  const auto expiry = received + kLeaseDuration;
  const auto heartbeat = makeHeartbeat({makeTopicDemand(topic, 0)});
  const auto first = sendHeartbeatAndExtractStatus(registry, *session.state, "alice", heartbeat, received);
  const std::string track_name = first["delivery"]["track_name"].get<std::string>();

  ASSERT_TRUE(spinUntil(executor, [&publisher]() { return publisher->get_subscription_count() == 1U; }));

  registry.pruneExpiredLeases(expiry);

  EXPECT_TRUE(session.state->unpublished_video_track_names.empty());
  ASSERT_TRUE(spinUntil(executor, [&publisher]() { return publisher->get_subscription_count() == 0U; }));

  const auto recreated = sendHeartbeatAndExtractStatus(registry, *session.state, "alice", heartbeat, expiry);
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

  auto registry = makeLeaseManager(*node, session);
  const auto received = Clock::now();
  const auto status = sendHeartbeatAndExtractStatus(
    registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}), received);
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  registry.pruneExpiredLeases(received + kLeaseDuration);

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

  auto registry = makeLeaseManager(*node, session);
  const auto received = Clock::now();
  const auto status = sendHeartbeatAndExtractStatus(
    registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}), received);
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  ASSERT_TRUE(publishUntil(
    executor, publisher, makeRgbImage(), [&]() { return session.state->publishedVideoTrackCount() == 1U; }));
  EXPECT_EQ(session.state->published_video_track_names, std::vector<std::string>{track_name});

  registry.pruneExpiredLeases(received + kLeaseDuration);

  EXPECT_EQ(session.state->unpublished_video_track_names, std::vector<std::string>{track_name});
}

TEST(SubscriptionLeaseManagerTest, ShutdownWaitsForActiveSerializedMessageCallback)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_shutdown_quiesce_test");
  auto session = std::make_shared<FakeRoomConnection>();
  const std::string topic = "/battery/shutdown_quiesce";
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(*executor, node, topic);
  auto registry = makeSharedLeaseManager(*node, *session);
  const auto status =
    sendHeartbeatAndExtractStatus(*registry, *session->state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  const std::string track_name = status["delivery"]["track_name"].get<std::string>();

  std::promise<void> release;
  const auto entered = blockDataPush(*session, release);
  DetachedTask spin_task([executor, node, session, publisher]() { executor->spin(); });
  ScopeExit cancel([executor]() { executor->cancel(); });
  ASSERT_TRUE(waitUntil([&publisher]() { return publisher->get_subscription_count() >= 1U; }));
  publisher->publish(makeBatteryState());
  ASSERT_EQ(entered.wait_for(kConcurrencyTimeout), std::future_status::ready);

  test_support::ScopedLogCapture logs;
  DetachedTask shutdown_task([node, session, registry]() { registry->shutdown(); });
  ASSERT_TRUE(waitUntil([&]() { return logs.countLines({"event=subscription_registry_shutdown_begin"}) > 0U; }));
  EXPECT_FALSE(shutdown_task.waitFor(kBlockedObservationWindow));

  release.set_value();
  ASSERT_TRUE(shutdown_task.waitFor(kConcurrencyTimeout)) << "Shutdown did not return";
  executor->cancel();
  ASSERT_TRUE(spin_task.waitFor(kConcurrencyTimeout)) << "Executor spin did not stop";
  shutdown_task.get();
  spin_task.get();
  EXPECT_EQ(session->state->pushed_data_track_frames.size(), 1U);
  EXPECT_EQ(session->state->unpublished_data_track_names, std::vector<std::string>{track_name});
}

TEST(SubscriptionLeaseManagerTest, ShutdownRefusesConcurrentCallsAndWaitsForActiveHeartbeat)
{
  ScopedRclcppInit init;
  auto node = std::make_shared<rclcpp::Node>("subscription_registry_shutdown_concurrent_calls_test");
  auto session = std::make_shared<FakeRoomConnection>();
  const std::string topic = "/battery/shutdown_concurrent_calls";
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node, topic);

  auto registry = makeSharedLeaseManager(*node, *session);
  const std::string cached_topic = "/battery/shutdown_cached";
  auto cached = node->create_publisher<sensor_msgs::msg::BatteryState>(cached_topic, rclcpp::QoS(1).transient_local());
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor, node, cached_topic));
  sendHeartbeat(*registry, *session->state, "bob", makeHeartbeat({makeTopicDemand(cached_topic)}));
  ASSERT_TRUE(publishUntil(
    executor, cached, makeBatteryState(), [&]() { return !session->state->pushed_data_track_frames.empty(); }));
  const auto echo = [node, session, registry, cached_topic]() {
    return registry->dispatchEchoOnce(SubscriptionTargetKind::Topic, cached_topic, "bob");
  };
  ASSERT_EQ(echo(), EchoOnceResult::Sent);
  session->state->published_data_calls.clear();

  BlockFirstPublication blocked(*session);
  const auto creator_payload = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic, 0)}));
  DetachedTask creator(
    [node, session, registry, creator_payload]() { registry->handleHeartbeatPayload("alice", creator_payload); });
  ASSERT_TRUE(blocked.waitForEntry());

  DetachedTask first_shutdown([node, session, registry]() { registry->shutdown(); });

  ASSERT_TRUE(test_support::finishesWithin(
    2 * kConcurrencyTimeout,
    [echo]() {
      EXPECT_TRUE(waitUntil([&]() { return echo() == EchoOnceResult::None; })) << "Shutdown never refused echo";
    }))
    << "Echo blocked during shutdown";
  session->state->sent_byte_streams.clear();

  DetachedTask second_shutdown([node, session, registry]() { registry->shutdown(); });
  ASSERT_TRUE(second_shutdown.waitForStart(kConcurrencyTimeout));
  DetachedTask other_calls([node, session, registry, echo, creator_payload]() {
    registry->handleHeartbeatPayload("bob", creator_payload);
    EXPECT_EQ(echo(), EchoOnceResult::None);
  });
  ASSERT_TRUE(other_calls.waitFor(kConcurrencyTimeout)) << "Calls during shutdown should return immediately";
  other_calls.get();
  EXPECT_TRUE(session->state->published_data_calls.empty());
  EXPECT_TRUE(session->state->sent_byte_streams.empty());
  EXPECT_FALSE(second_shutdown.waitFor(kBlockedObservationWindow));
  EXPECT_FALSE(first_shutdown.ready());

  blocked.release();
  ASSERT_TRUE(creator.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(first_shutdown.waitFor(kConcurrencyTimeout));
  ASSERT_TRUE(second_shutdown.waitFor(kConcurrencyTimeout));
  creator.get();
  first_shutdown.get();
  second_shutdown.get();

  const auto & published = session->state->published_data_track_names;
  const auto & unpublished = session->state->unpublished_data_track_names;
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

TEST(SubscriptionLeaseManagerTest, ShutdownReportsNotFoundSubscriptionsAndFurtherLifecycleCallsAreNoOps)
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

  const auto unavailable =
    sendHeartbeatAndExtractStatus(registry, *session.state, "alice", makeHeartbeat({makeTopicDemand(topic, 0)}));
  expectStatusEntry(unavailable, "topic", topic.c_str(), "error");
  EXPECT_EQ(unavailable["error"]["reason"], "not_found");
  EXPECT_EQ(unavailable["error"]["message"], "Subscription registry is shut down.");

  registry.pruneExpiredLeases();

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
  ASSERT_TRUE(waitUntil([&session]() { return !session.publishedAudioTrackNames().empty(); }));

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
  ASSERT_TRUE(waitUntil([&session]() { return !session.publishedAudioTrackNames().empty(); }));

  const auto second = sendHeartbeatAndExtractStatus(
    registry, *session.state, "bob", makeHeartbeat({makeOtherAudioDemand(variant_source)}));

  EXPECT_EQ(first["name"], canonical_source);
  EXPECT_EQ(second["name"], canonical_source);
  EXPECT_EQ(first["delivery"]["kind"], "audio");
  EXPECT_EQ(second["delivery"]["track_name"], track_name);

  EXPECT_EQ(session.publishedAudioTrackNames(), (std::vector<std::string>{track_name}));
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ActiveSubscriptionPublishesSubscriptionStatusEnvelope)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);

  const auto payload = payloadBytes(
    R"({"session_id":"session-1","subscriptions":[{"kind":"topic","name":"/battery_state","delivery_preferences":{"interval_ms":125}}]})");
  manager.handleHeartbeatPayload("requester-1", payload);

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
  EXPECT_EQ(delivery["interval_ms"], 125);
  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, AnonymousHeartbeatRenewsKnownClientSession)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto publisher = advertiseTopic<sensor_msgs::msg::BatteryState>(executor, node_, "/battery_state");

  auto manager = makeManager(access_policy_);

  const auto bound = Clock::now();
  const auto heartbeat = makeHeartbeat({makeTopicDemand("/battery_state", 100)}, std::string("session-1"));
  sendHeartbeat(manager, *state_, "requester-1", heartbeat, bound);
  sendHeartbeat(manager, *state_, "", heartbeat, bound + kLeaseDuration / 2);
  // A late copy of the original heartbeat must not shorten the anonymous renewal.
  sendHeartbeat(manager, *state_, "requester-1", heartbeat, bound);
  sendHeartbeat(manager, *state_, "", heartbeat, bound + kLeaseDuration);

  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  EXPECT_EQ(envelope["session_id"], "session-1");

  const auto status = extractStatusEntry(envelope);
  expectStatusEntry(status, "topic", "/battery_state", "active");
  (void)publisher;
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ExpiredSessionRejectsAnonymousRenewalAndCanBeReboundBeforePruning)
{
  auto manager = makeManager(access_policy_);
  const auto bound = Clock::now();
  const auto expired = bound + std::chrono::seconds(45);
  const auto bind = heartbeatPayloadBytes(makeHeartbeat({}, std::string("tab")));
  const auto request = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand("/battery_state")}, std::string("tab")));

  manager.handleHeartbeatPayload("alice", bind, bound);
  manager.handleHeartbeatPayload("bob", bind, expired);
  manager.handleHeartbeatPayload("", request, expired);
  EXPECT_EQ(extractPublishedStatusEnvelope(*state_, "bob")["session_id"], "tab");

  state_->published_data_calls.clear();
  manager.handleHeartbeatPayload("", request, expired + std::chrono::seconds(45));
  EXPECT_TRUE(state_->published_data_calls.empty());
}

TEST_F(SubscriptionLeaseManagerHeartbeatTest, ExpiredQueuedHeartbeatCannotBindAnAnonymousFollowUp)
{
  auto manager = makeManager(access_policy_);
  const auto now = Clock::now();
  const auto bind = makeHeartbeat({}, std::string("tab"));
  const auto request = makeHeartbeat({makeTopicDemand("/battery_state")}, std::string("tab"));

  // Both packets were queued before the first deadline. Only the second is still timely.
  sendHeartbeat(manager, *state_, "alice", bind, now - kLeaseDuration);
  sendHeartbeat(manager, *state_, "", request, now - std::chrono::seconds(1));
  EXPECT_TRUE(state_->published_data_calls.empty());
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

  SubscriptionLeaseManager makeManager()
  {
    return makeLeaseManager(*node_, *fake_room_connection_);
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

TEST_F(SubscriptionLeaseManagerEchoOnceTest, TimelyQueuedRenewalKeepsCacheUntilReceiptBasedExpiry)
{
  const std::string topic = "/battery/echo_once_teardown_evicts";
  rclcpp::QoS transient_local_qos(1);
  transient_local_qos.transient_local();
  auto publisher = node_->create_publisher<sensor_msgs::msg::BatteryState>(topic, transient_local_qos);
  ASSERT_TRUE(waitForTopic<sensor_msgs::msg::BatteryState>(executor_, node_, topic));

  const auto first = Clock::now();
  auto now = first;
  auto manager = makeLeaseManager(*node_, *fake_room_connection_, now);
  const auto heartbeat = heartbeatPayloadBytes(makeHeartbeat({makeTopicDemand(topic)}, std::string("tab")));
  const auto renewal = first + std::chrono::seconds(44);
  manager.handleHeartbeatPayload("requester-1", heartbeat, first);
  state_->published_data_calls.clear();

  const auto message = makeBatteryState();
  ASSERT_TRUE(publishUntil(executor_, publisher, message, [&]() { return !state_->pushed_data_track_frames.empty(); }));

  // Admission protects both the session and the cache while the worker is busy.
  now = renewal;
  auto queued = manager.admitHeartbeat("", heartbeat, now);
  ASSERT_TRUE(queued);
  now = first + std::chrono::seconds(47);
  manager.pruneExpiredLeases(now);
  manager.processHeartbeat(std::move(*queued));
  const auto envelope = extractPublishedStatusEnvelope(*state_, "requester-1");
  EXPECT_EQ(envelope.at("lease_expires_in_ms"), 42000);
  const auto expiry = renewal + std::chrono::seconds(45);

  manager.pruneExpiredLeases(expiry - std::chrono::milliseconds(1));
  EXPECT_EQ(manager.dispatchEchoOnce(SubscriptionTargetKind::Topic, topic, "requester-1"), EchoOnceResult::Sent);
  state_->sent_byte_streams.clear();

  manager.pruneExpiredLeases(expiry);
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

  // Both failures are real, but only the first inside the window is logged.
  EXPECT_EQ(logs.fieldValues({"echo_once_send_failed"}, "count"), std::vector<std::string>{"1"});
}

}  // namespace
}  // namespace livekit_ros2_bridge
