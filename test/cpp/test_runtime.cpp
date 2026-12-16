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
#include <cstdlib>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "core/connection_watchdog.hpp"
#include "core/runtime.hpp"
#include "core/runtime_config.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "gtest/gtest.h"
#include "livekit/rpc_error.h"
#include "nlohmann/json.hpp"
#include "protocol/cdr.hpp"
#include "protocol/constants.hpp"
#include "rclcpp/serialization.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_srvs/srv/set_bool.hpp"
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
const test_support::ScopedLiveKitInit kLiveKitInit;

constexpr char kBatteryCommandTopic[] = "/runtime/battery/cmd";
constexpr float kWarmupVoltage = -1.0F;
constexpr auto kHealthyConnectionObservationWindow = std::chrono::milliseconds(1200);
constexpr auto kWatchdogObservationWindow = std::chrono::seconds(2);
constexpr auto kRuntimeTestPollInterval = std::chrono::milliseconds(20);
constexpr int kRuntimeScenarioCompleted = EXIT_SUCCESS;
constexpr int kRuntimeScenarioTimedOutWithoutWatchdog = 64;

std::string nextNodeName(const std::string & prefix)
{
  static std::atomic<size_t> next_suffix{0};
  return prefix + "_" + std::to_string(next_suffix.fetch_add(1));
}

const std::vector<std::string> & expectedRpcMethods()
{
  static const std::vector<std::string> methods{
    protocol::kCallServiceMethod,
    protocol::kShowInterfaceMethod,
    protocol::kListServicesMethod,
    protocol::kListTopicsMethod,
    protocol::kTopicEchoOnceMethod,
    protocol::kCapabilityMethod,
  };
  return methods;
}

std::vector<std::string> expectedShutdownEventLog()
{
  std::vector<std::string> event_log;
  event_log.reserve(expectedRpcMethods().size() + 1U);
  for (const auto & method : expectedRpcMethods()) {
    event_log.push_back("unregister:" + method);
  }
  event_log.emplace_back("stop");
  return event_log;
}

std::size_t requireEventIndex(const std::vector<std::string> & event_log, const std::string & event)
{
  const auto it = std::find(event_log.begin(), event_log.end(), event);
  EXPECT_NE(it, event_log.end());
  return it == event_log.end() ? event_log.size() : static_cast<std::size_t>(std::distance(event_log.begin(), it));
}

void expectRpcUnregistersBeforeStop(const FakeRoomConnectionState & state)
{
  const std::size_t stop_index = requireEventIndex(state.event_log, "stop");
  for (const auto & method : expectedRpcMethods()) {
    EXPECT_LT(requireEventIndex(state.event_log, "unregister:" + method), stop_index);
  }
}

rclcpp::NodeOptions makeBaseOptions()
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("livekit.url", "ws://test:7880");
  return options;
}

rclcpp::NodeOptions makeStaticTokenOptions()
{
  auto options = makeBaseOptions();
  options.append_parameter_override("livekit.token", "test_token");
  return options;
}

template <typename MessageT>
std::vector<std::uint8_t> serializeMessage(const MessageT & message)
{
  rclcpp::Serialization<MessageT> serialization;
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&message, &serialized);
  const auto & rcl_msg = serialized.get_rcl_serialized_message();
  return std::vector<std::uint8_t>(rcl_msg.buffer, rcl_msg.buffer + rcl_msg.buffer_length);
}

std::string batteryCommandPacket(float voltage, float percentage = 0.0F)
{
  sensor_msgs::msg::BatteryState message;
  message.voltage = voltage;
  message.percentage = percentage;
  return nlohmann::json{
    {"topic", kBatteryCommandTopic},
    {"interface_type", "sensor_msgs/msg/BatteryState"},
    {"message", protocol::cdr::serialize(serializeMessage(message))},
  }
    .dump();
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
    std::this_thread::sleep_for(kRuntimeTestPollInterval);
  }
  return predicate();
}

nlohmann::json extractSinglePublishedStatusEnvelope(
  const FakeRoomConnectionState & state, const std::string & requester_identity)
{
  if (state.published_data_calls.size() != 1U) {
    ADD_FAILURE() << "Expected one published status response, got " << state.published_data_calls.size();
    return nlohmann::json::object();
  }

  const auto & packet = state.published_data_calls.front();
  EXPECT_EQ(packet.topic, protocol::kStatusTopic);
  EXPECT_EQ(packet.destination_identities, (std::vector<std::string>{requester_identity}));
  return nlohmann::json::parse(packet.payload.begin(), packet.payload.end());
}

void spinExecutorFor(rclcpp::executors::SingleThreadedExecutor & executor, std::chrono::milliseconds duration)
{
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(kRuntimeTestPollInterval);
  }
}

struct RuntimeHarness
{
  std::shared_ptr<rclcpp::Node> node;
  FakeRoomConnection * fake_room_connection = nullptr;
  std::shared_ptr<FakeRoomConnectionState> state;
  std::unique_ptr<Runtime> runtime;
};

template <typename ConfigureConnectionT>
RuntimeHarness makeRuntimeHarness(
  const rclcpp::NodeOptions & options,
  ConfigureConnectionT configure_room_connection,
  std::function<std::chrono::steady_clock::time_point()> now = std::chrono::steady_clock::now)
{
  RuntimeHarness harness;
  harness.node = std::make_shared<rclcpp::Node>(nextNodeName("runtime_test_node"), options);

  auto room_connection = std::make_unique<FakeRoomConnection>();
  harness.fake_room_connection = room_connection.get();
  harness.state = room_connection->state;
  configure_room_connection(*room_connection);

  RuntimeConfig config = loadRuntimeConfig(harness.node->get_node_parameters_interface());
  harness.runtime =
    std::make_unique<Runtime>(*harness.node, std::move(room_connection), std::move(config), std::move(now));
  return harness;
}

RuntimeHarness makeRuntimeHarness(const rclcpp::NodeOptions & options)
{
  return makeRuntimeHarness(options, [](FakeRoomConnection &) {});
}

[[noreturn]] void runRuntimeScenario(
  const rclcpp::NodeOptions & options,
  const std::function<void(RuntimeHarness &)> & configure_runtime,
  std::chrono::milliseconds observation_window,
  int exit_code_after_observation)
{
  ScopedRclcppInit rclcpp_init;
  auto harness = makeRuntimeHarness(options);
  configure_runtime(harness);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  spinExecutorFor(executor, observation_window);
  std::_Exit(exit_code_after_observation);
}

}  // namespace

class RuntimeTest : public test_support::RclcppTestSuite
{};

TEST_F(RuntimeTest, RegistersRpcMethodsDuringStartup)
{
  auto harness = makeRuntimeHarness(makeStaticTokenOptions());

  EXPECT_TRUE(harness.state->started);
  EXPECT_TRUE(static_cast<bool>(harness.state->callbacks.on_user_packet_received));
  EXPECT_EQ(harness.state->registered_rpc_methods, expectedRpcMethods());
  EXPECT_EQ(harness.state->rpc_handlers.size(), expectedRpcMethods().size());
}

TEST_F(RuntimeTest, WatchdogExitsWhenInitialConnectNeverSucceeds)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.0);
      runRuntimeScenario(
        options, [](RuntimeHarness &) {}, kWatchdogObservationWindow, kRuntimeScenarioTimedOutWithoutWatchdog);
    },
    ::testing::ExitedWithCode(EXIT_FAILURE),
    ".*");
}

TEST_F(RuntimeTest, PublishesConnectionStateDiagnosticsOnStateChange)
{
  auto harness = makeRuntimeHarness(makeStaticTokenOptions());
  std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
  auto subscription = harness.node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&received](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      received.push_back(*message);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);

  harness.fake_room_connection->emitConnected();

  ASSERT_TRUE(spinUntil(executor, [&received]() {
    return !received.empty() && 1U == received.back().status.size() &&
           diagnostic_msgs::msg::DiagnosticStatus::OK == received.back().status.front().level;
  }));
  const auto & status = received.back().status.front();
  EXPECT_EQ("livekit_ros2_bridge: connection", status.name);
  EXPECT_EQ("Connected", status.message);

  harness.fake_room_connection->emitDisconnected();

  ASSERT_TRUE(spinUntil(executor, [&received]() {
    return diagnostic_msgs::msg::DiagnosticStatus::ERROR == received.back().status.front().level;
  }));
  EXPECT_EQ("Disconnected", received.back().status.front().message);
}

TEST_F(RuntimeTest, WatchdogDoesNotExitAfterInitialConnectSucceeds)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.3);
      runRuntimeScenario(
        options,
        [](RuntimeHarness & harness) { harness.fake_room_connection->emitConnected(); },
        kHealthyConnectionObservationWindow,
        kRuntimeScenarioCompleted);
    },
    ::testing::ExitedWithCode(kRuntimeScenarioCompleted),
    ".*");
}

TEST_F(RuntimeTest, WatchdogExitsWhenSdkTerminalDisconnects)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.0);
      runRuntimeScenario(
        options,
        [](RuntimeHarness & harness) {
          harness.fake_room_connection->emitConnected();
          harness.fake_room_connection->emitDisconnected();
        },
        kWatchdogObservationWindow,
        kRuntimeScenarioTimedOutWithoutWatchdog);
    },
    ::testing::ExitedWithCode(EXIT_FAILURE),
    ".*");
}

TEST_F(RuntimeTest, WatchdogExitsWhenSdkRoomEosArrives)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.0);
      runRuntimeScenario(
        options,
        [](RuntimeHarness & harness) {
          harness.fake_room_connection->emitConnected();
          harness.fake_room_connection->emitRoomEos();
        },
        kWatchdogObservationWindow,
        kRuntimeScenarioTimedOutWithoutWatchdog);
    },
    ::testing::ExitedWithCode(EXIT_FAILURE),
    ".*");
}

TEST_F(RuntimeTest, WatchdogExitsWhenSdkReconnectNeverRecovers)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.0);
      runRuntimeScenario(
        options,
        [](RuntimeHarness & harness) {
          harness.fake_room_connection->emitConnected();
          harness.fake_room_connection->emitReconnecting();
        },
        kWatchdogObservationWindow,
        kRuntimeScenarioTimedOutWithoutWatchdog);
    },
    ::testing::ExitedWithCode(EXIT_FAILURE),
    ".*");
}

TEST_F(RuntimeTest, WatchdogClearsSdkReconnectTimeoutAfterRecovery)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.3);
      runRuntimeScenario(
        options,
        [](RuntimeHarness & harness) {
          harness.fake_room_connection->emitConnected();
          harness.fake_room_connection->emitReconnecting();
          harness.fake_room_connection->emitReconnected();
        },
        kHealthyConnectionObservationWindow,
        kRuntimeScenarioCompleted);
    },
    ::testing::ExitedWithCode(kRuntimeScenarioCompleted),
    ".*");
}

TEST_F(RuntimeTest, WatchdogDisabledNeverExitsForDisconnectedConnection)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.enabled", false);
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.0);
      runRuntimeScenario(
        options, [](RuntimeHarness &) {}, kHealthyConnectionObservationWindow, kRuntimeScenarioCompleted);
    },
    ::testing::ExitedWithCode(kRuntimeScenarioCompleted),
    ".*");
}

TEST_F(RuntimeTest, ShutdownPreventsPendingWatchdogExitDuringSlowRpcUnregistration)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.3);
      auto harness = makeRuntimeHarness(options);
      bool delayed_unregister = false;
      harness.state->unregister_rpc_hook = [&](const std::string &) {
        if (!std::exchange(delayed_unregister, true)) {
          std::this_thread::sleep_for(kHealthyConnectionObservationWindow);
        }
      };
      harness.runtime.reset();
      std::_Exit(delayed_unregister ? kRuntimeScenarioCompleted : EXIT_FAILURE);
    },
    ::testing::ExitedWithCode(kRuntimeScenarioCompleted),
    ".*");
}

TEST_F(RuntimeTest, StartupFailsWhenRequiredRpcRegistrationFails)
{
  auto node = std::make_shared<rclcpp::Node>(nextNodeName("runtime_test_node"), makeStaticTokenOptions());
  RuntimeConfig config = loadRuntimeConfig(node->get_node_parameters_interface());
  auto room_connection = std::make_unique<FakeRoomConnection>();
  auto state = room_connection->state;
  state->rejected_rpc_methods = {protocol::kShowInterfaceMethod};

  try {
    Runtime runtime(*node, std::move(room_connection), std::move(config));
    FAIL() << "Expected std::runtime_error";
  } catch (const std::runtime_error & exc) {
    EXPECT_STREQ(exc.what(), "Failed to register required RPC methods");
  }

  EXPECT_FALSE(state->started);
  EXPECT_TRUE(state->stopped);
  EXPECT_EQ(state->registered_rpc_methods, expectedRpcMethods());
  EXPECT_EQ(state->unregistered_rpc_methods, expectedRpcMethods());
  EXPECT_TRUE(state->rpc_handlers.empty());
}

TEST_F(RuntimeTest, FailedRoomStartClosesCallbacksRetainedByTheSdk)
{
  RoomEventCallbacks retained;
  std::shared_ptr<FakeRoomConnectionState> state;
  auto configure = [&](FakeRoomConnection & connection) {
    state = connection.state;
    state->throw_on_start = true;
    state->stop_hook = [&](FakeRoomConnection & room) { retained = room.state->callbacks; };
  };
  EXPECT_THROW(makeRuntimeHarness(makeStaticTokenOptions(), configure), std::runtime_error);
  ASSERT_TRUE(state);
  EXPECT_EQ(state->event_log, expectedShutdownEventLog());

  test_support::ScopedLogCapture logs;
  retained.on_state_changed(livekit::ConnectionState::Connected);
  livekit::UserDataPacketEvent packet;
  packet.topic = "unsupported.topic";
  retained.on_user_packet_received(packet);
  EXPECT_EQ(logs.countLines({"event=connection_state_changed"}), 0U);
  EXPECT_EQ(logs.countLines({"event=livekit_packet_dropped"}), 0U);
}

TEST_F(RuntimeTest, RepeatedResetLeavesSingleOrderedTeardown)
{
  const auto expected_event_log = expectedShutdownEventLog();
  auto harness = makeRuntimeHarness(makeStaticTokenOptions());

  harness.runtime.reset();
  EXPECT_EQ(harness.state->event_log, expected_event_log);

  harness.runtime.reset();

  EXPECT_EQ(harness.state->event_log, expected_event_log);
}

TEST_F(RuntimeTest, DataTrackTeardownHappensBeforeRoomStop)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/battery"});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_data_shutdown_observer"));
  [[maybe_unused]] auto publisher =
    observer->create_publisher<sensor_msgs::msg::BatteryState>("/battery", rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/battery", "sensor_msgs/msg/BatteryState"));

  const std::string heartbeat =
    R"({"subscriptions":[{"kind":"topic","name":"/battery","delivery_preferences":{"interval_ms":125}}]})";
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");

  ASSERT_TRUE(harness.fake_room_connection->waitForDataCalls(1U));
  ASSERT_EQ(harness.state->published_data_track_names.size(), 1U);
  const std::string track_name = harness.state->published_data_track_names.front();

  harness.runtime.reset();

  expectRpcUnregistersBeforeStop(*harness.state);
  EXPECT_LT(
    requireEventIndex(harness.state->event_log, "unpublish_data_track"),
    requireEventIndex(harness.state->event_log, "stop"));
  EXPECT_EQ(harness.state->unpublished_data_track_names, (std::vector<std::string>{track_name}));
}

TEST_F(RuntimeTest, VideoHeartbeatReportsThePublishedTrackAndTearsItDownBeforeRoomStop)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/camera/front"});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_video_shutdown_observer"));
  auto publisher = observer->create_publisher<sensor_msgs::msg::Image>("/camera/front", rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/camera/front", "sensor_msgs/msg/Image"));

  const std::string heartbeat = R"({"subscriptions":[{"kind":"topic","name":"/camera/front"}]})";
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");

  ASSERT_TRUE(harness.fake_room_connection->waitForDataCalls(1U));
  const auto status = extractSinglePublishedStatusEnvelope(*harness.state, "participant-1");
  const auto & subscriptions = status.at("subscriptions");
  ASSERT_EQ(subscriptions.size(), 1U);
  const auto & delivery = subscriptions.at(0).at("delivery");
  EXPECT_EQ(delivery.at("kind"), "video");
  const auto reported_track = delivery.at("track_name").get<std::string>();
  EXPECT_FALSE(reported_track.empty());

  sensor_msgs::msg::Image image;
  image.header.stamp.sec = 1;
  image.width = 2;
  image.height = 2;
  image.step = 6;
  image.encoding = "rgb8";
  image.data = {
    255,
    0,
    0,
    0,
    255,
    0,
    0,
    0,
    255,
    255,
    255,
    255,
  };
  ASSERT_TRUE(
    publishUntil(executor, publisher, image, [&]() { return harness.state->publishedVideoTrackCount() == 1U; }));
  const std::string track_name = harness.state->published_video_track_names.front();
  EXPECT_EQ(reported_track, track_name);

  harness.runtime.reset();

  expectRpcUnregistersBeforeStop(*harness.state);
  EXPECT_LT(
    requireEventIndex(harness.state->event_log, "unpublish_video_track:" + track_name),
    requireEventIndex(harness.state->event_log, "stop"));
  EXPECT_EQ(harness.state->unpublished_video_track_names, (std::vector<std::string>{track_name}));
}

TEST_F(RuntimeTest, UserPacketPublishesWithoutSpinningBridgeExecutor)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.publish.allow", std::vector<std::string>{kBatteryCommandTopic});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_publish_observer"));
  std::optional<sensor_msgs::msg::BatteryState> received_message;
  const auto subscription = observer->create_subscription<sensor_msgs::msg::BatteryState>(
    kBatteryCommandTopic, rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      if (message.voltage != kWarmupVoltage) {
        received_message = message;
      }
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  // Only spin the observer so a publish queued on the bridge executor would never run.
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, kBatteryCommandTopic, "sensor_msgs/msg/BatteryState"));

  auto & room = *harness.fake_room_connection;
  room.emitUserPacket(batteryCommandPacket(kWarmupVoltage), protocol::kPublishRequestTopic, "participant-1");
  ASSERT_TRUE(waitUntil([&]() { return subscription->get_publisher_count() == 1U; }));

  room.emitUserPacket(batteryCommandPacket(48.5F, 0.75F), protocol::kPublishRequestTopic, "participant-1");
  ASSERT_TRUE(spinUntil(executor, [&received_message]() { return received_message.has_value(); }));
  EXPECT_NEAR(received_message->voltage, 48.5F, 1e-6F);
  EXPECT_NEAR(received_message->percentage, 0.75F, 1e-6F);
}

TEST_F(RuntimeTest, UserPacketDropsUnsupportedTopics)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.publish.allow", std::vector<std::string>{kBatteryCommandTopic});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_unsupported_packet_observer"));
  std::vector<float> voltages;
  const auto subscription = observer->create_subscription<sensor_msgs::msg::BatteryState>(
    kBatteryCommandTopic, rclcpp::QoS(10), [&voltages](const sensor_msgs::msg::BatteryState & message) {
      if (message.voltage != kWarmupVoltage) {
        voltages.push_back(message.voltage);
      }
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, kBatteryCommandTopic, "sensor_msgs/msg/BatteryState"));

  auto & room = *harness.fake_room_connection;
  room.emitUserPacket(batteryCommandPacket(kWarmupVoltage), protocol::kPublishRequestTopic, "participant-1");
  ASSERT_TRUE(waitUntil([&]() { return subscription->get_publisher_count() == 1U; }));

  test_support::ScopedLogCapture logs;
  room.emitUserPacket(batteryCommandPacket(10.0F), "ros.topics.publish", "participant-1");
  room.emitUserPacket(batteryCommandPacket(20.0F), "ros.topics.publish", "participant-1");
  room.emitUserPacket(batteryCommandPacket(30.0F), protocol::kPublishRequestTopic, "participant-1");
  ASSERT_TRUE(spinUntil(executor, [&]() { return !voltages.empty(); }));
  EXPECT_EQ(voltages, std::vector<float>{30.0F});
  EXPECT_EQ(
    logs.fieldValues({"livekit_packet_dropped", "reason=unsupported_topic"}, "count"), std::vector<std::string>{"1"});
}

TEST_F(RuntimeTest, ParticipantRefreshReusesDataTrackOnNextHeartbeat)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/battery"});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("participant_refresh_observer"));
  [[maybe_unused]] auto publisher =
    observer->create_publisher<sensor_msgs::msg::BatteryState>("/battery", rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/battery", "sensor_msgs/msg/BatteryState"));

  const std::string heartbeat =
    R"({"subscriptions":[{"kind":"topic","name":"/battery","delivery_preferences":{"interval_ms":1000}}]})";
  harness.fake_room_connection->emitConnected();
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");

  ASSERT_TRUE(harness.fake_room_connection->waitForDataCalls(1U));
  ASSERT_EQ(harness.state->published_data_track_names.size(), 1U);
  const auto track_name = harness.state->published_data_track_names.front();

  harness.fake_room_connection->emitParticipantDisconnected("participant-1");
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");

  ASSERT_TRUE(harness.fake_room_connection->waitForDataCalls(2U));
  EXPECT_EQ(harness.state->published_data_track_names, std::vector<std::string>{track_name});
  EXPECT_TRUE(harness.state->unpublished_data_track_names.empty());
}

TEST_F(RuntimeTest, HeartbeatRepliesPreserveRequesterAndSessionOrderWithoutSpinningRos)
{
  auto harness = makeRuntimeHarness(makeStaticTokenOptions());
  constexpr std::size_t kHeartbeatCount = 8U;
  const nlohmann::json subscriptions = {{{"kind", "other_video"}, {"name", "missing"}}};
  for (std::size_t i = 0; i < kHeartbeatCount; ++i) {
    const auto session = "tab-" + std::to_string(i);
    const auto payload = nlohmann::json{{"session_id", session}, {"subscriptions", subscriptions}}.dump();
    harness.fake_room_connection->emitUserPacket(
      payload, protocol::kHeartbeatTopic, "participant-" + std::to_string(i));
  }
  ASSERT_TRUE(harness.fake_room_connection->waitForDataCalls(kHeartbeatCount));
  harness.runtime.reset();
  const auto & calls = harness.state->published_data_calls;
  ASSERT_EQ(calls.size(), kHeartbeatCount);
  for (std::size_t i = 0; i < calls.size(); ++i) {
    EXPECT_EQ(calls[i].destination_identities, std::vector<std::string>{"participant-" + std::to_string(i)});
    const auto status = nlohmann::json::parse(calls[i].payload);
    EXPECT_EQ(status.at("session_id"), "tab-" + std::to_string(i));
  }
}

TEST_F(RuntimeTest, StopTimeCallbacksDoNotSubmitNewIngressAfterShutdownStarts)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/battery"});

  const std::string heartbeat =
    R"({"subscriptions":[{"kind":"topic","name":"/battery","delivery_preferences":{"interval_ms":125}}]})";
  auto harness =
    std::make_shared<RuntimeHarness>(makeRuntimeHarness(options, [&heartbeat](FakeRoomConnection & room_connection) {
      room_connection.state->stop_hook = [heartbeat](FakeRoomConnection & connection) {
        connection.emitParticipantDisconnected("participant-1");
        connection.emitDisconnected();
        connection.emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");
      };
    }));
  harness->fake_room_connection->emitConnected();

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("shutdown_stop_observer"));
  [[maybe_unused]] auto publisher =
    observer->create_publisher<sensor_msgs::msg::BatteryState>("/battery", rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness->node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness->node, "/battery", "sensor_msgs/msg/BatteryState"));

  test_support::ScopedLogCapture logs;
  std::thread executor_thread([&executor]() { executor.spin(); });
  EXPECT_TRUE(waitUntil([&executor]() { return executor.is_spinning(); }));
  const bool destroyed =
    test_support::finishesWithin(std::chrono::seconds(1), [harness]() { harness->runtime.reset(); });
  executor.cancel();
  executor_thread.join();

  ASSERT_TRUE(destroyed);
  EXPECT_EQ(logs.countLines({"event=connection_state_changed"}), 0U);
  EXPECT_TRUE(harness->state->published_data_calls.empty());
  EXPECT_TRUE(harness->state->published_data_track_names.empty());
}

TEST_F(RuntimeTest, LeaseExpiryAndTimelyRenewalDoNotWaitForUnrelatedPublication)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"*"});
  std::atomic<int> seconds{0};
  std::promise<void> blocked;
  std::promise<void> release;
  test_support::ScopedLogCapture logs;
  auto harness = makeRuntimeHarness(
    options,
    [&](FakeRoomConnection & room) {
      room.state->publish_data_track_handler =
        [&room, &blocked, resume = release.get_future().share()](const std::string & name) {
          if (name == "lkros.data.slow") {
            blocked.set_value();
            EXPECT_EQ(resume.wait_for(std::chrono::seconds(8)), std::future_status::ready)
              << "Renewal or echo blocked behind the unrelated track publication.";
          }
          return room.makeSyntheticDataTrack();
        };
    },
    [start = std::chrono::steady_clock::now(), &seconds]() { return start + std::chrono::seconds(seconds.load()); });
  bool released = false;
  const ScopeExit unblock([&]() {
    if (!released) {
      release.set_value();
    }
  });

  using Battery = sensor_msgs::msg::BatteryState;
  const auto qos = rclcpp::QoS(1).transient_local();
  auto expired = harness.node->create_publisher<Battery>("/expired", qos);
  auto renewed = harness.node->create_publisher<Battery>("/renewed", qos);
  [[maybe_unused]] auto slow = harness.node->create_publisher<Battery>("/slow", qos);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  for (const auto & name : {"/expired", "/renewed", "/slow"}) {
    ASSERT_TRUE(waitForTopicType(executor, harness.node, name, "sensor_msgs/msg/BatteryState"));
  }

  auto & room = *harness.fake_room_connection;
  room.emitUserPacket(
    R"({"session_id":"tab","subscriptions":[{"kind":"topic","name":"/expired"},{"kind":"topic","name":"/renewed"}]})",
    protocol::kHeartbeatTopic,
    "viewer");
  ASSERT_TRUE(room.waitForDataCalls(1));
  auto & frames = harness.state->pushed_data_track_frames;
  ASSERT_TRUE(publishUntil(executor, expired, Battery{}, [&]() { return !frames.empty(); }));
  const auto echo = [&](const std::string & name) {
    livekit::RpcInvocationData invocation;
    invocation.caller_identity = "viewer";
    invocation.payload = nlohmann::json{{"kind", "topic"}, {"name", name}}.dump();
    const auto response = harness.state->rpc_handlers.at(protocol::kTopicEchoOnceMethod)(invocation);
    return nlohmann::json::parse(response.value()).at("result").get<std::string>();
  };
  ASSERT_EQ(echo("/expired"), "sent");

  // The first renewal is behind a slow target within the same heartbeat.
  seconds = 40;
  room.emitUserPacket(
    R"({"session_id":"tab","subscriptions":[{"kind":"topic","name":"/slow"},{"kind":"topic","name":"/renewed"}]})",
    protocol::kHeartbeatTopic,
    "");
  ASSERT_EQ(blocked.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);

  seconds = 45;
  EXPECT_EQ(echo("/expired"), "none");
  frames.clear();
  ASSERT_TRUE(spinUntil(executor, [&]() {
    expired->publish(Battery{});
    renewed->publish(Battery{});
    return std::any_of(
      frames.begin(), frames.end(), [](const auto & frame) { return frame.track_name == "lkros.data.renewed"; });
  }));
  EXPECT_TRUE(std::all_of(
    frames.begin(), frames.end(), [](const auto & frame) { return frame.track_name == "lkros.data.renewed"; }));
  EXPECT_EQ(echo("/renewed"), "sent");
  EXPECT_EQ(echo("/expired"), "none");

  // Resubscribing after a gap must not expose the old cache, even before the next prune.
  room.emitUserPacket(R"({"subscriptions":[{"kind":"topic","name":"/expired"}]})", protocol::kHeartbeatTopic, "viewer");
  EXPECT_EQ(echo("/expired"), "none");

  // The first renewal expires in flight. A second one covers the same track through t=125.
  seconds = 80;
  room.emitUserPacket(
    R"({"session_id":"tab","subscriptions":[{"kind":"topic","name":"/renewed"}]})", protocol::kHeartbeatTopic, "");
  seconds = 86;
  EXPECT_EQ(echo("/renewed"), "sent");
  release.set_value();
  released = true;
  ASSERT_TRUE(room.waitForDataCalls(3));
  EXPECT_EQ(logs.countLines({"event=subscription_pruned", "resource=/expired"}), 1U);
  EXPECT_EQ(echo("/expired"), "none");
  EXPECT_EQ(echo("/renewed"), "sent");

  harness.runtime.reset();
  EXPECT_EQ(harness.state->published_data_calls.size(), 3U);
  const auto & tracks = harness.state->published_data_track_names;
  EXPECT_EQ(std::count(tracks.begin(), tracks.end(), "lkros.data.renewed"), 1);
}

TEST_F(RuntimeTest, HeartbeatReturnsBeforeTrackPublicationButShutdownWaitsForIt)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/battery"});

  auto publish_started_promise = std::make_shared<std::promise<void>>();
  auto publish_started = publish_started_promise->get_future();
  auto release_publish_promise = std::make_shared<std::promise<void>>();
  auto release_publish = release_publish_promise->get_future().share();
  auto publish_started_once = std::make_shared<std::atomic<bool>>(false);
  auto harness = std::make_shared<RuntimeHarness>(makeRuntimeHarness(
    options, [publish_started_promise, release_publish, publish_started_once](FakeRoomConnection & room_connection) {
      room_connection.state->publish_data_track_handler =
        [publish_started_promise, release_publish, publish_started_once, &room_connection](const std::string &) {
          if (!publish_started_once->exchange(true)) {
            publish_started_promise->set_value();
          }
          release_publish.wait();
          return room_connection.makeSyntheticDataTrack();
        };
    }));

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("shutdown_publish_track_observer"));
  auto publisher = observer->create_publisher<sensor_msgs::msg::BatteryState>("/battery", rclcpp::QoS(10));
  (void)publisher;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness->node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness->node, "/battery", "sensor_msgs/msg/BatteryState"));

  test_support::ScopedLogCapture logs;
  const std::string heartbeat =
    R"({"subscriptions":[{"kind":"topic","name":"/battery","delivery_preferences":{"interval_ms":125}}]})";
  DetachedTask heartbeat_task([harness, heartbeat]() {
    // Keep the worker blocked while the SDK fills the backlog and overflows it.
    for (int i = 0; i < 128; ++i) {
      harness->fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");
    }
  });

  bool publish_released = false;
  auto release_publish_callback = [&]() {
    if (publish_released) {
      return;
    }
    publish_released = true;
    release_publish_promise->set_value();
  };
  const ScopeExit release_on_exit([&]() {
    release_publish_callback();
    heartbeat_task.waitFor(std::chrono::seconds(2));
  });

  ASSERT_TRUE(publish_started.wait_for(std::chrono::seconds(1)) == std::future_status::ready)
    << "Publish track callback did not start.";
  ASSERT_TRUE(heartbeat_task.waitFor(std::chrono::seconds(1)))
    << "Heartbeat blocked the SDK callback while publishing a track.";
  heartbeat_task.get();
  EXPECT_EQ(
    logs.fieldValues({"livekit_packet_dropped", "reason=heartbeat_queue_full"}, "count"),
    std::vector<std::string>{"1"});

  DetachedTask destroy_task([harness]() { harness->runtime.reset(); });
  ASSERT_TRUE(waitUntil([&logs]() { return logs.countLines({"event=node_shutdown_start"}) == 1U; }));
  EXPECT_FALSE(destroy_task.ready()) << "Runtime destruction returned while publish track was still running.";

  release_publish_callback();

  ASSERT_TRUE(destroy_task.waitFor(std::chrono::seconds(1)))
    << "Runtime destruction did not finish after releasing publish track.";
  destroy_task.get();
  EXPECT_EQ(harness->state->published_data_track_names.size(), 1U);
  EXPECT_EQ(harness->state->published_data_calls.size(), 1U) << "Queued heartbeats ran during shutdown.";
}

TEST_F(RuntimeTest, DestructionUnblocksInflightRpcServiceCall)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.service.allow", std::vector<std::string>{"*"});
  auto harness = std::make_shared<RuntimeHarness>(makeRuntimeHarness(options));
  const auto call_service_entry = harness->state->rpc_handlers.find(protocol::kCallServiceMethod);
  ASSERT_NE(call_service_entry, harness->state->rpc_handlers.end());
  const livekit::LocalParticipant::RpcHandler call_service = call_service_entry->second;

  const std::string service_name = "/runtime_shutdown_blocked_service";
  auto request_received_promise = std::make_shared<std::promise<void>>();
  auto request_received = request_received_promise->get_future();
  auto request_received_once = std::make_shared<std::atomic<bool>>(false);
  auto release_server_promise = std::make_shared<std::promise<void>>();
  auto release_server = release_server_promise->get_future().share();

  auto server_node = std::make_shared<rclcpp::Node>(nextNodeName("runtime_shutdown_service_server"));
  auto service = server_node->create_service<std_srvs::srv::SetBool>(
    service_name,
    [request_received_promise, request_received_once, release_server](
      const std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr response) {
      if (!request_received_once->exchange(true)) {
        request_received_promise->set_value();
      }
      release_server.wait();
      response->success = true;
    });
  (void)service;

  std_srvs::srv::SetBool::Request service_request;
  service_request.data = true;
  const std::string payload =
    nlohmann::json{
      {"service", service_name},
      {"interface_type", "std_srvs/srv/SetBool"},
      {"request", protocol::cdr::serialize(serializeMessage(service_request))},
      {"timeout_ms", 10000},
    }
      .dump();
  livekit::RpcInvocationData invocation;
  invocation.caller_identity = "participant-1";
  invocation.payload = payload;
  invocation.request_id = "shutdown-blocked-call";
  invocation.response_timeout_sec = 0.0;

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(harness->node);
  executor->add_node(server_node);
  ASSERT_TRUE(
    spinUntil(*executor, [&]() { return harness->node->get_service_names_and_types().count(service_name) > 0U; }));

  DetachedTask executor_task([executor, harness, server_node]() {
    (void)harness;
    (void)server_node;
    executor->spin();
  });
  DetachedTask handler_task([harness, call_service, invocation]() {
    (void)harness;
    (void)call_service(invocation);
  });

  bool server_released = false;
  auto release_server_callback = [&]() {
    if (server_released) {
      return;
    }
    server_released = true;
    release_server_promise->set_value();
  };
  bool destroy_started = false;
  const ScopeExit release_on_exit([&]() {
    release_server_callback();
    const bool handler_finished = handler_task.waitFor(std::chrono::seconds(2));
    if (!destroy_started && handler_finished) {
      harness->runtime.reset();
    }
    executor->cancel();
    executor_task.waitFor(std::chrono::seconds(2));
  });

  ASSERT_EQ(request_received.wait_for(std::chrono::seconds(2)), std::future_status::ready)
    << "ROS service request was not received.";
  EXPECT_FALSE(handler_task.ready()) << "RPC handler returned before runtime destruction.";

  destroy_started = true;
  const bool destroy_finished =
    test_support::finishesWithin(std::chrono::seconds(1), [harness]() { harness->runtime.reset(); });
  ASSERT_TRUE(destroy_finished) << "Runtime destruction did not finish within timeout.";

  ASSERT_TRUE(handler_task.waitFor(std::chrono::seconds(1))) << "RPC handler did not return after runtime destruction.";

  try {
    handler_task.get();
    ADD_FAILURE() << "Expected livekit::RpcError";
  } catch (const livekit::RpcError & exc) {
    EXPECT_EQ(exc.code(), protocol::kInternalRpcCode);
    EXPECT_EQ(exc.message(), "Service caller shut down.");
  } catch (const std::exception & exc) {
    ADD_FAILURE() << "Unexpected exception: " << exc.what();
  }

  release_server_callback();
  executor->cancel();
  ASSERT_TRUE(executor_task.waitFor(std::chrono::seconds(2))) << "Executor task did not finish within timeout.";
  executor_task.get();
}

TEST_F(RuntimeTest, CapabilityAdvertisesAudioOutputOnlyWithSinkConfigured)
{
  auto configured_options = makeStaticTokenOptions();
  configured_options.append_parameter_override("audio.out.sink", "fakesink sync=false");
  auto configured_harness = makeRuntimeHarness(configured_options);

  const auto capability_entry = configured_harness.state->rpc_handlers.find(protocol::kCapabilityMethod);
  ASSERT_TRUE(capability_entry != configured_harness.state->rpc_handlers.end());
  livekit::RpcInvocationData invocation;
  invocation.caller_identity = "";
  invocation.payload = "{}";
  invocation.request_id = "capability-request";
  invocation.response_timeout_sec = 0.0;
  const auto response = capability_entry->second(invocation);
  ASSERT_TRUE(response.has_value());
  EXPECT_EQ(
    nlohmann::json::parse(*response),
    nlohmann::json::parse(R"({"v":2,"features":{"audio":{"out":{"track_name":"lkros.audio.out"}}}})"));

  configured_harness.runtime.reset();

  // Without `audio.out.sink`, the feature must be absent entirely.
  auto default_harness = makeRuntimeHarness(makeStaticTokenOptions());
  const auto default_capability_entry = default_harness.state->rpc_handlers.find(protocol::kCapabilityMethod);
  ASSERT_TRUE(default_capability_entry != default_harness.state->rpc_handlers.end());
  const auto default_response = default_capability_entry->second(invocation);
  ASSERT_TRUE(default_response.has_value());
  EXPECT_EQ(nlohmann::json::parse(*default_response), nlohmann::json::parse(R"({"v":2,"features":{}})"));
}

TEST_F(RuntimeTest, CapabilityAdvertisesConfiguredOtherSourceIds)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("audio.out.sink", "fakesink sync=false");
  options.append_parameter_override("audio_other_ids", std::vector<std::string>{"cab_mic", "ambient"});
  options.append_parameter_override("audio.other.cab_mic.source", "audiotestsrc is-live=true wave=sine");
  options.append_parameter_override("audio.other.ambient.source", "audiotestsrc is-live=true wave=silence");
  options.append_parameter_override("video_other_ids", std::vector<std::string>{"front_rtsp"});
  options.append_parameter_override("video.other.front_rtsp.source", "videotestsrc is-live=true pattern=ball");
  auto harness = makeRuntimeHarness(options);

  const auto capability_entry = harness.state->rpc_handlers.find(protocol::kCapabilityMethod);
  ASSERT_TRUE(capability_entry != harness.state->rpc_handlers.end());
  livekit::RpcInvocationData invocation;
  invocation.caller_identity = "";
  invocation.payload = "{}";
  invocation.request_id = "capability-request";
  invocation.response_timeout_sec = 0.0;
  const auto response = capability_entry->second(invocation);
  ASSERT_TRUE(response.has_value());
  EXPECT_EQ(
    nlohmann::json::parse(*response),
    nlohmann::json::parse(
      R"({"v":2,"features":{"audio":{"out":{"track_name":"lkros.audio.out"},"other":{"ids":["cab_mic","ambient"]}},)"
      R"("video":{"other":{"ids":["front_rtsp"]}}}})"));
}

TEST_F(RuntimeTest, AudioOutputSubscribesOnlyTheOutputTrack)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("audio.out.sink", "fakesink sync=false");
  auto harness = makeRuntimeHarness(options);
  harness.fake_room_connection->emitConnected();

  // The audio output track publish triggers exactly one subscribe call.
  harness.fake_room_connection->emitRemoteTrackPublished("publisher-1", "PA_out", protocol::kAudioOutTrackName);
  ASSERT_EQ(harness.state->subscribe_remote_track_calls.size(), 1U);
  EXPECT_EQ(
    harness.state->subscribe_remote_track_calls.front(),
    (std::pair<std::string, std::string>{"publisher-1", "PA_out"}));

  // A second, unrelated publication is never subscribed.
  harness.fake_room_connection->emitRemoteTrackPublished("spectator-1", "PA_other", "unrelated_feed");
  EXPECT_EQ(harness.state->subscribe_remote_track_calls.size(), 1U);
}

TEST_F(RuntimeTest, AudioOutputResumeKeepsTheExistingSubscription)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("audio.out.sink", "fakesink sync=false");
  auto harness = makeRuntimeHarness(options);

  // A published-but-unsubscribed output track exists before the first connect.
  harness.fake_room_connection->setRemoteTrackSnapshot({RoomConnection::RemoteTrackSnapshotEntry{
    "publisher-1", "PA_out", protocol::kAudioOutTrackName, livekit::TrackKind::KIND_AUDIO, false}});

  harness.fake_room_connection->emitConnected();
  EXPECT_EQ(harness.state->subscribe_remote_track_calls.size(), 1U);

  // A resume sends no track events; the track stays subscribed, so neither
  // Reconnecting nor Reconnected issues another subscription.
  harness.fake_room_connection->emitReconnecting();
  harness.fake_room_connection->emitReconnected();
  EXPECT_EQ(harness.state->subscribe_remote_track_calls.size(), 1U);
}

TEST_F(RuntimeTest, AudioOutputCatchUpRunsOnRemoteTracksReadyNotOnStateChange)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("audio.out.sink", "fakesink sync=false");
  auto harness = makeRuntimeHarness(options);
  harness.fake_room_connection->setRemoteTrackSnapshot({RoomConnection::RemoteTrackSnapshotEntry{
    "publisher-1", "PA_out", protocol::kAudioOutTrackName, livekit::TrackKind::KIND_AUDIO, false}});

  // The bridge state only feeds the watchdog; the snapshot is read only where it is safe.
  harness.state->callbacks.on_state_changed(livekit::ConnectionState::Connected);
  EXPECT_TRUE(harness.state->subscribe_remote_track_calls.empty());

  harness.state->callbacks.on_remote_tracks_ready();
  ASSERT_EQ(harness.state->subscribe_remote_track_calls.size(), 1U);
  EXPECT_EQ(
    harness.state->subscribe_remote_track_calls.front(),
    (std::pair<std::string, std::string>{"publisher-1", "PA_out"}));
}

TEST_F(RuntimeTest, AudioOutputFullRestartResubscribesOnlyOnConnected)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("audio.out.sink", "fakesink sync=false");
  auto harness = makeRuntimeHarness(options);
  harness.fake_room_connection->emitConnected();
  harness.fake_room_connection->emitRemoteTrackPublished("publisher-1", "PA_out", protocol::kAudioOutTrackName);
  ASSERT_EQ(harness.state->subscribe_remote_track_calls.size(), 1U);

  // A full restart unpublishes the track and disconnects its participant while
  // still Connected, then re-announces it while Reconnecting.
  auto track = harness.fake_room_connection->makeSyntheticRemoteTrack(livekit::TrackKind::KIND_AUDIO, "PA_out");
  harness.fake_room_connection->emitRemoteTrackUnsubscribed("publisher-1", track, protocol::kAudioOutTrackName);
  harness.fake_room_connection->emitRemoteTrackUnpublished("publisher-1", "PA_out", protocol::kAudioOutTrackName);
  harness.fake_room_connection->emitParticipantDisconnected("publisher-1");
  harness.fake_room_connection->emitReconnecting();
  harness.fake_room_connection->emitRemoteTrackPublished("publisher-1", "PA_out", protocol::kAudioOutTrackName);
  EXPECT_EQ(harness.state->subscribe_remote_track_calls.size(), 1U);

  // Reconnected subscribes the re-announced track from the snapshot.
  harness.fake_room_connection->emitReconnected();
  ASSERT_EQ(harness.state->subscribe_remote_track_calls.size(), 2U);
  EXPECT_EQ(
    harness.state->subscribe_remote_track_calls.back(), (std::pair<std::string, std::string>{"publisher-1", "PA_out"}));
}

TEST_F(RuntimeTest, AudioOutputWiresSubscriptionFailuresOnlyWhenConfigured)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("audio.out.sink", "fakesink sync=false");
  auto audio_output_harness = makeRuntimeHarness(options);
  EXPECT_TRUE(static_cast<bool>(audio_output_harness.state->callbacks.on_remote_track_subscription_failed));

  auto plain_harness = makeRuntimeHarness(makeStaticTokenOptions());
  EXPECT_FALSE(static_cast<bool>(plain_harness.state->callbacks.on_remote_track_subscription_failed));
}

TEST_F(RuntimeTest, AudioOutputEnabledShutdownUnregistersRpcsBeforeRoomStop)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("audio.out.sink", "fakesink sync=false");
  auto harness = makeRuntimeHarness(options);

  harness.runtime.reset();

  expectRpcUnregistersBeforeStop(*harness.state);
}

}  // namespace livekit_ros2_bridge
