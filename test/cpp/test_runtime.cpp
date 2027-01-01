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
#include <mutex>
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

livekit::RpcInvocationData makeServiceInvocation(const std::string & service_name)
{
  std_srvs::srv::SetBool::Request service_request;
  service_request.data = true;
  livekit::RpcInvocationData invocation;
  invocation.caller_identity = "participant-1";
  invocation.payload =
    nlohmann::json{
      {"service", service_name},
      {"interface_type", "std_srvs/srv/SetBool"},
      {"request", protocol::cdr::serialize(serializeMessage(service_request))},
      {"timeout_ms", 10000},
    }
      .dump();
  invocation.request_id = service_name;
  invocation.response_timeout_sec = 0.0;
  return invocation;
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
  SubscriptionLeaseManager::Clock::duration heartbeat_lease_duration = SubscriptionLeaseManager::kDefaultLeaseDuration,
  const std::function<void(RuntimeConfig &)> & configure_config = {})
{
  RuntimeHarness harness;
  harness.node = std::make_shared<rclcpp::Node>(nextNodeName("runtime_test_node"), options);

  auto room_connection = std::make_unique<FakeRoomConnection>();
  harness.fake_room_connection = room_connection.get();
  harness.state = room_connection->state;
  configure_room_connection(*room_connection);

  RuntimeConfig config = loadRuntimeConfig(harness.node->get_node_parameters_interface());
  if (configure_config) {
    configure_config(config);
  }
  harness.runtime =
    std::make_unique<Runtime>(*harness.node, std::move(room_connection), std::move(config), heartbeat_lease_duration);
  return harness;
}

std::optional<std::string> diagnosticValue(
  const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key)
{
  for (const auto & pair : status.values) {
    if (pair.key == key) {
      return pair.value;
    }
  }
  return std::nullopt;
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
  EXPECT_EQ(diagnosticValue(status, "connection_state"), "Connected");
  EXPECT_EQ(diagnosticValue(status, "health_state"), "healthy");
  EXPECT_EQ(diagnosticValue(status, "publisher_transport_state"), "ok");
  EXPECT_EQ(diagnosticValue(status, "max_worker_age_seconds"), "0.00");

  harness.fake_room_connection->emitDisconnected();

  ASSERT_TRUE(spinUntil(executor, [&received]() {
    return diagnostic_msgs::msg::DiagnosticStatus::ERROR == received.back().status.front().level;
  }));
  const auto & disconnected_status = received.back().status.front();
  EXPECT_EQ("Disconnected", disconnected_status.message);
  EXPECT_EQ(diagnosticValue(disconnected_status, "connection_state"), "Disconnected");
  EXPECT_EQ(diagnosticValue(disconnected_status, "health_state"), "healthy");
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

  ASSERT_TRUE(waitUntil([&]() { return harness.fake_room_connection->publishedStatusCount() == 1U; }));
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

  ASSERT_TRUE(waitUntil([&]() { return harness.fake_room_connection->publishedStatusCount() == 1U; }));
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

TEST_F(RuntimeTest, ServiceReplyCompletesWhileExpiredCameraIsBeingUnpublished)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/camera"});
  options.append_parameter_override("access.rules.service.allow", std::vector<std::string>{"/ping"});
  auto harness =
    std::make_shared<RuntimeHarness>(makeRuntimeHarness(options, [](FakeRoomConnection &) {}, std::chrono::seconds(1)));
  auto unpublishing = std::make_shared<std::promise<void>>();
  std::promise<void> release;
  const auto resume = release.get_future().share();
  harness->state->unpublish_video_track_hook = [unpublishing, resume](const std::string &) {
    unpublishing->set_value();
    EXPECT_EQ(resume.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  };
  auto server = std::make_shared<rclcpp::Node>(nextNodeName("camera_service_server"));
  auto publisher = server->create_publisher<sensor_msgs::msg::Image>("/camera", 1);
  bool replied = false;
  auto service = server->create_service<std_srvs::srv::SetBool>(
    "/ping", [&](std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr response) {
      response->success = true;
      replied = true;
    });
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(harness->node);
  ASSERT_TRUE(waitForTopicType(*executor, harness->node, "/camera", "sensor_msgs/msg/Image"));
  harness->fake_room_connection->emitUserPacket(
    R"({"subscriptions":[{"kind":"topic","name":"/camera"}]})", protocol::kHeartbeatTopic, "participant-1");
  sensor_msgs::msg::Image image;
  image.width = image.height = 2;
  image.encoding = "rgb8";
  image.step = 6;
  image.data.resize(12);
  ASSERT_TRUE(
    publishUntil(*executor, publisher, image, [&]() { return harness->state->publishedVideoTrackCount() == 1U; }));

  // Keep the server independent so it can send its reply even if the bridge executor stalls.
  rclcpp::executors::SingleThreadedExecutor server_executor;
  server_executor.add_node(server);
  DetachedTask spin([executor, harness, resume]() { executor->spin_until_future_complete(resume); });
  const ScopeExit stop([&]() {
    release.set_value();
    EXPECT_NO_THROW(executor->cancel());
    ASSERT_TRUE(spin.waitFor(std::chrono::seconds(2))) << "Bridge executor did not stop";
    EXPECT_NO_THROW(spin.get());
  });
  ASSERT_EQ(unpublishing->get_future().wait_for(std::chrono::seconds(4)), std::future_status::ready);
  const auto call_service = harness->state->rpc_handlers.at(protocol::kCallServiceMethod);
  DetachedTask call([harness, call_service]() { EXPECT_TRUE(call_service(makeServiceInvocation("/ping"))); });
  ASSERT_TRUE(spinUntil(server_executor, [&]() { return replied; }));
  ASSERT_TRUE(call.waitFor(std::chrono::seconds(2)));
  call.get();
}

TEST_F(RuntimeTest, UserPacketPublishesOnlySupportedTopicsWithoutSpinningBridgeExecutor)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.publish.allow", std::vector<std::string>{kBatteryCommandTopic});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_publish_observer"));
  std::vector<sensor_msgs::msg::BatteryState> received;
  bool warmed_up = false;
  const auto subscription = observer->create_subscription<sensor_msgs::msg::BatteryState>(
    kBatteryCommandTopic, rclcpp::QoS(10), [&warmed_up, &received](const sensor_msgs::msg::BatteryState & message) {
      if (message.voltage == kWarmupVoltage) {
        warmed_up = true;
      } else {
        received.push_back(message);
      }
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  // Only spin the observer so a publish queued on the bridge executor would never run.
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, kBatteryCommandTopic, "sensor_msgs/msg/BatteryState"));

  auto & room = *harness.fake_room_connection;
  ASSERT_TRUE(spinUntil(executor, [&]() {
    if (!warmed_up) {
      room.emitUserPacket(batteryCommandPacket(kWarmupVoltage), protocol::kPublishRequestTopic, "participant-1");
    }
    return warmed_up;
  }));

  test_support::ScopedLogCapture logs;
  room.emitUserPacket(batteryCommandPacket(10.0F), "ros.topics.publish", "participant-1");
  room.emitUserPacket(batteryCommandPacket(20.0F), "ros.topics.publish", "participant-1");
  room.emitUserPacket(batteryCommandPacket(48.5F, 0.75F), protocol::kPublishRequestTopic, "participant-1");
  ASSERT_TRUE(spinUntil(executor, [&]() { return !received.empty(); }));
  ASSERT_EQ(received.size(), 1U);
  EXPECT_NEAR(received.front().voltage, 48.5F, 1e-6F);
  EXPECT_NEAR(received.front().percentage, 0.75F, 1e-6F);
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

  ASSERT_TRUE(waitUntil([&]() { return harness.fake_room_connection->publishedStatusCount() == 1U; }));
  ASSERT_EQ(harness.state->published_data_track_names.size(), 1U);
  const auto track_name = harness.state->published_data_track_names.front();

  harness.fake_room_connection->emitParticipantDisconnected("participant-1");
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");

  ASSERT_TRUE(waitUntil([&]() { return harness.fake_room_connection->publishedStatusCount() == 2U; }));
  EXPECT_EQ(harness.state->published_data_track_names, std::vector<std::string>{track_name});
  EXPECT_TRUE(harness.state->unpublished_data_track_names.empty());
}

TEST_F(RuntimeTest, SessionRenewalTakesEffectWhileExecutorIsPaused)
{
  constexpr auto kLeaseDuration = std::chrono::milliseconds(1600);
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/renewed", "/expired"});
  auto harness = makeRuntimeHarness(options, [](FakeRoomConnection &) {}, kLeaseDuration);
  auto & room = *harness.fake_room_connection;
  auto & state = *harness.state;
  auto renewed =
    harness.node->create_publisher<sensor_msgs::msg::BatteryState>("/renewed", rclcpp::QoS(1).transient_local());
  [[maybe_unused]] auto expired =
    harness.node->create_publisher<sensor_msgs::msg::BatteryState>("/expired", rclcpp::QoS(1));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/renewed", "sensor_msgs/msg/BatteryState"));
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/expired", "sensor_msgs/msg/BatteryState"));

  const auto start = std::chrono::steady_clock::now();
  room.emitUserPacket(
    R"({"session_id":"tab","subscriptions":[{"kind":"topic","name":"/renewed"},{"kind":"topic","name":"/expired"}]})",
    protocol::kHeartbeatTopic,
    "participant-1");
  ASSERT_TRUE(waitUntil([&]() { return room.publishedStatusCount() == 1U; }));
  ASSERT_TRUE(publishUntil(
    executor, renewed, sensor_msgs::msg::BatteryState{}, [&]() { return !state.pushed_data_track_frames.empty(); }));

  // Only the first lease should be due when we resume the executor and run the prune timer.
  std::this_thread::sleep_until(start + kLeaseDuration / 2);
  const std::string renewal = R"({"session_id":"tab","subscriptions":[{"kind":"topic","name":"/renewed"}]})";
  room.emitUserPacket(renewal, protocol::kHeartbeatTopic, "");
  ASSERT_LT(std::chrono::steady_clock::now() - start, kLeaseDuration);
  ASSERT_TRUE(waitUntil([&]() { return room.publishedStatusCount() == 2U; }));
  std::this_thread::sleep_until(start + kLeaseDuration + std::chrono::milliseconds(200));

  ASSERT_TRUE(spinUntil(executor, [&]() { return !room.unpublishedDataTrackNames().empty(); }));
  EXPECT_EQ(room.unpublishedDataTrackNames(), std::vector<std::string>{"lkros.data.expired"});
  EXPECT_EQ(state.published_data_track_names.size(), 2U);
  ASSERT_EQ(state.published_data_calls.size(), 2U);

  // Check the cached sample before another heartbeat can restore a pruned subscription.
  livekit::RpcInvocationData echo;
  echo.caller_identity = "participant-1";
  echo.payload = R"({"kind":"topic","name":"/renewed"})";
  const auto response = state.rpc_handlers.at(protocol::kTopicEchoOnceMethod)(echo);
  ASSERT_TRUE(response.has_value());
  EXPECT_EQ(nlohmann::json::parse(*response)["result"].get<std::string>(), "sent");

  // The session must still resolve after pruning.
  state.published_data_calls.clear();
  room.emitUserPacket(renewal, protocol::kHeartbeatTopic, "");
  ASSERT_TRUE(waitUntil([&]() { return room.publishedStatusCount() == 1U; }));
  const auto status = extractSinglePublishedStatusEnvelope(state, "participant-1");
  EXPECT_EQ(status.at("session_id"), "tab");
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

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(harness->node);
  executor->add_node(observer);
  ASSERT_TRUE(waitForTopicType(*executor, harness->node, "/battery", "sensor_msgs/msg/BatteryState"));

  test_support::ScopedLogCapture logs;
  std::promise<void> stop;
  DetachedTask spin([executor, node = harness->node, observer, stopped = stop.get_future()]() {
    executor->spin_until_future_complete(stopped, std::chrono::seconds(5));
  });
  EXPECT_TRUE(waitUntil([&executor]() { return executor->is_spinning(); }));
  const bool destroyed =
    test_support::finishesWithin(std::chrono::seconds(1), [harness]() { harness->runtime.reset(); });
  stop.set_value();
  executor->cancel();
  ASSERT_TRUE(spin.waitFor(std::chrono::seconds(1))) << "Executor did not stop after runtime destruction";
  spin.get();

  ASSERT_TRUE(destroyed);
  EXPECT_EQ(logs.countLines({"event=connection_state_changed"}), 0U);
  EXPECT_TRUE(harness->state->published_data_calls.empty());
  EXPECT_TRUE(harness->state->published_data_track_names.empty());
}

TEST_F(RuntimeTest, StalledSessionCannotOccupyEveryHeartbeatWorker)
{
  auto harness = std::make_shared<RuntimeHarness>(makeRuntimeHarness(makeStaticTokenOptions()));
  auto first = std::make_shared<std::atomic<bool>>(true);
  std::promise<void> release;
  harness->state->publish_data_hook = [first, resume = release.get_future().share()]() {
    if (first->exchange(false)) {
      resume.wait();
    }
  };
  DetachedTask ingress([harness, first]() {
    auto & room = *harness->fake_room_connection;
    const std::string heartbeat = R"({"session_id":"tab","subscriptions":[{"kind":"topic","name":"/unknown"}]})";
    room.emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "alice");
    ASSERT_TRUE(waitUntil([&]() { return !*first; }));
    constexpr std::size_t kLimit = 64;
    for (std::size_t i = 1; i < kLimit; ++i) {
      room.emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "");
    }
    // Retry if the burst still has all workers briefly in flight.
    EXPECT_TRUE(waitUntil([&]() {
      if (room.publishedStatusCount() > 0U) {
        return true;
      }
      room.emitUserPacket(R"({"subscriptions":[{"kind":"topic","name":"/other"}]})", protocol::kHeartbeatTopic, "bob");
      return false;
    }));
  });
  EXPECT_TRUE(ingress.waitFor(std::chrono::seconds(5))) << "Heartbeat ingress blocked on Alice's status";
  release.set_value();
  ASSERT_TRUE(ingress.waitFor(std::chrono::seconds(2)));
  ingress.get();
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(2), [harness]() { harness->runtime.reset(); }));
  const auto & calls = harness->state->published_data_calls;
  ASSERT_FALSE(calls.empty());
  EXPECT_EQ(calls.front().destination_identities, std::vector<std::string>{"bob"});
}

TEST_F(RuntimeTest, StalledStatusReportsAreBoundedAndCapacityRecovers)
{
  constexpr std::size_t kLimit = 64;
  auto started = std::make_shared<std::atomic<std::size_t>>(0);
  std::promise<void> release;
  auto harness = std::make_shared<RuntimeHarness>(makeRuntimeHarness(
    makeStaticTokenOptions(), [started, resume = release.get_future().share()](FakeRoomConnection & room) {
      room.state->publish_data_hook = [started, resume]() {
        ++*started;
        resume.wait();
      };
    }));

  auto heartbeat = [harness](std::size_t client) {
    harness->fake_room_connection->emitUserPacket(
      R"({"subscriptions":[{"kind":"topic","name":"/unknown"}]})",
      protocol::kHeartbeatTopic,
      "participant-" + std::to_string(client));
  };
  test_support::ScopedLogCapture logs;
  DetachedTask burst([heartbeat]() {
    for (std::size_t i = 0; i <= kLimit; ++i) {
      heartbeat(i);
    }
  });
  const bool returned = burst.waitFor(std::chrono::seconds(2));
  const bool saturated = waitUntil([&]() { return *started == kLimit; });
  release.set_value();
  ASSERT_TRUE(returned);
  burst.get();
  ASSERT_TRUE(saturated);
  EXPECT_EQ(logs.countLines({"event=livekit_packet_handler_failed", "reason=too_many_in_flight"}), 1U);
  auto & room = *harness->fake_room_connection;
  ASSERT_TRUE(waitUntil([&]() { return room.publishedStatusCount() == kLimit; }));
  // A worker can still occupy its slot briefly after the fake records its status.
  EXPECT_TRUE(waitUntil([&]() {
    if (room.publishedStatusCount() > kLimit) {
      return true;
    }
    heartbeat(0);
    return false;
  }));
}

TEST_F(RuntimeTest, ShutdownWaitsForBlockedTrackPublicationAfterPacketCallbackReturns)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/battery"});
  auto harness = std::make_shared<RuntimeHarness>(makeRuntimeHarness(options));
  auto started = std::make_shared<std::promise<void>>();
  // Destroying the promise also releases the publisher if an assertion fails before shutdown.
  std::promise<void> release;
  harness->state->publish_data_track_handler =
    [started, resume = release.get_future().share(), room = harness->fake_room_connection](const std::string &) {
      started->set_value();
      resume.wait();
      return room->makeSyntheticDataTrack();
    };

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("shutdown_publish_track_observer"));
  [[maybe_unused]] auto publisher =
    observer->create_publisher<sensor_msgs::msg::BatteryState>("/battery", rclcpp::QoS(10));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness->node, "/battery", "sensor_msgs/msg/BatteryState"));

  DetachedTask heartbeat([harness]() {
    harness->fake_room_connection->emitUserPacket(
      R"({"subscriptions":[{"kind":"topic","name":"/battery"}]})", protocol::kHeartbeatTopic, "participant-1");
  });
  ASSERT_EQ(started->get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_TRUE(heartbeat.waitFor(std::chrono::seconds(1)));
  heartbeat.get();

  auto unregistering = std::make_shared<std::promise<void>>();
  harness->state->unregister_rpc_hook = [unregistering](const std::string & method) {
    if (method == protocol::kCapabilityMethod) {
      unregistering->set_value();
    }
  };
  DetachedTask shutdown([harness]() { harness->runtime.reset(); });
  ASSERT_EQ(unregistering->get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_FALSE(shutdown.waitFor(std::chrono::milliseconds(500)));

  release.set_value();
  ASSERT_TRUE(shutdown.waitFor(std::chrono::seconds(2)));
  shutdown.get();
  EXPECT_TRUE(harness->state->published_data_calls.empty());
  EXPECT_LT(
    requireEventIndex(harness->state->event_log, "unpublish_data_track"),
    requireEventIndex(harness->state->event_log, "stop"));
}

TEST_F(RuntimeTest, DestructionUnblocksInflightRpcServiceCall)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.service.allow", std::vector<std::string>{"*"});
  auto harness = std::make_shared<RuntimeHarness>(makeRuntimeHarness(options));
  const auto call_service = harness->state->rpc_handlers.at(protocol::kCallServiceMethod);

  const std::string service_name = "/runtime_shutdown_blocked_service";
  auto received = std::make_shared<std::atomic<bool>>(false);
  std::promise<void> release;
  const auto resume = release.get_future().share();
  auto server_node = std::make_shared<rclcpp::Node>(nextNodeName("runtime_shutdown_service_server"));
  const auto service = server_node->create_service<std_srvs::srv::SetBool>(
    service_name,
    [received, resume](
      const std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr response) {
      *received = true;
      EXPECT_EQ(resume.wait_for(std::chrono::seconds(10)), std::future_status::ready);
      response->success = true;
    });

  const auto invocation = makeServiceInvocation(service_name);

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(harness->node);
  executor->add_node(server_node);
  ASSERT_TRUE(
    spinUntil(*executor, [&]() { return harness->node->get_service_names_and_types().count(service_name) > 0U; }));

  DetachedTask executor_task([executor, harness, server_node, service, resume]() {
    executor->spin_until_future_complete(resume, std::chrono::seconds(5));
  });
  DetachedTask handler_task([harness, call_service, invocation]() { (void)call_service(invocation); });

  EXPECT_TRUE(waitUntil([&]() { return received->load(); })) << "ROS service request was not received.";
  EXPECT_FALSE(handler_task.ready()) << "RPC handler returned before runtime destruction.";
  const bool destroyed =
    test_support::finishesWithin(std::chrono::seconds(1), [harness]() { harness->runtime.reset(); });
  const bool handler_finished = handler_task.waitFor(std::chrono::seconds(1));

  release.set_value();
  executor->cancel();
  ASSERT_TRUE(executor_task.waitFor(std::chrono::seconds(2))) << "Executor task did not finish within timeout.";
  executor_task.get();
  ASSERT_TRUE(destroyed) << "Runtime destruction did not finish within timeout.";
  ASSERT_TRUE(handler_finished) << "RPC handler did not return after runtime destruction.";

  try {
    handler_task.get();
    ADD_FAILURE() << "Expected livekit::RpcError";
  } catch (const livekit::RpcError & exc) {
    EXPECT_EQ(exc.code(), protocol::kInternalRpcCode);
    EXPECT_EQ(exc.message(), "Service caller shut down.");
  } catch (const std::exception & exc) {
    ADD_FAILURE() << "Unexpected exception: " << exc.what();
  }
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

TEST_F(RuntimeTest, RejectsInvalidRuntimeConfigWithoutArmingWatchdog)
{
  test_support::ScopedLogCapture logs;
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.0);

  EXPECT_THROW(
    makeRuntimeHarness(
      options,
      [](FakeRoomConnection &) {},
      SubscriptionLeaseManager::kDefaultLeaseDuration,
      [](RuntimeConfig & config) { config.worker_stall_threshold = std::chrono::milliseconds::zero(); }),
    std::invalid_argument);
  EXPECT_THROW(
    makeRuntimeHarness(
      options,
      [](FakeRoomConnection &) {},
      SubscriptionLeaseManager::kDefaultLeaseDuration,
      [](RuntimeConfig & config) { config.worker_stall_threshold = std::chrono::milliseconds(-1); }),
    std::invalid_argument);
  EXPECT_THROW(
    makeRuntimeHarness(
      options,
      [](FakeRoomConnection &) {},
      SubscriptionLeaseManager::kDefaultLeaseDuration,
      [](RuntimeConfig & config) {
        config.publisher_transport_monitor.poll_interval = std::chrono::milliseconds::zero();
      }),
    std::invalid_argument);
  EXPECT_THROW(
    makeRuntimeHarness(
      options,
      [](FakeRoomConnection &) {},
      SubscriptionLeaseManager::kDefaultLeaseDuration,
      [](RuntimeConfig & config) {
        config.publisher_transport_monitor.probe_timeout = std::chrono::milliseconds::zero();
      }),
    std::invalid_argument);
  EXPECT_THROW(
    makeRuntimeHarness(
      options,
      [](FakeRoomConnection &) {},
      SubscriptionLeaseManager::kDefaultLeaseDuration,
      [](RuntimeConfig & config) {
        config.publisher_transport_monitor.failure_threshold = std::chrono::milliseconds(-1);
      }),
    std::invalid_argument);

  EXPECT_EQ(logs.countLines({"event=connection_watchdog_unhealthy"}), 0U);
}

TEST_F(RuntimeTest, DiagnosticsReportWorkerStalledAndRecover)
{
  test_support::ScopedLogCapture logs;
  std::promise<void> worker_started;
  auto worker_started_future = worker_started.get_future();
  std::promise<void> release_worker;
  auto release_worker_future = release_worker.get_future().share();
  std::atomic<bool> block_once{true};

  auto harness = makeRuntimeHarness(
    makeStaticTokenOptions(),
    [&](FakeRoomConnection & connection) {
      connection.state->publish_data_hook = [&]() {
        if (block_once.exchange(false)) {
          worker_started.set_value();
          release_worker_future.wait();
        }
      };
    },
    SubscriptionLeaseManager::kDefaultLeaseDuration,
    [](RuntimeConfig & config) { config.worker_stall_threshold = std::chrono::milliseconds(50); });
  std::once_flag release_flag;
  const auto release_once = [&]() { std::call_once(release_flag, [&]() { release_worker.set_value(); }); };
  // Declared after harness so the blocked worker is released before ~Runtime() joins it.
  const ScopeExit ensure_released(release_once);

  std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
  auto subscription = harness.node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&received](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      received.push_back(*message);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);

  harness.fake_room_connection->emitConnected();

  // Empty allowlist rejects /battery as forbidden immediately without ROS graph discovery.
  const std::string heartbeat = R"({"subscriptions":[{"kind":"topic","name":"/battery"}]})";
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");
  ASSERT_EQ(worker_started_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
             diagnosticValue(status, "health_state") == "worker_stalled";
    },
    std::chrono::seconds(4)));
  const auto & stalled_status = received.back().status.front();
  EXPECT_EQ(stalled_status.message, "Connected (worker stalled)");
  const auto stalled_age = diagnosticValue(stalled_status, "max_worker_age_seconds");
  ASSERT_TRUE(stalled_age.has_value());
  EXPECT_NE(*stalled_age, "0.00");
  EXPECT_GT(std::stod(*stalled_age), 0.0);
  EXPECT_EQ(logs.countLines({"event=worker_stalled", "worker=heartbeat"}), 1U);

  release_once();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::OK &&
             diagnosticValue(status, "health_state") == "healthy";
    },
    std::chrono::seconds(4)));
  EXPECT_EQ(diagnosticValue(received.back().status.front(), "max_worker_age_seconds"), "0.00");
  EXPECT_EQ(logs.countLines({"event=worker_recovered"}), 1U);
}

TEST_F(RuntimeTest, DiagnosticsReportPruneWorkerStalledAndRecover)
{
  test_support::ScopedLogCapture logs;
  std::promise<void> prune_started;
  auto prune_started_future = prune_started.get_future();
  std::promise<void> release_prune;
  auto release_prune_future = release_prune.get_future().share();
  std::atomic<bool> block_once{true};

  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/battery"});

  auto harness = makeRuntimeHarness(
    options,
    [&](FakeRoomConnection & connection) {
      connection.state->unpublish_data_track_hook = [&](const std::string &) {
        if (block_once.exchange(false)) {
          prune_started.set_value();
          release_prune_future.wait();
        }
      };
    },
    std::chrono::milliseconds(500),
    [](RuntimeConfig & config) { config.worker_stall_threshold = std::chrono::milliseconds(50); });
  std::once_flag release_flag;
  const auto release_once = [&]() { std::call_once(release_flag, [&]() { release_prune.set_value(); }); };
  // Declared after harness so the blocked prune worker is released before ~Runtime() joins it.
  const ScopeExit ensure_released(release_once);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_prune_worker_observer"));
  [[maybe_unused]] auto battery_publisher = observer->create_publisher<sensor_msgs::msg::BatteryState>("/battery", 10);
  std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
  auto subscription = harness.node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&received](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      received.push_back(*message);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);

  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/battery", "sensor_msgs/msg/BatteryState"));
  harness.fake_room_connection->emitConnected();

  const std::string heartbeat = R"({"subscriptions":[{"kind":"topic","name":"/battery"}]})";
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");
  ASSERT_TRUE(waitUntil([&]() { return harness.fake_room_connection->publishedStatusCount() == 1U; }));

  ASSERT_TRUE(spinUntil(
    executor,
    [&prune_started_future]() {
      return prune_started_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
    },
    std::chrono::seconds(4)));

  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
             diagnosticValue(status, "health_state") == "worker_stalled";
    },
    std::chrono::seconds(4)));
  const auto & stalled_prune_status = received.back().status.front();
  EXPECT_EQ(stalled_prune_status.message, "Connected (worker stalled)");
  const auto stalled_prune_age = diagnosticValue(stalled_prune_status, "max_worker_age_seconds");
  ASSERT_TRUE(stalled_prune_age.has_value());
  EXPECT_NE(*stalled_prune_age, "0.00");
  EXPECT_GT(std::stod(*stalled_prune_age), 0.0);
  EXPECT_EQ(logs.countLines({"event=worker_stalled", "worker=prune"}), 1U);

  release_once();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::OK &&
             diagnosticValue(status, "health_state") == "healthy";
    },
    std::chrono::seconds(4)));
  EXPECT_EQ(diagnosticValue(received.back().status.front(), "max_worker_age_seconds"), "0.00");
  EXPECT_EQ(logs.countLines({"event=worker_recovered"}), 1U);
}

TEST_F(RuntimeTest, DiagnosticsReportPublisherTransportFailureAndClear)
{
  std::atomic<bool> fail_transport{true};

  auto harness = makeRuntimeHarness(
    makeStaticTokenOptions(),
    [&fail_transport](FakeRoomConnection & connection) {
      connection.state->request_session_stats_hook =
        [&fail_transport]() -> std::optional<std::future<livekit::SessionStats>> {
        livekit::SessionStats stats;
        livekit::RtcTransportStats transport;
        transport.transport.ice_state =
          fail_transport.load() ? livekit::IceTransportState::Failed : livekit::IceTransportState::Connected;
        transport.transport.dtls_state = livekit::DtlsTransportState::Connected;
        stats.publisher_stats.push_back(livekit::RtcStats{transport});
        std::promise<livekit::SessionStats> promise;
        promise.set_value(std::move(stats));
        return promise.get_future();
      };
    },
    SubscriptionLeaseManager::kDefaultLeaseDuration,
    [](RuntimeConfig & config) {
      config.publisher_transport_monitor.poll_interval = std::chrono::milliseconds(15);
      config.publisher_transport_monitor.probe_timeout = std::chrono::milliseconds(50);
      config.publisher_transport_monitor.failure_threshold = std::chrono::milliseconds(30);
    });

  std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
  auto subscription = harness.node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&received](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      received.push_back(*message);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);

  harness.fake_room_connection->emitConnected();

  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
             diagnosticValue(status, "health_state") == "publisher_transport_failed";
    },
    std::chrono::seconds(4)));
  EXPECT_EQ(received.back().status.front().message, "Connected (publisher transport failed)");
  EXPECT_EQ(diagnosticValue(received.back().status.front(), "publisher_transport_state"), "ice_failed");

  harness.fake_room_connection->emitReconnecting();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::WARN &&
             diagnosticValue(status, "health_state") == "healthy" &&
             diagnosticValue(status, "publisher_transport_state") == "ok";
    },
    std::chrono::seconds(4)));

  fail_transport.store(false);
  harness.fake_room_connection->emitReconnected();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::OK &&
             diagnosticValue(status, "health_state") == "healthy" &&
             diagnosticValue(status, "publisher_transport_state") == "ok";
    },
    std::chrono::seconds(4)));
}

TEST_F(RuntimeTest, DiagnosticsHideStalledWorkerWhileDisconnectedAndRestoreOnReconnect)
{
  std::promise<void> worker_started;
  auto worker_started_future = worker_started.get_future();
  std::promise<void> release_worker;
  auto release_worker_future = release_worker.get_future().share();
  std::atomic<bool> block_once{true};

  auto harness = makeRuntimeHarness(
    makeStaticTokenOptions(),
    [&](FakeRoomConnection & connection) {
      connection.state->publish_data_hook = [&]() {
        if (block_once.exchange(false)) {
          worker_started.set_value();
          release_worker_future.wait();
        }
      };
    },
    SubscriptionLeaseManager::kDefaultLeaseDuration,
    [](RuntimeConfig & config) { config.worker_stall_threshold = std::chrono::milliseconds(50); });
  std::once_flag release_flag;
  const auto release_once = [&]() { std::call_once(release_flag, [&]() { release_worker.set_value(); }); };
  const ScopeExit ensure_released(release_once);

  std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
  auto subscription = harness.node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&received](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      received.push_back(*message);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);

  harness.fake_room_connection->emitConnected();
  harness.fake_room_connection->emitUserPacket(
    R"({"subscriptions":[{"kind":"topic","name":"/battery"}]})", protocol::kHeartbeatTopic, "participant-1");
  ASSERT_EQ(worker_started_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      return !received.empty() && !received.back().status.empty() &&
             diagnosticValue(received.back().status.front(), "health_state") == "worker_stalled";
    },
    std::chrono::seconds(4)));

  harness.fake_room_connection->emitReconnecting();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::WARN &&
             diagnosticValue(status, "connection_state") == "Reconnecting" &&
             diagnosticValue(status, "health_state") == "healthy";
    },
    std::chrono::seconds(4)));

  harness.fake_room_connection->emitDisconnected();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
             diagnosticValue(status, "connection_state") == "Disconnected" &&
             diagnosticValue(status, "health_state") == "healthy";
    },
    std::chrono::seconds(4)));

  harness.fake_room_connection->emitConnected();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
             diagnosticValue(status, "connection_state") == "Connected" &&
             diagnosticValue(status, "health_state") == "worker_stalled";
    },
    std::chrono::seconds(4)));

  release_once();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::OK &&
             diagnosticValue(status, "health_state") == "healthy";
    },
    std::chrono::seconds(4)));
}

TEST_F(RuntimeTest, DiagnosticsPrioritizeWorkerStallOverPublisherTransportFailure)
{
  std::promise<void> worker_started;
  auto worker_started_future = worker_started.get_future();
  std::promise<void> release_worker;
  auto release_worker_future = release_worker.get_future().share();
  std::atomic<bool> block_once{true};

  auto harness = makeRuntimeHarness(
    makeStaticTokenOptions(),
    [&](FakeRoomConnection & connection) {
      connection.state->request_session_stats_hook = []() -> std::optional<std::future<livekit::SessionStats>> {
        livekit::SessionStats stats;
        livekit::RtcTransportStats transport;
        transport.transport.ice_state = livekit::IceTransportState::Failed;
        transport.transport.dtls_state = livekit::DtlsTransportState::Connected;
        stats.publisher_stats.push_back(livekit::RtcStats{transport});
        std::promise<livekit::SessionStats> promise;
        promise.set_value(std::move(stats));
        return promise.get_future();
      };
      connection.state->publish_data_hook = [&]() {
        if (block_once.exchange(false)) {
          worker_started.set_value();
          release_worker_future.wait();
        }
      };
    },
    SubscriptionLeaseManager::kDefaultLeaseDuration,
    [](RuntimeConfig & config) {
      config.worker_stall_threshold = std::chrono::milliseconds(50);
      config.publisher_transport_monitor.poll_interval = std::chrono::milliseconds(15);
      config.publisher_transport_monitor.probe_timeout = std::chrono::milliseconds(50);
      config.publisher_transport_monitor.failure_threshold = std::chrono::milliseconds(30);
    });
  std::once_flag release_flag;
  const auto release_once = [&]() { std::call_once(release_flag, [&]() { release_worker.set_value(); }); };
  const ScopeExit ensure_released(release_once);

  std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
  auto subscription = harness.node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&received](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      received.push_back(*message);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);

  harness.fake_room_connection->emitConnected();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return diagnosticValue(status, "health_state") == "publisher_transport_failed" &&
             diagnosticValue(status, "publisher_transport_state") == "ice_failed";
    },
    std::chrono::seconds(4)));

  harness.fake_room_connection->emitUserPacket(
    R"({"subscriptions":[{"kind":"topic","name":"/battery"}]})", protocol::kHeartbeatTopic, "participant-1");
  ASSERT_EQ(worker_started_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
             diagnosticValue(status, "health_state") == "worker_stalled" &&
             diagnosticValue(status, "publisher_transport_state") == "ice_failed";
    },
    std::chrono::seconds(4)));

  release_once();
  ASSERT_TRUE(spinUntil(
    executor,
    [&received]() {
      if (received.empty() || received.back().status.empty()) {
        return false;
      }
      const auto & status = received.back().status.front();
      return status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
             diagnosticValue(status, "health_state") == "publisher_transport_failed" &&
             diagnosticValue(status, "publisher_transport_state") == "ice_failed";
    },
    std::chrono::seconds(4)));
}

}  // namespace livekit_ros2_bridge
