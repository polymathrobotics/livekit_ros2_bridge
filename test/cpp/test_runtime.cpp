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
using test_support::ScopedRclcppInit;
using test_support::spinUntil;
using test_support::waitForTopicType;
using test_support::waitUntil;
const test_support::ScopedLiveKitInit kLiveKitInit;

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

// Runs a task on a detached thread so shared state keeps it alive if the test abandons it
// after a timeout instead of joining.
class DetachedTask
{
public:
  template <typename TaskT>
  explicit DetachedTask(TaskT task)
  : completion_promise_(std::make_shared<std::promise<void>>())
  , completion_future_(completion_promise_->get_future())
  {
    auto promise = completion_promise_;
    std::thread([task = std::move(task), promise]() mutable {
      try {
        task();
      } catch (...) {
        promise->set_exception(std::current_exception());
        return;
      }
      promise->set_value();
    }).detach();
  }

  // Waits for bounded completion instead of joining, so a regression fails the test.
  bool finishesWithin(std::chrono::milliseconds timeout)
  {
    if (completed_) {
      return true;
    }
    if (completion_future_.wait_for(timeout) != std::future_status::ready) {
      return false;
    }
    try {
      completion_future_.get();
    } catch (...) {
      failure_ = std::current_exception();
    }
    completed_ = true;
    return true;
  }

  std::exception_ptr failure() const
  {
    return failure_;
  }

private:
  std::shared_ptr<std::promise<void>> completion_promise_;
  std::future<void> completion_future_;
  std::exception_ptr failure_;
  bool completed_ = false;
};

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
RuntimeHarness makeRuntimeHarness(const rclcpp::NodeOptions & options, ConfigureConnectionT configure_room_connection)
{
  RuntimeHarness harness;
  harness.node = std::make_shared<rclcpp::Node>(nextNodeName("runtime_test_node"), options);

  auto room_connection = std::make_unique<FakeRoomConnection>();
  harness.fake_room_connection = room_connection.get();
  harness.state = room_connection->state;
  configure_room_connection(*room_connection);

  RuntimeConfig config = loadRuntimeConfig(harness.node->get_node_parameters_interface());
  harness.runtime = std::make_unique<Runtime>(*harness.node, std::move(room_connection), std::move(config));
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

TEST_F(RuntimeTest, ShutdownPreventsPendingWatchdogExit)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(
    {
      auto options = makeStaticTokenOptions();
      options.append_parameter_override("health.watchdog.recovery_timeout_seconds", 0.3);
      runRuntimeScenario(
        options,
        [](RuntimeHarness & harness) { harness.runtime.reset(); },
        kHealthyConnectionObservationWindow,
        kRuntimeScenarioCompleted);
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

TEST_F(RuntimeTest, DestructionRunsSingleOrderedTeardown)
{
  auto harness = makeRuntimeHarness(makeStaticTokenOptions());

  harness.runtime.reset();

  EXPECT_EQ(harness.state->event_log, expectedShutdownEventLog());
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

  ASSERT_TRUE(spinUntil(executor, [&]() { return harness.state->published_data_track_names.size() == 1U; }));
  const std::string track_name = harness.state->published_data_track_names.front();

  harness.runtime.reset();

  expectRpcUnregistersBeforeStop(*harness.state);
  EXPECT_LT(
    requireEventIndex(harness.state->event_log, "unpublish_data_track"),
    requireEventIndex(harness.state->event_log, "stop"));
  EXPECT_EQ(harness.state->unpublished_data_track_names, (std::vector<std::string>{track_name}));
}

TEST_F(RuntimeTest, VideoTrackTeardownHappensBeforeRoomStop)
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

  harness.runtime.reset();

  expectRpcUnregistersBeforeStop(*harness.state);
  EXPECT_LT(
    requireEventIndex(harness.state->event_log, "unpublish_video_track:" + track_name),
    requireEventIndex(harness.state->event_log, "stop"));
  EXPECT_EQ(harness.state->unpublished_video_track_names, (std::vector<std::string>{track_name}));
}

TEST_F(RuntimeTest, UserPacketPublishesDirectly)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.publish.allow", std::vector<std::string>{"/battery/cmd"});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_publish_observer"));
  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] auto subscription = observer->create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery/cmd", rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/battery/cmd", "sensor_msgs/msg/BatteryState"));

  sensor_msgs::msg::BatteryState expected_message;
  expected_message.voltage = 48.5F;
  expected_message.percentage = 0.75F;

  const std::string payload =
    nlohmann::json{
      {"topic", "/battery/cmd"},
      {"interface_type", "sensor_msgs/msg/BatteryState"},
      {"message", protocol::cdr::serialize(serializeMessage(expected_message))},
    }
      .dump();
  harness.fake_room_connection->emitUserPacket(payload, protocol::kPublishRequestTopic, "participant-1");

  EXPECT_FALSE(received_message.has_value());
  ASSERT_TRUE(spinUntil(executor, [&received_message]() { return received_message.has_value(); }));
  EXPECT_NEAR(received_message->voltage, expected_message.voltage, 1e-6F);
  EXPECT_NEAR(received_message->percentage, expected_message.percentage, 1e-6F);
}

TEST_F(RuntimeTest, UserPacketDropsUnsupportedTopics)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.publish.allow", std::vector<std::string>{"/battery/cmd"});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_unsupported_packet_observer"));
  std::optional<sensor_msgs::msg::BatteryState> received_message;
  [[maybe_unused]] auto subscription = observer->create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery/cmd", rclcpp::QoS(10), [&received_message](const sensor_msgs::msg::BatteryState & message) {
      received_message = message;
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/battery/cmd", "sensor_msgs/msg/BatteryState"));

  sensor_msgs::msg::BatteryState message;
  const std::string payload =
    nlohmann::json{
      {"topic", "/battery/cmd"},
      {"interface_type", "sensor_msgs/msg/BatteryState"},
      {"message", protocol::cdr::serialize(serializeMessage(message))},
    }
      .dump();
  harness.fake_room_connection->emitUserPacket(payload, "ros.topics.publish", "participant-1");

  spinExecutorFor(executor, std::chrono::milliseconds(200));
  EXPECT_FALSE(received_message.has_value());
}

TEST_F(RuntimeTest, UnsupportedUserPacketTopicIsLoggedOncePerWindowWithCount)
{
  auto harness = makeRuntimeHarness(makeStaticTokenOptions());
  test_support::ScopedLogCapture logs;

  harness.fake_room_connection->emitUserPacket("{}", "unsupported.topic", "participant-1");
  harness.fake_room_connection->emitUserPacket("{}", "unsupported.topic", "participant-1");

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

  ASSERT_TRUE(spinUntil(executor, [&]() { return harness.state->published_data_track_names.size() == 1U; }));
  const auto track_name = harness.state->published_data_track_names.front();

  harness.fake_room_connection->emitParticipantDisconnected("participant-1");
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");

  ASSERT_TRUE(spinUntil(executor, [&]() { return harness.state->published_data_calls.size() == 2U; }));
  EXPECT_EQ(harness.state->published_data_track_names, std::vector<std::string>{track_name});
  EXPECT_TRUE(harness.state->unpublished_data_track_names.empty());
}

TEST_F(RuntimeTest, VideoHeartbeatPublishesTrackNameAndInProcessVideoTrack)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/camera/front"});

  auto harness = makeRuntimeHarness(options);

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("runtime_video_watchdog_observer"));
  auto publisher = observer->create_publisher<sensor_msgs::msg::Image>("/camera/front", rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/camera/front", "sensor_msgs/msg/Image"));

  const std::string heartbeat = R"({"subscriptions":[{"kind":"topic","name":"/camera/front"}]})";
  harness.fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");

  ASSERT_TRUE(spinUntil(executor, [&]() { return harness.state->published_data_calls.size() == 1U; }));
  const auto status = extractSinglePublishedStatusEnvelope(*harness.state, "participant-1");
  ASSERT_TRUE(status.contains("subscriptions"));
  ASSERT_EQ(status["subscriptions"].size(), 1U);
  const auto & delivery = status["subscriptions"][0]["delivery"];
  EXPECT_EQ(delivery["kind"], "video");
  EXPECT_FALSE(delivery["track_name"].get<std::string>().empty());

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
  publisher->publish(image);

  ASSERT_TRUE(spinUntil(executor, [&]() { return harness.state->publishedVideoTrackCount() == 1U; }));
}

TEST_F(RuntimeTest, StopTimeCallbacksDoNotSubmitNewIngressAfterShutdownStarts)
{
  auto options = makeStaticTokenOptions();
  options.append_parameter_override("access.rules.subscribe.allow", std::vector<std::string>{"/battery"});

  const std::string heartbeat =
    R"({"subscriptions":[{"kind":"topic","name":"/battery","delivery_preferences":{"interval_ms":125}}]})";
  auto harness = makeRuntimeHarness(options, [&heartbeat](FakeRoomConnection & room_connection) {
    room_connection.state->stop_hook = [heartbeat](FakeRoomConnection & connection) {
      connection.emitDisconnected();
      connection.emitParticipantDisconnected("participant-1");
      connection.emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");
    };
  });

  auto observer = std::make_shared<rclcpp::Node>(nextNodeName("shutdown_stop_observer"));
  [[maybe_unused]] auto publisher =
    observer->create_publisher<sensor_msgs::msg::BatteryState>("/battery", rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.node);
  executor.add_node(observer);
  ASSERT_TRUE(waitForTopicType(executor, harness.node, "/battery", "sensor_msgs/msg/BatteryState"));

  std::thread executor_thread([&executor]() { executor.spin(); });

  std::promise<void> destroy_finished_promise;
  auto destroy_finished = destroy_finished_promise.get_future();
  std::thread destroy_thread([&harness, &destroy_finished_promise]() {
    harness.runtime.reset();
    destroy_finished_promise.set_value();
  });

  EXPECT_EQ(destroy_finished.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  destroy_thread.join();
  executor.cancel();
  executor_thread.join();

  EXPECT_TRUE(harness.state->published_data_calls.empty());
  EXPECT_TRUE(harness.state->published_data_track_names.empty());
}

TEST_F(RuntimeTest, ShutdownWaitsForRunningPublishTrackBeforeClearingSubscriptions)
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

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(harness->node);
  executor->add_node(observer);
  ASSERT_TRUE(waitForTopicType(*executor, harness->node, "/battery", "sensor_msgs/msg/BatteryState"));

  DetachedTask executor_task([executor, harness, observer]() {
    (void)harness;
    (void)observer;
    executor->spin();
  });

  const std::string heartbeat =
    R"({"subscriptions":[{"kind":"topic","name":"/battery","delivery_preferences":{"interval_ms":125}}]})";
  DetachedTask heartbeat_task([harness, heartbeat]() {
    harness->fake_room_connection->emitUserPacket(heartbeat, protocol::kHeartbeatTopic, "participant-1");
  });

  bool publish_released = false;
  auto release_publish_callback = [&]() {
    if (publish_released) {
      return;
    }
    publish_released = true;
    release_publish_promise->set_value();
  };
  bool cleaned_up = false;
  bool heartbeat_finished = false;
  bool executor_finished = false;
  auto cleanup = [&]() {
    if (cleaned_up) {
      return;
    }
    cleaned_up = true;
    release_publish_callback();
    heartbeat_finished = heartbeat_task.finishesWithin(std::chrono::seconds(2));
    executor->cancel();
    executor_finished = executor_task.finishesWithin(std::chrono::seconds(2));
  };
  const ScopeExit cleanup_guard(cleanup);

  ASSERT_TRUE(publish_started.wait_for(std::chrono::seconds(1)) == std::future_status::ready)
    << "Publish track callback did not start.";

  DetachedTask destroy_task([harness]() { harness->runtime.reset(); });
  EXPECT_FALSE(destroy_task.finishesWithin(std::chrono::milliseconds(100)))
    << "Runtime destruction returned while publish track was still running.";

  release_publish_callback();

  EXPECT_TRUE(destroy_task.finishesWithin(std::chrono::seconds(1)))
    << "Runtime destruction did not finish after releasing publish track.";
  EXPECT_TRUE(heartbeat_task.finishesWithin(std::chrono::seconds(1))) << "Heartbeat callback did not finish.";

  cleanup();
  EXPECT_TRUE(heartbeat_finished) << "Heartbeat task did not finish within timeout.";
  EXPECT_TRUE(executor_finished) << "Executor task did not finish within timeout.";
  EXPECT_EQ(harness->state->published_data_track_names.size(), 1U);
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

  auto response_promise = std::make_shared<std::promise<std::optional<std::string>>>();
  auto response_future = response_promise->get_future();

  DetachedTask executor_task([executor, harness, server_node]() {
    (void)harness;
    (void)server_node;
    executor->spin();
  });
  DetachedTask handler_task([harness, call_service, invocation, response_promise]() {
    (void)harness;
    try {
      response_promise->set_value(call_service(invocation));
    } catch (...) {
      response_promise->set_exception(std::current_exception());
    }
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
  bool cleaned_up = false;
  bool cleanup_handler_finished = false;
  bool cleanup_executor_finished = false;
  auto cleanup = [&]() {
    if (cleaned_up) {
      return;
    }
    cleaned_up = true;
    release_server_callback();
    cleanup_handler_finished = handler_task.finishesWithin(std::chrono::seconds(2));
    if (!destroy_started && cleanup_handler_finished) {
      harness->runtime.reset();
    }
    executor->cancel();
    cleanup_executor_finished = executor_task.finishesWithin(std::chrono::seconds(2));
  };
  const ScopeExit cleanup_guard(cleanup);

  ASSERT_EQ(request_received.wait_for(std::chrono::seconds(2)), std::future_status::ready)
    << "ROS service request was not received.";
  EXPECT_EQ(response_future.wait_for(std::chrono::milliseconds(100)), std::future_status::timeout)
    << "RPC handler returned before runtime destruction.";

  destroy_started = true;
  const bool destroy_finished =
    test_support::finishesWithin(std::chrono::seconds(1), [harness]() { harness->runtime.reset(); });
  ASSERT_TRUE(destroy_finished) << "Runtime destruction did not finish within timeout.";

  ASSERT_EQ(response_future.wait_for(std::chrono::seconds(1)), std::future_status::ready)
    << "RPC handler did not return after runtime destruction.";

  try {
    (void)response_future.get();
    ADD_FAILURE() << "Expected livekit::RpcError";
  } catch (const livekit::RpcError & exc) {
    EXPECT_EQ(exc.code(), protocol::kInternalRpcCode);
    EXPECT_EQ(exc.message(), "Service caller shut down.");
  } catch (const std::exception & exc) {
    ADD_FAILURE() << "Unexpected exception: " << exc.what();
  }

  EXPECT_TRUE(handler_task.finishesWithin(std::chrono::seconds(1))) << "RPC handler task did not finish.";

  cleanup();
  EXPECT_TRUE(cleanup_handler_finished) << "RPC handler task did not finish during cleanup.";
  EXPECT_TRUE(cleanup_executor_finished) << "Executor task did not finish within timeout.";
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
