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
#include <cstdint>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "core/ros_service_caller.hpp"
#include "gtest/gtest.h"
#include "protocol/services.hpp"
#include "rcl/client.h"
#include "rcl/wait.h"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/guard_condition.hpp"
#include "rclcpp/node_interfaces/node_base.hpp"
#include "rclcpp/node_interfaces/node_graph.hpp"
#include "rclcpp/node_interfaces/node_waitables.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/wait_set.hpp"
#include "rosidl_runtime_cpp/traits.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "support/detached_task.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "utils/scope_exit.hpp"
#include "utils/serialized_message.hpp"

namespace livekit_ros2_bridge
{

namespace
{

constexpr int kDefaultTimeoutMs = 2000;
constexpr int kMaxInflightPerRequester = 4;
constexpr auto kSpinTimeout = std::chrono::seconds(5);
constexpr auto kDefaultTimeoutSlack = std::chrono::milliseconds(250);
constexpr auto kDefaultTimeoutUpperBoundSlack = std::chrono::milliseconds(2000);
constexpr auto kExplicitTimeoutLowerBound = std::chrono::milliseconds(150);
constexpr auto kExplicitTimeoutUpperBound = std::chrono::milliseconds(2000);
constexpr auto kShutdownCoordinationTimeout = std::chrono::seconds(2);
constexpr int kStandardRequestTimeoutMs = 5000;
constexpr int kResponseSettleTimeoutMs = 2000;

const char * setBoolServiceType()
{
  return rosidl_generator_traits::name<std_srvs::srv::SetBool>();
}

template <typename MessageT>
rclcpp::SerializedMessage serializeMessage(const MessageT & message)
{
  rclcpp::Serialization<MessageT> serialization;
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&message, &serialized);
  return serialized;
}

template <typename MessageT>
MessageT deserializeMessage(const std::vector<std::uint8_t> & payload)
{
  auto serialized = makeSerializedMessage(payload);
  rclcpp::Serialization<MessageT> serialization;
  MessageT message;
  serialization.deserialize_message(&serialized, &message);
  return message;
}

template <typename FutureT>
std::string expectRuntimeErrorMessage(FutureT & future)
{
  try {
    (void)future.get();
    ADD_FAILURE() << "Expected std::runtime_error";
  } catch (const std::runtime_error & exc) {
    return exc.what();
  } catch (...) {
    ADD_FAILURE() << "Expected std::runtime_error";
  }
  return "";
}

template <typename FutureT>
std::string expectInvalidArgumentMessage(FutureT & future)
{
  try {
    (void)future.get();
    ADD_FAILURE() << "Expected std::invalid_argument";
  } catch (const std::invalid_argument & exc) {
    return exc.what();
  } catch (...) {
    ADD_FAILURE() << "Expected std::invalid_argument";
  }
  return "";
}

template <typename FutureT>
void expectFuturePending(FutureT & future)
{
  EXPECT_EQ(future.wait_for(std::chrono::milliseconds(0)), std::future_status::timeout);
}

template <typename FutureT>
bool waitForFutureReady(
  rclcpp::executors::SingleThreadedExecutor & executor,
  FutureT & future,
  std::chrono::milliseconds timeout = kSpinTimeout)
{
  return test_support::spinUntil(
    executor, [&]() { return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; }, timeout);
}

void expectReleasedInflightSlot(
  RosServiceCaller & caller, const std::string & requester, const ServiceCallRequest & request)
{
  auto recovered_future = caller.call(requester, request);
  expectFuturePending(recovered_future);

  auto overflow_future = caller.call(requester, request);
  EXPECT_EQ(expectRuntimeErrorMessage(overflow_future), "Requester identity service call limit reached.");
}

bool waitForService(
  rclcpp::executors::SingleThreadedExecutor & executor,
  rclcpp::Node & node,
  const std::string & service_name,
  std::chrono::milliseconds timeout = kSpinTimeout)
{
  return test_support::spinUntil(
    executor,
    [&]() {
      const auto services = node.get_service_names_and_types();
      return services.find(service_name) != services.end();
    },
    timeout);
}

RosServiceCaller makeServiceCaller(
  const std::shared_ptr<rclcpp::Node> & node,
  std::chrono::milliseconds default_timeout = RosServiceCaller::kDefaultTimeout)
{
  return RosServiceCaller(
    node->get_node_base_interface(),
    node->get_node_graph_interface(),
    node->get_node_waitables_interface(),
    default_timeout);
}

ServiceCallRequest makeSetBoolRequest(
  const std::string & service, int timeout_ms, std::optional<std::string> interface_type, bool data = true)
{
  ServiceCallRequest request;
  request.name = service;
  request.interface_type = interface_type.value_or("");
  std_srvs::srv::SetBool::Request ros_request;
  ros_request.data = data;
  request.payload = serializeMessage(ros_request);
  request.timeout = std::chrono::milliseconds(timeout_ms);
  return request;
}

ServiceCallRequest makeSetBoolRequest(const std::string & service, int timeout_ms, bool data = true)
{
  return makeSetBoolRequest(service, timeout_ms, std::optional<std::string>{setBoolServiceType()}, data);
}

void saturateInflightQuota(
  RosServiceCaller & caller,
  const std::string & requester,
  const ServiceCallRequest & request,
  int count = kMaxInflightPerRequester)
{
  for (int i = 0; i < count; ++i) {
    (void)caller.call(requester, request);
  }
}

class RosServiceCallerTest : public test_support::RclcppTestSuite
{};

TEST_F(RosServiceCallerTest, CallsServiceAndReturnsResponse)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_node");
  auto server_node = std::make_shared<rclcpp::Node>("service_server_node");

  auto service = server_node->create_service<std_srvs::srv::SetBool>(
    "/test_set_bool",
    [](const std_srvs::srv::SetBool::Request::SharedPtr request, std_srvs::srv::SetBool::Response::SharedPtr response) {
      response->success = request->data;
      response->message = request->data ? "enabled" : "disabled";
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(caller_node);
  executor.add_node(server_node);

  auto caller = makeServiceCaller(caller_node);

  auto future = caller.call("requester-1", makeSetBoolRequest("/test_set_bool", kResponseSettleTimeoutMs));

  ASSERT_TRUE(waitForFutureReady(executor, future));

  const RosServiceCaller::Response result = future.get();
  const auto response = deserializeMessage<std_srvs::srv::SetBool::Response>(result.payload);
  EXPECT_TRUE(response.success);
  EXPECT_EQ(response.message, "enabled");

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, MatchesConcurrentResponsesByClientAndSequence)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_multi_client_node");
  auto server_node = std::make_shared<rclcpp::Node>("service_server_multi_client_node");

  auto alpha_service = server_node->create_service<std_srvs::srv::SetBool>(
    "/test_set_bool_alpha",
    [](const std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr response) {
      response->success = true;
      response->message = "alpha";
    });
  auto beta_service = server_node->create_service<std_srvs::srv::SetBool>(
    "/test_set_bool_beta",
    [](const std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr response) {
      response->success = false;
      response->message = "beta";
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(caller_node);
  executor.add_node(server_node);

  ASSERT_TRUE(waitForService(executor, *caller_node, "/test_set_bool_alpha"));
  ASSERT_TRUE(waitForService(executor, *caller_node, "/test_set_bool_beta"));

  auto caller = makeServiceCaller(caller_node);

  auto alpha_future = caller.call("requester-alpha", makeSetBoolRequest("/test_set_bool_alpha", 1000));
  auto beta_future = caller.call("requester-beta", makeSetBoolRequest("/test_set_bool_beta", 1000, false));

  ASSERT_TRUE(waitForFutureReady(executor, alpha_future));
  ASSERT_TRUE(waitForFutureReady(executor, beta_future));

  const auto alpha_result = alpha_future.get();
  EXPECT_EQ(alpha_result.name, "/test_set_bool_alpha");
  const auto alpha_response = deserializeMessage<std_srvs::srv::SetBool::Response>(alpha_result.payload);
  EXPECT_TRUE(alpha_response.success);
  EXPECT_EQ(alpha_response.message, "alpha");

  const auto beta_result = beta_future.get();
  EXPECT_EQ(beta_result.name, "/test_set_bool_beta");
  const auto beta_response = deserializeMessage<std_srvs::srv::SetBool::Response>(beta_result.payload);
  EXPECT_FALSE(beta_response.success);
  EXPECT_EQ(beta_response.message, "beta");

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, UsesDefaultAndExplicitTimeoutsWhenServiceUnavailable)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_timeout_node");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(caller_node);

  auto caller = makeServiceCaller(caller_node);

  {
    const auto start = std::chrono::steady_clock::now();
    auto future = caller.call("requester-1", makeSetBoolRequest("/nonexistent_service", 0));

    ASSERT_TRUE(waitForFutureReady(executor, future, std::chrono::seconds(4)));

    const auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
    EXPECT_GE(elapsed, std::chrono::milliseconds(kDefaultTimeoutMs) - kDefaultTimeoutSlack);
    EXPECT_LT(elapsed, std::chrono::milliseconds(kDefaultTimeoutMs) + kDefaultTimeoutUpperBoundSlack);
    EXPECT_EQ(expectRuntimeErrorMessage(future), "Service call timed out.");
  }

  {
    const auto start = std::chrono::steady_clock::now();
    auto future = caller.call("requester-1", makeSetBoolRequest("/nonexistent_service", 200));

    ASSERT_TRUE(waitForFutureReady(executor, future, std::chrono::seconds(3)));

    const auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
    EXPECT_GE(elapsed, kExplicitTimeoutLowerBound);
    EXPECT_LT(elapsed, kExplicitTimeoutUpperBound);
    EXPECT_EQ(expectRuntimeErrorMessage(future), "Service call timed out.");
  }

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, SpinOnceKeepsTheServiceDeadlineWhenAnotherTimerIsAlsoReady)
{
  auto node = std::make_shared<rclcpp::Node>("service_caller_competing_timer");
  auto caller = makeServiceCaller(node);
  rclcpp::TimerBase::SharedPtr timer;
  timer = node->create_wall_timer(std::chrono::milliseconds(1), [&timer]() { timer->cancel(); });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto pending = caller.call("requester", makeSetBoolRequest("/unavailable", 100));
  ASSERT_TRUE(test_support::waitUntil([&]() { return timer->is_ready(); }));

  const auto limit = std::chrono::steady_clock::now() + kShutdownCoordinationTimeout;
  while (pending.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready &&
         std::chrono::steady_clock::now() < limit)
  {
    executor.spin_once(std::chrono::milliseconds(50));
  }
  EXPECT_TRUE(timer->is_canceled());
  ASSERT_EQ(pending.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
  EXPECT_EQ(expectRuntimeErrorMessage(pending), "Service call timed out.");
}

TEST_F(RosServiceCallerTest, UsesTheConfiguredDefaultTimeoutForRequestsWithoutOne)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_configured_timeout_node");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(caller_node);

  constexpr auto kConfiguredTimeout = std::chrono::milliseconds(400);
  auto caller = makeServiceCaller(caller_node, kConfiguredTimeout);

  for (const int timeout_ms : {0, -5}) {
    const auto start = std::chrono::steady_clock::now();
    auto future = caller.call("requester-1", makeSetBoolRequest("/nonexistent_service", timeout_ms));

    ASSERT_TRUE(waitForFutureReady(executor, future, std::chrono::seconds(3)));

    const auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
    EXPECT_GE(elapsed, kConfiguredTimeout - kDefaultTimeoutSlack);
    EXPECT_LT(elapsed, std::chrono::milliseconds(kDefaultTimeoutMs));
    EXPECT_EQ(expectRuntimeErrorMessage(future), "Service call timed out.");
  }

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, ReleasesRequesterIdentityInflightQuotaWhenRequestBuildFails)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_build_failure_node");

  auto caller = makeServiceCaller(caller_node);

  const auto request = makeSetBoolRequest("/blocked_service", kStandardRequestTimeoutMs);
  saturateInflightQuota(caller, "requester-1", request, kMaxInflightPerRequester - 1);

  ServiceCallRequest malformed_request = request;
  malformed_request.payload = rclcpp::SerializedMessage();
  auto malformed_future = caller.call("requester-1", malformed_request);
  const std::string malformed_error = expectRuntimeErrorMessage(malformed_future);
  EXPECT_NE(malformed_error.find("Failed to build service request:"), std::string::npos);

  expectReleasedInflightSlot(caller, "requester-1", request);

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, ReleasesRequesterIdentityInflightQuotaWhenCallSettlesByResponse)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_response_release_node");
  auto server_node = std::make_shared<rclcpp::Node>("service_server_response_release_node");

  auto service = server_node->create_service<std_srvs::srv::SetBool>(
    "/release_response",
    [](const std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr response) {
      response->success = true;
      response->message = "released";
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(caller_node);
  executor.add_node(server_node);

  ASSERT_TRUE(waitForService(executor, *caller_node, "/release_response"));

  auto caller = makeServiceCaller(caller_node);

  const auto holding_request = makeSetBoolRequest("/blocked_response_release", kStandardRequestTimeoutMs);
  saturateInflightQuota(caller, "requester-1", holding_request, kMaxInflightPerRequester - 1);

  auto settled_future = caller.call("requester-1", makeSetBoolRequest("/release_response", kResponseSettleTimeoutMs));

  ASSERT_TRUE(waitForFutureReady(executor, settled_future));
  (void)settled_future.get();

  expectReleasedInflightSlot(caller, "requester-1", holding_request);

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, ReleasesRequesterIdentityInflightQuotaWhenCallTimesOut)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_timeout_release_node");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(caller_node);

  auto caller = makeServiceCaller(caller_node);

  const auto holding_request = makeSetBoolRequest("/blocked_timeout_release", kStandardRequestTimeoutMs);
  saturateInflightQuota(caller, "requester-1", holding_request, kMaxInflightPerRequester - 1);

  auto settled_future = caller.call("requester-1", makeSetBoolRequest("/timed_out_release", 200));

  ASSERT_TRUE(waitForFutureReady(executor, settled_future, std::chrono::seconds(3)));

  EXPECT_EQ(expectRuntimeErrorMessage(settled_future), "Service call timed out.");

  expectReleasedInflightSlot(caller, "requester-1", holding_request);

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, TimesOutWhenALateResponseIsQueuedBeforeTheExecutorResumes)
{
  auto caller_node = std::make_shared<rclcpp::Node>("paused_caller");
  auto server_node = std::make_shared<rclcpp::Node>("late_server");
  bool served = false;
  auto service = server_node->create_service<std_srvs::srv::SetBool>(
    "/queued_late_response",
    [&served](std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr) {
      served = true;
    });
  rclcpp::executors::SingleThreadedExecutor server_executor;
  server_executor.add_node(server_node);
  ASSERT_TRUE(waitForService(server_executor, *caller_node, "/queued_late_response"));

  const rcl_client_t * client = nullptr;
  RosServiceCaller caller(
    caller_node->get_node_base_interface(),
    caller_node->get_node_graph_interface(),
    caller_node->get_node_waitables_interface(),
    RosServiceCaller::kDefaultTimeout,
    [&client](const auto * handle, const void * request, std::int64_t * sequence_number) {
      client = handle;
      return rcl_send_request(handle, request, sequence_number);
    });
  const auto request = makeSetBoolRequest("/queued_late_response", 50);
  auto future = caller.call("requester", request);
  ASSERT_NE(client, nullptr);
  std::this_thread::sleep_for(*request.timeout);
  ASSERT_TRUE(test_support::spinUntil(server_executor, [&]() { return served; }));

  // Observe the queued reply without consuming it or running the caller's deadline timer.
  auto wait_set = rcl_get_zero_initialized_wait_set();
  const auto context = caller_node->get_node_base_interface()->get_context()->get_rcl_context();
  ASSERT_EQ(rcl_wait_set_init(&wait_set, 0, 0, 0, 1, 0, 0, context.get(), rcl_get_default_allocator()), RCL_RET_OK);
  const ScopeExit cleanup([&]() { EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK); });
  ASSERT_EQ(rcl_wait_set_add_client(&wait_set, client, nullptr), RCL_RET_OK);
  ASSERT_EQ(rcl_wait(&wait_set, std::chrono::nanoseconds(kSpinTimeout).count()), RCL_RET_OK);
  ASSERT_EQ(wait_set.clients[0], client);
  expectFuturePending(future);

  rclcpp::executors::SingleThreadedExecutor caller_executor;
  caller_executor.add_node(caller_node);
  ASSERT_TRUE(waitForFutureReady(caller_executor, future));
  EXPECT_EQ(expectRuntimeErrorMessage(future), "Service call timed out.");
}

TEST_F(RosServiceCallerTest, DropsLateTimedOutResponseBeforeSettlingLaterCallOnSameService)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_late_timeout_drop_node");
  auto server_node = std::make_shared<rclcpp::Node>("service_server_late_timeout_drop_node");

  auto first_request_started = std::make_shared<std::promise<void>>();
  auto first_request_started_future = first_request_started->get_future();
  auto release_first_response = std::make_shared<std::promise<void>>();
  auto release_first_response_future = release_first_response->get_future().share();
  auto second_request_started = std::make_shared<std::promise<void>>();
  auto second_request_started_future = second_request_started->get_future();
  auto release_second_response = std::make_shared<std::promise<void>>();
  auto release_second_response_future = release_second_response->get_future().share();
  auto first_request_observed = std::make_shared<std::atomic<bool>>(false);
  auto second_request_observed = std::make_shared<std::atomic<bool>>(false);

  auto service = server_node->create_service<std_srvs::srv::SetBool>(
    "/late_timeout_drop",
    [first_request_started,
     release_first_response_future,
     second_request_started,
     release_second_response_future,
     first_request_observed,
     second_request_observed](
      const std_srvs::srv::SetBool::Request::SharedPtr request, std_srvs::srv::SetBool::Response::SharedPtr response) {
      if (request->data) {
        bool expected = false;
        if (first_request_observed->compare_exchange_strong(expected, true, std::memory_order_relaxed)) {
          first_request_started->set_value();
        }
        release_first_response_future.wait();
      } else {
        bool expected = false;
        if (second_request_observed->compare_exchange_strong(expected, true, std::memory_order_relaxed)) {
          second_request_started->set_value();
        }
        release_second_response_future.wait();
      }

      response->success = request->data;
      response->message = "completed";
    });
  (void)service;

  rclcpp::executors::SingleThreadedExecutor caller_executor;
  caller_executor.add_node(caller_node);

  rclcpp::executors::SingleThreadedExecutor server_executor;
  server_executor.add_node(server_node);

  ASSERT_TRUE(waitForService(caller_executor, *caller_node, "/late_timeout_drop"));

  auto caller = makeServiceCaller(caller_node);

  std::thread caller_spin_thread([&caller_executor]() { caller_executor.spin(); });
  std::thread server_spin_thread([&server_executor]() { server_executor.spin(); });

  bool first_response_released = false;
  bool second_response_released = false;
  const auto release_first_callback = [&]() {
    if (first_response_released) {
      return;
    }
    first_response_released = true;
    release_first_response->set_value();
  };
  const auto release_second_callback = [&]() {
    if (second_response_released) {
      return;
    }
    second_response_released = true;
    release_second_response->set_value();
  };

  auto first_future = caller.call("requester-1", makeSetBoolRequest("/late_timeout_drop", 100));

  ASSERT_EQ(first_request_started_future.wait_for(kShutdownCoordinationTimeout), std::future_status::ready);
  ASSERT_TRUE(test_support::waitUntil(
    [&]() { return first_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; },
    std::chrono::seconds(3)));
  EXPECT_EQ(expectRuntimeErrorMessage(first_future), "Service call timed out.");

  auto second_future =
    caller.call("requester-1", makeSetBoolRequest("/late_timeout_drop", kResponseSettleTimeoutMs, false));

  release_first_callback();

  ASSERT_EQ(second_request_started_future.wait_for(kShutdownCoordinationTimeout), std::future_status::ready);
  EXPECT_EQ(second_future.wait_for(std::chrono::milliseconds(200)), std::future_status::timeout);

  release_second_callback();

  ASSERT_TRUE(test_support::waitUntil(
    [&]() { return second_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; },
    std::chrono::seconds(3)));
  const auto second_result = second_future.get();
  const auto second_response = deserializeMessage<std_srvs::srv::SetBool::Response>(second_result.payload);
  EXPECT_FALSE(second_response.success);
  EXPECT_EQ(second_response.message, "completed");

  release_first_callback();
  release_second_callback();
  caller.shutdown();
  caller_executor.cancel();
  server_executor.cancel();
  caller_spin_thread.join();
  server_spin_thread.join();
}

TEST_F(RosServiceCallerTest, CancelForRequesterOnlySettlesMatchingCalls)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_scoped_disconnect_node");

  auto caller = makeServiceCaller(caller_node);

  const auto request = makeSetBoolRequest("/scoped_disconnect_release", kStandardRequestTimeoutMs);

  std::vector<std::future<RosServiceCaller::Response>> requester_one_futures;
  for (int i = 0; i < kMaxInflightPerRequester; ++i) {
    requester_one_futures.push_back(caller.call("requester-1", request));
  }
  auto requester_two_future = caller.call("requester-2", request);

  caller.cancelForRequester("requester-1");

  for (auto & requester_one_future : requester_one_futures) {
    EXPECT_EQ(expectRuntimeErrorMessage(requester_one_future), "Requester identity disconnected.");
  }

  saturateInflightQuota(caller, "requester-1", request);
  auto requester_one_overflow_future = caller.call("requester-1", request);
  EXPECT_EQ(expectRuntimeErrorMessage(requester_one_overflow_future), "Requester identity service call limit reached.");

  saturateInflightQuota(caller, "requester-2", request, kMaxInflightPerRequester - 1);
  auto requester_two_overflow_future = caller.call("requester-2", request);
  EXPECT_EQ(expectRuntimeErrorMessage(requester_two_overflow_future), "Requester identity service call limit reached.");

  caller.shutdown();
}

struct BlockingDispatch
{
  class BlockingNodeBase final : public rclcpp::node_interfaces::NodeBase
  {
  public:
    using NodeBase::get_shared_rcl_node_handle;

    BlockingNodeBase()
    : NodeBase(
        "ros_service_caller_blocking_client_node",
        "",
        rclcpp::contexts::get_global_default_context(),
        rcl_node_get_default_options(),
        false,
        {})  // Topic statistics on older ROS versions, default callback group on Rolling.
    {}

    std::shared_ptr<rcl_node_t> get_shared_rcl_node_handle() override
    {
      if (on_create) {
        std::exchange(on_create, nullptr)();
      }
      return NodeBase::get_shared_rcl_node_handle();
    }

    std::function<void()> on_create;
  };

  std::shared_ptr<BlockingNodeBase> base = std::make_shared<BlockingNodeBase>();
  std::function<void()> on_send;
  int sent = 0;
  RosServiceCaller caller{
    base,
    std::make_shared<rclcpp::node_interfaces::NodeGraph>(base.get()),
    std::make_shared<rclcpp::node_interfaces::NodeWaitables>(base.get()),
    RosServiceCaller::kDefaultTimeout,
    [this](const auto * client, const void * request, std::int64_t * sequence_number) {
      ++sent;
      const auto result = rcl_send_request(client, request, sequence_number);
      if (on_send) {
        std::exchange(on_send, nullptr)();
      }
      return result;
    }};
};

TEST_F(RosServiceCallerTest, DefersRepeatedServiceWakesUntilTheCallbackGroupIsFree)
{
  BlockingDispatch dispatch;
  auto group = dispatch.base->get_default_callback_group();
  auto waitable = group->find_waitable_ptrs_if([](const auto &) { return true; });
  ASSERT_NE(waitable, nullptr);
  rclcpp::WaitSet wait_set;
  // An executor also has its own interrupt guard, even when the group is busy.
  auto interrupt = std::make_shared<rclcpp::GuardCondition>();
  wait_set.add_guard_condition(interrupt);
  wait_set.add_waitable(waitable);

  auto pending = dispatch.caller.call("requester", makeSetBoolRequest("/unavailable", kStandardRequestTimeoutMs));
  expectFuturePending(pending);
  const auto poll = [&]() { return wait_set.wait(std::chrono::nanoseconds(0)).kind(); };
  EXPECT_EQ(poll(), rclcpp::WaitResultKind::Ready);

  // A different callback takes the group before the service refresh can execute.
  group->can_be_taken_from() = false;
  EXPECT_EQ(poll(), rclcpp::WaitResultKind::Timeout);

  group->can_be_taken_from() = true;
  EXPECT_EQ(poll(), rclcpp::WaitResultKind::Ready);
}

TEST_F(RosServiceCallerTest, OtherClientsAndTheExecutorProgressWhileASendAwaitsRegistration)
{
  ASSERT_TRUE(test_support::finishesWithin(3 * kSpinTimeout, []() {
    BlockingDispatch dispatch;
    auto server = std::make_shared<rclcpp::Node>("independent_service_server");
    auto alpha = server->create_service<std_srvs::srv::SetBool>(
      "/alpha", [](std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr) {});
    int beta_requests = 0;
    auto beta = server->create_service<std_srvs::srv::SetBool>(
      "/beta",
      [&beta_requests](std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr) {
        ++beta_requests;
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(dispatch.base);
    executor.add_node(server);

    // Put beta in the wait set before pausing its next send with a reply on the way.
    const auto beta_request = makeSetBoolRequest("/beta", kStandardRequestTimeoutMs);
    auto warmup = dispatch.caller.call("beta", beta_request);
    ASSERT_TRUE(waitForFutureReady(executor, warmup));
    ASSERT_NO_THROW(warmup.get());

    const auto alpha_request = makeSetBoolRequest("/alpha", kStandardRequestTimeoutMs);
    auto pending = dispatch.caller.call("alpha", alpha_request);
    auto expiring = dispatch.caller.call("alpha", makeSetBoolRequest("/unavailable", 100));
    std::future<void> progress;
    dispatch.on_send = [&]() {
      progress = std::async(std::launch::async, [&]() {
        ASSERT_TRUE(waitForFutureReady(executor, pending));
        EXPECT_NO_THROW(pending.get());
        ASSERT_TRUE(waitForFutureReady(executor, expiring));
        EXPECT_EQ(expectRuntimeErrorMessage(expiring), "Service call timed out.");
        auto next = dispatch.caller.call("alpha", alpha_request);
        ASSERT_TRUE(waitForFutureReady(executor, next));
        EXPECT_NO_THROW(next.get());
        ASSERT_TRUE(
          test_support::spinUntil(executor, [&]() { return beta_requests == 2; }, kShutdownCoordinationTimeout / 2));
      });
      EXPECT_EQ(progress.wait_for(kShutdownCoordinationTimeout), std::future_status::ready);
    };
    auto sending = dispatch.caller.call("beta", beta_request);
    ASSERT_TRUE(progress.valid());
    progress.get();
    ASSERT_TRUE(waitForFutureReady(executor, sending));
    EXPECT_NO_THROW(sending.get());
  }));
}

void expectDisconnectDuringDispatch(
  BlockingDispatch & dispatch, std::function<void()> & pause_dispatch, int expected_sends)
{
  auto & caller = dispatch.caller;
  auto pending = caller.call("requester-1", makeSetBoolRequest("/pending", kStandardRequestTimeoutMs));
  expectFuturePending(pending);

  std::promise<void> paused;
  std::promise<void> release;
  pause_dispatch = [&paused, resume = release.get_future().share()]() {
    paused.set_value();
    EXPECT_EQ(resume.wait_for(kSpinTimeout), std::future_status::ready);
  };
  const auto request = makeSetBoolRequest("/new_client", kStandardRequestTimeoutMs);
  auto sending = std::async(std::launch::async, [&]() { return caller.call("requester-2", request); });
  EXPECT_EQ(paused.get_future().wait_for(kShutdownCoordinationTimeout), std::future_status::ready);
  auto disconnect = std::async(std::launch::async, [&caller]() {
    caller.cancelForRequester("requester-1");
    caller.cancelForRequester("requester-2");
  });
  const auto disconnected = disconnect.wait_for(kShutdownCoordinationTimeout);
  const auto settled = pending.wait_for(std::chrono::milliseconds(0));
  release.set_value();
  disconnect.get();
  auto interrupted = sending.get();
  pause_dispatch = nullptr;
  EXPECT_EQ(dispatch.sent, expected_sends);
  EXPECT_EQ(disconnected, std::future_status::ready);
  ASSERT_EQ(settled, std::future_status::ready);
  EXPECT_EQ(expectRuntimeErrorMessage(pending), "Requester identity disconnected.");
  ASSERT_EQ(interrupted.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
  EXPECT_EQ(expectRuntimeErrorMessage(interrupted), "Requester identity disconnected.");

  saturateInflightQuota(caller, "requester-2", request, kMaxInflightPerRequester - 1);
  expectReleasedInflightSlot(caller, "requester-2", request);
}

TEST_F(RosServiceCallerTest, DisconnectSettlesInflightCallWhileAnotherClientIsBeingCreated)
{
  ASSERT_TRUE(test_support::finishesWithin(2 * kSpinTimeout + kShutdownCoordinationTimeout, []() {
    BlockingDispatch dispatch;
    expectDisconnectDuringDispatch(dispatch, dispatch.base->on_create, 1);  // Only requester-1 reached ROS.
  }));
}

TEST_F(RosServiceCallerTest, DisconnectSettlesInflightCallWhileAnotherRequestIsBeingSent)
{
  ASSERT_TRUE(test_support::finishesWithin(2 * kSpinTimeout + kShutdownCoordinationTimeout, []() {
    BlockingDispatch dispatch;
    expectDisconnectDuringDispatch(dispatch, dispatch.on_send, 2);
  }));
}

void expectShutdownDuringDispatch(
  RosServiceCaller & caller, std::function<void()> & pause_dispatch, const char * expected_error)
{
  auto pending = caller.call("requester-1", makeSetBoolRequest("/pending", kStandardRequestTimeoutMs));
  expectFuturePending(pending);

  std::future<void> shutdown;
  auto settled = std::future_status::timeout;
  pause_dispatch = [&]() {
    shutdown = std::async(std::launch::async, [&caller]() { caller.shutdown(); });
    // The first call settles once shutdown has closed admission. Only then resume dispatch.
    settled = pending.wait_for(kShutdownCoordinationTimeout);
  };
  auto interrupted = caller.call("requester-2", makeSetBoolRequest("/new_client", kStandardRequestTimeoutMs));
  ASSERT_TRUE(shutdown.valid());
  shutdown.get();

  ASSERT_EQ(settled, std::future_status::ready);
  EXPECT_EQ(expectRuntimeErrorMessage(pending), "Service caller shut down.");
  ASSERT_EQ(interrupted.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
  EXPECT_EQ(expectRuntimeErrorMessage(interrupted), expected_error);
}

TEST_F(RosServiceCallerTest, ShutdownPreventsDispatchWhileAnotherClientIsBeingCreated)
{
  ASSERT_TRUE(test_support::finishesWithin(kSpinTimeout, []() {
    BlockingDispatch dispatch;
    expectShutdownDuringDispatch(dispatch.caller, dispatch.base->on_create, "Service caller is shut down.");
    EXPECT_EQ(dispatch.sent, 1);
  }));
}

TEST_F(RosServiceCallerTest, ShutdownSettlesAnAlreadySentRequestBeforeItCanRegisterForAResponse)
{
  ASSERT_TRUE(test_support::finishesWithin(kSpinTimeout, []() {
    BlockingDispatch dispatch;
    expectShutdownDuringDispatch(dispatch.caller, dispatch.on_send, "Service caller shut down.");
    EXPECT_EQ(dispatch.sent, 2);
  }));
}

TEST_F(RosServiceCallerTest, DisconnectDuringTypeLookupPreventsDispatch)
{
  class DisconnectingGraph final : public rclcpp::node_interfaces::NodeGraph
  {
  public:
    using NodeGraph::NodeGraph;

    std::map<std::string, std::vector<std::string>> get_service_names_and_types() const override
    {
      on_lookup();
      return NodeGraph::get_service_names_and_types();
    }

    std::function<void()> on_lookup;
  };

  // Cancel at the exact point where the graph lookup is outstanding, without racing a timer.
  ASSERT_TRUE(test_support::finishesWithin(2 * kSpinTimeout + kShutdownCoordinationTimeout, []() {
    auto node = std::make_shared<rclcpp::Node>("ros_service_caller_lookup_disconnect_node");
    const std::string name = "/disconnect_during_lookup";
    std::vector<bool> received;
    auto service = node->create_service<std_srvs::srv::SetBool>(
      name,
      [&received](
        const std_srvs::srv::SetBool::Request::SharedPtr request, std_srvs::srv::SetBool::Response::SharedPtr) {
        received.push_back(request->data);
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    ASSERT_TRUE(waitForService(executor, *node, name));

    auto graph = std::make_shared<DisconnectingGraph>(node->get_node_base_interface().get());
    RosServiceCaller caller(node->get_node_base_interface(), graph, node->get_node_waitables_interface());
    graph->on_lookup = [&caller]() { caller.cancelForRequester("requester-1"); };
    auto cancelled =
      caller.call("requester-1", makeSetBoolRequest(name, kStandardRequestTimeoutMs, std::nullopt, true));
    ASSERT_EQ(cancelled.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(expectRuntimeErrorMessage(cancelled), "Requester identity disconnected.");

    auto other = caller.call("requester-2", makeSetBoolRequest(name, kStandardRequestTimeoutMs, std::nullopt, false));
    ASSERT_TRUE(waitForFutureReady(executor, other));
    EXPECT_NO_THROW(other.get());
    EXPECT_EQ(received, std::vector<bool>{false});
  }));
}

TEST_F(RosServiceCallerTest, RejectsEmptyRequesterIdentity)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_empty_requester_node");

  auto caller = makeServiceCaller(caller_node);

  auto anonymous_future = caller.call("", makeSetBoolRequest("/blocked_service", kStandardRequestTimeoutMs));
  ASSERT_EQ(anonymous_future.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
  EXPECT_EQ(expectInvalidArgumentMessage(anonymous_future), "requester_identity is required");

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, LogsHostileClientServiceNameAndInterfaceTypeAsQuotedEscapedValues)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_hostile_log_node");
  auto caller = makeServiceCaller(caller_node);
  const auto request = makeSetBoolRequest("bad\"service\nx", kStandardRequestTimeoutMs, std::string("bad\"type\nx"));

  test_support::ScopedLogCapture logs;
  auto future = caller.call("requester-1", request);
  ASSERT_EQ(future.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
  EXPECT_THROW(future.get(), std::runtime_error);

  EXPECT_EQ(
    logs.countLines(
      {"event=service_call_failed",
       " reason=start_failed",
       " service=\"bad\\\"service\\nx\"",
       " interface_type=\"bad\\\"type\\nx\"",
       " requester_identity=requester-1"}),
    1U);
  EXPECT_EQ(logs.countLines({"bad\"service"}), 0U);
  EXPECT_EQ(logs.countLines({"bad\"type"}), 0U);

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, ResolvesServiceTypeFromGraph)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_resolve_node");
  auto server_node = std::make_shared<rclcpp::Node>("service_server_resolve_node");

  auto service = server_node->create_service<std_srvs::srv::SetBool>(
    "/resolve_test",
    [](const std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr response) {
      response->success = true;
      response->message = "resolved";
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(caller_node);
  executor.add_node(server_node);

  ASSERT_TRUE(waitForService(executor, *caller_node, "/resolve_test"));

  auto caller = makeServiceCaller(caller_node);

  auto future =
    caller.call("requester-1", makeSetBoolRequest("/resolve_test", kResponseSettleTimeoutMs, std::nullopt, false));

  ASSERT_TRUE(waitForFutureReady(executor, future));

  const RosServiceCaller::Response result = future.get();
  EXPECT_EQ(result.interface_type, setBoolServiceType());
  const auto response = deserializeMessage<std_srvs::srv::SetBool::Response>(result.payload);
  EXPECT_TRUE(response.success);

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, RejectsUnresolvableServiceType)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_unresolvable_node");

  auto caller = makeServiceCaller(caller_node);

  ServiceCallRequest request = makeSetBoolRequest("/no_such_service", 100, std::nullopt, false);

  auto future = caller.call("requester-1", request);

  EXPECT_EQ(expectInvalidArgumentMessage(future), "No ROS types found for service '/no_such_service'.");

  caller.shutdown();
}

TEST_F(RosServiceCallerTest, RejectsCallAfterShutdown)
{
  auto caller_node = std::make_shared<rclcpp::Node>("ros_service_caller_post_shutdown_node");

  auto caller = makeServiceCaller(caller_node);

  caller.shutdown();

  auto future = caller.call("requester-1", makeSetBoolRequest("/any_service", 100));

  EXPECT_EQ(expectRuntimeErrorMessage(future), "Service caller is shut down.");
}

}  // namespace

}  // namespace livekit_ros2_bridge
