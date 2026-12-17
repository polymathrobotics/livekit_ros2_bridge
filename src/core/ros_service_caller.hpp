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

#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <string>

#include "protocol/services.hpp"
#include "rcl/client.h"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_waitables_interface.hpp"

namespace livekit_ros2_bridge
{

// Owns runtime-discovered ROS service clients and settles requests from a waitable.
class RosServiceCaller final
{
public:
  using Response = ServiceCallResponse;
  // Calls on different ROS clients can invoke this function concurrently.
  using SendRequest = std::function<rcl_ret_t(const rcl_client_t *, const void *, std::int64_t *)>;

  static constexpr std::chrono::milliseconds kDefaultTimeout{2000};

  // `default_timeout` applies to a request without a positive timeout.
  RosServiceCaller(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr waitables,
    std::chrono::milliseconds default_timeout = kDefaultTimeout,
    SendRequest send_request = rcl_send_request);

  ~RosServiceCaller();

  RosServiceCaller(const RosServiceCaller &) = delete;
  RosServiceCaller & operator=(const RosServiceCaller &) = delete;

  // `requester` scopes inflight quota and cancelForRequester().
  // Empty request.interface_type resolves from the ROS graph and must match one type.
  std::future<Response> call(const std::string & requester, const ServiceCallRequest & request);

  void cancelForRequester(const std::string & requester);

  // Rejects new calls, fails inflight calls and waits for pending dispatches.
  // Detaches the waitable and waits for its active entry points before clearing clients.
  void shutdown();

private:
  class Impl;

  std::unique_ptr<Impl> impl_;
};

}  // namespace livekit_ros2_bridge
