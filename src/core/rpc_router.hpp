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

#include <optional>
#include <string>
#include <vector>

#include "core/access_policy.hpp"
#include "core/room_connection.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "utils/callback_gate.hpp"

namespace livekit_ros2_bridge
{

class RosServiceCaller;
class SubscriptionLeaseManager;

// What lkros.capability advertises; derived from configuration.
struct CapabilityFeatures
{
  bool audio_output_enabled = false;
  // Configured other-audio source ids, in configured order.
  std::vector<std::string> audio_other_ids;
  // Configured other-video source ids, in configured order.
  std::vector<std::string> video_other_ids;
};

class RpcRouter
{
public:
  RpcRouter(
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    const AccessPolicy & policy,
    RosServiceCaller & caller,
    SubscriptionLeaseManager & lease_manager,
    CapabilityFeatures features = {});
  ~RpcRouter();

  RpcRouter(const RpcRouter &) = delete;
  RpcRouter & operator=(const RpcRouter &) = delete;
  RpcRouter(RpcRouter &&) = delete;
  RpcRouter & operator=(RpcRouter &&) = delete;

  // Handlers borrow this router until unregistration/destruction; false means any method failed.
  bool registerRpcs(RoomConnection & connection);

  // Idempotently unregisters methods from the most recent connection.
  void unregisterRpcs() noexcept;

  // Idempotently unregisters methods and rejects new handler invocations.
  void beginShutdown() noexcept;

  // Waits for active registered handlers to finish.
  void waitForHandlers();

private:
  using HandlerMethod = std::optional<std::string> (RpcRouter::*)(const livekit::RpcInvocationData &);

  bool registerHandler(RoomConnection & connection, const char * method, HandlerMethod handler);
  std::optional<std::string> runHandler(HandlerMethod handler, const livekit::RpcInvocationData & invocation);

  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph_;
  // Registered callbacks must not depend on caller-owned config.
  AccessPolicy policy_;
  // Borrowed by registered callbacks; must outlive this router.
  RosServiceCaller & caller_;
  SubscriptionLeaseManager & lease_manager_;
  // Gates registered handler invocations and drains them on shutdown.
  CallbackGate handler_gate_;
  // Borrowed only for unregistration; must outlive unregisterRpcs()/destruction.
  RoomConnection * registered_connection_ = nullptr;

  std::optional<std::string> callService(const livekit::RpcInvocationData & invocation);
  std::optional<std::string> showInterfaces(const livekit::RpcInvocationData & invocation);
  std::optional<std::string> listServices(const livekit::RpcInvocationData & invocation);
  std::optional<std::string> listTopics(const livekit::RpcInvocationData & invocation);
  std::optional<std::string> requestEchoOnce(const livekit::RpcInvocationData & invocation);
  std::optional<std::string> capability(const livekit::RpcInvocationData & invocation);

  CapabilityFeatures features_;
};

}  // namespace livekit_ros2_bridge
