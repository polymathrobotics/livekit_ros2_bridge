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

#include <memory>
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

  // False means at least one method failed to register.
  bool registerRpcs(RoomConnection & connection);

  // Rejects new handler invocations before unregistering the methods.
  void beginShutdown() noexcept;

  // Waits for active registered handlers to finish.
  void waitForHandlers();

private:
  using HandlerMethod = std::optional<std::string> (RpcRouter::*)(const livekit::RpcInvocationData &);

  struct Method
  {
    const char * name;
    HandlerMethod handler;
  };

  static const Method kMethods[];

  bool registerHandler(RoomConnection & connection, const Method & method);
  void unregisterRpcs() noexcept;

  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph_;
  // Registered callbacks must not depend on caller-owned config.
  AccessPolicy policy_;
  // Borrowed by registered callbacks; must outlive this router.
  RosServiceCaller & caller_;
  SubscriptionLeaseManager & lease_manager_;
  // The SDK can retain a handler past this router's lifetime. Each copy owns the gate.
  const std::shared_ptr<CallbackGate> handler_gate_ = std::make_shared<CallbackGate>();
  // Borrowed only for unregistration; must outlive beginShutdown()/destruction.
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
