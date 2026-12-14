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

#include "core/rpc_router.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <exception>
#include <future>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "core/ros_executor_queue.hpp"
#include "core/ros_service_caller.hpp"
#include "core/subscription_lease_manager.hpp"
#include "livekit/rpc_error.h"
#include "nlohmann/json.hpp"
#include "protocol/constants.hpp"
#include "protocol/echo_once_json.hpp"
#include "protocol/interfaces_json.hpp"
#include "protocol/resources.hpp"
#include "protocol/resources_json.hpp"
#include "protocol/services_json.hpp"
#include "protocol/validation_error.hpp"
#include "rclcpp/logging.hpp"
#include "ros_interfaces/definition_lookup.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"

namespace livekit_ros2_bridge
{

namespace
{

const auto kLogger = rclcpp::get_logger("livekit_ros2_bridge.rpc_router");

constexpr std::array<const char *, 6> kMethods{
  protocol::kCallServiceMethod,
  protocol::kShowInterfaceMethod,
  protocol::kListServicesMethod,
  protocol::kListTopicsMethod,
  protocol::kTopicEchoOnceMethod,
  protocol::kCapabilityMethod,
};

constexpr auto kLogThrottle = std::chrono::seconds(5);

// Shared by every router; a stuck executor makes all pending requests time out together.
EventThrottle executor_busy_log_throttle{kLogThrottle};

// Thrown when the ROS executor did not answer in time; it maps to an internal RPC error.
class ExecutorBusyError : public std::runtime_error
{
public:
  ExecutorBusyError()
  : std::runtime_error("Bridge is busy, try again shortly.")
  {}
};

// Runs work on the ROS executor and waits at most `limit` for its answer. Whichever side claims the
// work first wins: if the wait ends first, the executor skips the work when it finally runs it.
// Work that had already started is not undone and its result is dropped.
template <typename WorkT>
auto submitAbandonable(RosExecutorQueue & queue, std::chrono::milliseconds limit, WorkT work)
{
  auto claimed = std::make_shared<std::atomic<bool>>(false);
  auto future = queue.submit([claimed, work = std::move(work)]() mutable {
    if (claimed->exchange(true)) {
      throw ExecutorBusyError();
    }
    return work();
  });

  if (future.wait_for(limit) != std::future_status::ready) {
    claimed->exchange(true);
    throw ExecutorBusyError();
  }

  return future.get();
}

void logExecutorBusy(
  const char * method, const livekit::RpcInvocationData & invocation, std::optional<std::string_view> service)
{
  const std::size_t pending = executor_busy_log_throttle.record();
  if (pending == 0U) {
    return;
  }

  LogEvent event(kLogger, "rpc_executor_busy");
  event.field("method", method)
    .fieldOr("request_id", invocation.request_id)
    .fieldOr("requester_identity", invocation.caller_identity);
  if (service) {
    event.fieldOr("service", *service);
  }
  event.field("count", pending).warn();
}

[[noreturn]] void throwRpcError(
  const char * method,
  const livekit::RpcInvocationData & invocation,
  const std::exception & exc,
  std::optional<std::string_view> service = std::nullopt)
{
  if (dynamic_cast<const ExecutorBusyError *>(&exc) != nullptr) {
    logExecutorBusy(method, invocation, service);
    throw livekit::RpcError(protocol::kInternalRpcCode, exc.what());
  }

  // Payload/range validation maps to invalid_request; arbitrary exceptions become internal.
  const bool invalid_request = dynamic_cast<const std::invalid_argument *>(&exc) != nullptr ||
                               dynamic_cast<const std::out_of_range *>(&exc) != nullptr;
  const auto code = invalid_request ? protocol::kInvalidRequestRpcCode : protocol::kInternalRpcCode;
  const bool internal = code == protocol::kInternalRpcCode;
  LogEvent event(kLogger, internal ? "rpc_request_failed" : "rpc_request_rejected");
  event.field("method", method)
    .fieldOr("request_id", invocation.request_id)
    .fieldOr("requester_identity", invocation.caller_identity);
  if (!internal) {
    event.field("reason", "invalid_request");
  }
  const auto * validation = dynamic_cast<const protocol::ValidationError *>(&exc);
  if (validation != nullptr) {
    event.field("request_field", validation->field());
  }

  if (service) {
    event.fieldOr("service", *service);
  }
  event.fieldQuoted("error", exc.what());

  if (internal) {
    event.error();
  } else {
    event.warn();
  }

  throw livekit::RpcError(code, exc.what());
}

ResourceTypesByName filterResources(
  const ResourceTypesByName & resources,
  const AccessPolicy & policy,
  AccessOperation operation,
  const ResourceListRequest & request)
{
  ResourceTypesByName filtered;

  for (const auto & [name, types] : resources) {
    // The RPC schema exposes one interface type per resource; omit ambiguous ROS resources.
    if (types.size() != 1U) {
      continue;
    }
    if (!policy.allows(operation, name)) {
      continue;
    }
    const auto & type = types.front();
    if (request.query) {
      const auto & query = *request.query;
      if (name.find(query) == std::string::npos && type.find(query) == std::string::npos) {
        continue;
      }
    }

    filtered.emplace(name, ResourceTypesByName::mapped_type{type});
    // Limit after policy/query filtering; denied resources do not consume capacity.
    if (request.limit && filtered.size() >= *request.limit) {
      break;
    }
  }

  return filtered;
}

template <typename HandlerT>
std::optional<std::string> withCallerIdentity(
  const char * method, const livekit::RpcInvocationData & invocation, HandlerT handler)
{
  // Reject anonymous callers before parsing; validation details must not leak.
  if (invocation.caller_identity.empty()) {
    LogEvent(kLogger, "rpc_request_rejected")
      .field("method", method)
      .fieldOr("request_id", invocation.request_id)
      .fieldOr("requester_identity", invocation.caller_identity)
      .field("reason", "unauthorized")
      .warn();
    throw livekit::RpcError(protocol::kUnauthorizedRpcCode, "caller_identity is required for this RPC");
  }

  try {
    return handler();
  } catch (const livekit::RpcError &) {
    throw;
  } catch (const std::exception & exc) {
    throwRpcError(method, invocation, exc);
  }
}

}  // namespace

RpcRouter::RpcRouter(
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
  const AccessPolicy & policy,
  RosExecutorQueue & queue,
  RosServiceCaller & caller,
  SubscriptionLeaseManager & lease_manager,
  CapabilityFeatures features,
  std::chrono::milliseconds executor_wait_limit)
: graph_(std::move(graph))
, policy_(policy)
, queue_(queue)
, caller_(caller)
, lease_manager_(lease_manager)
, features_(std::move(features))
, executor_wait_limit_(executor_wait_limit)
{}

RpcRouter::~RpcRouter()
{
  unregisterRpcs();
}

bool RpcRouter::registerRpcs(RoomConnection & connection)
{
  registered_connection_ = &connection;
  bool all_registered = true;

  // Registration is best-effort rather than transactional so one failure does
  // not hide other methods that can still be served on this connection.
  all_registered = connection.registerRpc(
                     protocol::kCallServiceMethod,
                     [this](const livekit::RpcInvocationData & invocation) { return callService(invocation); }) &&
                   all_registered;
  all_registered = connection.registerRpc(
                     protocol::kShowInterfaceMethod,
                     [this](const livekit::RpcInvocationData & invocation) { return showInterfaces(invocation); }) &&
                   all_registered;
  all_registered = connection.registerRpc(
                     protocol::kListServicesMethod,
                     [this](const livekit::RpcInvocationData & invocation) { return listServices(invocation); }) &&
                   all_registered;
  all_registered = connection.registerRpc(
                     protocol::kListTopicsMethod,
                     [this](const livekit::RpcInvocationData & invocation) { return listTopics(invocation); }) &&
                   all_registered;
  all_registered = connection.registerRpc(
                     protocol::kTopicEchoOnceMethod,
                     [this](const livekit::RpcInvocationData & invocation) { return requestEchoOnce(invocation); }) &&
                   all_registered;
  all_registered = connection.registerRpc(
                     protocol::kCapabilityMethod,
                     [this](const livekit::RpcInvocationData & invocation) { return capability(invocation); }) &&
                   all_registered;

  return all_registered;
}

void RpcRouter::unregisterRpcs() noexcept
{
  if (registered_connection_ == nullptr) {
    return;
  }

  RoomConnection & connection = *registered_connection_;
  registered_connection_ = nullptr;

  for (const char * method : kMethods) {
    (void)connection.unregisterRpc(method);
  }
}

std::optional<std::string> RpcRouter::callService(const livekit::RpcInvocationData & invocation)
{
  return withCallerIdentity(protocol::kCallServiceMethod, invocation, [this, &invocation]() {
    auto request = protocol::services::parse(invocation.payload);

    if (!policy_.allows(AccessOperation::CallService, request.name)) {
      LogEvent(kLogger, "rpc_request_rejected")
        .field("method", protocol::kCallServiceMethod)
        .fieldOr("request_id", invocation.request_id)
        .fieldOr("requester_identity", invocation.caller_identity)
        .field("reason", "forbidden")
        .fieldOr("service", request.name)
        .warn();
      throw livekit::RpcError(protocol::kForbiddenRpcCode, "ROS service '" + request.name + "' not permitted.");
    }

    // Keep the normalized service name available after request ownership moves to the executor.
    const std::string service = request.name;
    try {
      auto result_future = submitAbandonable(
        queue_,
        executor_wait_limit_,
        [this, requester_identity = invocation.caller_identity, request = std::move(request)]() {
          return caller_.call(requester_identity, request);
        });

      // This wait is bounded by the service-call timeout, not by executor_wait_limit_.
      return protocol::services::serialize(result_future.get());
    } catch (const std::exception & exc) {
      throwRpcError(protocol::kCallServiceMethod, invocation, exc, std::string_view(service));
    }
  });
}

std::optional<std::string> RpcRouter::showInterfaces(const livekit::RpcInvocationData & invocation)
{
  return withCallerIdentity(protocol::kShowInterfaceMethod, invocation, [&invocation]() {
    auto types = protocol::interfaces::parse(invocation.payload);

    // Preserve first-seen protocol order while deduplicating shared definitions.
    std::set<std::string> seen;
    std::vector<InterfaceDefinition> definitions;

    for (const auto & type : types) {
      for (auto & definition : ros_interfaces::lookupDefinitions(type)) {
        if (!seen.insert(definition.type).second) {
          continue;
        }
        definitions.push_back(std::move(definition));
      }
    }
    return protocol::interfaces::serialize(definitions);
  });
}

std::optional<std::string> RpcRouter::listServices(const livekit::RpcInvocationData & invocation)
{
  return withCallerIdentity(protocol::kListServicesMethod, invocation, [this, &invocation]() {
    auto request = protocol::resources::parse(invocation.payload);
    return protocol::resources::serializeServices(
      submitAbandonable(queue_, executor_wait_limit_, [this, request = std::move(request)]() {
        return filterResources(graph_->get_service_names_and_types(), policy_, AccessOperation::CallService, request);
      }));
  });
}

std::optional<std::string> RpcRouter::listTopics(const livekit::RpcInvocationData & invocation)
{
  return withCallerIdentity(protocol::kListTopicsMethod, invocation, [this, &invocation]() {
    auto request = protocol::resources::parse(invocation.payload);
    return protocol::resources::serializeTopics(
      submitAbandonable(queue_, executor_wait_limit_, [this, request = std::move(request)]() {
        return filterResources(graph_->get_topic_names_and_types(), policy_, AccessOperation::Subscribe, request);
      }));
  });
}

std::optional<std::string> RpcRouter::requestEchoOnce(const livekit::RpcInvocationData & invocation)
{
  return withCallerIdentity(protocol::kTopicEchoOnceMethod, invocation, [this, &invocation]() {
    // Parse rejects an unsupported `kind` and malformed payloads as validation errors.
    auto request = protocol::echo_once::parse(invocation.payload);

    // Caches are shared per topic, so the *requesting* identity's Subscribe permission must be
    // checked on every call — never inferred from "they already have a subscription/cache".
    if (!policy_.allows(AccessOperation::Subscribe, request.name)) {
      LogEvent(kLogger, "rpc_request_rejected")
        .field("method", protocol::kTopicEchoOnceMethod)
        .fieldOr("request_id", invocation.request_id)
        .fieldOr("requester_identity", invocation.caller_identity)
        .field("reason", "forbidden")
        .fieldOr("resource", request.name)
        .warn();
      throw livekit::RpcError(protocol::kForbiddenRpcCode, "ROS topic '" + request.name + "' not permitted.");
    }

    // The lookup + dispatch reads the shared subscription map, which the ROS executor owns, so it
    // runs there. The byte stream it may trigger is non-blocking, so the executor is never stuck on it.
    return protocol::echo_once::serialize(submitAbandonable(
      queue_,
      executor_wait_limit_,
      [this, kind = request.kind, name = request.name, requester_identity = invocation.caller_identity]() {
        return lease_manager_.dispatchEchoOnce(kind, name, requester_identity);
      }));
  });
}

std::optional<std::string> RpcRouter::capability(const livekit::RpcInvocationData & invocation)
{
  (void)invocation;
  // Features are configuration-derived: present if and only if configured.
  nlohmann::json features = nlohmann::json::object();
  if (features_.audio_output_enabled) {
    features["audio"]["out"]["track_name"] = protocol::kAudioOutTrackName;
  }
  if (!features_.audio_other_ids.empty()) {
    features["audio"]["other"]["ids"] = features_.audio_other_ids;
  }
  if (!features_.video_other_ids.empty()) {
    features["video"]["other"]["ids"] = features_.video_other_ids;
  }
  const nlohmann::json response = {
    {"features", features},
    {"v", protocol::kProtocolVersion},
  };
  return response.dump();
}

}  // namespace livekit_ros2_bridge
