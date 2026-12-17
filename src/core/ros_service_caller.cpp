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

#include "core/ros_service_caller.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rcl/client.h"
#include "rcl/error_handling.h"
#include "rcl/node.h"
#include "rcl/timer.h"
#include "rcl/wait.h"
#include "rclcpp/client.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/expand_topic_or_service_name.hpp"
#include "rclcpp/guard_condition.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp/version.h"
#include "rclcpp/waitable.hpp"
#include "rmw/types.h"
#include "ros_interfaces/entity_lifecycle.hpp"
#include "ros_interfaces/graph_lookup.hpp"
#include "ros_interfaces/message_type_support.hpp"
#include "ros_interfaces/service_type_support.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"
#include "utils/scope_exit.hpp"

namespace livekit_ros2_bridge
{

namespace
{

using ros_interfaces::MessageBuffer;
using ros_interfaces::ServiceTypeSupport;

constexpr auto kLogThrottle = std::chrono::seconds(5);
constexpr int kMaxInflightPerRequester = 4;
constexpr std::size_t kMaxCachedServiceClients = 256U;
constexpr char kAnyServiceLogValue[] = "*";
constexpr char kInflightLimitReachedError[] = "Requester identity service call limit reached.";
constexpr char kRequesterDisconnectedError[] = "Requester identity disconnected.";
constexpr char kShutdownError[] = "Service caller shut down.";
constexpr int kReadyEntityId = 0;
const auto kLogger = rclcpp::get_logger("livekit_ros2_bridge.ros_service_caller");

void logRejectedCall(
  const ServiceCallRequest & request,
  const std::string & requester,
  const std::string & interface_type,
  const char * reason,
  const std::exception & exc,
  bool log_error = true)
{
  const std::string & logged_type = interface_type.empty() ? request.interface_type : interface_type;
  LogEvent event(kLogger, "service_call_rejected");
  event.field("reason", reason)
    .fieldOr("service", request.name)
    .fieldOr("interface_type", logged_type)
    .fieldOr("requester_identity", requester);
  if (log_error) {
    event.fieldQuoted("error", exc.what());
  }
  event.warn();
}

// Use ClientBase directly because ServiceCallRequest supplies the service type at runtime.
struct ServiceClient : public rclcpp::ClientBase
{
  ServiceClient(
    const std::string & service_name,
    const std::string & interface_type,
    std::shared_ptr<ServiceTypeSupport> support,
    rclcpp::node_interfaces::NodeBaseInterface * node_base,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph)
  : rclcpp::ClientBase(node_base, std::move(node_graph))
  , interface_type(interface_type)
  , support(std::move(support))
  {
    rcl_client_options_t options = rcl_client_get_default_options();
    rcl_ret_t ret = rcl_client_init(
      get_client_handle().get(), get_rcl_node_handle(), this->support->handle, service_name.c_str(), &options);
    if (ret != RCL_RET_OK) {
      if (ret == RCL_RET_SERVICE_NAME_INVALID) {
        // Match rclcpp::Client's constructor path so service-name validation stays
        // owned by rclcpp even for runtime-discovered service types.
        rcl_reset_error();
        rclcpp::expand_topic_or_service_name(
          service_name, rcl_node_get_name(get_rcl_node_handle()), rcl_node_get_namespace(get_rcl_node_handle()), true);
      }

      rclcpp::exceptions::throw_from_rcl_error(ret, "could not create service client");
    }
#if RCLCPP_VERSION_GTE(28, 0, 0)
    ros_interfaces::guardFinalRelease(client_handle_);
#endif
  }

  ~ServiceClient() override = default;

  std::shared_ptr<void> create_response() override
  {
    struct ResponseBuffer
    {
      explicit ResponseBuffer(std::shared_ptr<ServiceTypeSupport> support)
      : support(std::move(support))
      , message(this->support->response.members, rosidl_runtime_cpp::MessageInitialization::ZERO)
      {}

      std::shared_ptr<ServiceTypeSupport> support;
      MessageBuffer message;
    };

    auto storage = std::make_shared<ResponseBuffer>(support);
    void * data = storage->message.data();
    return std::shared_ptr<void>(std::move(storage), data);
  }

  std::shared_ptr<rmw_request_id_t> create_request_header() override
  {
    return std::make_shared<rmw_request_id_t>();
  }

// rclcpp 31+ passes response pointers by const reference.
#if RCLCPP_VERSION_GTE(31, 0, 0)
  void handle_response(
    const std::shared_ptr<rmw_request_id_t> & request_header, const std::shared_ptr<void> & response) override
#else
  void handle_response(std::shared_ptr<rmw_request_id_t> request_header, std::shared_ptr<void> response) override
#endif
  {
    (void)request_header;
    (void)response;
  }

  ServiceClient(const ServiceClient &) = delete;
  ServiceClient & operator=(const ServiceClient &) = delete;

  std::string interface_type;
  std::shared_ptr<ServiceTypeSupport> support;
  // A response can arrive before send_request returns its sequence number.
  std::mutex dispatch_mutex;
  std::atomic<bool> sending{false};
};

struct InflightKey
{
  // rcl sequence numbers are client-local.
  const ServiceClient * client = nullptr;
  std::int64_t sequence_number = 0;

  bool operator==(const InflightKey & other) const
  {
    return client == other.client && sequence_number == other.sequence_number;
  }
};

struct InflightKeyHash
{
  std::size_t operator()(const InflightKey & key) const
  {
    return std::hash<const ServiceClient *>{}(key.client) ^ (std::hash<std::int64_t>{}(key.sequence_number) << 1U);
  }
};

}  // namespace

struct RosServiceCaller::Impl
{
  struct PendingCall
  {
    std::string requester;
    bool disconnected = false;
  };

  struct InflightCall
  {
    // Keep the rcl client and type support alive until settlement.
    std::shared_ptr<ServiceClient> client;
    std::string service;
    std::string interface_type;
    std::string requester;
    std::promise<Response> promise;
    std::chrono::steady_clock::time_point deadline;
  };

  class ServiceWaitable;

  using ClientPtr = std::shared_ptr<ServiceClient>;
  using InflightMap = std::unordered_map<InflightKey, InflightCall, InflightKeyHash>;
  using InflightIter = InflightMap::iterator;

  Impl(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr waitables,
    std::chrono::milliseconds default_timeout,
    SendRequest send_request);

  ClientPtr getClient(const std::string & service, const std::string & interface_type);
  void reserveInflightSlot(const std::string & requester);
  void releaseInflightSlot(const std::string & requester);
  std::vector<ClientPtr> snapshotClients();
  void drainResponses(const std::vector<ClientPtr> & clients);
  InflightIter findLiveCall(const InflightKey & key);
  std::optional<std::chrono::steady_clock::time_point> expireCallsAndNextDeadline();

  template <typename ShouldFailFn>
  void failMatchingCalls(
    ShouldFailFn should_fail,
    const char * exception_message,
    const char * reason,
    bool warn = false,
    const char * requester = kAnyServiceLogValue)
  {
    std::size_t count = 0U;
    for (auto it = inflight_calls.begin(); it != inflight_calls.end();) {
      if (!should_fail(it->second)) {
        ++it;
        continue;
      }

      it = settle(it, [exception_message](InflightCall & call) {
        call.promise.set_exception(std::make_exception_ptr(std::runtime_error(exception_message)));
      });
      ++count;
    }

    if (count == 0U) {
      return;
    }

    auto event = LogEvent(kLogger, "service_calls_settled")
                   .field("reason", reason)
                   .field("count", count)
                   .fieldIf(requester != kAnyServiceLogValue, "requester_identity", requester);
    if (warn) {
      event.warn();
      return;
    }
    event.info();
  }

  template <typename SettlePromiseFn>
  InflightIter settle(InflightIter it, SettlePromiseFn && settle_promise)
  {
    // Every terminal path must release the requester's inflight slot exactly once.
    auto & call = it->second;
    std::forward<SettlePromiseFn>(settle_promise)(call);
    releaseInflightSlot(call.requester);
    return inflight_calls.erase(it);
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base;
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph;
  rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr waitables;
  // Deadline of a request without a positive timeout.
  std::chrono::milliseconds default_timeout;
  SendRequest send_request;
  const rclcpp::CallbackGroup::SharedPtr callback_group;
  // Serialize type support lookup and rcl_client_init only on cache misses.
  std::mutex creation_mutex;
  ros_interfaces::ServiceTypeSupportCache type_supports;
  // rmw_deserialize does not guarantee thread safety for shared type support.
  std::mutex deserialize_mutex;
  // Never wait for client creation, dispatch or a response under state_mutex.
  std::mutex state_mutex;
  std::shared_ptr<ServiceWaitable> waitable;
  std::unordered_map<std::string, ClientPtr> cached_clients;
  std::condition_variable pending_idle;
  bool shutting_down = false;
  std::list<PendingCall> pending_calls;
  InflightMap inflight_calls;
  std::unordered_map<std::string, int> inflight_counts;
  EventThrottle late_response_throttle{kLogThrottle};
};

// The executor refreshes its client snapshot and deadline together on each wake.
class RosServiceCaller::Impl::ServiceWaitable final : public rclcpp::Waitable
{
public:
  ServiceWaitable(Impl & impl, const rclcpp::Context::SharedPtr & context)
  : impl_(impl)
  , context_(context)
  , guard_condition_(std::make_shared<rclcpp::GuardCondition>(context))
  , deadline_clock_(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME))
  , deadline_timer_(rcl_get_zero_initialized_timer())
  {
    // The waitable handles expired deadlines; the timer needs no callback.
    // Jazzy added rcl_timer_init2() with explicit autostart.
#if RCLCPP_VERSION_GTE(28, 0, 0)
    const rcl_ret_t init_ret = rcl_timer_init2(
      &deadline_timer_,
      deadline_clock_->get_clock_handle(),
      context_->get_rcl_context().get(),
      std::chrono::nanoseconds(1).count(),
      nullptr,
      rcl_get_default_allocator(),
      false);
#else
    const rcl_ret_t init_ret = rcl_timer_init(
      &deadline_timer_,
      deadline_clock_->get_clock_handle(),
      context_->get_rcl_context().get(),
      std::chrono::nanoseconds(1).count(),
      nullptr,
      rcl_get_default_allocator());
#endif
    if (init_ret != RCL_RET_OK) {
      rclcpp::exceptions::throw_from_rcl_error(init_ret, "Failed to initialize service deadline timer");
    }

    const rcl_ret_t cancel_ret = rcl_timer_cancel(&deadline_timer_);
    if (cancel_ret != RCL_RET_OK) {
      rclcpp::exceptions::throw_from_rcl_error(cancel_ret, "Failed to cancel initial service deadline timer");
    }
  }

  ~ServiceWaitable() override
  {
    stopAndWait();
    std::lock_guard<std::mutex> lock(timer_mutex_);
    const rcl_ret_t ret = rcl_timer_fini(&deadline_timer_);
    (void)ret;
  }

  ServiceWaitable(const ServiceWaitable &) = delete;
  ServiceWaitable & operator=(const ServiceWaitable &) = delete;

// Jazzy changed Waitable overrides from wait-set pointers to references.
#if RCLCPP_VERSION_GTE(28, 0, 0)
  void add_to_wait_set(rcl_wait_set_t & wait_set) override
  {
    if (!beginUse()) {
      return;
    }
    const ScopeExit finish([this]() { endUse(); });
    addToWaitSet(&wait_set);
  }

  bool is_ready(const rcl_wait_set_t & wait_set) override
  {
    if (!beginUse()) {
      return false;
    }
    const ScopeExit finish([this]() { endUse(); });
    return isReady(&wait_set);
  }

  void execute(const std::shared_ptr<void> & ignored_data) override
  {
    (void)ignored_data;
    if (!beginUse()) {
      return;
    }
    const ScopeExit finish([this]() { endUse(); });
    executeReady();
  }
#else
  void add_to_wait_set(rcl_wait_set_t * wait_set) override
  {
    if (!beginUse()) {
      return;
    }
    const ScopeExit finish([this]() { endUse(); });
    addToWaitSet(wait_set);
  }

  bool is_ready(rcl_wait_set_t * wait_set) override
  {
    if (!beginUse()) {
      return false;
    }
    const ScopeExit finish([this]() { endUse(); });
    return isReady(wait_set);
  }

  void execute(std::shared_ptr<void> & ignored_data) override
  {
    (void)ignored_data;
    if (!beginUse()) {
      return;
    }
    const ScopeExit finish([this]() { endUse(); });
    executeReady();
  }
#endif

  std::shared_ptr<void> take_data() override
  {
    if (!beginUse()) {
      return nullptr;
    }
    const ScopeExit finish([this]() { endUse(); });
    return nullptr;
  }

  std::shared_ptr<void> take_data_by_entity_id(size_t entity_id) override
  {
    (void)entity_id;
    if (!beginUse()) {
      return nullptr;
    }
    const ScopeExit finish([this]() { endUse(); });
    return nullptr;
  }

  size_t get_number_of_ready_clients() override
  {
    if (!beginUse()) {
      return 0U;
    }
    const ScopeExit finish([this]() { endUse(); });
    // Kilted reuses wait-set capacity after attach, so report the bounded cap.
    // getClient() enforces the same limit.
    return kMaxCachedServiceClients;
  }

  size_t get_number_of_ready_timers() override
  {
    if (!beginUse()) {
      return 0U;
    }
    const ScopeExit finish([this]() { endUse(); });
    return 1U;
  }

  size_t get_number_of_ready_guard_conditions() override
  {
    if (!beginUse()) {
      return 0U;
    }
    const ScopeExit finish([this]() { endUse(); });
    return 1U;
  }

  void set_on_ready_callback(std::function<void(size_t, int)> on_ready) override
  {
    if (!beginUse()) {
      return;
    }
    const ScopeExit finish([this]() { endUse(); });
    std::function<void(size_t, int)> callback;
    size_t pending_wakes = 0U;

    {
      std::lock_guard<std::mutex> lock(callback_mutex_);
      on_ready_ = std::move(on_ready);
      callback = on_ready_;
      if (callback == nullptr) {
        return;
      }

      pending_wakes = std::exchange(pending_wakes_, 0U);
    }

    if (pending_wakes == 0U) {
      return;
    }

    callback(pending_wakes, kReadyEntityId);
  }

  void clear_on_ready_callback() override
  {
    if (!beginUse()) {
      return;
    }
    const ScopeExit finish([this]() { endUse(); });
    std::lock_guard<std::mutex> lock(callback_mutex_);
    on_ready_ = nullptr;
  }

  std::vector<std::shared_ptr<rclcpp::TimerBase>> get_timers() const
  {
    if (!beginUse()) {
      return {};
    }
    const ScopeExit finish([this]() { endUse(); });
    return {};
  }

private:
  void setDeadline(std::optional<std::chrono::steady_clock::time_point> deadline)
  {
    std::lock_guard<std::mutex> lock(timer_mutex_);
    if (!deadline.has_value()) {
      const rcl_ret_t ret = rcl_timer_cancel(&deadline_timer_);
      if (ret != RCL_RET_OK) {
        rclcpp::exceptions::throw_from_rcl_error(ret, "Failed to cancel service deadline timer");
      }
      return;
    }

    auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(*deadline - std::chrono::steady_clock::now());
    if (duration < std::chrono::nanoseconds(1)) {
      duration = std::chrono::nanoseconds(1);
    }

    int64_t old_period = 0;
    rcl_ret_t ret = rcl_timer_exchange_period(&deadline_timer_, duration.count(), &old_period);
    if (ret != RCL_RET_OK) {
      rclcpp::exceptions::throw_from_rcl_error(ret, "Failed to update service deadline timer period");
    }

    ret = rcl_timer_reset(&deadline_timer_);
    if (ret != RCL_RET_OK) {
      rclcpp::exceptions::throw_from_rcl_error(ret, "Failed to reset service deadline timer");
    }
  }

public:
  void wake()
  {
    if (!beginUse()) {
      return;
    }
    const ScopeExit finish([this]() { endUse(); });
    refresh_pending_ = true;
    guard_condition_->trigger();
    std::function<void(size_t, int)> callback;

    {
      std::lock_guard<std::mutex> lock(callback_mutex_);
      callback = on_ready_;
      if (callback == nullptr) {
        ++pending_wakes_;
        return;
      }
    }

    callback(1U, kReadyEntityId);
  }

  void stopAndWait()
  {
    // This guard protects raw rclcpp Waitable entry points during waitable
    // removal and timer finalization, so it intentionally stays local/atomic.
    std::size_t state = use_state_.fetch_or(kUseStopped, std::memory_order_acq_rel) | kUseStopped;
    while ((state & kUseCountMask) != 0U) {
      std::this_thread::yield();
      state = use_state_.load(std::memory_order_acquire);
    }
  }

private:
  bool beginUse() const
  {
    std::size_t state = use_state_.load(std::memory_order_acquire);
    while ((state & kUseStopped) == 0U) {
      if (use_state_.compare_exchange_weak(state, state + 1U, std::memory_order_acq_rel, std::memory_order_acquire)) {
        return true;
      }
    }
    return false;
  }

  void endUse() const
  {
    (void)use_state_.fetch_sub(1U, std::memory_order_acq_rel);
  }

  void addToWaitSet(rcl_wait_set_t * wait_set)
  {
    if (wait_set == nullptr) {
      throw std::invalid_argument("wait set is null");
    }

    // A ready reply, deadline or pending refresh would repeatedly wake the
    // executor while this group is busy. rclcpp wakes it when the group is free.
    if (!impl_.callback_group->can_be_taken_from()) {
      return;
    }

    {
      std::lock_guard<std::mutex> lock(clients_mutex_);
      for (const auto & client : clients_) {
        // A ready reply would otherwise spin the executor until registration.
        // The sending thread wakes us again after releasing dispatch_mutex.
        if (client->sending) {
          continue;
        }
        const rcl_ret_t ret = rcl_wait_set_add_client(wait_set, client->get_client_handle().get(), nullptr);
        if (ret != RCL_RET_OK) {
          rclcpp::exceptions::throw_from_rcl_error(ret, "Failed to add service client to wait set");
        }
      }
    }

    {
      std::lock_guard<std::mutex> lock(timer_mutex_);
      const rcl_ret_t ret = rcl_wait_set_add_timer(wait_set, &deadline_timer_, nullptr);
      if (ret != RCL_RET_OK) {
        rclcpp::exceptions::throw_from_rcl_error(ret, "Failed to add service deadline timer to wait set");
      }
    }

#if RCLCPP_VERSION_GTE(28, 0, 0)
    guard_condition_->add_to_wait_set(*wait_set);
#else
    guard_condition_->add_to_wait_set(wait_set);
#endif
    // spin_once() can consume a guard trigger but execute a different ready
    // callback. Keep the refresh ready until executeReady() actually runs.
    if (refresh_pending_) {
      guard_condition_->trigger();
    }
  }

  bool isReady(const rcl_wait_set_t * wait_set)
  {
    if (wait_set == nullptr) {
      return false;
    }

    {
      std::lock_guard<std::mutex> lock(clients_mutex_);
      for (size_t i = 0; i < wait_set->size_of_clients; ++i) {
        const auto * ready_client = wait_set->clients[i];
        if (ready_client == nullptr) {
          continue;
        }
        const auto ready_it = std::find_if(clients_.begin(), clients_.end(), [ready_client](const ClientPtr & client) {
          return client->get_client_handle().get() == ready_client;
        });
        if (ready_it != clients_.end()) {
          return true;
        }
      }
    }

    for (size_t i = 0; i < wait_set->size_of_timers; ++i) {
      if (wait_set->timers[i] == &deadline_timer_) {
        return true;
      }
    }

    const auto * rcl_guard_condition = &guard_condition_->get_rcl_guard_condition();
    for (size_t i = 0; i < wait_set->size_of_guard_conditions; ++i) {
      if (wait_set->guard_conditions[i] == rcl_guard_condition) {
        return true;
      }
    }

    return false;
  }

  void executeReady()
  {
    refresh_pending_ = false;
    // The default mutually exclusive callback group serializes executions.
    // Wait-set construction and readiness checks can also read the snapshot.
    {
      std::lock_guard<std::mutex> lock(clients_mutex_);
      clients_ = impl_.snapshotClients();
    }
    callReadyDeadlineTimer();
    impl_.drainResponses(clients_);
    setDeadline(impl_.expireCallsAndNextDeadline());
  }

  void callReadyDeadlineTimer()
  {
    std::lock_guard<std::mutex> lock(timer_mutex_);

    bool ready = false;
    rcl_ret_t ret = rcl_timer_is_ready(&deadline_timer_, &ready);
    if (ret == RCL_RET_TIMER_CANCELED) {
      rcl_reset_error();
      return;
    }
    if (ret != RCL_RET_OK) {
      rclcpp::exceptions::throw_from_rcl_error(ret, "Failed to check service deadline timer readiness");
    }
    if (!ready) {
      return;
    }

    ret = rcl_timer_call(&deadline_timer_);
    if (ret == RCL_RET_TIMER_CANCELED) {
      rcl_reset_error();
      return;
    }
    if (ret != RCL_RET_OK) {
      rclcpp::exceptions::throw_from_rcl_error(ret, "Failed to consume service deadline timer");
    }
  }

  Impl & impl_;
  static constexpr std::size_t kUseStopped = ~(~std::size_t{0} >> 1U);
  static constexpr std::size_t kUseCountMask = ~kUseStopped;

  rclcpp::Context::SharedPtr context_;
  rclcpp::GuardCondition::SharedPtr guard_condition_;
  std::atomic<bool> refresh_pending_{false};
  rclcpp::Clock::SharedPtr deadline_clock_;
  rcl_timer_t deadline_timer_;
  std::mutex clients_mutex_;
  std::vector<ClientPtr> clients_;
  std::mutex timer_mutex_;
  std::mutex callback_mutex_;
  std::function<void(size_t, int)> on_ready_;
  size_t pending_wakes_ = 0U;
  mutable std::atomic<std::size_t> use_state_{0};
};

RosServiceCaller::Impl::Impl(
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
  rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr waitables,
  std::chrono::milliseconds default_timeout,
  SendRequest send_request)
: base(std::move(base))
, graph(std::move(graph))
, waitables(std::move(waitables))
, default_timeout(default_timeout)
, send_request(std::move(send_request))
, callback_group(this->base->get_default_callback_group())
{
  waitable = std::make_shared<ServiceWaitable>(*this, this->base->get_context());
  this->waitables->add_waitable(waitable, callback_group);
}

RosServiceCaller::RosServiceCaller(
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
  rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr waitables,
  std::chrono::milliseconds default_timeout,
  SendRequest send_request)
: impl_(std::make_unique<Impl>(
    std::move(base), std::move(graph), std::move(waitables), default_timeout, std::move(send_request)))
{}

RosServiceCaller::~RosServiceCaller()
{
  shutdown();
}

std::future<RosServiceCaller::Response> RosServiceCaller::call(
  const std::string & requester, const ServiceCallRequest & request)
{
  std::promise<Response> promise;
  auto future = promise.get_future();

  Impl::ClientPtr client;
  std::unique_lock<std::mutex> dispatch_lock;
  std::shared_ptr<Impl::ServiceWaitable> waitable;
  std::unique_ptr<MessageBuffer> body;
  try {
    std::unique_lock<std::mutex> lock(impl_->state_mutex);
    std::string interface_type = request.interface_type;
    const auto reject_if_shutdown = [&]() {
      if (!impl_->shutting_down) {
        return false;
      }
      const std::runtime_error exc("Service caller is shut down.");
      logRejectedCall(request, requester, interface_type, "shutdown", exc, false);
      promise.set_exception(std::make_exception_ptr(exc));
      return true;
    };
    if (reject_if_shutdown()) {
      return future;
    }
    if (requester.empty()) {
      const std::invalid_argument exc("requester_identity is required");
      logRejectedCall(request, requester, interface_type, "missing_requester_identity", exc, false);
      throw exc;
    }

    // Keep the call visible to disconnects from discovery through the send.
    auto & pending = impl_->pending_calls;
    const auto call = pending.insert(pending.end(), {requester});
    bool reserved = false;
    const ScopeExit remove_call([&]() {
      if (!lock.owns_lock()) {
        lock.lock();
      }
      pending.erase(call);
      if (reserved) {
        impl_->releaseInflightSlot(requester);
      }
      if (impl_->shutting_down && pending.empty()) {
        impl_->pending_idle.notify_all();
      }
    });

    if (interface_type.empty()) {
      lock.unlock();
      try {
        interface_type =
          ros_interfaces::requireSingleType(impl_->graph->get_service_names_and_types(), request.name, "service");
      } catch (const std::exception & exc) {
        logRejectedCall(request, requester, interface_type, "interface_type_resolution_failed", exc);
        throw;
      }
      lock.lock();
      if (reject_if_shutdown()) {
        return future;
      }
      if (call->disconnected) {
        throw std::runtime_error(kRequesterDisconnectedError);
      }
    }

    // Hold quota until inflight_calls takes over release ownership.
    try {
      impl_->reserveInflightSlot(requester);
      reserved = true;
    } catch (const std::runtime_error & exc) {
      logRejectedCall(request, requester, interface_type, "requester_inflight_limit_reached", exc, false);
      throw;
    }
    lock.unlock();

    InflightKey key;
    try {
      try {
        client = impl_->getClient(request.name, interface_type);
      } catch (const std::exception & exc) {
        throw std::runtime_error(std::string("Failed creating service client: ") + exc.what());
      }

      try {
        auto serialized = request.payload;
        body = std::make_unique<MessageBuffer>(
          client->support->request.members, rosidl_runtime_cpp::MessageInitialization::ZERO);
        std::lock_guard<std::mutex> deserialize_lock(impl_->deserialize_mutex);
        client->support->request.serializer.deserialize_message(&serialized, body->data());
      } catch (const std::exception & exc) {
        throw std::runtime_error(std::string("Failed to build service request: ") + exc.what());
      }

      // Exclude takes on this client until the sequence number is registered.
      dispatch_lock = std::unique_lock<std::mutex>(client->dispatch_mutex);
      lock.lock();
      if (reject_if_shutdown()) {
        return future;
      }
      if (call->disconnected) {
        promise.set_exception(std::make_exception_ptr(std::runtime_error(kRequesterDisconnectedError)));
        return future;
      }
      client->sending = true;
      waitable = impl_->waitable;
      lock.unlock();

      std::int64_t sequence_number = 0;
      const rcl_ret_t ret = impl_->send_request(client->get_client_handle().get(), body->data(), &sequence_number);
      if (ret != RCL_RET_OK) {
        rclcpp::exceptions::throw_from_rcl_error(ret, "failed to send request");
      }

      key = InflightKey{client.get(), sequence_number};
    } catch (const std::exception & exc) {
      LogEvent(kLogger, "service_call_failed")
        .field("reason", "start_failed")
        .fieldOr("service", request.name)
        .fieldOr("interface_type", interface_type)
        .fieldOr("requester_identity", requester)
        .fieldQuoted("error", exc.what())
        .error();
      throw;
    }

    // Shutdown or a disconnect may have settled all other calls during the send.
    lock.lock();
    if (call->disconnected) {
      throw std::runtime_error(kRequesterDisconnectedError);
    }
    if (impl_->shutting_down) {
      throw std::runtime_error(kShutdownError);
    }
    if (impl_->inflight_calls.find(key) != impl_->inflight_calls.end()) {
      throw std::runtime_error("Duplicate pending service call key.");
    }

    const auto timeout = request.timeout.has_value() && *request.timeout > std::chrono::milliseconds::zero()
                           ? *request.timeout
                           : impl_->default_timeout;

    impl_->inflight_calls.emplace(
      key,
      Impl::InflightCall{
        client,
        request.name,
        interface_type,
        requester,
        std::move(promise),
        std::chrono::steady_clock::now() + timeout,
      });
    reserved = false;
  } catch (...) {
    promise.set_exception(std::current_exception());
  }

  // Even a failed or cancelled send may have kept another reply out of the wait set.
  if (waitable != nullptr) {
    client->sending = false;
    dispatch_lock.unlock();
    waitable->wake();
  }
  return future;
}

void RosServiceCaller::cancelForRequester(const std::string & requester)
{
  if (requester.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(impl_->state_mutex);
  for (auto & call : impl_->pending_calls) {
    if (call.requester == requester) {
      call.disconnected = true;
    }
  }
  impl_->failMatchingCalls(
    [&requester](const Impl::InflightCall & call) { return call.requester == requester; },
    kRequesterDisconnectedError,
    "requester_disconnected",
    false,
    requester.c_str());
  // Removing calls can only postpone the next deadline. Let the executor
  // refresh the timer on its next wake without waiting on any ROS client.
}

void RosServiceCaller::shutdown()
{
  std::unique_lock<std::mutex> lock(impl_->state_mutex);
  impl_->shutting_down = true;
  impl_->failMatchingCalls([](const Impl::InflightCall &) { return true; }, kShutdownError, "shutdown");
  impl_->pending_idle.wait(lock, [this]() { return impl_->pending_calls.empty(); });
  if (impl_->waitable == nullptr) {
    return;
  }

  auto waitable = std::move(impl_->waitable);
  auto node_waitables = std::move(impl_->waitables);

  lock.unlock();
  node_waitables->remove_waitable(waitable, impl_->callback_group);
  waitable->stopAndWait();
  // No pending dispatch or active waitable can access the cache now.
  impl_->cached_clients.clear();
}

RosServiceCaller::Impl::ClientPtr RosServiceCaller::Impl::getClient(
  const std::string & service, const std::string & interface_type)
{
  const std::string key = service + ":" + interface_type;
  const auto find_cached = [&]() -> ClientPtr {
    std::lock_guard<std::mutex> lock(state_mutex);
    if (auto it = cached_clients.find(key); it != cached_clients.end()) {
      return it->second;
    }
    if (cached_clients.size() >= kMaxCachedServiceClients) {
      throw std::runtime_error("Service client cache limit reached.");
    }
    return nullptr;
  };

  if (auto client = find_cached()) {
    return client;
  }
  std::lock_guard<std::mutex> creation_lock(creation_mutex);
  if (auto client = find_cached()) {
    return client;
  }

  auto support = type_supports.get(interface_type);
  ClientPtr entry;
  {
    std::lock_guard<std::mutex> lifecycle_lock(ros_interfaces::entity_lifecycle_mutex);
    entry = std::make_shared<ServiceClient>(service, interface_type, support, base.get(), graph);
  }
  std::lock_guard<std::mutex> lock(state_mutex);
  return cached_clients.emplace(key, std::move(entry)).first->second;
}

void RosServiceCaller::Impl::reserveInflightSlot(const std::string & requester)
{
  const int current = inflight_counts[requester];
  if (current >= kMaxInflightPerRequester) {
    throw std::runtime_error(kInflightLimitReachedError);
  }
  inflight_counts[requester] = current + 1;
}

void RosServiceCaller::Impl::releaseInflightSlot(const std::string & requester)
{
  auto it = inflight_counts.find(requester);
  if (it == inflight_counts.end()) {
    return;
  }
  if (it->second <= 1) {
    inflight_counts.erase(it);
    return;
  }
  it->second -= 1;
}

std::vector<RosServiceCaller::Impl::ClientPtr> RosServiceCaller::Impl::snapshotClients()
{
  std::lock_guard<std::mutex> lock(state_mutex);
  std::vector<ClientPtr> clients;
  clients.reserve(cached_clients.size());
  for (const auto & [key, client] : cached_clients) {
    (void)key;
    clients.push_back(client);
  }

  return clients;
}

std::optional<std::chrono::steady_clock::time_point> RosServiceCaller::Impl::expireCallsAndNextDeadline()
{
  std::lock_guard<std::mutex> lock(state_mutex);
  const auto now = std::chrono::steady_clock::now();
  failMatchingCalls(
    [now](const InflightCall & call) { return now >= call.deadline; }, "Service call timed out.", "timeout", true);
  std::optional<std::chrono::steady_clock::time_point> earliest_deadline;
  for (const auto & [key, call] : inflight_calls) {
    (void)key;
    if (!earliest_deadline.has_value() || call.deadline < *earliest_deadline) {
      earliest_deadline = call.deadline;
    }
  }
  return earliest_deadline;
}

RosServiceCaller::Impl::InflightIter RosServiceCaller::Impl::findLiveCall(const InflightKey & key)
{
  // Leave expired calls for the waitable to settle together as timeouts.
  auto it = inflight_calls.find(key);
  if (it != inflight_calls.end() && std::chrono::steady_clock::now() >= it->second.deadline) {
    return inflight_calls.end();
  }
  return it;
}

void RosServiceCaller::Impl::drainResponses(const std::vector<ClientPtr> & clients)
{
  for (const auto & client : clients) {
    while (true) {
      std::unique_lock<std::mutex> dispatch_lock(client->dispatch_mutex, std::try_to_lock);
      if (!dispatch_lock.owns_lock()) {
        break;
      }
      MessageBuffer response(client->support->response.members, rosidl_runtime_cpp::MessageInitialization::ZERO);
      rmw_request_id_t header{};
      if (!client->take_type_erased_response(response.data(), header)) {
        break;
      }
      dispatch_lock.unlock();

      const InflightKey key{client.get(), header.sequence_number};
      std::unique_lock<std::mutex> lock(state_mutex);
      if (findLiveCall(key) == inflight_calls.end()) {
        lock.unlock();
        // Never match late responses by service name; a newer call on the same
        // service may now be inflight.
        if (const std::size_t pending = late_response_throttle.record(); pending > 0U) {
          LogEvent(kLogger, "service_response_dropped")
            .field("reason", "late_or_unknown_pending_call")
            .fieldOr("service", client->get_service_name())
            .fieldOr("interface_type", client->interface_type)
            .field("count", pending)
            .warn();
        }
        continue;
      }

      lock.unlock();
      std::vector<std::uint8_t> payload;
      std::exception_ptr error;
      try {
        rclcpp::SerializedMessage serialized;
        client->support->response.serializer.serialize_message(response.data(), &serialized);
        const auto & raw = serialized.get_rcl_serialized_message();
        if (raw.buffer != nullptr && raw.buffer_length > 0U) {
          payload.assign(raw.buffer, raw.buffer + raw.buffer_length);
        }
      } catch (const std::exception & exc) {
        error =
          std::make_exception_ptr(std::runtime_error(std::string("Failed to convert service response: ") + exc.what()));
      }

      // Serialization can cross the deadline or race a disconnect.
      lock.lock();
      if (auto it = findLiveCall(key); it != inflight_calls.end()) {
        settle(it, [&](InflightCall & call) {
          if (error) {
            call.promise.set_exception(error);
          } else {
            call.promise.set_value(Response{call.service, call.interface_type, std::move(payload)});
          }
        });
      }
    }
  }
}

}  // namespace livekit_ros2_bridge
