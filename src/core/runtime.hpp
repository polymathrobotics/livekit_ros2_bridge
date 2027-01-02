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

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>

#include "core/connection_watchdog.hpp"
#include "core/publisher_transport_monitor.hpp"
#include "core/room_connection.hpp"
#include "core/ros_service_caller.hpp"
#include "core/ros_topic_publisher.hpp"
#include "core/rpc_router.hpp"
#include "core/runtime_config.hpp"
#include "core/subscription_lease_manager.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "livekit/room_event_types.h"
#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_clock_interface.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/node_interfaces/node_logging_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_timers_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "rclcpp/node_interfaces/node_waitables_interface.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/timer.hpp"
#include "utils/callback_gate.hpp"
#include "utils/event_throttle.hpp"

namespace livekit_ros2_bridge
{

namespace audio
{
class AudioOutputManager;
}  // namespace audio

class Runtime final
{
public:
  using NodeInterfaces = rclcpp::node_interfaces::NodeInterfaces<
    rclcpp::node_interfaces::NodeBaseInterface,
    rclcpp::node_interfaces::NodeClockInterface,
    rclcpp::node_interfaces::NodeGraphInterface,
    rclcpp::node_interfaces::NodeLoggingInterface,
    rclcpp::node_interfaces::NodeParametersInterface,
    rclcpp::node_interfaces::NodeTimersInterface,
    rclcpp::node_interfaces::NodeTopicsInterface,
    rclcpp::node_interfaces::NodeWaitablesInterface>;

  Runtime(
    NodeInterfaces interfaces,
    std::unique_ptr<RoomConnection> connection,
    RuntimeConfig config,
    SubscriptionLeaseManager::Clock::duration heartbeat_lease_duration =
      SubscriptionLeaseManager::kDefaultLeaseDuration);
  ~Runtime();

  Runtime(const Runtime &) = delete;
  Runtime & operator=(const Runtime &) = delete;
  Runtime(Runtime &&) = delete;
  Runtime & operator=(Runtime &&) = delete;

private:
  struct WorkerAgeInfo
  {
    std::chrono::nanoseconds max_age{0};
    const char * worker = "none";
  };

  struct WorkerSlot
  {
    std::future<void> task;
    std::atomic<std::int64_t> started_ns{0};
  };

  void start(NodeInterfaces interfaces);
  void shutdown();
  void onUserPacketReceived(const livekit::UserDataPacketEvent & event);
  void startPrune();
  void startHeartbeat(SubscriptionLeaseManager::AcceptedHeartbeat heartbeat);
  template <typename Callback>
  void launchWorker(WorkerSlot & slot, Callback && callback);
  void onConnectionStateChanged(livekit::ConnectionState state);
  WorkerAgeInfo maxWorkerAge() const;
  void publishDiagnostics();
  void publishDiagnosticsLocked();
  RoomEventCallbacks makeRoomCallbacks();
  template <typename Callback>
  void runGuardedCallback(EventThrottle & throttle, const char * event_name, Callback && callback);

  static constexpr auto kLogThrottle = std::chrono::seconds(5);
  static constexpr std::size_t kMaxConcurrentHeartbeatTasks = 64;

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  RuntimeConfig config_;
  // SDK callbacks and timers retain the gate and can only use this while it is open.
  std::shared_ptr<CallbackGate> callback_gate_ = std::make_shared<CallbackGate>();
  std::unique_ptr<RoomConnection> room_connection_;
  RosTopicPublisher ros_topic_publisher_;
  RosServiceCaller ros_service_caller_;
  SubscriptionLeaseManager subscription_lease_manager_;
  std::unique_ptr<audio::AudioOutputManager> audio_output_manager_;
  RpcRouter rpc_router_;
  PublisherTransportMonitor publisher_transport_monitor_;
  ConnectionWatchdog watchdog_;
  std::atomic<livekit::ConnectionState> connection_state_{livekit::ConnectionState::Disconnected};
  // Serializes state updates, worker_stalled_logged_, and diagnostic publishing.
  // Lock order: diagnostics_mutex_ -> PublisherTransportMonitor::mutex_ (leaf).
  std::mutex diagnostics_mutex_;
  bool worker_stalled_logged_{false};
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr prune_timer_;

  std::mutex heartbeat_tasks_mutex_;
  std::array<WorkerSlot, kMaxConcurrentHeartbeatTasks> heartbeat_slots_;
  // Only the mutually exclusive timer callback accesses this until shutdown drains the callback gate.
  WorkerSlot prune_slot_;

  // Packets arrive on LiveKit SDK delegate threads, which the bridge cannot assume are serialized.
  EventThrottle unsupported_topic_throttle_{kLogThrottle};
  EventThrottle prune_failed_throttle_{kLogThrottle};
  EventThrottle packet_handler_failed_throttle_{kLogThrottle};
  EventThrottle participant_disconnected_failed_throttle_{kLogThrottle};
};

}  // namespace livekit_ros2_bridge
