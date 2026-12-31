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
#include <memory>
#include <optional>
#include <string>

#include "audio/stream_spec.hpp"
#include "core/access_policy.hpp"
#include "core/publisher_transport_monitor.hpp"
#include "core/room_connection.hpp"
#include "core/subscription_qos.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "video/stream_spec.hpp"

namespace livekit_ros2_bridge
{

struct RuntimeConfig
{
  struct Watchdog
  {
    bool enabled = true;
    // Watchdog closes the room when SDK reconnect exceeds this window.
    std::chrono::milliseconds recovery_timeout{std::chrono::seconds(75)};
  };

  // Audio output. The sink fragment is a free-form GStreamer fragment;
  // empty means the feature does not exist on this deployment (no playback
  // pipeline, no track subscription, and no capability advertisement).
  struct AudioOutput
  {
    std::string sink_fragment;
  };

  struct Rpc
  {
    // Deadline of a ros2.service.call request without a positive timeout_ms.
    std::chrono::milliseconds service_call_default_timeout{std::chrono::seconds(2)};
  };

  LiveKitConfig livekit;
  Watchdog watchdog;
  Rpc rpc;
  std::chrono::milliseconds worker_stall_threshold{std::chrono::seconds(20)};
  PublisherTransportMonitor::Config publisher_transport_monitor;
  AccessPolicy access_policy;
  SubscriptionQosConfig subscription_qos;
  video::StreamConfig video_stream;
  audio::StreamConfig audio_stream;
  AudioOutput audio_output;
};

// Loads one ROS parameter snapshot; falls back to LIVEKIT_TOKEN when livekit.token is unset.
RuntimeConfig loadRuntimeConfig(const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & parameters);

}  // namespace livekit_ros2_bridge
