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

#include <mutex>

namespace livekit_ros2_bridge::ros_interfaces
{

// ROSIDL lazily loads type support into a process-wide cache. A publisher and a
// subscription can be the first users of the same message type on different topics.
// Lock only while creating the ROS endpoint, never while publishing.
inline std::mutex topic_creation_mutex;

}  // namespace livekit_ros2_bridge::ros_interfaces
