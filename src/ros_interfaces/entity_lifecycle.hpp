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
#include <mutex>
#include <utility>

namespace livekit_ros2_bridge::ros_interfaces
{

// ROSIDL lazily loads process-wide type support. On Jazzy and later RCL
// also updates a per-node type cache at init and fini (ros2/rclcpp#3434).
// Limit this lock to lifecycle operations. Never publish or send under it.
inline std::mutex entity_lifecycle_mutex;

// The executor and QoS events can keep the RCL handle alive past the C++
// entity. Give them the same owner before exposing the handle to rclcpp.
template <typename Handle>
void guardFinalRelease(std::shared_ptr<Handle> & handle)
{
  struct Owner
  {
    std::shared_ptr<Handle> original;

    ~Owner()
    {
      std::lock_guard<std::mutex> lock(entity_lifecycle_mutex);
      original.reset();
    }
  };

  auto owner = std::make_shared<Owner>();
  owner->original = std::move(handle);
  handle = std::shared_ptr<Handle>(owner, owner->original.get());
}

}  // namespace livekit_ros2_bridge::ros_interfaces
