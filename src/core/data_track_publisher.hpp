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
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "protocol/subscriptions.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "utils/blocking_call_runner.hpp"

namespace livekit_ros2_bridge
{

struct CachedMessage
{
  // Resolved ROS topic name of the cached message.
  std::string name;
  // Raw CDR bytes of the cached message, shared immutably with the publisher's cache so a snapshot
  // costs a pointer copy rather than copying the whole (potentially multi-MB) message.
  std::shared_ptr<const std::vector<std::uint8_t>> cdr;
};

struct SubscriptionQosConfig;
class RoomConnection;

namespace utils
{
class SerialWorker;
}  // namespace utils

// Lets a caller wait, off the ROS executor, for an in-flight data-track create call to settle.
// Heartbeats that arrive during one create call share one probe.
class PublishProbe final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  // Returns the subscription QoS once the track is published, or nullopt when the create failed,
  // the publication was retired, or the deadline passed first.
  std::optional<SubscriptionQos> waitSettled(TimePoint deadline) const;

  // Returns the QoS while the track is still published, or nullopt once retired or unsettled.
  std::optional<SubscriptionQos> publishedQos() const;

private:
  friend class DataTrackPublisher;

  // Called by the publisher; the first call wins and wakes every waiter.
  void settle(std::optional<SubscriptionQos> qos);
  // Marks the publication retired, so waiters and later checks see no QoS.
  void retire();

  mutable std::mutex mutex_;
  mutable std::condition_variable settled_changed_;
  bool settled_ = false;
  bool retired_ = false;
  std::optional<SubscriptionQos> qos_;
};

// One serial lane per data-track name, so a publish and an unpublish of one name never overlap.
class TrackLanes final
{
public:
  explicit TrackLanes(std::shared_ptr<utils::BlockingCallRunner> runner);
  ~TrackLanes();

  TrackLanes(const TrackLanes &) = delete;
  TrackLanes & operator=(const TrackLanes &) = delete;

  // Never blocks. False means refused: the lane is closed or the runner refused to start it, and the
  // task is destroyed unrun. True does not guarantee the task runs: a full lane drops its oldest
  // Droppable task before any Required one, and a refused concurrent start drops queued tasks.
  bool post(
    const std::string & track_name,
    std::function<void()> task,
    utils::BlockingCallRunner::Priority priority = utils::BlockingCallRunner::Priority::Droppable);

  // Forgets lanes with nothing queued or running.
  void pruneIdle();

  std::size_t laneCount() const;

  // Tasks one lane holds before it drops the oldest droppable one.
  static constexpr std::size_t kLaneCapacity = 16U;

private:
  std::shared_ptr<utils::BlockingCallRunner> runner_;
  mutable std::mutex mutex_;
  std::map<std::string, std::shared_ptr<utils::SerialWorker>> lanes_;
};

// Publishes one ROS topic/interface pair to a deterministic LiveKit data track.
class DataTrackPublisher final
{
public:
  // room_connection is borrowed; qos_config is optional and borrowed. Publishers that share lanes
  // never overlap a publish and an unpublish of one track name.
  DataTrackPublisher(
    std::string ros_topic,
    std::string interface_type,
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    RoomConnection & room_connection,
    const SubscriptionQosConfig * qos_config,
    std::shared_ptr<TrackLanes> track_lanes);

  ~DataTrackPublisher();

  DataTrackPublisher(const DataTrackPublisher &) = delete;
  DataTrackPublisher & operator=(const DataTrackPublisher &) = delete;
  DataTrackPublisher(DataTrackPublisher &&) = delete;
  DataTrackPublisher & operator=(DataTrackPublisher &&) = delete;

  // Never blocks. Starts the LiveKit track create call if none is running or done, and returns the
  // probe of a create call that is still in flight (nullptr otherwise). Failures retry on later calls.
  std::shared_ptr<PublishProbe> publish();
  int intervalMs() const;
  // True once the LiveKit track exists.
  bool isPublished() const;

  // Zero disables suppression; nonzero values update active and future publications.
  void setIntervalMs(int interval_ms);

  const std::string & trackName() const;

  SubscriptionQos qos() const;

  // Returns the cached last message for transient_local topics, or nullopt if the topic is volatile,
  // the track is not published yet, or no message has arrived yet.
  std::optional<CachedMessage> cachedMessage() const;

private:
  class Publication;

  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_;
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph_;
  RoomConnection & room_connection_;
  const SubscriptionQosConfig * qos_config_;
  std::shared_ptr<TrackLanes> track_lanes_;

  std::string ros_topic_;
  std::string interface_type_;
  std::string track_name_;

  int interval_ms_ = 0;
  std::unique_ptr<Publication> publication_;
};

}  // namespace livekit_ros2_bridge
