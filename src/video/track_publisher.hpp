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
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "core/room_connection.hpp"
#include "core/subscription_qos.hpp"
#include "livekit/encoded_video_source.h"
#include "livekit/video_codec.h"
#include "livekit/video_frame.h"
#include "livekit/video_source.h"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "video/stream_spec.hpp"

namespace livekit_ros2_bridge::video
{

struct EncodedVideoFrame;
class GStreamerStream;
struct PipelineCallbacks;
class RosStream;

class PassthroughBitrateMonitor final
{
public:
  using Clock = std::chrono::steady_clock;

  void setTarget(std::uint64_t target_bitrate_bps)
  {
    target_bitrate_bps_ = target_bitrate_bps;
  }

  std::uint64_t targetBitrateBps() const
  {
    return target_bitrate_bps_;
  }

  // Returns the camera's bitrate when a window of a few seconds averaged well above the target.
  std::optional<std::uint64_t> record(std::size_t frame_bytes, Clock::time_point now);

private:
  std::uint64_t target_bitrate_bps_ = 0U;
  std::optional<Clock::time_point> window_started_at_;
  std::uint64_t window_bytes_ = 0U;
};

// The public face of a video publisher. All state lives in a Core that SerialWorker tasks hold
// while they run, so destroying this wrapper never waits on an SDK call that is stuck.
class TrackPublisher final
{
public:
  // The seams for tests: a real source can't be driven without a room, or held in a call.
  using EncodedFeedbackReader =
    std::function<livekit::EncodedVideoSource::Feedback(const livekit::EncodedVideoSource & source)>;
  using RawFrameSender = std::function<void(
    livekit::VideoSource & source, const livekit::VideoFrame & frame, const livekit::VideoCaptureOptions & options)>;
  using EncodedFrameSender =
    std::function<bool(const livekit::EncodedVideoSource & source, const livekit::EncodedVideoSource::Frame & frame)>;

  // Starts the input stream the spec names; the publisher owns it. A null sender means the SDK call.
  static std::shared_ptr<TrackPublisher> create(
    rclcpp::node_interfaces::NodeInterfaces<
      rclcpp::node_interfaces::NodeParametersInterface,
      rclcpp::node_interfaces::NodeTopicsInterface,
      rclcpp::node_interfaces::NodeGraphInterface> node_interfaces,
    RoomConnection & connection,
    StreamSpec spec,
    const SubscriptionQosConfig * qos_config,
    RawFrameSender send_raw_frame = nullptr,
    EncodedFrameSender send_encoded_frame = nullptr);

  // The seam for tests: lets them advance time instead of sleeping.
  using NowProvider = std::function<std::chrono::steady_clock::time_point()>;

  // Does not start a ROS or GStreamer input stream.
  TrackPublisher(
    RoomConnection & connection,
    StreamSpec spec,
    EncodedFeedbackReader read_encoded_feedback = nullptr,
    NowProvider now_provider = nullptr,
    RawFrameSender send_raw_frame = nullptr,
    EncodedFrameSender send_encoded_frame = nullptr);

  // Never waits for the SDK: unpublishing runs on a blocking-call thread.
  ~TrackPublisher();

  TrackPublisher(const TrackPublisher &) = delete;
  TrackPublisher & operator=(const TrackPublisher &) = delete;
  TrackPublisher(TrackPublisher &&) = delete;
  TrackPublisher & operator=(TrackPublisher &&) = delete;

  const StreamSpec & spec() const;

  // First frame publishes; size changes recreate the LiveKit VideoSource. This and captureEncoded()
  // run on the calling thread, for tests; pipelines post to the worker instead.
  void capture(const livekit::VideoFrame & frame, std::int64_t timestamp_us);

  // Passthrough: publishes on the first keyframe, in its codec. Discards frames until then, after a
  // gap, on a failed send, or in another codec. Passes on LiveKit's keyframe requests. Throws on a
  // failed publish or a stall without a keyframe. Returns whether the frame was sent.
  bool captureEncoded(
    EncodedVideoFrame encoded, const std::function<void()> & request_key_frame, bool discontinuous = false);

  // Queued behind the frames already posted, so a frame from before the restart cannot resume the track.
  void awaitKeyFrame();

private:
  friend class GStreamerStream;
  friend class RosStream;
  friend struct TrackPublisherTestAccess;

  class Core;

  // May be invoked from ROS, GStreamer, or LiveKit worker threads after close() starts.
  void onSampleUnpackFailed(const std::string & error);
  void onCaptureFailed(const std::string & error);
  void onRestartFailed(const std::string & error);
  void onAppsrcPushFailed(const std::string & error);

  PipelineCallbacks makePipelineCallbacks(
    std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed);
  PipelineCallbacks makeEncodedPipelineCallbacks(
    std::function<bool()> is_shutdown,
    std::function<void(const std::string & reason)> on_failed,
    std::function<void(const std::string & reason, const std::string & offered_caps)> on_caps_mismatch,
    std::function<void()> request_key_frame);

  std::shared_ptr<Core> core_;
};

}  // namespace livekit_ros2_bridge::video
