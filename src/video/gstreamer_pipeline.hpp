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

#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "livekit/encoded_video_source.h"
#include "livekit/video_codec.h"
#include "livekit/video_frame.h"
#include "video/gstreamer_resources.hpp"

namespace livekit_ros2_bridge::video
{

using GstAppSrcPtr = GstObjectPtr<GstAppSrc>;
using GstAppSinkPtr = GstObjectPtr<GstAppSink>;

enum class PipelineOutput
{
  RawI420,
  EncodedVideo,
};

// The codec comes from the sample's caps.
struct EncodedVideoFrame
{
  livekit::VideoCodec codec = livekit::VideoCodec::H264;
  livekit::EncodedVideoSource::Frame frame;
  // A keyframe without the parameter sets a decoder needs to start from it.
  bool lacks_parameter_sets = false;
};

struct PipelineCallbacks
{
  std::function<bool()> is_shutdown;
  // By value, so a callback can hand the frame to another thread.
  std::function<void(livekit::VideoFrame frame, std::int64_t timestamp_us)> on_frame;
  std::function<void(const std::string & error)> on_unpack_failed;
  std::function<void(const std::string & error)> on_capture_failed;
  std::function<void(const std::string & reason)> on_failed;

  // The rest are used only with PipelineOutput::EncodedVideo.
  // discontinuous: frames before this one were dropped or lost.
  std::function<void(EncodedVideoFrame encoded, bool discontinuous)> on_encoded_frame;
  // Reported instead of on_failed; offered_caps may be empty.
  std::function<void(const std::string & reason, const std::string & offered_caps)> on_caps_mismatch;
};

class GStreamerPipeline final
{
public:
  explicit GStreamerPipeline(PipelineCallbacks callbacks, PipelineOutput output = PipelineOutput::RawI420);
  ~GStreamerPipeline();

  GStreamerPipeline(const GStreamerPipeline &) = delete;
  GStreamerPipeline & operator=(const GStreamerPipeline &) = delete;
  GStreamerPipeline(GStreamerPipeline &&) = delete;
  GStreamerPipeline & operator=(GStreamerPipeline &&) = delete;

  bool isActive() const noexcept;
  // Borrowed pointer; non-null after start(..., require_appsrc=true) until stop() or next start().
  GstAppSrc * appsrc() const noexcept;

  void start(const std::string & description, bool require_appsrc);
  // Waits for pipeline callbacks and GStreamer's state change, which can block on a device source.
  // It does not wait for an in-flight requestKeyFrame(): the request keeps its own references.
  void stop();

  // Safe from any thread. A request keeps its pad and pipeline alive, so stop() does not wait for
  // it; an in-flight request finishes against those retained objects. A source element holding
  // its stream lock can still block the calling thread.
  void requestKeyFrame();

private:
  friend struct GStreamerPipelineTestAccess;

  struct KeyFrameTarget
  {
    GstElementPtr pipeline;
    GstObjectPtr<GstPad> pad;
  };

  bool beginCallback();
  void endCallback();
  void resumeCallbacks();
  void stopCallbacksAndWait();

  GstFlowReturn onSample(GstAppSink * sink);
  void onBusMessage(GstMessage * message);

  static constexpr std::size_t kCallbacksStopped = ~(~std::size_t{0} >> 1U);
  static constexpr std::size_t kCallbackCountMask = ~kCallbacksStopped;

  const PipelineCallbacks callbacks_;
  const PipelineOutput output_;
  std::atomic<std::size_t> callback_state_{0};
  GstElementPtr pipeline_;
  GstAppSrcPtr appsrc_;
  std::mutex key_frame_mutex_;
  std::shared_ptr<KeyFrameTarget> key_frame_target_;
  // Shared so an in-flight request can decrement it after this object is gone.
  std::shared_ptr<std::atomic<std::size_t>> key_frame_requests_active_ = std::make_shared<std::atomic<std::size_t>>(0U);
};

}  // namespace livekit_ros2_bridge::video
