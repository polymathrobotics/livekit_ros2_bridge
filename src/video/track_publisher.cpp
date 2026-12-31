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

#include "video/track_publisher.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

#include "livekit/encoded_video_source.h"
#include "livekit/video_codec.h"
#include "livekit/video_frame.h"
#include "livekit/video_source.h"
#include "rclcpp/logging.hpp"
#include "utils/callback_gate.hpp"
#include "utils/log_event.hpp"
#include "video/gstreamer_pipeline.hpp"
#include "video/gstreamer_stream.hpp"
#include "video/pipeline_description.hpp"
#include "video/ros_stream.hpp"

namespace livekit_ros2_bridge::video
{

namespace
{

const auto kLogger = rclcpp::get_logger("livekit_ros2_bridge.video_track_publisher");
constexpr auto kBitrateWindow = std::chrono::seconds(3);

void tryUnpublish(RoomConnection & connection, const std::shared_ptr<livekit::LocalVideoTrack> & track) noexcept
{
  if (track == nullptr) {
    return;
  }

  try {
    connection.unpublishVideoTrack(track);
  } catch (...) {
  }
}

livekit::TrackPublishOptions publishOptionsWithFrameMetadata(livekit::TrackPublishOptions options)
{
  livekit::FrameMetadataFeatures metadata_features;
  metadata_features.user_timestamp = true;
  metadata_features.frame_id = false;
  options.frame_metadata_features = metadata_features;
  return options;
}

std::optional<livekit::VideoFrameMetadata> userTimestampMetadata(std::int64_t timestamp_us)
{
  if (timestamp_us < 0) {
    return std::nullopt;
  }
  livekit::VideoFrameMetadata metadata;
  metadata.user_timestamp_us = static_cast<std::uint64_t>(timestamp_us);
  return metadata;
}

livekit::VideoCaptureOptions captureOptions(std::int64_t timestamp_us)
{
  livekit::VideoCaptureOptions options;
  options.timestamp_us = timestamp_us;
  options.metadata = userTimestampMetadata(timestamp_us);
  return options;
}

const char * passthroughCodecName(livekit::VideoCodec codec)
{
  for (const PassthroughFormat & format : kPassthroughFormats) {
    if (format.codec == codec) {
      return format.name;
    }
  }
  return "unknown";
}

const char * missingParameterSetsHint(livekit::VideoCodec codec)
{
  switch (codec) {
    case livekit::VideoCodec::H265:
      return "a keyframe arrived without VPS, SPS and PPS, so viewers who join late or reconnect may not be able to "
             "decode the video; end the source with h265parse config-interval=-1";
    case livekit::VideoCodec::AV1:
      return "a keyframe arrived without a sequence header, so viewers who join late or reconnect may not be able to "
             "decode the video; set the encoder to send a sequence header with every keyframe";
    case livekit::VideoCodec::H264:
      return "a keyframe arrived without SPS and PPS, so viewers who join late or reconnect may not be able to decode "
             "the video; end the source with h264parse config-interval=-1";
    default:
      // The caps filter admits only the codecs above.
      return "a keyframe arrived without parameter sets, so viewers who join late or reconnect may not be able to "
             "decode the video";
  }
}

}  // namespace

std::optional<std::uint64_t> PassthroughBitrateMonitor::record(std::size_t frame_bytes, Clock::time_point now)
{
  if (!window_started_at_.has_value()) {
    window_started_at_ = now;
  }
  const auto elapsed = now - *window_started_at_;
  if (elapsed < kBitrateWindow) {
    window_bytes_ += frame_bytes;
    return std::nullopt;
  }

  const auto elapsed_us =
    static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count());
  const std::uint64_t bitrate_bps = window_bytes_ * 8U * 1'000'000U / elapsed_us;
  window_started_at_ = now;
  window_bytes_ = frame_bytes;

  // Over budget means above 3/2 of the target.
  if (target_bitrate_bps_ == 0U || bitrate_bps * 2U <= target_bitrate_bps_ * 3U) {
    return std::nullopt;
  }
  return bitrate_bps;
}

std::shared_ptr<TrackPublisher> TrackPublisher::create(
  rclcpp::node_interfaces::NodeInterfaces<
    rclcpp::node_interfaces::NodeParametersInterface,
    rclcpp::node_interfaces::NodeTopicsInterface,
    rclcpp::node_interfaces::NodeGraphInterface> node_interfaces,
  RoomConnection & connection,
  StreamSpec spec,
  const SubscriptionQosConfig * qos_config,
  const ForwardingLease & lease)
{
  auto publisher = std::make_shared<TrackPublisher>(connection, std::move(spec), nullptr, nullptr, lease);
  if (std::holds_alternative<OtherInput>(publisher->spec_.input)) {
    auto stream = std::make_unique<GStreamerStream>(publisher->spec_, *publisher);
    stream->start();
    publisher->gstreamer_stream_ = std::move(stream);
    return publisher;
  }

  auto stream = std::make_shared<RosStream>(std::move(node_interfaces), publisher->spec_, qos_config, *publisher);
  stream->start();
  publisher->ros_stream_ = std::move(stream);
  return publisher;
}

TrackPublisher::TrackPublisher(
  RoomConnection & connection,
  StreamSpec spec,
  EncodedFeedbackReader read_encoded_feedback,
  NowProvider now_provider,
  const ForwardingLease & lease)
: connection_(connection)
, spec_(std::move(spec))
, lease_(lease)
, read_encoded_feedback_(std::move(read_encoded_feedback))
, now_provider_(std::move(now_provider))
{
  if (read_encoded_feedback_ == nullptr) {
    read_encoded_feedback_ = [](const livekit::EncodedVideoSource & source) { return source.takeFeedback(); };
  }
  if (now_provider_ == nullptr) {
    now_provider_ = []() { return std::chrono::steady_clock::now(); };
  }
}

TrackPublisher::~TrackPublisher()
{
  close();
}

std::function<void(const std::string &)> TrackPublisher::makeSendFailureCallback(
  const std::function<void(const std::string & reason)> & on_failed)
{
  return [this, on_failed](const std::string & error) {
    on_failed(error);
    onCaptureFailed(error);
  };
}

PipelineCallbacks TrackPublisher::makePipelineCallbacks(
  std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed)
{
  PipelineCallbacks callbacks;
  callbacks.is_shutdown = std::move(is_shutdown);
  callbacks.on_capture_failed = [this](const std::string & error) { onCaptureFailed(error); };
  auto fail_send = makeSendFailureCallback(on_failed);
  callbacks.on_frame = [this, fail_send = std::move(fail_send)](livekit::VideoFrame frame, std::int64_t timestamp_us) {
    if (!lease_.expired()) {
      const auto generation = pipeline_generation_.load();
      sender_.trySend(
        [this, frame = std::move(frame), timestamp_us, generation](CallbackGate &) {
          capture(frame, timestamp_us, generation);
        },
        fail_send);
    }
  };
  callbacks.on_unpack_failed = [this](const std::string & error) { onSampleUnpackFailed(error); };
  callbacks.on_failed = std::move(on_failed);
  callbacks.on_stopped = [this]() {
    // A publish may return after stop but before the next pipeline starts.
    advancePipelineGeneration();
    sender_.endRun();
  };
  return callbacks;
}

PipelineCallbacks TrackPublisher::makeEncodedPipelineCallbacks(
  std::function<bool()> is_shutdown,
  std::function<void(const std::string & reason)> on_failed,
  std::function<void(const std::string & reason, const std::string & offered_caps)> on_caps_mismatch,
  std::function<void()> request_key_frame)
{
  PipelineCallbacks callbacks;
  callbacks.is_shutdown = std::move(is_shutdown);
  callbacks.on_capture_failed = [this](const std::string & error) { onCaptureFailed(error); };
  auto fail_send = makeSendFailureCallback(on_failed);
  callbacks.on_encoded_frame =
    [this, request_key_frame, fail_send = std::move(fail_send), dropped = false, lease_dropped = false](
      EncodedVideoFrame encoded, bool discontinuous) mutable {
      if (lease_.expired()) {
        lease_dropped = true;
        return;
      }
      // Appsink serializes its samples. Carry a lost frame forward as a gap so
      // later delta frames cannot follow it, even when GStreamer saw no loss.
      // Lease drops are tracked separately so renewal quietly awaits a keyframe.
      const auto generation = pipeline_generation_.load();
      const auto codec = encoded.codec;
      const bool handed_off = sender_.trySend(
        [this,
         encoded = std::move(encoded),
         gap = discontinuous || dropped,
         was_lease_dropped = lease_dropped,
         generation,
         request_key_frame](CallbackGate & notifications) mutable {
          (void)captureEncoded(
            std::move(encoded), [&]() { notifications.run(request_key_frame); }, gap, generation, was_lease_dropped);
        },
        fail_send,
        [this, generation, codec, request_key_frame]() {
          // The replacement camera may wait for this request before sending another frame.
          std::unique_lock<std::mutex> lock(mutex_);
          if (!prepareEncodedCaptureLocked(codec, generation) || !keyFrameRequestDueLocked()) {
            return;
          }
          lock.unlock();
          request_key_frame();
        });
      lease_dropped = false;
      dropped = !handed_off;
    };
  callbacks.on_unpack_failed = [this](const std::string & error) { onSampleUnpackFailed(error); };
  callbacks.on_failed = std::move(on_failed);
  callbacks.on_caps_mismatch = std::move(on_caps_mismatch);
  callbacks.on_stopped = [this]() {
    // A publish may return after stop but before the next pipeline starts.
    awaitKeyFrame();
    sender_.endRun();
  };
  return callbacks;
}

void TrackPublisher::capture(const livekit::VideoFrame & frame, std::int64_t timestamp_us)
{
  capture(frame, timestamp_us, pipeline_generation_.load());
}

void TrackPublisher::capture(const livekit::VideoFrame & frame, std::int64_t timestamp_us, std::uint64_t generation)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto stopped = [&]() { return closed_ || lease_.expired() || generation != pipeline_generation_; };
  if (stopped()) {
    return;
  }

  const int width = frame.width();
  const int height = frame.height();
  if (source_ == nullptr || source_->width() != width || source_->height() != height) {
    const bool republish = published_once_;

    if (track_ != nullptr) {
      tryUnpublish(connection_, track_);
      track_.reset();
      source_.reset();
      if (stopped()) {
        return;
      }
    }
    auto source = std::make_shared<livekit::VideoSource>(width, height);
    auto track =
      connection_.publishVideoTrack(spec_.track_name, source, publishOptionsWithFrameMetadata(spec_.publish_options));
    source_ = std::move(source);
    track_ = std::move(track);
    captured_frame_logged_ = false;

    published_once_ = true;
    // A publish can outlast this pipeline run or its lease. Keep the track for cleanup but drop the stale frame.
    if (stopped()) {
      return;
    }
    if (republish) {
      LogEvent(kLogger, "video_stream_track_republished")
        .fieldOr("stream_key", spec_.stream_key)
        .field("width", width)
        .field("height", height)
        .info();
    }
  }

  source_->captureFrame(frame, captureOptions(timestamp_us));
  if (stopped()) {
    return;
  }
  if (!captured_frame_logged_) {
    LogEvent(kLogger, "video_stream_frame_captured")
      .fieldOr("stream_key", spec_.stream_key)
      .fieldOr("track_name", spec_.track_name)
      .field("width", width)
      .field("height", height)
      .field("timestamp_us", timestamp_us)
      .info();
    captured_frame_logged_ = true;
  }
}

bool TrackPublisher::captureEncoded(
  EncodedVideoFrame encoded, const std::function<void()> & request_key_frame, bool discontinuous)
{
  return captureEncoded(std::move(encoded), request_key_frame, discontinuous, pipeline_generation_.load());
}

bool TrackPublisher::captureEncoded(
  EncodedVideoFrame encoded,
  const std::function<void()> & request_key_frame,
  bool discontinuous,
  std::uint64_t generation,
  bool lease_dropped)
{
  bool sent = false;
  bool key_frame_needed = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!prepareEncodedCaptureLocked(encoded.codec, generation)) {
      return false;
    }
    sent = captureEncodedLocked(std::move(encoded), discontinuous, lease_dropped);
    if (closed_ || generation != pipeline_generation_) {
      return sent;
    }
    // A viewer's request shares the throttle with discarded frames.
    key_frame_needed = (!sent || livekit_key_frame_request_pending_) && !lease_.expired() && keyFrameRequestDueLocked();
    if (key_frame_needed && livekit_key_frame_request_pending_) {
      logViewerKeyFrameRequestLocked();
    }
  }
  // Never call into GStreamer while holding mutex_: the request travels upstream
  // through user-supplied source elements, which may block on their own locks.
  if (key_frame_needed) {
    request_key_frame();
  }
  return sent;
}

bool TrackPublisher::prepareEncodedCaptureLocked(livekit::VideoCodec codec, std::uint64_t generation)
{
  if (closed_ || generation != pipeline_generation_) {
    return false;
  }
  if (capture_generation_ != generation) {
    capture_generation_ = generation;
    awaitKeyFrameLocked(true);
  }
  if (lease_.expired()) {
    // A dropped frame breaks the delta chain even if the lease is renewed before teardown.
    awaitKeyFrameLocked();
    return false;
  }
  // A track keeps the codec it was published with, and LiveKit rejects every frame in another one.
  // Restarting the pipeline or asking the source for a keyframe can't help, so drop the frames
  // without either; if the source goes back to the original codec, it resumes at a keyframe.
  if (encoded_source_ != nullptr && encoded_source_->codec() != codec) {
    awaitKeyFrameLocked();
    logCodecChangedLocked(encoded_source_->codec(), codec);
    return false;
  }
  return true;
}

bool TrackPublisher::captureEncodedLocked(EncodedVideoFrame encoded, bool discontinuous, bool lease_dropped)
{
  livekit::EncodedVideoSource::Frame & frame = encoded.frame;

  // After a gap delta frames can't be decoded; no change while already awaiting a keyframe.
  const bool follows_publish = std::exchange(just_published_, false);
  if (lease_dropped) {
    awaitKeyFrameLocked();
  }
  if (discontinuous && !awaiting_key_frame_) {
    if (!follows_publish) {
      logDiscontinuityLocked();
    }
    if (!frame.is_keyframe) {
      awaitKeyFrameLocked();
    }
  }
  if (awaiting_key_frame_ && !frame.is_keyframe) {
    ++discarded_frame_count_;
    // Before the first publish the source may just not be ready.
    if (encoded_source_ == nullptr) {
      logWaitingForFirstKeyFrameLocked();
    } else {
      checkKeyFrameStallLocked();
    }
    return false;
  }

  if (encoded_source_ == nullptr) {
    publishEncodedSourceLocked(encoded.codec, frame.width, frame.height);
    if (closed_ || lease_.expired() || capture_generation_ != pipeline_generation_) {
      awaitKeyFrameLocked();
      return false;
    }
  }
  if (encoded.lacks_parameter_sets && !parameter_sets_warning_logged_) {
    parameter_sets_warning_logged_ = true;
    LogEvent(kLogger, "video_stream_passthrough_missing_parameter_sets")
      .fieldOr("stream_key", spec_.stream_key)
      .field("codec", passthroughCodecName(encoded.codec))
      .fieldQuoted("hint", missingParameterSetsHint(encoded.codec))
      .warn();
  }
  // Logging a warning can block past the deadline.
  if (closed_ || lease_.expired() || capture_generation_ != pipeline_generation_) {
    awaitKeyFrameLocked();
    return false;
  }
  if (!sendEncodedFrameLocked(frame)) {
    return false;
  }
  if (closed_ || capture_generation_ != pipeline_generation_) {
    if (frame.is_keyframe) {
      livekit_key_frame_request_pending_ = false;
      current_key_frame_stall_timeout_ = kKeyFrameStallTimeout;
    }
    return true;
  }

  if (!captured_frame_logged_) {
    LogEvent(kLogger, "video_stream_frame_captured")
      .fieldOr("stream_key", spec_.stream_key)
      .fieldOr("track_name", spec_.track_name)
      .field("codec", passthroughCodecName(encoded.codec))
      .field("width", frame.width)
      .field("height", frame.height)
      .field("timestamp_us", frame.timestamp_us)
      .info();
    captured_frame_logged_ = true;
  }
  if (awaiting_key_frame_) {
    awaiting_key_frame_ = false;
    awaiting_since_.reset();
    current_key_frame_stall_timeout_ = kKeyFrameStallTimeout;
    logResumedLocked();
  }
  // Cleared before reading feedback so a request reported with this keyframe stays pending.
  if (frame.is_keyframe) {
    livekit_key_frame_request_pending_ = false;
  }
  readEncodedFeedbackLocked();
  checkEncodedBitrateLocked(frame.data.size());
  return true;
}

void TrackPublisher::readEncodedFeedbackLocked()
{
  livekit::EncodedVideoSource::Feedback feedback;
  try {
    feedback = read_encoded_feedback_(*encoded_source_);
  } catch (const std::exception & exc) {
    logThrottledFailureLocked(feedback_failed_log_throttle_, "video_stream_passthrough_feedback_failed", exc.what());
  }
  if (feedback.keyframe_requested) {
    livekit_key_frame_request_pending_ = true;
  }
  if (feedback.rate_control.has_value()) {
    bitrate_monitor_.setTarget(feedback.rate_control->target_bitrate_bps);
  }
}

void TrackPublisher::checkEncodedBitrateLocked(std::size_t frame_bytes)
{
  // Without max_bitrate_bps, LiveKit's target is only a default, so exceeding it proves nothing.
  const auto & encoding = spec_.publish_options.video_encoding;
  if (!encoding.has_value() || encoding->max_bitrate == 0U) {
    return;
  }

  const auto bitrate_bps = bitrate_monitor_.record(frame_bytes, now_provider_());
  if (!bitrate_bps.has_value()) {
    return;
  }

  LogEvent(kLogger, "video_stream_passthrough_over_budget")
    .fieldOr("stream_key", spec_.stream_key)
    .field("bitrate_bps", *bitrate_bps)
    .field("target_bitrate_bps", bitrate_monitor_.targetBitrateBps())
    .warn();
}

void TrackPublisher::logViewerKeyFrameRequestLocked()
{
  const std::size_t pending = viewer_key_frame_request_log_throttle_.record();
  if (pending == 0U) {
    return;
  }

  LogEvent(kLogger, "video_stream_passthrough_viewer_key_frame_request")
    .fieldOr("stream_key", spec_.stream_key)
    .field("count", pending)
    .info();
}

void TrackPublisher::logCodecChangedLocked(livekit::VideoCodec published_codec, livekit::VideoCodec source_codec)
{
  const std::size_t pending = codec_changed_log_throttle_.record();
  if (pending == 0U) {
    return;
  }

  LogEvent(kLogger, "video_stream_passthrough_codec_changed")
    .fieldOr("stream_key", spec_.stream_key)
    .field("published_codec", passthroughCodecName(published_codec))
    .field("source_codec", passthroughCodecName(source_codec))
    .fieldQuoted("hint", "the source codec has changed; restart the bridge to publish it")
    .field("count", pending)
    .warn();
}

void TrackPublisher::logThrottledFailureLocked(EventThrottle & throttle, const char * event, const std::string & error)
{
  const std::size_t pending = throttle.record();
  if (pending == 0U) {
    return;
  }

  LogEvent(kLogger, event)
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .field("count", pending)
    .warn();
}

void TrackPublisher::logWaitingForFirstKeyFrameLocked()
{
  const std::size_t pending = waiting_log_throttle_.record();
  if (pending == 0U) {
    return;
  }

  LogEvent(kLogger, "video_stream_passthrough_waiting_for_key_frame")
    .fieldOr("stream_key", spec_.stream_key)
    .field("discarded_frames", discarded_frame_count_)
    .field("count", pending)
    .info();
}

void TrackPublisher::logResumedLocked()
{
  // While throttled, keep counting so the next log includes these frames.
  if (discarded_frame_count_ == 0U) {
    return;
  }
  const std::size_t pending = resumed_log_throttle_.record();
  if (pending == 0U) {
    return;
  }

  LogEvent(kLogger, "video_stream_passthrough_resumed")
    .fieldOr("stream_key", spec_.stream_key)
    .field("discarded_frames", discarded_frame_count_)
    .field("count", pending)
    .info();
  discarded_frame_count_ = 0U;
}

bool TrackPublisher::sendEncodedFrameLocked(livekit::EncodedVideoSource::Frame & frame)
{
  frame.metadata = userTimestampMetadata(frame.timestamp_us);
  std::string error = "LiveKit did not accept the encoded frame.";
  bool accepted = false;
  try {
    accepted = encoded_source_->captureFrame(frame);
  } catch (const std::invalid_argument & exc) {
    // The SDK rejected this frame. Other exceptions restart the pipeline, which calls
    // awaitKeyFrame(), so later frames can't follow a lost one.
    error = exc.what();
  }
  if (accepted) {
    return true;
  }

  // Not awaitKeyFrameLocked(): resetting the throttle would request a keyframe after every failure.
  awaiting_key_frame_ = true;
  if (closed_ || capture_generation_ != pipeline_generation_) {
    return false;
  }
  logThrottledFailureLocked(send_failed_log_throttle_, "video_stream_passthrough_send_failed", error);
  checkKeyFrameStallLocked();
  return false;
}

void TrackPublisher::awaitKeyFrame()
{
  advancePipelineGeneration();
}

void TrackPublisher::advancePipelineGeneration()
{
  ++pipeline_generation_;
}

void TrackPublisher::logDiscontinuityLocked()
{
  const std::size_t pending = discontinuity_log_throttle_.record();
  if (pending == 0U) {
    return;
  }

  LogEvent(kLogger, "video_stream_passthrough_discontinuity")
    .fieldOr("stream_key", spec_.stream_key)
    .field("count", pending)
    .warn();
}

void TrackPublisher::awaitKeyFrameLocked(bool new_run)
{
  // The stall clock begins with the first frame after a (re)start.
  awaiting_since_.reset();
  if (awaiting_key_frame_ && !new_run) {
    return;
  }

  awaiting_key_frame_ = true;
  // The first discarded frame requests a keyframe immediately; later requests stay throttled.
  key_frame_request_throttle_.reset();
}

bool TrackPublisher::keyFrameRequestDueLocked()
{
  return key_frame_request_throttle_.record() > 0U;
}

// Throwing restarts the pipeline, the only way out when a source never sends a keyframe again.
void TrackPublisher::checkKeyFrameStallLocked()
{
  const auto now = now_provider_();
  if (!awaiting_since_.has_value()) {
    awaiting_since_ = now;
  }
  const auto waited = now - *awaiting_since_;
  if (waited < current_key_frame_stall_timeout_) {
    return;
  }

  const auto waited_ms = std::chrono::duration_cast<std::chrono::milliseconds>(waited).count();
  LogEvent(kLogger, "video_stream_passthrough_key_frame_stalled")
    .fieldOr("stream_key", spec_.stream_key)
    .field("waited_ms", waited_ms)
    .field("timeout_ms", current_key_frame_stall_timeout_.count())
    .warn();
  current_key_frame_stall_timeout_ =
    std::min(current_key_frame_stall_timeout_ * 2, std::chrono::milliseconds(kMaxKeyFrameStallTimeout));
  throw std::runtime_error("no keyframe for " + std::to_string(waited_ms) + " ms");
}

void TrackPublisher::publishEncodedSourceLocked(livekit::VideoCodec codec, std::uint32_t width, std::uint32_t height)
{
  auto source = std::make_shared<livekit::EncodedVideoSource>(codec, static_cast<int>(width), static_cast<int>(height));
  // LiveKit rejects every frame when the source's codec and the track's differ.
  livekit::TrackPublishOptions options = publishOptionsWithFrameMetadata(spec_.publish_options);
  options.video_codec = codec;
  auto track = connection_.publishVideoTrack(spec_.track_name, source, options);
  encoded_source_ = std::move(source);
  track_ = std::move(track);
  just_published_ = true;
}

void TrackPublisher::close()
{
  closed_ = true;
  if (ros_stream_ != nullptr) {
    ros_stream_->close();
  }
  if (gstreamer_stream_ != nullptr) {
    gstreamer_stream_->close();
  }
  sender_.close();
  tryUnpublish(connection_, std::exchange(track_, nullptr));
}

void TrackPublisher::onSampleUnpackFailed(const std::string & error)
{
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "video_stream_sample_unpack_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::onCaptureFailed(const std::string & error)
{
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "video_stream_capture_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::onRestartFailed(const std::string & error)
{
  if (closed_) {
    return;
  }

  const std::size_t pending = restart_failed_log_throttle_.record();
  if (pending == 0U) {
    return;
  }

  LogEvent(kLogger, "video_stream_restart_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .field("count", pending)
    .warn();
}

void TrackPublisher::onAppsrcPushFailed(const std::string & error)
{
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "video_stream_push_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

}  // namespace livekit_ros2_bridge::video
