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

#include "audio/track_publisher.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "audio/gstreamer_pipeline.hpp"
#include "audio/gstreamer_stream.hpp"
#include "livekit/local_audio_track.h"
#include "rclcpp/logging.hpp"
#include "utils/log_event.hpp"

namespace livekit_ros2_bridge::audio
{

namespace
{

const auto kLogger = rclcpp::get_logger("livekit_ros2_bridge.audio_track_publisher");
// Buffered AudioSource mode. A GStreamer source can deliver variable-size buffers
// (not fixed 10 ms frames), and buffered mode smooths those for WebRTC. The LiveKit
// header recommends queue_size_ms == 0 for hardware-paced capture; this is a
// deliberate exception for a GStreamer producer. A capture tie-up is recovered by
// dropping frames (see capture()), never by tearing down the pipeline.
constexpr int kAudioSourceQueueSizeMs = 100;
static_assert(
  kAudioSourceQueueSizeMs >= 10 && kAudioSourceQueueSizeMs % 10 == 0,
  "kAudioSourceQueueSizeMs must be a positive multiple of 10 ms");
constexpr auto kFailureLogInterval = std::chrono::seconds(1);

void tryUnpublish(RoomConnection & connection, const std::shared_ptr<livekit::LocalAudioTrack> & track) noexcept
{
  if (track == nullptr) {
    return;
  }

  try {
    connection.unpublishAudioTrack(track);
  } catch (...) {
  }
}

}  // namespace

std::shared_ptr<TrackPublisher> TrackPublisher::create(
  RoomConnection & connection, StreamSpec spec, const ForwardingLease & lease)
{
  auto publisher = std::make_shared<TrackPublisher>(connection, std::move(spec), kDefaultPublishRetryInterval, lease);
  auto stream = std::make_unique<GStreamerStream>(publisher->spec_, *publisher);
  stream->start();
  publisher->gstreamer_stream_ = std::move(stream);
  return publisher;
}

TrackPublisher::TrackPublisher(
  RoomConnection & connection,
  StreamSpec spec,
  std::chrono::milliseconds publish_retry_interval,
  const ForwardingLease & lease)
: connection_(connection)
, spec_(std::move(spec))
, lease_(lease)
, publish_retry_interval_(publish_retry_interval)
{}

TrackPublisher::~TrackPublisher()
{
  close();
}

PipelineCallbacks TrackPublisher::makePipelineCallbacks(
  std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed)
{
  PipelineCallbacks callbacks;
  callbacks.is_shutdown = std::move(is_shutdown);
  callbacks.on_capture_failed = [this](const std::string & error) { onCaptureFailed(error); };
  std::function<void(const std::string &)> on_async_failed = [this, on_failed](const std::string & error) {
    on_failed(error);
    onCaptureFailed(error);
  };
  callbacks.on_frame = [this, on_async_failed = std::move(on_async_failed)](livekit::AudioFrame frame) {
    if (!lease_.expired()) {
      sender_.trySend([this, frame = std::move(frame)](CallbackGate & run) { capture(frame, &run); }, on_async_failed);
    }
  };
  callbacks.on_unpack_failed = [this](const std::string & error) { onSampleUnpackFailed(error); };
  callbacks.on_failed = std::move(on_failed);
  callbacks.on_stopped = [this]() { sender_.endRun(); };
  return callbacks;
}

void TrackPublisher::capture(const livekit::AudioFrame & frame)
{
  capture(frame, nullptr);
}

void TrackPublisher::capture(const livekit::AudioFrame & frame, const CallbackGate * run)
{
  const auto stopped = [&]() { return closed_ || lease_.expired() || (run != nullptr && run->isClosed()); };
  if (stopped()) {
    return;
  }
  if (frame.sampleRate() <= 0 || frame.numChannels() <= 0 || frame.samplesPerChannel() <= 0) {
    return;
  }
  if (
    static_cast<std::size_t>(frame.samplesPerChannel()) >
    frame.data().size() / static_cast<std::size_t>(frame.numChannels()))
  {
    logTransientFailure("audio_stream_capture_failed_drop", "audio frame buffer smaller than declared dimensions");
    return;
  }

  if (source_ == nullptr) {
    // The bridge tail forces mono 48 kHz, so the first sample's caps define the
    // AudioSource for the life of the stream. A failed publish is a LiveKit-side
    // hiccup, not a pipeline fault: keep the pipeline alive, drop this frame, and
    // retry the publish after a short backoff. Escalating to a GStreamer error
    // would tear the pipeline down and immediately fail again on its first frame,
    // producing an endless stop/start cycle for a source that is perfectly fine.
    //
    // No bridge-side republish machinery exists on purpose: livekit-client-sdk-cpp
    // v1.6.0 (Rust core handle_restarted, submodule commit 06371a3) auto-republishes
    // every local track after a full reconnect, reusing bound sources. Residual
    // risk is an SDK republish failure, which surfaces as a silent track gap
    // rather than being handled here.
    const auto now = std::chrono::steady_clock::now();
    if (now < next_publish_attempt_) {
      return;
    }

    try {
      auto source =
        std::make_shared<livekit::AudioSource>(frame.sampleRate(), frame.numChannels(), kAudioSourceQueueSizeMs);
      if (stopped()) {
        return;
      }
      auto track = connection_.publishAudioTrack(spec_.track_name, source, spec_.publish_options);
      source_ = std::move(source);
      track_ = std::move(track);
      captured_frame_logged_ = false;
    } catch (const std::exception & exc) {
      next_publish_attempt_ = now + publish_retry_interval_;
      logTransientFailure("audio_stream_publish_failed_retry", exc.what());
      return;
    }
  }

  if (stopped()) {
    return;
  }

  try {
    // The SDK drains large buffers one queue at a time. Submit those slices separately
    // so expiry or shutdown can interrupt a long sample. A timeout can leave a send pending.
    const int samples_per_10ms = std::max(1, frame.sampleRate() / 100);
    const int slice_size = samples_per_10ms * (kAudioSourceQueueSizeMs / 10);
    for (int offset = 0; offset < frame.samplesPerChannel();) {
      if (stopped()) {
        return;
      }
      const int count = std::min(slice_size, frame.samplesPerChannel() - offset);
      if (count == frame.samplesPerChannel()) {
        source_->captureFrame(frame, 0);
      } else {
        const auto channels = static_cast<std::ptrdiff_t>(frame.numChannels());
        const auto first = frame.data().begin() + offset * channels;
        const auto last = first + count * channels;
        source_->captureFrame({{first, last}, frame.sampleRate(), frame.numChannels(), count}, 0);
      }
      offset += count;
    }
  } catch (const std::exception & exc) {
    logTransientFailure("audio_stream_capture_failed_drop", exc.what());
    return;
  }

  if (stopped()) {
    return;
  }
  if (!captured_frame_logged_) {
    LogEvent(kLogger, "audio_stream_frame_captured")
      .fieldOr("stream_key", spec_.stream_key)
      .fieldOr("track_name", spec_.track_name)
      .field("sample_rate", frame.sampleRate())
      .field("channels", frame.numChannels())
      .info();
    captured_frame_logged_ = true;
  }
}

void TrackPublisher::logTransientFailure(const char * event_name, const std::string & error)
{
  const auto now = std::chrono::steady_clock::now();
  if (now < next_failure_log_) {
    return;
  }
  next_failure_log_ = now + kFailureLogInterval;

  LogEvent(kLogger, event_name)
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOr("track_name", spec_.track_name)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::close()
{
  closed_ = true;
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

  LogEvent(kLogger, "audio_stream_sample_unpack_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::onCaptureFailed(const std::string & error)
{
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "audio_stream_capture_failed")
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

  LogEvent(kLogger, "audio_stream_restart_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .field("count", pending)
    .warn();
}

}  // namespace livekit_ros2_bridge::audio
