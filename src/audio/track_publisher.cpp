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

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "audio/gstreamer_pipeline.hpp"
#include "audio/gstreamer_stream.hpp"
#include "livekit/local_audio_track.h"
#include "rclcpp/logging.hpp"
#include "utils/blocking_call_runner.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"
#include "utils/serial_worker.hpp"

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
constexpr auto kFailureLogInterval = std::chrono::seconds(1);
constexpr auto kLogThrottle = std::chrono::seconds(5);
// Safety bound on queued frames and worker tasks, far above what kMaxQueuedAudioDuration allows.
constexpr std::size_t kMaxQueuedFrames = 1024U;

std::chrono::microseconds frameDuration(const livekit::AudioFrame & frame)
{
  if (frame.sampleRate() <= 0) {
    return std::chrono::microseconds{0};
  }
  return std::chrono::microseconds{
    static_cast<std::int64_t>(frame.samplesPerChannel()) * 1'000'000 / frame.sampleRate()};
}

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

// All state and logic. Worker tasks keep it alive while they run, so it can outlive the wrapper
// when an SDK call is stuck.
class TrackPublisher::Core : public std::enable_shared_from_this<Core>
{
public:
  Core(RoomConnection & connection, StreamSpec spec, std::chrono::milliseconds publish_retry_interval, Seams seams);

  const StreamSpec & spec() const
  {
    return spec_;
  }

  void attachStream(std::unique_ptr<GStreamerStream> stream);
  PipelineCallbacks makePipelineCallbacks(
    std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed);

  // Runs on the worker in production, so the members it touches without a lock are worker-confined.
  void capture(const livekit::AudioFrame & frame);
  void submitFrame(livekit::AudioFrame frame);

  void close();

  void onSampleUnpackFailed(const std::string & error);
  void onCaptureFailed(const std::string & error);
  void onRestartFailed(const std::string & error);

private:
  std::chrono::steady_clock::time_point now() const
  {
    return seams_.now ? seams_.now() : std::chrono::steady_clock::now();
  }

  void captureNextBackloggedFrame();
  void logDroppedFrames(std::size_t dropped_now);

  // Publishes a source for the first frame; returns null while backing off, after a failed publish,
  // or when close() ran meanwhile. Holds no lock across the SDK calls.
  std::shared_ptr<livekit::AudioSource> publishSource(const livekit::AudioFrame & frame);

  // Logs a transient LiveKit failure at most once per interval. Worker-confined.
  void logTransientFailure(const char * event_name, const std::string & error);

  // Borrowed: the connection is never destroyed while a runner job can still use it.
  RoomConnection & connection_;
  const std::shared_ptr<utils::BlockingCallRunner> runner_;
  const StreamSpec spec_;
  const std::chrono::milliseconds publish_retry_interval_;
  const Seams seams_;

  // Guards closed_, restart_failed_log_throttle_ and the stream, source and track handles. Never held
  // across an SDK call; the on*Failed handlers log while holding it.
  mutable std::mutex mutex_;
  bool closed_ = false;
  // A source that stays broken fails every restart; log it once per interval.
  EventThrottle restart_failed_log_throttle_{kLogThrottle};
  std::unique_ptr<GStreamerStream> gstreamer_stream_;
  std::shared_ptr<livekit::AudioSource> source_;
  std::shared_ptr<livekit::LocalAudioTrack> track_;

  // Touched only by the worker, or by the caller of capture() when no worker is in use.
  bool captured_frame_logged_ = false;
  // Backoff before the next (re)publish attempt after a LiveKit publish failure. Keeps a
  // dead room from turning a healthy pipeline into a per-frame publish storm.
  std::chrono::steady_clock::time_point next_publish_attempt_{};
  // Throttle for transient-failure logging so a persistent hiccup cannot flood the log.
  std::chrono::steady_clock::time_point next_failure_log_{};

  // Serializes submitFrame() against close(), so a racing frame is queued and counted or refused.
  std::mutex submit_mutex_;
  // Frames wait here, not in the worker, so the oldest can be dropped by their total duration.
  // Each submitted frame also posts one task, which takes the oldest frame left, if any.
  mutable std::mutex backlog_mutex_;
  std::deque<livekit::AudioFrame> backlog_;
  std::chrono::microseconds backlog_duration_{0};

  // Drops are expected while the first publish stalls the worker, so they are not a warning until
  // that publish has succeeded.
  std::atomic<bool> first_publish_succeeded_{false};
  EventThrottle dropped_log_throttle_{kLogThrottle};
  EventThrottle startup_dropped_log_throttle_{kLogThrottle};

  const std::unique_ptr<utils::SerialWorker> worker_;
};

TrackPublisher::Core::Core(
  RoomConnection & connection, StreamSpec spec, std::chrono::milliseconds publish_retry_interval, Seams seams)
: connection_(connection)
, runner_(connection.blockingCalls())
, spec_(std::move(spec))
, publish_retry_interval_(publish_retry_interval)
, seams_(std::move(seams))
, worker_(std::make_unique<utils::SerialWorker>(
    runner_, "audio_capture:" + spec_.stream_key, kMaxQueuedFrames, utils::BlockingCallRunner::Priority::Droppable))
{}

void TrackPublisher::Core::attachStream(std::unique_ptr<GStreamerStream> stream)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (closed_) {
    return;
  }
  gstreamer_stream_ = std::move(stream);
}

PipelineCallbacks TrackPublisher::Core::makePipelineCallbacks(
  std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed)
{
  // The stream lives in this core and is closed before it goes, so `this` outlives every callback.
  return PipelineCallbacks{
    std::move(is_shutdown),
    [this](livekit::AudioFrame frame) { submitFrame(std::move(frame)); },
    [this](const std::string & error) { onSampleUnpackFailed(error); },
    [this](const std::string & error) { onCaptureFailed(error); },
    std::move(on_failed),
  };
}

void TrackPublisher::Core::submitFrame(livekit::AudioFrame frame)
{
  const std::lock_guard<std::mutex> submit_lock(submit_mutex_);
  if (closed_) {
    return;
  }

  std::size_t dropped_now = 0U;
  {
    const std::lock_guard<std::mutex> lock(backlog_mutex_);
    backlog_duration_ += frameDuration(frame);
    backlog_.push_back(std::move(frame));
    // The newest frame always stays, even when it alone is longer than the cap.
    while (backlog_.size() > 1U && (backlog_duration_ > kMaxQueuedAudioDuration || backlog_.size() > kMaxQueuedFrames))
    {
      backlog_duration_ -= frameDuration(backlog_.front());
      backlog_.pop_front();
      ++dropped_now;
    }
  }
  if (seams_.after_submit_queued) {
    seams_.after_submit_queued();
  }

  // The task holds the core weakly while queued and strongly while it runs.
  const bool posted = worker_->postTo(weak_from_this(), [](Core & core) { core.captureNextBackloggedFrame(); });
  if (!posted) {
    // The runner refused the drain, so the worker lost its tasks and nothing will take the frames.
    const std::lock_guard<std::mutex> lock(backlog_mutex_);
    dropped_now += backlog_.size();
    backlog_.clear();
    backlog_duration_ = std::chrono::microseconds{0};
  }
  logDroppedFrames(dropped_now);
}

void TrackPublisher::Core::captureNextBackloggedFrame()
{
  std::optional<livekit::AudioFrame> frame;
  {
    const std::lock_guard<std::mutex> lock(backlog_mutex_);
    if (backlog_.empty()) {
      return;
    }
    frame = std::move(backlog_.front());
    backlog_.pop_front();
    backlog_duration_ -= frameDuration(*frame);
  }

  capture(*frame);
}

void TrackPublisher::Core::logDroppedFrames(std::size_t dropped_now)
{
  const bool published = first_publish_succeeded_.load(std::memory_order_acquire);
  EventThrottle & throttle = published ? dropped_log_throttle_ : startup_dropped_log_throttle_;
  std::size_t pending = 0U;
  for (std::size_t counted = 0U; counted < dropped_now; ++counted) {
    const std::size_t recorded = throttle.record();
    if (recorded != 0U) {
      pending = recorded;
    }
  }
  if (pending == 0U) {
    return;
  }

  LogEvent event(kLogger, "audio_stream_frames_dropped");
  event.fieldOr("stream_key", spec_.stream_key).fieldOr("track_name", spec_.track_name).field("count", pending);
  if (published) {
    event.warn();
    return;
  }
  event.info();
}

void TrackPublisher::Core::capture(const livekit::AudioFrame & frame)
{
  std::shared_ptr<livekit::AudioSource> source;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return;
    }
    source = source_;
  }

  if (source == nullptr) {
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
    source = publishSource(frame);
    if (source == nullptr) {
      return;
    }
  }

  try {
    if (seams_.capture_frame) {
      seams_.capture_frame(*source, frame);
    } else {
      source->captureFrame(frame);
    }
  } catch (const std::exception & exc) {
    // captureFrame can time out when the LiveKit sink is backpressured; drop this
    // frame but keep the pipeline and track alive rather than failing the stream.
    logTransientFailure("audio_stream_capture_failed_drop", exc.what());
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

std::shared_ptr<livekit::AudioSource> TrackPublisher::Core::publishSource(const livekit::AudioFrame & frame)
{
  const auto current_time = now();
  if (current_time < next_publish_attempt_) {
    return nullptr;
  }

  std::shared_ptr<livekit::AudioSource> source;
  std::shared_ptr<livekit::LocalAudioTrack> track;
  try {
    source = std::make_shared<livekit::AudioSource>(frame.sampleRate(), frame.numChannels(), kAudioSourceQueueSizeMs);
    track = connection_.publishAudioTrack(spec_.track_name, source, spec_.publish_options);
  } catch (const std::exception & exc) {
    next_publish_attempt_ = current_time + publish_retry_interval_;
    logTransientFailure("audio_stream_publish_failed_retry", exc.what());
    return nullptr;
  }

  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!closed_) {
      source_ = source;
      track_ = track;
      captured_frame_logged_ = false;
      first_publish_succeeded_.store(true, std::memory_order_release);
      return source;
    }
  }

  // close() ran while publishing and never saw this track, so discard it here.
  tryUnpublish(connection_, track);
  return nullptr;
}

void TrackPublisher::Core::logTransientFailure(const char * event_name, const std::string & error)
{
  const auto current_time = now();
  if (current_time < next_failure_log_) {
    return;
  }
  next_failure_log_ = current_time + kFailureLogInterval;

  LogEvent(kLogger, event_name)
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOr("track_name", spec_.track_name)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::Core::close()
{
  // Stop streams outside mutex_; their callbacks can re-enter this publisher.
  std::unique_ptr<GStreamerStream> gstreamer_stream;
  std::shared_ptr<livekit::AudioSource> source;
  std::shared_ptr<livekit::LocalAudioTrack> track;
  std::size_t dropped_on_close = 0U;
  {
    const std::lock_guard<std::mutex> submit_lock(submit_mutex_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) {
        return;
      }

      closed_ = true;
      gstreamer_stream = std::move(gstreamer_stream_);
      source = std::move(source_);
      track = std::move(track_);
    }

    // Drops the queued frames. A running task finishes on its own thread; one that is mid-publish
    // sees closed_ and unpublishes its late track itself.
    worker_->close();
    {
      const std::lock_guard<std::mutex> lock(backlog_mutex_);
      dropped_on_close = backlog_.size();
      backlog_.clear();
      backlog_duration_ = std::chrono::microseconds{0};
    }
  }
  logDroppedFrames(dropped_on_close);
  if (gstreamer_stream != nullptr) {
    gstreamer_stream->close();
  }
  if (track == nullptr) {
    return;
  }

  // Required work, so it gets the runner's headroom above the cap. If the runner refuses, the track
  // stays published until the room disconnects.
  RoomConnection * const connection = &connection_;
  runner_->run(
    "audio_unpublish:" + spec_.track_name,
    [connection, track = std::move(track), source = std::move(source)](utils::BlockingCallRunner::Lease &) {
      tryUnpublish(*connection, track);
    },
    utils::BlockingCallRunner::Priority::Required);
}

void TrackPublisher::Core::onSampleUnpackFailed(const std::string & error)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "audio_stream_sample_unpack_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::Core::onCaptureFailed(const std::string & error)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "audio_stream_capture_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::Core::onRestartFailed(const std::string & error)
{
  std::lock_guard<std::mutex> lock(mutex_);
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

std::shared_ptr<TrackPublisher> TrackPublisher::create(
  RoomConnection & connection, StreamSpec spec, std::chrono::milliseconds publish_retry_interval, Seams seams)
{
  auto publisher =
    std::make_shared<TrackPublisher>(connection, std::move(spec), publish_retry_interval, std::move(seams));
  auto stream = std::make_unique<GStreamerStream>(publisher->spec(), *publisher);
  GStreamerStream * const started_stream = stream.get();
  // Attached first, so a start() that throws still leaves the stream owned and closed with the publisher.
  publisher->core_->attachStream(std::move(stream));
  started_stream->start();
  return publisher;
}

TrackPublisher::TrackPublisher(
  RoomConnection & connection, StreamSpec spec, std::chrono::milliseconds publish_retry_interval, Seams seams)
: core_(std::make_shared<Core>(connection, std::move(spec), publish_retry_interval, std::move(seams)))
{}

TrackPublisher::~TrackPublisher()
{
  core_->close();
}

const StreamSpec & TrackPublisher::spec() const
{
  return core_->spec();
}

PipelineCallbacks TrackPublisher::makePipelineCallbacks(
  std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed)
{
  return core_->makePipelineCallbacks(std::move(is_shutdown), std::move(on_failed));
}

void TrackPublisher::capture(const livekit::AudioFrame & frame)
{
  core_->capture(frame);
}

void TrackPublisher::submitFrame(livekit::AudioFrame frame)
{
  const std::shared_ptr<Core> core = core_;
  core->submitFrame(std::move(frame));
}

void TrackPublisher::onRestartFailed(const std::string & error)
{
  core_->onRestartFailed(error);
}

}  // namespace livekit_ros2_bridge::audio
