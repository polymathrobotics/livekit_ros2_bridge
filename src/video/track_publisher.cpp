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
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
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
#include "utils/blocking_call_runner.hpp"
#include "utils/event_throttle.hpp"
#include "utils/log_event.hpp"
#include "utils/serial_worker.hpp"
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

// Everything a publisher owns. Pipeline threads only post to worker_; the worker runs the SDK calls
// and owns the capture state, so no lock is ever held across an SDK call.
class TrackPublisher::Core final : public std::enable_shared_from_this<Core>
{
public:
  Core(
    RoomConnection & connection,
    StreamSpec spec,
    EncodedFeedbackReader read_encoded_feedback,
    NowProvider now_provider,
    RawFrameSender send_raw_frame,
    EncodedFrameSender send_encoded_frame);

  Core(const Core &) = delete;
  Core & operator=(const Core &) = delete;
  Core(Core &&) = delete;
  Core & operator=(Core &&) = delete;

  const StreamSpec & spec() const
  {
    return spec_;
  }

  void attachStream(std::shared_ptr<RosStream> stream);
  void attachStream(std::shared_ptr<GStreamerStream> stream);

  PipelineCallbacks makePipelineCallbacks(
    std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed);
  PipelineCallbacks makeEncodedPipelineCallbacks(
    std::function<bool()> is_shutdown,
    std::function<void(const std::string & reason)> on_failed,
    std::function<void(const std::string & reason, const std::string & offered_caps)> on_caps_mismatch,
    std::function<void()> request_key_frame);

  // Synchronous, for tests: they run on the calling thread.
  void capture(const livekit::VideoFrame & frame, std::int64_t timestamp_us);
  bool captureEncoded(EncodedVideoFrame encoded, const std::function<void()> & request_key_frame, bool discontinuous);

  // Called on a pipeline thread: queue the work for the worker and return.
  void submitFrame(livekit::VideoFrame frame, std::int64_t timestamp_us);
  void submitEncoded(
    EncodedVideoFrame encoded, std::shared_ptr<const std::function<void()>> request_key_frame, bool discontinuous);
  void awaitKeyFrame();

  void close();

  void onSampleUnpackFailed(const std::string & error);
  void onCaptureFailed(const std::string & error);
  void onRestartFailed(const std::string & error);
  void onAppsrcPushFailed(const std::string & error);

private:
  struct EncodedOutcome
  {
    bool sent = false;
    bool key_frame_needed = false;
  };

  // Keeps a track being replaced reachable until its unpublish finishes. Only the first caller,
  // the worker or close's Required retry, invokes the SDK unpublish; the other is a no-op.
  struct RetiringTrack
  {
    std::shared_ptr<livekit::LocalVideoTrack> track;
    std::shared_ptr<livekit::VideoSource> source;
    std::atomic<bool> unpublish_claimed{false};
    std::atomic<bool> unpublish_finished{false};
  };

  static constexpr auto kKeyFrameRequestInterval = std::chrono::milliseconds(500);
  // How long a published track may wait for a keyframe before the pipeline restarts.
  static constexpr auto kKeyFrameStallTimeout = std::chrono::seconds(5);
  // A restart of a source with a long keyframe interval can need longer than the base to get one.
  static constexpr auto kMaxKeyFrameStallTimeout = std::chrono::seconds(30);
  static constexpr auto kLogThrottle = std::chrono::seconds(5);
  // Raw video keeps only the newest frame; encoded video queues about a second, and a longer backlog is a gap.
  static constexpr std::size_t kRawQueueCapacity = 1U;
  static constexpr std::size_t kEncodedQueueCapacity = 30U;

  static std::size_t queueCapacity(const StreamSpec & spec);

  // Worker side. Only the worker, or a test calling the synchronous API, runs these.
  void captureOnWorker(const livekit::VideoFrame & frame, std::int64_t timestamp_us);
  std::shared_ptr<livekit::VideoSource> republishOnWorker(int width, int height);
  static void unpublishRetiringTrack(RoomConnection & connection, const std::shared_ptr<RetiringTrack> & retiring);
  EncodedOutcome captureEncodedOnWorker(EncodedVideoFrame encoded, bool discontinuous);
  bool captureEncodedFrameOnWorker(
    EncodedVideoFrame encoded, bool discontinuous, std::shared_ptr<livekit::EncodedVideoSource> & source);
  void logWaitingForFirstKeyFrameOnWorker();
  bool sendEncodedFrameOnWorker(const livekit::EncodedVideoSource & source, livekit::EncodedVideoSource::Frame & frame);
  void awaitKeyFrameOnWorker();
  bool keyFrameRequestDueOnWorker();
  void checkKeyFrameStallOnWorker();
  std::shared_ptr<livekit::EncodedVideoSource> publishEncodedSourceOnWorker(
    livekit::VideoCodec codec, std::uint32_t width, std::uint32_t height);
  void readEncodedFeedbackOnWorker(const livekit::EncodedVideoSource & source);
  void checkEncodedBitrateOnWorker(std::size_t frame_bytes);
  void logResumedOnWorker();
  void logDiscontinuityOnWorker();
  void logViewerKeyFrameRequestOnWorker();
  void logCodecChangedOnWorker(livekit::VideoCodec published_codec, livekit::VideoCodec source_codec);
  void logThrottledFailureOnWorker(EventThrottle & throttle, const char * event, const std::string & error);

  void runEncodedTask(
    std::uint64_t sequence,
    std::uint64_t failure_generation,
    EncodedVideoFrame encoded,
    const std::shared_ptr<const std::function<void()>> & request_key_frame,
    bool discontinuous);
  void requestKeyFrameFromWorker(const std::function<void()> & request_key_frame, std::uint64_t failure_generation);

  void rethrowStoredFailure();
  void storeFailure(std::exception_ptr failure, std::uint64_t failure_generation);
  // A restart makes a failure that an earlier pipeline's frame left behind stale.
  void discardStoredFailure();

  RoomConnection & connection_;
  const StreamSpec spec_;
  EncodedFeedbackReader read_encoded_feedback_;
  NowProvider now_provider_;
  RawFrameSender send_raw_frame_;
  EncodedFrameSender send_encoded_frame_;
  const std::shared_ptr<utils::BlockingCallRunner> runner_;
  const std::unique_ptr<utils::SerialWorker> worker_;

  // Guards closed_ and the stream, source and track handles. Never held across an SDK call; the
  // on*Failed handlers log while holding it.
  std::mutex mutex_;
  bool closed_ = false;
  std::shared_ptr<RosStream> ros_stream_;
  std::shared_ptr<GStreamerStream> gstreamer_stream_;
  std::shared_ptr<livekit::VideoSource> source_;
  std::shared_ptr<livekit::LocalVideoTrack> track_;
  std::shared_ptr<RetiringTrack> retiring_track_;
  std::shared_ptr<livekit::EncodedVideoSource> encoded_source_;
  // A source that stays broken fails every restart; log it once per interval.
  EventThrottle restart_failed_log_throttle_{kLogThrottle};

  // Set by the worker, thrown by the next submit on a pipeline thread so the pipeline restarts. The
  // generation advances at every restart, and a failure from a task posted before it is discarded.
  std::mutex failure_mutex_;
  std::exception_ptr stored_failure_;
  std::atomic<bool> has_stored_failure_{false};
  std::atomic<std::uint64_t> failure_generation_{0U};

  // Numbers every posted encoded task, so the worker can tell that the queue dropped some.
  std::atomic<std::uint64_t> next_sequence_{0U};
  // Set when awaitKeyFrame() could not post; the next encoded task acts on it.
  std::atomic<bool> await_key_frame_unposted_{false};

  // Touched only on the worker (or by a test on its own thread).
  std::uint64_t last_sequence_ = 0U;
  // Doubles after each stall restart and persists across them; a sent keyframe resets it.
  std::chrono::milliseconds current_key_frame_stall_timeout_ = kKeyFrameStallTimeout;
  bool published_once_ = false;
  bool captured_frame_logged_ = false;
  bool awaiting_key_frame_ = true;
  // Only set while awaiting_key_frame_, by the first frame the wait discards or fails, so a slow
  // camera start doesn't count.
  std::optional<std::chrono::steady_clock::time_point> awaiting_since_;
  // Set by a publish, which stalls the worker, so a gap right after it is expected.
  bool just_published_ = false;
  // LiveKit asks once and then drops delta frames until a keyframe arrives, so keep asking the source.
  bool livekit_key_frame_request_pending_ = false;
  // Warn once: the cause is the source's setup, and the publisher outlives restarts.
  bool parameter_sets_warning_logged_ = false;
  std::size_t discarded_frame_count_ = 0U;
  EventThrottle key_frame_request_throttle_{kKeyFrameRequestInterval};
  EventThrottle discontinuity_log_throttle_{kLogThrottle};
  EventThrottle resumed_log_throttle_{kLogThrottle};
  EventThrottle waiting_log_throttle_{kLogThrottle};
  EventThrottle viewer_key_frame_request_log_throttle_{kLogThrottle};
  EventThrottle feedback_failed_log_throttle_{kLogThrottle};
  EventThrottle send_failed_log_throttle_{kLogThrottle};
  EventThrottle codec_changed_log_throttle_{kLogThrottle};
  PassthroughBitrateMonitor bitrate_monitor_;
};

std::shared_ptr<TrackPublisher> TrackPublisher::create(
  rclcpp::node_interfaces::NodeInterfaces<
    rclcpp::node_interfaces::NodeParametersInterface,
    rclcpp::node_interfaces::NodeTopicsInterface,
    rclcpp::node_interfaces::NodeGraphInterface> node_interfaces,
  RoomConnection & connection,
  StreamSpec spec,
  const SubscriptionQosConfig * qos_config,
  RawFrameSender send_raw_frame,
  EncodedFrameSender send_encoded_frame)
{
  auto publisher = std::make_shared<TrackPublisher>(
    connection, std::move(spec), nullptr, nullptr, std::move(send_raw_frame), std::move(send_encoded_frame));
  if (std::holds_alternative<OtherInput>(publisher->spec().input)) {
    auto stream = std::make_shared<GStreamerStream>(publisher->spec(), *publisher);
    // Attached before start(), so a start() that throws leaves the stream owned and closed with the publisher.
    publisher->core_->attachStream(stream);
    stream->start();
    return publisher;
  }

  auto stream = std::make_shared<RosStream>(std::move(node_interfaces), publisher->spec(), qos_config, *publisher);
  publisher->core_->attachStream(stream);
  stream->start();
  return publisher;
}

TrackPublisher::TrackPublisher(
  RoomConnection & connection,
  StreamSpec spec,
  EncodedFeedbackReader read_encoded_feedback,
  NowProvider now_provider,
  RawFrameSender send_raw_frame,
  EncodedFrameSender send_encoded_frame)
: core_(std::make_shared<Core>(
    connection,
    std::move(spec),
    std::move(read_encoded_feedback),
    std::move(now_provider),
    std::move(send_raw_frame),
    std::move(send_encoded_frame)))
{}

TrackPublisher::~TrackPublisher()
{
  core_->close();
}

const StreamSpec & TrackPublisher::spec() const
{
  return core_->spec();
}

void TrackPublisher::capture(const livekit::VideoFrame & frame, std::int64_t timestamp_us)
{
  core_->capture(frame, timestamp_us);
}

bool TrackPublisher::captureEncoded(
  EncodedVideoFrame encoded, const std::function<void()> & request_key_frame, bool discontinuous)
{
  return core_->captureEncoded(std::move(encoded), request_key_frame, discontinuous);
}

void TrackPublisher::awaitKeyFrame()
{
  core_->awaitKeyFrame();
}

void TrackPublisher::onRestartFailed(const std::string & error)
{
  core_->onRestartFailed(error);
}

void TrackPublisher::onAppsrcPushFailed(const std::string & error)
{
  core_->onAppsrcPushFailed(error);
}

PipelineCallbacks TrackPublisher::makePipelineCallbacks(
  std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed)
{
  return core_->makePipelineCallbacks(std::move(is_shutdown), std::move(on_failed));
}

PipelineCallbacks TrackPublisher::makeEncodedPipelineCallbacks(
  std::function<bool()> is_shutdown,
  std::function<void(const std::string & reason)> on_failed,
  std::function<void(const std::string & reason, const std::string & offered_caps)> on_caps_mismatch,
  std::function<void()> request_key_frame)
{
  return core_->makeEncodedPipelineCallbacks(
    std::move(is_shutdown), std::move(on_failed), std::move(on_caps_mismatch), std::move(request_key_frame));
}

TrackPublisher::Core::Core(
  RoomConnection & connection,
  StreamSpec spec,
  EncodedFeedbackReader read_encoded_feedback,
  NowProvider now_provider,
  RawFrameSender send_raw_frame,
  EncodedFrameSender send_encoded_frame)
: connection_(connection)
, spec_(std::move(spec))
, read_encoded_feedback_(std::move(read_encoded_feedback))
, now_provider_(std::move(now_provider))
, send_raw_frame_(std::move(send_raw_frame))
, send_encoded_frame_(std::move(send_encoded_frame))
, runner_(connection.blockingCalls())
, worker_(std::make_unique<utils::SerialWorker>(runner_, "video_capture:" + spec_.stream_key, queueCapacity(spec_)))
{
  if (read_encoded_feedback_ == nullptr) {
    read_encoded_feedback_ = [](const livekit::EncodedVideoSource & source) { return source.takeFeedback(); };
  }
  if (now_provider_ == nullptr) {
    now_provider_ = []() { return std::chrono::steady_clock::now(); };
  }
  if (send_raw_frame_ == nullptr) {
    send_raw_frame_ = [](
                        livekit::VideoSource & source,
                        const livekit::VideoFrame & frame,
                        const livekit::VideoCaptureOptions & options) { source.captureFrame(frame, options); };
  }
  if (send_encoded_frame_ == nullptr) {
    send_encoded_frame_ = [](
                            const livekit::EncodedVideoSource & source,
                            const livekit::EncodedVideoSource::Frame & frame) { return source.captureFrame(frame); };
  }
}

std::size_t TrackPublisher::Core::queueCapacity(const StreamSpec & spec)
{
  const auto * other_input = std::get_if<OtherInput>(&spec.input);
  const bool passthrough = other_input != nullptr && other_input->passthrough;
  return passthrough ? kEncodedQueueCapacity : kRawQueueCapacity;
}

void TrackPublisher::Core::attachStream(std::shared_ptr<RosStream> stream)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  ros_stream_ = std::move(stream);
}

void TrackPublisher::Core::attachStream(std::shared_ptr<GStreamerStream> stream)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  gstreamer_stream_ = std::move(stream);
}

PipelineCallbacks TrackPublisher::Core::makePipelineCallbacks(
  std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed)
{
  PipelineCallbacks callbacks;
  callbacks.is_shutdown = std::move(is_shutdown);
  callbacks.on_frame = [this](livekit::VideoFrame frame, std::int64_t timestamp_us) {
    submitFrame(std::move(frame), timestamp_us);
  };
  callbacks.on_unpack_failed = [this](const std::string & error) { onSampleUnpackFailed(error); };
  callbacks.on_capture_failed = [this](const std::string & error) { onCaptureFailed(error); };
  callbacks.on_failed = [this, on_failed = std::move(on_failed)](const std::string & reason) {
    discardStoredFailure();
    if (on_failed) {
      on_failed(reason);
    }
  };
  return callbacks;
}

PipelineCallbacks TrackPublisher::Core::makeEncodedPipelineCallbacks(
  std::function<bool()> is_shutdown,
  std::function<void(const std::string & reason)> on_failed,
  std::function<void(const std::string & reason, const std::string & offered_caps)> on_caps_mismatch,
  std::function<void()> request_key_frame)
{
  PipelineCallbacks callbacks = makePipelineCallbacks(std::move(is_shutdown), std::move(on_failed));
  // Encoded streams deliver no raw frames.
  callbacks.on_frame = nullptr;
  const auto shared_request = std::make_shared<const std::function<void()>>(std::move(request_key_frame));
  callbacks.on_encoded_frame = [this, shared_request](EncodedVideoFrame encoded, bool discontinuous) {
    submitEncoded(std::move(encoded), shared_request, discontinuous);
  };
  callbacks.on_caps_mismatch = [this, on_caps_mismatch = std::move(on_caps_mismatch)](
                                 const std::string & reason, const std::string & offered_caps) {
    discardStoredFailure();
    if (on_caps_mismatch) {
      on_caps_mismatch(reason, offered_caps);
    }
  };
  return callbacks;
}

void TrackPublisher::Core::rethrowStoredFailure()
{
  if (!has_stored_failure_.load(std::memory_order_acquire)) {
    return;
  }

  std::exception_ptr failure;
  {
    const std::lock_guard<std::mutex> lock(failure_mutex_);
    failure = std::exchange(stored_failure_, nullptr);
    has_stored_failure_.store(false, std::memory_order_release);
  }
  if (failure != nullptr) {
    std::rethrow_exception(failure);
  }
}

void TrackPublisher::Core::storeFailure(std::exception_ptr failure, std::uint64_t failure_generation)
{
  const std::lock_guard<std::mutex> lock(failure_mutex_);
  if (failure_generation != failure_generation_.load(std::memory_order_acquire)) {
    return;
  }
  stored_failure_ = std::move(failure);
  has_stored_failure_.store(true, std::memory_order_release);
}

void TrackPublisher::Core::discardStoredFailure()
{
  const std::lock_guard<std::mutex> lock(failure_mutex_);
  failure_generation_.fetch_add(1U, std::memory_order_acq_rel);
  stored_failure_ = nullptr;
  has_stored_failure_.store(false, std::memory_order_release);
}

void TrackPublisher::Core::submitFrame(livekit::VideoFrame frame, std::int64_t timestamp_us)
{
  rethrowStoredFailure();
  const std::uint64_t failure_generation = failure_generation_.load(std::memory_order_acquire);
  // The task queue needs a copyable task, and a frame can only move.
  const auto shared_frame = std::make_shared<livekit::VideoFrame>(std::move(frame));
  (void)worker_->postTo(weak_from_this(), [shared_frame, timestamp_us, failure_generation](Core & core) {
    try {
      core.captureOnWorker(*shared_frame, timestamp_us);
    } catch (...) {
      core.storeFailure(std::current_exception(), failure_generation);
    }
  });
}

void TrackPublisher::Core::submitEncoded(
  EncodedVideoFrame encoded, std::shared_ptr<const std::function<void()>> request_key_frame, bool discontinuous)
{
  rethrowStoredFailure();
  const std::uint64_t failure_generation = failure_generation_.load(std::memory_order_acquire);
  const std::uint64_t sequence = next_sequence_.fetch_add(1U, std::memory_order_acq_rel) + 1U;
  (void)worker_->postTo(
    weak_from_this(),
    [sequence,
     failure_generation,
     encoded = std::move(encoded),
     request_key_frame = std::move(request_key_frame),
     discontinuous](Core & core) mutable {
      core.runEncodedTask(sequence, failure_generation, std::move(encoded), request_key_frame, discontinuous);
    });
}

void TrackPublisher::Core::runEncodedTask(
  std::uint64_t sequence,
  std::uint64_t failure_generation,
  EncodedVideoFrame encoded,
  const std::shared_ptr<const std::function<void()>> & request_key_frame,
  bool discontinuous)
{
  // A number that does not follow the last one means the queue dropped a frame or a request.
  const bool follows_dropped_task = last_sequence_ + 1U != sequence;
  last_sequence_ = sequence;
  EncodedOutcome outcome;
  try {
    if (await_key_frame_unposted_.exchange(false, std::memory_order_acq_rel)) {
      awaitKeyFrameOnWorker();
    }
    outcome = captureEncodedOnWorker(std::move(encoded), discontinuous || follows_dropped_task);
  } catch (...) {
    storeFailure(std::current_exception(), failure_generation);
    return;
  }
  if (outcome.key_frame_needed && request_key_frame != nullptr) {
    requestKeyFrameFromWorker(*request_key_frame, failure_generation);
  }
}

// Holds the GStreamer stream, if the publisher owns it, so a close() cannot free it mid-request.
void TrackPublisher::Core::requestKeyFrameFromWorker(
  const std::function<void()> & request_key_frame, std::uint64_t failure_generation)
{
  std::shared_ptr<GStreamerStream> stream_keepalive;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return;
    }
    stream_keepalive = gstreamer_stream_;
  }

  try {
    request_key_frame();
  } catch (...) {
    storeFailure(std::current_exception(), failure_generation);
  }
}

void TrackPublisher::Core::capture(const livekit::VideoFrame & frame, std::int64_t timestamp_us)
{
  captureOnWorker(frame, timestamp_us);
}

void TrackPublisher::Core::captureOnWorker(const livekit::VideoFrame & frame, std::int64_t timestamp_us)
{
  const int width = frame.width();
  const int height = frame.height();
  std::shared_ptr<livekit::VideoSource> source;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return;
    }
    source = source_;
  }

  if (source == nullptr || source->width() != width || source->height() != height) {
    source = republishOnWorker(width, height);
    if (source == nullptr) {
      return;
    }
  }

  send_raw_frame_(*source, frame, captureOptions(timestamp_us));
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

// Returns null if close() ran meanwhile. A track published after that is unpublished here.
std::shared_ptr<livekit::VideoSource> TrackPublisher::Core::republishOnWorker(int width, int height)
{
  const bool republish = published_once_;

  std::shared_ptr<livekit::VideoSource> old_source;
  std::shared_ptr<livekit::LocalVideoTrack> old_track;
  std::shared_ptr<RetiringTrack> retiring;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return nullptr;
    }
    old_source = std::move(source_);
    old_track = std::move(track_);
    if (old_track != nullptr) {
      retiring = std::make_shared<RetiringTrack>();
      retiring->track = old_track;
      retiring->source = old_source;
      retiring_track_ = retiring;
    }
  }
  if (old_track != nullptr) {
    unpublishRetiringTrack(connection_, retiring);
    const std::lock_guard<std::mutex> lock(mutex_);
    if (retiring_track_ == retiring) {
      retiring_track_.reset();
    }
  }
  old_track.reset();
  old_source.reset();
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return nullptr;
    }
  }

  auto source = std::make_shared<livekit::VideoSource>(width, height);
  auto track =
    connection_.publishVideoTrack(spec_.track_name, source, publishOptionsWithFrameMetadata(spec_.publish_options));
  bool installed = false;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    installed = !closed_;
    if (installed) {
      source_ = source;
      track_ = track;
    }
  }
  if (!installed) {
    tryUnpublish(connection_, track);
    return nullptr;
  }

  captured_frame_logged_ = false;
  published_once_ = true;
  if (republish) {
    LogEvent(kLogger, "video_stream_track_republished")
      .fieldOr("stream_key", spec_.stream_key)
      .field("width", width)
      .field("height", height)
      .info();
  }
  return source;
}

void TrackPublisher::Core::unpublishRetiringTrack(
  RoomConnection & connection, const std::shared_ptr<RetiringTrack> & retiring)
{
  if (retiring->unpublish_claimed.exchange(true, std::memory_order_acq_rel)) {
    return;
  }
  tryUnpublish(connection, retiring->track);
  retiring->unpublish_finished.store(true, std::memory_order_release);
}

bool TrackPublisher::Core::captureEncoded(
  EncodedVideoFrame encoded, const std::function<void()> & request_key_frame, bool discontinuous)
{
  const EncodedOutcome outcome = captureEncodedOnWorker(std::move(encoded), discontinuous);
  // Never call into GStreamer under a lock: the request travels upstream through user-supplied
  // source elements, which may block on their own locks.
  if (outcome.key_frame_needed) {
    request_key_frame();
  }
  return outcome.sent;
}

TrackPublisher::Core::EncodedOutcome TrackPublisher::Core::captureEncodedOnWorker(
  EncodedVideoFrame encoded, bool discontinuous)
{
  std::shared_ptr<livekit::EncodedVideoSource> source;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return {};
    }
    source = encoded_source_;
  }
  // A track keeps the codec it was published with, and LiveKit rejects every frame in another one.
  // Restarting the pipeline or asking the source for a keyframe can't help, so drop the frames
  // without either; if the source goes back to the original codec, it resumes at a keyframe.
  if (source != nullptr && source->codec() != encoded.codec) {
    awaitKeyFrameOnWorker();
    logCodecChangedOnWorker(source->codec(), encoded.codec);
    return {};
  }

  EncodedOutcome outcome;
  outcome.sent = captureEncodedFrameOnWorker(std::move(encoded), discontinuous, source);
  // A viewer's request shares the throttle with discarded frames.
  outcome.key_frame_needed = (!outcome.sent || livekit_key_frame_request_pending_) && keyFrameRequestDueOnWorker();
  if (outcome.key_frame_needed && livekit_key_frame_request_pending_) {
    logViewerKeyFrameRequestOnWorker();
  }
  return outcome;
}

bool TrackPublisher::Core::captureEncodedFrameOnWorker(
  EncodedVideoFrame encoded, bool discontinuous, std::shared_ptr<livekit::EncodedVideoSource> & source)
{
  livekit::EncodedVideoSource::Frame & frame = encoded.frame;

  // After a gap delta frames can't be decoded; no change while already awaiting a keyframe.
  const bool follows_publish = std::exchange(just_published_, false);
  if (discontinuous && !awaiting_key_frame_) {
    if (!follows_publish) {
      logDiscontinuityOnWorker();
    }
    if (!frame.is_keyframe) {
      awaitKeyFrameOnWorker();
    }
  }
  if (awaiting_key_frame_ && !frame.is_keyframe) {
    ++discarded_frame_count_;
    // Before the first publish the source may just not be ready.
    if (source == nullptr) {
      logWaitingForFirstKeyFrameOnWorker();
    } else {
      checkKeyFrameStallOnWorker();
    }
    return false;
  }

  if (source == nullptr) {
    source = publishEncodedSourceOnWorker(encoded.codec, frame.width, frame.height);
    if (source == nullptr) {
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
  if (!sendEncodedFrameOnWorker(*source, frame)) {
    return false;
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
    logResumedOnWorker();
  }
  // Cleared before reading feedback so a request reported with this keyframe stays pending.
  if (frame.is_keyframe) {
    livekit_key_frame_request_pending_ = false;
  }
  readEncodedFeedbackOnWorker(*source);
  checkEncodedBitrateOnWorker(frame.data.size());
  return true;
}

void TrackPublisher::Core::readEncodedFeedbackOnWorker(const livekit::EncodedVideoSource & source)
{
  livekit::EncodedVideoSource::Feedback feedback;
  try {
    feedback = read_encoded_feedback_(source);
  } catch (const std::exception & exc) {
    logThrottledFailureOnWorker(feedback_failed_log_throttle_, "video_stream_passthrough_feedback_failed", exc.what());
  }
  if (feedback.keyframe_requested) {
    livekit_key_frame_request_pending_ = true;
  }
  if (feedback.rate_control.has_value()) {
    bitrate_monitor_.setTarget(feedback.rate_control->target_bitrate_bps);
  }
}

void TrackPublisher::Core::checkEncodedBitrateOnWorker(std::size_t frame_bytes)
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

void TrackPublisher::Core::logViewerKeyFrameRequestOnWorker()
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

void TrackPublisher::Core::logCodecChangedOnWorker(
  livekit::VideoCodec published_codec, livekit::VideoCodec source_codec)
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

void TrackPublisher::Core::logThrottledFailureOnWorker(
  EventThrottle & throttle, const char * event, const std::string & error)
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

void TrackPublisher::Core::logWaitingForFirstKeyFrameOnWorker()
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

void TrackPublisher::Core::logResumedOnWorker()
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

bool TrackPublisher::Core::sendEncodedFrameOnWorker(
  const livekit::EncodedVideoSource & source, livekit::EncodedVideoSource::Frame & frame)
{
  frame.metadata = userTimestampMetadata(frame.timestamp_us);
  std::string error = "LiveKit did not accept the encoded frame.";
  bool accepted = false;
  try {
    accepted = send_encoded_frame_(source, frame);
  } catch (const std::invalid_argument & exc) {
    // The SDK rejected this frame. Other exceptions restart the pipeline, which calls
    // awaitKeyFrame(), so later frames can't follow a lost one.
    error = exc.what();
  }
  if (accepted) {
    return true;
  }

  // Not awaitKeyFrameOnWorker(): resetting the throttle would request a keyframe after every failure.
  awaiting_key_frame_ = true;
  logThrottledFailureOnWorker(send_failed_log_throttle_, "video_stream_passthrough_send_failed", error);
  checkKeyFrameStallOnWorker();
  return false;
}

void TrackPublisher::Core::awaitKeyFrame()
{
  // A restart: a failure stored by a frame of the old pipeline must not be thrown into the new one.
  discardStoredFailure();
  // A control task, so it runs after the frames already queued. If it cannot be posted, the next
  // encoded task acts on the flag instead.
  const std::uint64_t sequence = next_sequence_.fetch_add(1U, std::memory_order_acq_rel) + 1U;
  const bool posted = worker_->postTo(weak_from_this(), [sequence](Core & core) {
    core.last_sequence_ = sequence;
    core.awaitKeyFrameOnWorker();
  });
  if (!posted) {
    await_key_frame_unposted_.store(true, std::memory_order_release);
  }
}

void TrackPublisher::Core::logDiscontinuityOnWorker()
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

void TrackPublisher::Core::awaitKeyFrameOnWorker()
{
  // The stall clock begins with the first frame after a (re)start.
  awaiting_since_.reset();
  if (awaiting_key_frame_) {
    return;
  }

  awaiting_key_frame_ = true;
  // The first discarded frame requests a keyframe immediately; later requests stay throttled.
  key_frame_request_throttle_.reset();
}

bool TrackPublisher::Core::keyFrameRequestDueOnWorker()
{
  return key_frame_request_throttle_.record() > 0U;
}

// Throwing restarts the pipeline, the only way out when a source never sends a keyframe again.
void TrackPublisher::Core::checkKeyFrameStallOnWorker()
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

// Returns null if close() ran meanwhile. A track published after that is unpublished here.
std::shared_ptr<livekit::EncodedVideoSource> TrackPublisher::Core::publishEncodedSourceOnWorker(
  livekit::VideoCodec codec, std::uint32_t width, std::uint32_t height)
{
  auto source = std::make_shared<livekit::EncodedVideoSource>(codec, static_cast<int>(width), static_cast<int>(height));
  // LiveKit rejects every frame when the source's codec and the track's differ.
  livekit::TrackPublishOptions options = publishOptionsWithFrameMetadata(spec_.publish_options);
  options.video_codec = codec;
  auto track = connection_.publishVideoTrack(spec_.track_name, source, options);
  bool installed = false;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    installed = !closed_;
    if (installed) {
      encoded_source_ = source;
      track_ = track;
    }
  }
  if (!installed) {
    tryUnpublish(connection_, track);
    return nullptr;
  }

  just_published_ = true;
  return source;
}

void TrackPublisher::Core::close()
{
  // Stop streams outside mutex_; their callbacks can re-enter this publisher.
  std::shared_ptr<RosStream> ros_stream;
  std::shared_ptr<GStreamerStream> gstreamer_stream;
  std::shared_ptr<livekit::VideoSource> source;
  std::shared_ptr<livekit::EncodedVideoSource> encoded_source;
  std::shared_ptr<livekit::LocalVideoTrack> track;
  std::shared_ptr<RetiringTrack> retiring_track;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return;
    }

    closed_ = true;
    ros_stream = std::move(ros_stream_);
    gstreamer_stream = std::move(gstreamer_stream_);
    source = std::move(source_);
    encoded_source = std::move(encoded_source_);
    track = std::move(track_);
    retiring_track = std::move(retiring_track_);
  }

  worker_->close();
  if (ros_stream != nullptr) {
    ros_stream->close();
  }
  if (gstreamer_stream != nullptr) {
    gstreamer_stream->close();
  }

  // The SDK call and the handles' release move to a runner thread, so this never waits on them.
  RoomConnection * connection = &connection_;
  if (track != nullptr) {
    (void)runner_->run(
      "video_unpublish:" + spec_.track_name,
      [connection, track, source, encoded_source](utils::BlockingCallRunner::Lease &) {
        tryUnpublish(*connection, track);
      },
      utils::BlockingCallRunner::Priority::Required);
  }
  if (retiring_track != nullptr && !retiring_track->unpublish_finished.load(std::memory_order_acquire)) {
    (void)runner_->run(
      "video_unpublish:" + spec_.track_name,
      [connection, retiring = std::move(retiring_track)](utils::BlockingCallRunner::Lease &) {
        if (retiring->unpublish_finished.load(std::memory_order_acquire)) {
          return;
        }
        unpublishRetiringTrack(*connection, retiring);
      },
      utils::BlockingCallRunner::Priority::Required);
  }
}

void TrackPublisher::Core::onSampleUnpackFailed(const std::string & error)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "video_stream_sample_unpack_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::Core::onCaptureFailed(const std::string & error)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "video_stream_capture_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

void TrackPublisher::Core::onRestartFailed(const std::string & error)
{
  discardStoredFailure();
  const std::lock_guard<std::mutex> lock(mutex_);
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

void TrackPublisher::Core::onAppsrcPushFailed(const std::string & error)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (closed_) {
    return;
  }

  LogEvent(kLogger, "video_stream_push_failed")
    .fieldOr("stream_key", spec_.stream_key)
    .fieldOrQuoted("error", error)
    .warn();
}

}  // namespace livekit_ros2_bridge::video
