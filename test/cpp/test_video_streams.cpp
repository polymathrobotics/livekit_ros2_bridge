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

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "gtest/gtest.h"
#include "livekit/encoded_video_source.h"
#include "livekit/video_frame.h"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "support/controlled_start_element.hpp"
#include "support/detached_task.hpp"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/video_pipeline_callbacks.hpp"
#include "support/zombie_test_support.hpp"
#include "utils/log_event.hpp"
#include "utils/scope_exit.hpp"
#include "video/gstreamer_pipeline.hpp"
#include "video/gstreamer_resources.hpp"
#include "video/gstreamer_stream.hpp"
#include "video/pipeline_description.hpp"
#include "video/ros_stream.hpp"
#include "video/track_publisher.hpp"

namespace livekit_ros2_bridge::video
{

// Reaches the pipeline's callback counter, which a real start can't race.
struct GStreamerPipelineTestAccess
{
  static bool beginCallback(GStreamerPipeline & pipeline)
  {
    return pipeline.beginCallback();
  }

  static void endCallback(GStreamerPipeline & pipeline)
  {
    pipeline.endCallback();
  }

  static void resumeCallbacks(GStreamerPipeline & pipeline)
  {
    pipeline.resumeCallbacks();
  }

  static std::size_t callbackState(const GStreamerPipeline & pipeline)
  {
    return pipeline.callback_state_.load() & GStreamerPipeline::kCallbackCountMask;
  }
};

// Hands tests the callbacks a pipeline calls, which post to the publisher's worker; whether that
// worker runs on a thread of its own depends on the connection's spawn mode.
struct TrackPublisherTestAccess
{
  static PipelineCallbacks encodedCallbacks(TrackPublisher & publisher, std::function<void()> request_key_frame)
  {
    return publisher.makeEncodedPipelineCallbacks(
      []() { return false; },
      [](const std::string &) {},
      [](const std::string &, const std::string &) {},
      std::move(request_key_frame));
  }
};

namespace
{

// LiveKit 1.6.0+ requires livekit::initialize() before constructing livekit::VideoSource; see ScopedLiveKitInit.
const test_support::ScopedLiveKitInit kLiveKitInit;

// How long a call that could deadlock gets before the test gives up on it.
constexpr auto kHangTimeout = std::chrono::seconds(10);

// How long a real pipeline start or subscription discovery gets; only a failing run pays all of it.
constexpr auto kPipelineWait = std::chrono::seconds(10);

// The interval the stream throttles its restart warnings to.
constexpr auto kLogThrottle = std::chrono::seconds(5);

// Fragments of the format hint, enough to tell it from the other recovery lines.
constexpr char kPassthroughFormatHintStart[] = "hint=\"the source must output";
constexpr char kPassthroughFormatHintEnd[] = "av1parse\"";

// Expects `event` for the stream logged at least once, first with count=1, and at most once per throttle
// interval since `started_at`; bounding by the elapsed time keeps this right on a slow run.
void expectThrottledEvent(
  const test_support::ScopedLogCapture & logs,
  const char * event,
  const char * stream_key_field,
  std::chrono::steady_clock::time_point started_at)
{
  const std::vector<std::string> counts = logs.fieldValues({event, stream_key_field}, "count");
  const auto elapsed =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - started_at);
  const std::size_t max_lines = 1U + static_cast<std::size_t>(elapsed / kLogThrottle);
  ASSERT_FALSE(counts.empty()) << event << " was not logged.";
  EXPECT_EQ(counts.front(), "1") << event;
  EXPECT_LE(counts.size(), max_lines) << event << " after " << elapsed.count() << " ms";
}

StreamSpec makeOtherSpec()
{
  StreamSpec spec;
  spec.stream_key = "other_video:test";
  spec.track_name = "lkros.video.other.test";
  spec.input = OtherInput{"test", "", ""};
  return spec;
}

StreamSpec makeRosTopicSpec(const std::string & topic, const char * interface_type)
{
  StreamConfig config = makeDefaultConfig();
  config.ros_topic_rules.front().rule_id = "test";
  StreamSpec spec = resolveRosTopicSpec(config, topic, interface_type);
  spec.track_name = "lkros.video.test";
  return spec;
}

const char * imageInterfaceType()
{
  return rosidl_generator_traits::name<sensor_msgs::msg::Image>();
}

const char * compressedImageInterfaceType()
{
  return rosidl_generator_traits::name<sensor_msgs::msg::CompressedImage>();
}

StreamSpec makePassthroughSpec(const std::string & source_fragment)
{
  StreamSpec spec = makeOtherSpec();
  spec.input = OtherInput{"test", source_fragment, "", true};
  spec.publish_options.video_encoder = livekit::VideoEncoderBackend::PreEncoded;
  spec.publish_options.simulcast = false;
  return spec;
}

EncodedVideoFrame makeEncodedFrame(bool is_keyframe)
{
  EncodedVideoFrame encoded;
  encoded.codec = livekit::VideoCodec::H264;
  encoded.frame.is_keyframe = is_keyframe;
  encoded.frame.width = 64U;
  encoded.frame.height = 48U;
  encoded.frame.timestamp_us = 1000;
  // Annex-B start code and an IDR (type 5) or non-IDR (type 1) slice header.
  const std::uint8_t nal_header = is_keyframe ? 0x65U : 0x41U;
  encoded.frame.data = {0x00U, 0x00U, 0x00U, 0x01U, nal_header, 0x88U};
  return encoded;
}

// Codec, keyframe, and whether the keyframe lacked parameter sets.
struct ForwardedFrame
{
  livekit::VideoCodec codec;
  bool is_key_frame;
  bool lacks_parameter_sets;

  bool operator==(const ForwardedFrame & other) const
  {
    return codec == other.codec && is_key_frame == other.is_key_frame &&
           lacks_parameter_sets == other.lacks_parameter_sets;
  }
};

const char * codecName(livekit::VideoCodec codec)
{
  switch (codec) {
    case livekit::VideoCodec::H264:
      return "h264";
    case livekit::VideoCodec::H265:
      return "h265";
    case livekit::VideoCodec::AV1:
      return "av1";
    default:
      return "other";
  }
}

// Lets a failed comparison print {codec=h265, key=true, lacks_parameter_sets=false}.
void PrintTo(const ForwardedFrame & frame, std::ostream * stream)
{
  *stream << "{codec=" << codecName(frame.codec) << ", key=" << std::boolalpha << frame.is_key_frame
          << ", lacks_parameter_sets=" << frame.lacks_parameter_sets << "}";
}

struct PushedBuffer
{
  std::vector<std::uint8_t> bytes;
  bool delta_unit = false;
  // Set on the appsrc before this buffer, as a parser does when the stream's codec changes.
  std::optional<std::string> caps;
};

// The appsrc offers `caps`, as a parser would, until a buffer carries its own.
std::vector<ForwardedFrame> forwardThroughPassthroughPipeline(
  const std::string & caps, const std::vector<PushedBuffer> & buffers)
{
  std::mutex forwarded_mutex;
  std::vector<ForwardedFrame> forwarded;
  PipelineCallbacks callbacks = test_support::makeNoOpVideoPipelineCallbacks();
  callbacks.on_encoded_frame = [&](EncodedVideoFrame encoded, bool) {
    const std::lock_guard<std::mutex> lock(forwarded_mutex);
    forwarded.push_back(ForwardedFrame{encoded.codec, encoded.frame.is_keyframe, encoded.lacks_parameter_sets});
  };
  GStreamerPipeline pipeline(callbacks, PipelineOutput::EncodedVideo);

  pipeline.start(
    buildPassthroughPipelineDescription("appsrc name=" + std::string(kBridgeAppSrcName) + " caps=\"" + caps + "\""),
    true);
  for (const PushedBuffer & pushed : buffers) {
    if (pushed.caps.has_value()) {
      GstCaps * pushed_caps = gst_caps_from_string(pushed.caps->c_str());
      gst_app_src_set_caps(pipeline.appsrc(), pushed_caps);
      gst_caps_unref(pushed_caps);
    }
    GstBuffer * buffer = gst_buffer_new_memdup(pushed.bytes.data(), pushed.bytes.size());
    if (pushed.delta_unit) {
      GST_BUFFER_FLAG_SET(buffer, GST_BUFFER_FLAG_DELTA_UNIT);
    }
    (void)gst_app_src_push_buffer(pipeline.appsrc(), buffer);
  }
  (void)test_support::waitUntil(
    [&]() {
      const std::lock_guard<std::mutex> lock(forwarded_mutex);
      return forwarded.size() >= buffers.size();
    },
    std::chrono::seconds(10));
  pipeline.stop();
  return forwarded;
}

constexpr char kH264AppSrc[] =
  "appsrc name=bridge_video_src is-live=true format=time"
  " caps=\"video/x-h264,stream-format=byte-stream,alignment=au,width=64,height=48\"";

void pushIndexedFrame(
  GstAppSrc * appsrc, std::uint32_t frame_index, bool is_keyframe, std::chrono::nanoseconds timestamp)
{
  const auto index_high = static_cast<std::uint8_t>(frame_index >> 8U);
  const auto index_low = static_cast<std::uint8_t>(frame_index & 0xFFU);
  const std::uint8_t nal_header = is_keyframe ? 0x65U : 0x41U;
  const std::uint8_t access_unit[] = {0x00U, 0x00U, 0x00U, 0x01U, nal_header, 0x88U, index_high, index_low};
  GstBuffer * buffer = gst_buffer_new_memdup(access_unit, sizeof(access_unit));
  GST_BUFFER_PTS(buffer) = static_cast<GstClockTime>(timestamp.count());
  (void)gst_app_src_push_buffer(appsrc, buffer);
}

std::uint32_t readFrameIndex(const livekit::EncodedVideoSource::Frame & frame)
{
  return (std::uint32_t{frame.data[6]} << 8U) | frame.data[7];
}

void expectStartErrorContains(
  GStreamerPipeline & pipeline, const std::string & description, bool require_appsrc, const char * fragment)
{
  try {
    pipeline.start(description, require_appsrc);
    FAIL() << "Expected start to throw an error containing '" << fragment << "'";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find(fragment), std::string::npos) << "actual error: " << error.what();
  }
}

class StreamTest : public test_support::RclcppTestSuite
{
protected:
  static void SetUpTestSuite()
  {
    ensureGStreamerInitialized();
    RclcppTestSuite::SetUpTestSuite();
  }
};

TEST_F(StreamTest, PipelineStartRejectsNamedNonAppSink)
{
  GStreamerPipeline pipeline(test_support::makeNoOpVideoPipelineCallbacks());

  expectStartErrorContains(
    pipeline, "videotestsrc is-live=true ! fakesink name=bridge_video_sink", false, "must be a GstAppSink");
}

TEST_F(StreamTest, PipelineStartRejectsNamedNonAppSrcWhenRequired)
{
  GStreamerPipeline pipeline(test_support::makeNoOpVideoPipelineCallbacks());

  expectStartErrorContains(
    pipeline,
    "videotestsrc is-live=true ! identity name=bridge_video_src ! appsink name=bridge_video_sink",
    true,
    "must be a GstAppSrc");
}

TEST_F(StreamTest, PipelineCanRestartWithoutFrames)
{
  GStreamerPipeline pipeline(test_support::makeNoOpVideoPipelineCallbacks());

  // Exercise shutdown while the source may still be starting or waiting for data.
  for (int iteration = 0; iteration < 100; ++iteration) {
    SCOPED_TRACE(iteration);
    pipeline.start("appsrc name=bridge_video_src is-live=true ! appsink name=bridge_video_sink", true);

    EXPECT_NE(pipeline.appsrc(), nullptr);
    pipeline.stop();
    EXPECT_EQ(pipeline.appsrc(), nullptr);
    EXPECT_FALSE(pipeline.isActive());
  }
}

// A callback can be running when a restart resumes the callbacks. Resuming must leave its count
// alone, or its end underflows the counter and every later sample is refused.
TEST_F(StreamTest, ResumingCallbacksKeepsTheCountOfACallbackThatIsStillRunning)
{
  GStreamerPipeline pipeline(test_support::makeNoOpVideoPipelineCallbacks());

  ASSERT_TRUE(GStreamerPipelineTestAccess::beginCallback(pipeline));
  GStreamerPipelineTestAccess::resumeCallbacks(pipeline);
  GStreamerPipelineTestAccess::endCallback(pipeline);

  EXPECT_EQ(GStreamerPipelineTestAccess::callbackState(pipeline), 0U);
  EXPECT_TRUE(GStreamerPipelineTestAccess::beginCallback(pipeline));
  GStreamerPipelineTestAccess::endCallback(pipeline);
}

// Without a pipeline there is nothing to stop, but a callback can still be running, so stop() must
// refuse new ones all the same.
TEST_F(StreamTest, StoppingAPipelineWithoutAnActivePipelineStopsAdmittingCallbacks)
{
  GStreamerPipeline pipeline(test_support::makeNoOpVideoPipelineCallbacks());

  pipeline.stop();

  EXPECT_FALSE(GStreamerPipelineTestAccess::beginCallback(pipeline));
}

TEST_F(StreamTest, APipelineStillStartsAfterAStopWithoutAnActivePipeline)
{
  GStreamerPipeline pipeline(test_support::makeNoOpVideoPipelineCallbacks());
  pipeline.stop();

  pipeline.start("appsrc name=bridge_video_src is-live=true ! appsink name=bridge_video_sink", true);

  EXPECT_TRUE(pipeline.isActive());
  EXPECT_TRUE(GStreamerPipelineTestAccess::beginCallback(pipeline));
  GStreamerPipelineTestAccess::endCallback(pipeline);
  pipeline.stop();
}

TEST_F(StreamTest, PipelineContainsNonStandardCallbackExceptions)
{
  std::mutex error_mutex;
  std::string capture_error;
  std::string failure_reason;
  PipelineCallbacks callbacks = test_support::makeNoOpVideoPipelineCallbacks();
  // on_capture_failed also throws, so the exception reaches the new_sample catch;
  // the failed sample makes the pipeline post an error, which on_failed throws on.
  callbacks.on_frame = [](const livekit::VideoFrame &, std::int64_t) { throw 42; };
  callbacks.on_capture_failed = [&](const std::string & error) {
    const std::lock_guard<std::mutex> lock(error_mutex);
    if (capture_error.empty()) {
      capture_error = error;
    }
    throw 42;
  };
  callbacks.on_failed = [&](const std::string & reason) {
    const std::lock_guard<std::mutex> lock(error_mutex);
    if (failure_reason.empty()) {
      failure_reason = reason;
    }
    throw 42;
  };
  GStreamerPipeline pipeline(callbacks);

  pipeline.start(buildPipelineDescription("videotestsrc is-live=true ! video/x-raw,width=64,height=48", ""), false);
  const bool reported = test_support::waitUntil(
    [&]() {
      const std::lock_guard<std::mutex> lock(error_mutex);
      return !failure_reason.empty();
    },
    std::chrono::seconds(10));
  pipeline.stop();

  EXPECT_EQ(capture_error, std::string(kUnknownExceptionValue));
  EXPECT_TRUE(reported);
  EXPECT_NE(failure_reason, "eos");
}

struct ForceKeyUnitCounts
{
  std::atomic<int> received{0};
  std::atomic<int> without_all_headers{0};
};

GstPadProbeReturn countForceKeyUnitEvent(GstPad *, GstPadProbeInfo * info, gpointer user_data)
{
  GstEvent * event = GST_PAD_PROBE_INFO_EVENT(info);
  if (!gst_video_event_is_force_key_unit(event)) {
    return GST_PAD_PROBE_OK;
  }

  auto * counts = static_cast<ForceKeyUnitCounts *>(user_data);
  gboolean all_headers = FALSE;
  gst_video_event_parse_upstream_force_key_unit(event, nullptr, &all_headers, nullptr);
  ++counts->received;
  counts->without_all_headers += all_headers == TRUE ? 0 : 1;
  return GST_PAD_PROBE_OK;
}

struct BlockingKeyFrameProbe
{
  test_support::Gate gate;
  std::atomic<int> events{0};
};

GstPadProbeReturn blockForceKeyUnitEvent(GstPad *, GstPadProbeInfo * info, gpointer user_data)
{
  GstEvent * event = GST_PAD_PROBE_INFO_EVENT(info);
  if (!gst_video_event_is_force_key_unit(event)) {
    return GST_PAD_PROBE_OK;
  }

  auto * probe = static_cast<BlockingKeyFrameProbe *>(user_data);
  ++probe->events;
  probe->gate.pass();
  return GST_PAD_PROBE_OK;
}

struct SlowSendRun
{
  // False when the publisher's worker was still busy after the run, so the counts below are not final.
  bool worker_went_idle = false;
  std::uint32_t sent_delta_frames = 0U;
  std::uint32_t undecodable_delta_frames = 0U;
  std::uint32_t resumes_after_gap = 0U;
  // Most frames pushed after a frame by the time its send began.
  std::uint32_t most_frames_behind = 0U;
  // Force-key-unit events that reached the source.
  int key_frame_requests = 0;
  int key_frame_requests_without_all_headers = 0;
  std::size_t discontinuity_warnings = 0U;
};

constexpr std::uint32_t kSlowSendFramesPerSecond = 30U;
constexpr auto kSlowSendDuration = std::chrono::milliseconds(100);
// The publisher's private queue of encoded frames, about a second of video; one more frame is in the send.
constexpr std::uint32_t kPublisherQueueFrames = 30U;
// Frames between the source and the queue when a send begins.
constexpr std::uint32_t kFramesInFlight = 3U;

// What the publisher's sender saw. The sender owns it, so it can outlive a run whose worker hangs.
struct SlowSendObservations
{
  SlowSendRun run;
  std::optional<std::uint32_t> last_sent_index;
  std::atomic<std::uint32_t> pushed_frames{0U};
};

// A live 30 fps source whose sends take 100 ms each, as when the SDK call stalls on a busy host. The
// frames reach the publisher through its own callbacks, so its worker and queue take the backlog.
SlowSendRun runPassthroughWithSlowSends(
  const std::shared_ptr<FakeRoomConnection> & connection, std::uint32_t key_frame_interval)
{
  constexpr std::uint32_t kFrameCount = kSlowSendFramesPerSecond * 5U / 2U;
  const auto frame_interval = std::chrono::nanoseconds(std::chrono::seconds(1)) / kSlowSendFramesPerSecond;
  test_support::ScopedLogCapture logs;
  const auto observations = std::make_shared<SlowSendObservations>();
  auto publisher = std::make_unique<TrackPublisher>(
    *connection,
    makePassthroughSpec(kH264AppSrc),
    nullptr,
    nullptr,
    nullptr,
    [observations](const livekit::EncodedVideoSource &, const livekit::EncodedVideoSource::Frame & frame) {
      SlowSendRun & run = observations->run;
      const std::uint32_t frame_index = readFrameIndex(frame);
      const std::uint32_t frames_behind = observations->pushed_frames.load() - 1U - frame_index;
      const auto & last_sent_index = observations->last_sent_index;
      const bool follows_gap = last_sent_index.has_value() && *last_sent_index + 1U != frame_index;
      run.sent_delta_frames += frame.is_keyframe ? 0U : 1U;
      run.undecodable_delta_frames += !frame.is_keyframe && (follows_gap || !last_sent_index.has_value()) ? 1U : 0U;
      run.resumes_after_gap += follows_gap ? 1U : 0U;
      run.most_frames_behind = std::max(run.most_frames_behind, frames_behind);
      observations->last_sent_index = frame_index;
      std::this_thread::sleep_for(kSlowSendDuration);
      return true;
    });
  // The worker asks for key frames, so the pipeline it reaches must not be destroyed under it.
  const auto pipeline_handle = std::make_shared<std::atomic<GStreamerPipeline *>>(nullptr);
  const std::function<void()> request_key_frame = [pipeline_handle]() {
    GStreamerPipeline * const pipeline = pipeline_handle->load();
    if (pipeline != nullptr) {
      pipeline->requestKeyFrame();
    }
  };
  PipelineCallbacks callbacks = test_support::makeNoOpVideoPipelineCallbacks();
  callbacks.on_encoded_frame =
    TrackPublisherTestAccess::encodedCallbacks(*publisher, request_key_frame).on_encoded_frame;
  ForceKeyUnitCounts force_key_units;
  GStreamerPipeline pipeline(callbacks, PipelineOutput::EncodedVideo);
  pipeline_handle->store(&pipeline);

  pipeline.start(buildPassthroughPipelineDescription(kH264AppSrc), true);
  const GstObjectPtr<GstPad> source_pad(gst_element_get_static_pad(GST_ELEMENT(pipeline.appsrc()), "src"));
  gst_pad_add_probe(
    source_pad.get(), GST_PAD_PROBE_TYPE_EVENT_UPSTREAM, &countForceKeyUnitEvent, &force_key_units, nullptr);
  const auto started_at = std::chrono::steady_clock::now();
  for (std::uint32_t frame_index = 0U; frame_index < kFrameCount; ++frame_index) {
    std::this_thread::sleep_until(started_at + frame_index * frame_interval);
    observations->pushed_frames = frame_index + 1U;
    pushIndexedFrame(
      pipeline.appsrc(), frame_index, frame_index % key_frame_interval == 0U, frame_index * frame_interval);
  }
  pipeline.stop();
  pipeline_handle->store(nullptr);
  // Drops what is still queued; a send that is running finishes.
  publisher.reset();

  SlowSendRun run;
  run.worker_went_idle = connection->blockingCalls()->waitIdle(kHangTimeout);
  if (!run.worker_went_idle) {
    return run;
  }
  run = observations->run;
  run.worker_went_idle = true;
  run.key_frame_requests = force_key_units.received;
  run.key_frame_requests_without_all_headers = force_key_units.without_all_headers;
  run.discontinuity_warnings = logs.countLines({"video_stream_passthrough_discontinuity"});
  return run;
}

// The bytes stand in for what each codec's parser emits.
TEST_F(StreamTest, PassthroughPipelineTagsFramesWithTheCodecOfTheirCaps)
{
  using livekit::VideoCodec;
  {
    SCOPED_TRACE("h264");
    EXPECT_EQ(
      forwardThroughPassthroughPipeline(
        "video/x-h264,stream-format=byte-stream,alignment=au,width=64,height=48",
        {{{0x00U, 0x00U, 0x00U, 0x01U, 0x65U, 0x88U}}}),
      (std::vector<ForwardedFrame>{{VideoCodec::H264, true, true}}));
  }

  {
    // An IDR without VPS, SPS and PPS, then a CRA, then a trailing picture.
    SCOPED_TRACE("h265");
    EXPECT_EQ(
      forwardThroughPassthroughPipeline(
        "video/x-h265,stream-format=byte-stream,alignment=au,width=64,height=48",
        {{{0x00U, 0x00U, 0x00U, 0x01U, 0x26U, 0x01U, 0xAFU}},
         {{0x00U, 0x00U, 0x00U, 0x01U, 0x2AU, 0x01U, 0xAFU}},
         {{0x00U, 0x00U, 0x00U, 0x01U, 0x02U, 0x01U, 0xAFU}}}),
      (std::vector<ForwardedFrame>{
        {VideoCodec::H265, true, true}, {VideoCodec::H265, true, true}, {VideoCodec::H265, false, false}}));
  }

  {
    // Temporal delimiter, then an OBU_FRAME whose header byte is show_existing_frame, frame_type and
    // show_frame: a shown key frame (0x10) or a shown inter frame (0x30).
    const std::vector<std::uint8_t> key_frame_with_sequence_header{
      0x12U, 0x00U, 0x0AU, 0x01U, 0x00U, 0x32U, 0x01U, 0x10U};
    const std::vector<std::uint8_t> key_frame_alone{0x12U, 0x00U, 0x32U, 0x01U, 0x10U};
    const std::vector<std::uint8_t> inter_frame{0x12U, 0x00U, 0x32U, 0x01U, 0x30U};
    // A parser can leave DELTA_UNIT on a key frame (av1parse on 1.20 keeps the upstream's flag), so the third buffer
    // is a key frame flagged as a delta unit; the reader must trust the bitstream, not the flag.
    SCOPED_TRACE("av1");
    EXPECT_EQ(
      forwardThroughPassthroughPipeline(
        "video/x-av1,stream-format=obu-stream,alignment=tu,width=64,height=48",
        {{key_frame_with_sequence_header}, {inter_frame}, {key_frame_alone, true}}),
      (std::vector<ForwardedFrame>{
        {VideoCodec::AV1, true, false}, {VideoCodec::AV1, false, false}, {VideoCodec::AV1, true, true}}));
  }
}

// A parser that switches codec mid-stream changes the caps, not the pipeline. The H.265 bytes would read as an
// H.264 SEI NAL, not a key frame, if the codec were kept from the first sample.
TEST_F(StreamTest, PassthroughPipelineReadsTheCodecFromEachSamplesCaps)
{
  using livekit::VideoCodec;

  EXPECT_EQ(
    forwardThroughPassthroughPipeline(
      "video/x-h264,stream-format=byte-stream,alignment=au,width=64,height=48",
      {{{0x00U, 0x00U, 0x00U, 0x01U, 0x65U, 0x88U}},
       {{0x00U, 0x00U, 0x00U, 0x01U, 0x26U, 0x01U, 0xAFU},
        false,
        "video/x-h265,stream-format=byte-stream,alignment=au,width=64,height=48"}}),
    (std::vector<ForwardedFrame>{{VideoCodec::H264, true, true}, {VideoCodec::H265, true, true}}));
}

// Owns an other-source stream and what it borrows, so a call that never returns can keep
// all of it alive on its abandoned thread.
struct OtherStreamHarness
{
  explicit OtherStreamHarness(const StreamSpec & spec)
  : track_publisher(connection, spec)
  , stream(spec, track_publisher)
  {}

  FakeRoomConnection connection;
  TrackPublisher track_publisher;
  GStreamerStream stream;
};

TEST_F(StreamTest, OtherVideoLifecycleIsIdempotent)
{
  StreamSpec spec = makeOtherSpec();
  spec.input = OtherInput{"test", "videotestsrc is-live=true pattern=black", ""};
  const auto harness = std::make_shared<OtherStreamHarness>(spec);

  ASSERT_TRUE(test_support::finishesWithin(
    kHangTimeout,
    [harness]() {
      EXPECT_NO_THROW(harness->stream.start());
      EXPECT_NO_THROW(harness->stream.close());
      EXPECT_NO_THROW(harness->stream.close());
    }))
    << "The lifecycle calls did not return.";
}

// A source that fails while the state change runs (missing file) is delivered
// through the sync bus handler on the calling thread. The failure path must not
// take the stream mutex_: start() has to return or throw promptly, and close()
// has to complete afterwards.
TEST_F(StreamTest, StartWithUnavailableSourceDoesNotWedge)
{
  StreamSpec spec = makeOtherSpec();
  spec.input = OtherInput{"test", "filesrc location=/nonexistent/lkros_missing_source.raw", ""};
  const auto harness = std::make_shared<OtherStreamHarness>(spec);

  const auto start_stream = [harness]() {
    try {
      harness->stream.start();
    } catch (const std::exception &) {
    }
  };
  const auto close_stream = [harness]() { harness->stream.close(); };

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";
}

// A source that fails again after every restart, first by reaching EOS and then by
// failing to start at all, keeps being restarted, and its warnings are throttled.
TEST_F(StreamTest, SourceThatStaysBrokenKeepsBeingRestarted)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  // The mode is process-wide, so put it back for later tests.
  const ScopeExit restore_mode([]() { ControlledStartElement::setMode(ControlledStartElement::Mode::Normal); });
  StreamSpec spec = makeOtherSpec();
  // About 100 ms of video, then EOS: well after the restart that started it has returned.
  spec.input = OtherInput{
    "test",
    std::string("videotestsrc is-live=true num-buffers=4 ! video/x-raw,width=64,height=48,framerate=30/1 ! ") +
      ControlledStartElement::kFactoryName,
    ""};
  test_support::ScopedLogCapture logs;
  const auto harness = std::make_shared<OtherStreamHarness>(spec);
  const std::size_t attempts_before = ControlledStartElement::startAttempts();
  const auto attempts = [attempts_before]() { return ControlledStartElement::startAttempts() - attempts_before; };
  const auto start_stream = [harness]() { harness->stream.start(); };
  const auto close_stream = [harness]() { harness->stream.close(); };

  const auto started_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  // The initial start and two restarts after EOS.
  const bool restarted_after_eos = test_support::waitUntil([&]() { return attempts() >= 3U; }, std::chrono::seconds(5));
  // From the next restart on, every start() throws.
  ControlledStartElement::setMode(ControlledStartElement::Mode::FailStart);
  const bool retried_failed_restart =
    restarted_after_eos && test_support::waitUntil([&]() { return attempts() >= 6U; }, std::chrono::seconds(5));
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  EXPECT_TRUE(restarted_after_eos) << "start attempts: " << attempts();
  EXPECT_TRUE(retried_failed_restart) << "start attempts: " << attempts();
  // Three EOS failures and at least two failed restarts, logged as one line each unless
  // the run took longer than a throttle interval.
  expectThrottledEvent(logs, "video_stream_pipeline_recovery_scheduled", "stream_key=other_video:test", started_at);
  expectThrottledEvent(logs, "video_stream_restart_failed", "stream_key=other_video:test", started_at);
}

// A failure that arrives while a restart's start() runs, without making it throw,
// lands while the restart callback runs. It must still lead to another restart.
TEST_F(StreamTest, FailureDuringRestartLeadsToAnotherRestart)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::PostErrorOnStart);
  // The mode is process-wide, so put it back for later tests.
  const ScopeExit restore_mode([]() { ControlledStartElement::setMode(ControlledStartElement::Mode::Normal); });
  StreamSpec spec = makeOtherSpec();
  spec.input =
    OtherInput{"test", std::string("videotestsrc is-live=true ! ") + ControlledStartElement::kFactoryName, ""};
  const auto harness = std::make_shared<OtherStreamHarness>(spec);
  const std::size_t attempts_before = ControlledStartElement::startAttempts();
  const auto attempts = [attempts_before]() { return ControlledStartElement::startAttempts() - attempts_before; };
  const auto start_stream = [harness]() { harness->stream.start(); };
  const auto close_stream = [harness]() { harness->stream.close(); };

  // The first start's failure schedules a restart; that restart's failure is the
  // one that lands during the callback.
  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  const bool restarted_after_failed_restart =
    test_support::waitUntil([&]() { return attempts() >= 3U; }, std::chrono::seconds(5));
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  EXPECT_TRUE(restarted_after_failed_restart) << "start attempts: " << attempts();
}

TEST_F(StreamTest, PassthroughStreamExplainsUnsupportedSource)
{
  test_support::ScopedLogCapture logs;
  // The demuxer's dynamic pad fails at runtime, as with an RTSP camera that sends VP8.
  const auto harness = std::make_shared<OtherStreamHarness>(
    makePassthroughSpec("videotestsrc is-live=true ! vp8enc deadline=1 ! matroskamux streamable=true ! matroskademux"));
  const auto start_stream = [harness]() { harness->stream.start(); };
  const auto close_stream = [harness]() { harness->stream.close(); };
  const auto explained = [&]() {
    return logs.countLines(
             {"video_stream_pipeline_recovery_scheduled",
              kPassthroughFormatHintStart,
              kPassthroughFormatHintEnd,
              "offered_caps=\"video/x-vp8"}) > 0U;
  };

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  const bool hint_logged = test_support::waitUntil(explained, std::chrono::seconds(10));
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  ASSERT_TRUE(hint_logged);
  EXPECT_EQ(
    logs.countLines(
      {"video_stream_pipeline_recovery_scheduled", kPassthroughFormatHintStart, kPassthroughFormatHintEnd}),
    logs.countLines({"video_stream_pipeline_recovery_scheduled"}));
  EXPECT_EQ(harness->connection.state->publishedVideoTrackCount(), 0U);
}

// H.264 caps without width and height, as from rtph264depay without h264parse.
TEST_F(StreamTest, PassthroughStreamExplainsH264WithoutDimensions)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  test_support::ScopedLogCapture logs;
  const auto harness = std::make_shared<OtherStreamHarness>(makePassthroughSpec(
    std::string("fakesrc sizetype=fixed sizemax=16 filltype=zero"
                " ! capsfilter caps=video/x-h264,stream-format=byte-stream,alignment=au ! ") +
    ControlledStartElement::kFactoryName));
  const auto attempts_before = ControlledStartElement::startAttempts();
  const auto restarted_twice = [attempts_before]() {
    return ControlledStartElement::startAttempts() - attempts_before >= 3U;
  };
  const auto start_stream = [harness]() { harness->stream.start(); };
  const auto close_stream = [harness]() { harness->stream.close(); };

  const auto started_at = std::chrono::steady_clock::now();
  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  const bool restarted = test_support::waitUntil(restarted_twice, std::chrono::seconds(10));
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  ASSERT_TRUE(restarted);
  expectThrottledEvent(logs, "video_stream_pipeline_recovery_scheduled", "stream_key=other_video:test", started_at);
  EXPECT_EQ(
    logs.countLines(
      {"video_stream_pipeline_recovery_scheduled",
       kPassthroughFormatHintStart,
       kPassthroughFormatHintEnd,
       "offered_caps=\"video/x-h264"}),
    logs.countLines({"video_stream_pipeline_recovery_scheduled"}));
  EXPECT_EQ(logs.countLines({"video_stream_sample_unpack_failed", "stream_key=other_video:test"}), 0U);
  EXPECT_EQ(harness->connection.state->publishedVideoTrackCount(), 0U);
}

using AccessUnit = std::vector<std::uint8_t>;

AccessUnit concatenate(const AccessUnit & first, const AccessUnit & second)
{
  AccessUnit joined = first;
  joined.insert(joined.end(), second.begin(), second.end());
  return joined;
}

constexpr char kH264Extension[] = "h264";
constexpr char kH264Caps[] = "video/x-h264,stream-format=byte-stream,alignment=au";

const AccessUnit kH264ParameterSets = {
  0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1E, 0x00, 0x00, 0x00, 0x01, 0x68, 0xCE, 0x38, 0x80};
const AccessUnit kH264IdrSlice = {0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x00};
const AccessUnit kH264DeltaSlice = {0x00, 0x00, 0x00, 0x01, 0x41, 0x9A, 0x00};

// Files that multifilesrc reads, one buffer each; removed on destruction.
class AccessUnitFiles final
{
public:
  AccessUnitFiles(const char * file_extension, const std::vector<AccessUnit> & access_units)
  : path_prefix_(
      (std::filesystem::temp_directory_path() / ("lkros_access_unit_" + std::to_string(::getpid()))).string())
  , path_suffix_(std::string(".") + file_extension)
  {
    for (std::size_t index = 0U; index < access_units.size(); ++index) {
      paths_.push_back(path_prefix_ + "_" + std::to_string(index) + path_suffix_);
      std::ofstream file(paths_.back(), std::ios::binary);
      file.write(
        reinterpret_cast<const char *>(access_units[index].data()),
        static_cast<std::streamsize>(access_units[index].size()));
    }
  }

  ~AccessUnitFiles()
  {
    for (const std::filesystem::path & path : paths_) {
      std::filesystem::remove(path);
    }
  }

  AccessUnitFiles(const AccessUnitFiles &) = delete;
  AccessUnitFiles & operator=(const AccessUnitFiles &) = delete;

  // A source fragment that sends the files and then ends, so the stream keeps restarting it.
  std::string sourceFragment(const char * caps) const
  {
    return "multifilesrc location=" + path_prefix_ + "_%d" + path_suffix_ + " caps=\"" + caps +
           ",width=64,height=48\" ! " + test_support::ControlledStartElement::kFactoryName;
  }

private:
  std::string path_prefix_;
  std::string path_suffix_;
  std::vector<std::filesystem::path> paths_;
};

// multifilesrc sends one buffer per file and ends at the first missing one; the stream then restarts it.
void runPassthroughStreamOverAccessUnits(
  const char * file_extension, const char * caps, const std::vector<AccessUnit> & access_units)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  const AccessUnitFiles access_unit_files(file_extension, access_units);
  const auto harness =
    std::make_shared<OtherStreamHarness>(makePassthroughSpec(access_unit_files.sourceFragment(caps)));
  const auto attempts_before = ControlledStartElement::startAttempts();
  // The third start follows the second run's end, so its frames have arrived.
  const auto second_run_ended = [attempts_before]() {
    return ControlledStartElement::startAttempts() - attempts_before >= 3U;
  };
  const auto start_stream = [harness]() { harness->stream.start(); };
  const auto close_stream = [harness]() { harness->stream.close(); };

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  const bool restarted = test_support::waitUntil(second_run_ended, std::chrono::seconds(10));
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  EXPECT_TRUE(restarted);
}

// Layouts of the supported codecs that the filter must not accept, as a parser's other output modes would offer.
struct UnsupportedLayoutCase
{
  const char * name;
  const char * caps;
  // How the log spells the offered caps: GStreamer prints each field with its type.
  const char * offered_caps;
};

TEST_F(StreamTest, PassthroughStreamExplainsUnsupportedLayouts)
{
  const std::vector<UnsupportedLayoutCase> cases{
    {"h265_hvc1",
     "video/x-h265,stream-format=hvc1,alignment=au",
     "offered_caps=\"video/x-h265, stream-format=(string)hvc1, alignment=(string)au"},
    {"h265_hev1",
     "video/x-h265,stream-format=hev1,alignment=au",
     "offered_caps=\"video/x-h265, stream-format=(string)hev1, alignment=(string)au"},
    {"av1_annexb",
     "video/x-av1,stream-format=annexb,alignment=tu",
     "offered_caps=\"video/x-av1, stream-format=(string)annexb, alignment=(string)tu"},
    {"av1_obu_alignment",
     "video/x-av1,stream-format=obu-stream,alignment=obu",
     "offered_caps=\"video/x-av1, stream-format=(string)obu-stream, alignment=(string)obu"},
  };
  for (const UnsupportedLayoutCase & layout_case : cases) {
    SCOPED_TRACE(layout_case.name);
    test_support::ScopedLogCapture logs;

    runPassthroughStreamOverAccessUnits(layout_case.name, layout_case.caps, {{0x00U}, {0x00U}, {0x00U}});

    const std::size_t explained_lines = logs.countLines(
      {"video_stream_pipeline_recovery_scheduled",
       kPassthroughFormatHintStart,
       kPassthroughFormatHintEnd,
       layout_case.offered_caps});
    EXPECT_GT(explained_lines, 0U);
    EXPECT_EQ(explained_lines, logs.countLines({"video_stream_pipeline_recovery_scheduled"}));
  }
}

// Every frame is a delta frame, which the publisher discards while waiting for a keyframe.
TEST_F(StreamTest, PassthroughStreamForwardsKeyFrameRequestsToTheSource)
{
  const auto requests_before = test_support::ControlledStartElement::forceKeyUnitEvents();

  runPassthroughStreamOverAccessUnits(kH264Extension, kH264Caps, {kH264DeltaSlice, kH264DeltaSlice, kH264DeltaSlice});

  EXPECT_GT(test_support::ControlledStartElement::forceKeyUnitEvents(), requests_before);
}

// The warning must not repeat across the restart. What it names per codec is pinned by the track publisher tests.
TEST_F(StreamTest, PassthroughStreamWarnsOnceAboutKeyFramesWithoutParameterSets)
{
  test_support::ScopedLogCapture logs;

  runPassthroughStreamOverAccessUnits(kH264Extension, kH264Caps, {kH264IdrSlice, kH264IdrSlice, kH264IdrSlice});

  EXPECT_EQ(logs.countLines({"video_stream_passthrough_missing_parameter_sets", "stream_key=other_video:test"}), 1U);
}

TEST_F(StreamTest, PassthroughStreamDoesNotWarnWhenKeyFramesCarryParameterSets)
{
  test_support::ScopedLogCapture logs;

  runPassthroughStreamOverAccessUnits(
    kH264Extension, kH264Caps, {concatenate(kH264ParameterSets, kH264IdrSlice), kH264DeltaSlice, kH264DeltaSlice});

  EXPECT_GE(logs.countLines({"video_stream_frame_captured"}), 1U);
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_missing_parameter_sets", "stream_key=other_video:test"}), 0U);
}

TEST_F(StreamTest, PassthroughStreamWaitsForKeyFrameAfterRestart)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  // Ends at once without sending, so the stream keeps restarting and all frames come from the test.
  const auto harness = std::make_shared<OtherStreamHarness>(
    makePassthroughSpec(std::string("fakesrc num-buffers=0 ! ") + ControlledStartElement::kFactoryName));
  const auto attempts_before = ControlledStartElement::startAttempts();
  const auto attempts = [attempts_before]() { return ControlledStartElement::startAttempts() - attempts_before; };
  const auto key_frame_requests = std::make_shared<std::atomic<int>>(0);
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::encodedCallbacks(
    harness->track_publisher, [key_frame_requests]() { ++*key_frame_requests; });
  const auto start_stream = [harness]() { harness->stream.start(); };
  const auto close_stream = [harness]() { harness->stream.close(); };

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  // Frames go through the worker queue, in order with the restarts' key-frame waits.
  callbacks.on_encoded_frame(makeEncodedFrame(true), false);
  // A restart already under way may have waited before the keyframe; the second did not.
  const std::size_t attempts_after_key_frame = attempts();
  const bool restarted =
    test_support::waitUntil([&]() { return attempts() >= attempts_after_key_frame + 2U; }, kHangTimeout);
  callbacks.on_encoded_frame(makeEncodedFrame(false), false);
  const bool requested = test_support::waitUntil([&]() { return key_frame_requests->load() >= 1; }, kHangTimeout);
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  ASSERT_TRUE(restarted) << "start attempts: " << attempts();
  EXPECT_TRUE(requested) << "the delta frame after the restart never asked for a key frame";
  EXPECT_EQ(key_frame_requests->load(), 1);
}

void expectRosTopicStreamLifecycleIsIdempotent(
  const std::string & node_name, const std::string & topic, const char * interface_type)
{
  auto node = std::make_shared<rclcpp::Node>(node_name);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  StreamSpec spec = makeRosTopicSpec(topic, interface_type);
  FakeRoomConnection connection;
  TrackPublisher publisher(connection, spec);
  auto stream = std::make_shared<RosStream>(*node, spec, nullptr, publisher);

  stream->start();
  stream->start();
  ASSERT_TRUE(test_support::spinUntil(executor, [&]() { return node->count_subscribers(topic) == 1U; }));

  stream->close();
  stream->close();
  ASSERT_TRUE(test_support::spinUntil(executor, [&]() { return node->count_subscribers(topic) == 0U; }));
}

TEST_F(StreamTest, RawRosTopicStreamLifecycleIsIdempotent)
{
  expectRosTopicStreamLifecycleIsIdempotent(
    "video_pipeline_ros_topic_raw_source_test", "/video_pipeline/raw_image", imageInterfaceType());
}

TEST_F(StreamTest, CompressedRosTopicStreamLifecycleIsIdempotent)
{
  expectRosTopicStreamLifecycleIsIdempotent(
    "video_pipeline_ros_topic_compressed_source_test",
    "/video_pipeline/compressed_image",
    compressedImageInterfaceType());
}

// Owns a ROS image stream and everything it borrows, so a call that never returns can keep
// all of it alive on its abandoned thread.
struct RosImageStreamHarness
{
  RosImageStreamHarness(const std::string & node_name, const StreamSpec & spec)
  : node(std::make_shared<rclcpp::Node>(node_name))
  , track_publisher(connection, spec)
  , stream(std::make_shared<RosStream>(*node, spec, nullptr, track_publisher))
  {
    executor.add_node(node);
  }

  std::shared_ptr<rclcpp::Node> node;
  rclcpp::executors::SingleThreadedExecutor executor;
  FakeRoomConnection connection;
  TrackPublisher track_publisher;
  std::shared_ptr<RosStream> stream;
};

sensor_msgs::msg::Image makeRgbImage()
{
  sensor_msgs::msg::Image image;
  image.encoding = sensor_msgs::image_encodings::RGB8;
  image.width = 64U;
  image.height = 48U;
  image.step = 192U;
  image.data.resize(image.step * image.height);
  return image;
}

// A transform that reports an error while the pipeline starts delivers it on the ROS
// callback's thread, which holds the stream mutex_. The callback must still return.
TEST_F(StreamTest, RosImageWithFailingTransformDoesNotWedge)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::PostErrorOnStart);
  // The mode is process-wide, so put it back for later tests.
  const ScopeExit restore_mode([]() { ControlledStartElement::setMode(ControlledStartElement::Mode::Normal); });
  const std::string topic = "/video_pipeline/failing_transform_image";
  StreamSpec spec = makeRosTopicSpec(topic, imageInterfaceType());
  std::get<RosInput>(spec.input).transform_fragment = ControlledStartElement::kFactoryName;
  auto harness = std::make_shared<RosImageStreamHarness>("video_pipeline_ros_failing_transform_test", spec);
  const auto image_publisher = harness->node->create_publisher<sensor_msgs::msg::Image>(topic, 10);
  harness->stream->start();
  ASSERT_TRUE(
    test_support::spinUntil(harness->executor, [&]() { return image_publisher->get_subscription_count() == 1U; }));

  const std::size_t attempts_before = ControlledStartElement::startAttempts();
  image_publisher->publish(makeRgbImage());

  const auto spin_until_pipeline_starts = [harness, attempts_before]() {
    test_support::spinUntil(
      harness->executor, [&]() { return ControlledStartElement::startAttempts() > attempts_before; });
  };

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, spin_until_pipeline_starts))
    << "The ROS image callback did not return.";
  EXPECT_GT(ControlledStartElement::startAttempts(), attempts_before);
}

// A transform that fails on every start makes each ROS frame rebuild the pipeline, but the
// stream logs that its pipeline failed once per throttle interval, not once per frame.
TEST_F(StreamTest, RosImageWithFailingTransformThrottlesItsWarning)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::PostErrorOnStart);
  const ScopeExit restore_mode([]() { ControlledStartElement::setMode(ControlledStartElement::Mode::Normal); });
  test_support::ScopedLogCapture logs;
  const std::string topic = "/video_pipeline/throttled_failing_transform_image";
  StreamSpec spec = makeRosTopicSpec(topic, imageInterfaceType());
  std::get<RosInput>(spec.input).transform_fragment = ControlledStartElement::kFactoryName;
  auto harness = std::make_shared<RosImageStreamHarness>("video_pipeline_ros_throttled_transform_test", spec);
  const auto image_publisher = harness->node->create_publisher<sensor_msgs::msg::Image>(topic, 10);
  harness->stream->start();
  ASSERT_TRUE(
    test_support::spinUntil(harness->executor, [&]() { return image_publisher->get_subscription_count() == 1U; }));

  // One frame at a time, so the subscription's depth of one never drops a frame.
  constexpr std::size_t kFrameCount = 3U;
  const std::size_t attempts_before = ControlledStartElement::startAttempts();
  const auto publish_frames = [harness, image_publisher]() {
    for (std::size_t frame = 0U; frame < kFrameCount; ++frame) {
      const std::size_t attempts_before_frame = ControlledStartElement::startAttempts();
      image_publisher->publish(makeRgbImage());
      test_support::spinUntil(
        harness->executor, [&]() { return ControlledStartElement::startAttempts() > attempts_before_frame; });
    }
  };

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, publish_frames)) << "A ROS image callback did not return.";
  ASSERT_EQ(ControlledStartElement::startAttempts() - attempts_before, kFrameCount);
  const std::string stream_key_field = "stream_key=" + spec.stream_key;
  EXPECT_EQ(logs.countLines({"video_stream_pipeline_recovery_disabled", stream_key_field.c_str()}), 1U);
  EXPECT_EQ(
    logs.fieldValues({"video_stream_pipeline_recovery_disabled", stream_key_field.c_str()}, "count"),
    std::vector<std::string>{"1"});
}

// A request from outside a pipeline callback must reach the source while the pipeline runs; once
// the pipeline has stopped it must do nothing.
TEST_F(StreamTest, KeyFrameRequestFromAnyThreadReachesTheSourceOnlyWhileRunning)
{
  GStreamerPipeline pipeline(test_support::makeNoOpVideoPipelineCallbacks(), PipelineOutput::EncodedVideo);
  pipeline.start(buildPassthroughPipelineDescription(kH264AppSrc), true);
  ForceKeyUnitCounts force_key_units;
  const GstObjectPtr<GstPad> source_pad(gst_element_get_static_pad(GST_ELEMENT(pipeline.appsrc()), "src"));
  gst_pad_add_probe(
    source_pad.get(), GST_PAD_PROBE_TYPE_EVENT_UPSTREAM, &countForceKeyUnitEvent, &force_key_units, nullptr);

  pipeline.requestKeyFrame();
  EXPECT_EQ(force_key_units.received.load(), 1);
  pipeline.stop();
  pipeline.requestKeyFrame();
  EXPECT_EQ(force_key_units.received.load(), 1);
}

// A source that holds its stream lock in a force-key-unit handler must not block stop() or
// destruction, which run on the executor when a publisher closes.
TEST_F(StreamTest, StoppingAndDestroyingAPipelineDoesNotWaitForAStuckKeyFrameRequest)
{
  auto pipeline =
    std::make_unique<GStreamerPipeline>(test_support::makeNoOpVideoPipelineCallbacks(), PipelineOutput::EncodedVideo);
  pipeline->start(buildPassthroughPipelineDescription(kH264AppSrc), true);
  BlockingKeyFrameProbe probe;
  {
    const GstObjectPtr<GstPad> source_pad(gst_element_get_static_pad(GST_ELEMENT(pipeline->appsrc()), "src"));
    gst_pad_add_probe(source_pad.get(), GST_PAD_PROBE_TYPE_EVENT_UPSTREAM, &blockForceKeyUnitEvent, &probe, nullptr);
  }
  const ScopeExit open_probe([&probe]() { probe.gate.open(); });

  GStreamerPipeline * const pipeline_handle = pipeline.get();
  std::atomic<bool> request_finished{false};
  std::thread request_thread([pipeline_handle, &request_finished]() {
    pipeline_handle->requestKeyFrame();
    request_finished.store(true, std::memory_order_release);
  });
  const bool request_blocked = probe.gate.waitEntered(1U, kPipelineWait);
  std::atomic<bool> stop_finished{false};
  std::thread stop_thread([pipeline_handle, &stop_finished]() {
    pipeline_handle->stop();
    stop_finished.store(true, std::memory_order_release);
  });
  const bool stop_returned =
    test_support::waitUntil([&stop_finished]() { return stop_finished.load(std::memory_order_acquire); }, kHangTimeout);

  // Only a pipeline whose stop() returned is destroyed; a second stop() on a blocked one would hang too.
  std::atomic<bool> destroy_finished{false};
  std::thread destroy_thread;
  if (stop_returned) {
    destroy_thread = std::thread([pipeline = std::move(pipeline), &destroy_finished]() mutable {
      pipeline.reset();
      destroy_finished.store(true, std::memory_order_release);
    });
  }
  const bool destroy_returned =
    stop_returned &&
    test_support::waitUntil(
      [&destroy_finished]() { return destroy_finished.load(std::memory_order_acquire); }, kHangTimeout);
  probe.gate.open();
  request_thread.join();
  stop_thread.join();
  if (destroy_thread.joinable()) {
    destroy_thread.join();
  }

  EXPECT_TRUE(request_blocked) << "the key-frame request never reached the probe";
  EXPECT_TRUE(stop_returned) << "stop() waited for the stuck key-frame request";
  EXPECT_TRUE(destroy_returned) << "destroying the pipeline was skipped or waited for the stuck key-frame request";
  EXPECT_TRUE(request_finished.load(std::memory_order_acquire));
  EXPECT_EQ(probe.events.load(), 1);
}

sensor_msgs::msg::Image makeRgbImageOfSize(std::uint32_t width, std::uint32_t height)
{
  sensor_msgs::msg::Image image = makeRgbImage();
  image.width = width;
  image.height = height;
  image.step = width * 3U;
  image.data.assign(static_cast<std::size_t>(image.step) * height, 0U);
  return image;
}

// A ROS image stream owned by its publisher, as in production, with the SDK's capture held or replaced.
struct StuckRawStreamRig
{
  StuckRawStreamRig(
    const std::string & node_name,
    const std::string & topic,
    std::shared_ptr<FakeRoomConnection> connection_in,
    TrackPublisher::RawFrameSender send_raw_frame)
  : node(std::make_shared<rclcpp::Node>(node_name))
  , connection(std::move(connection_in))
  {
    executor.add_node(node);
    publisher = TrackPublisher::create(
      *node, *connection, makeRosTopicSpec(topic, imageInterfaceType()), nullptr, std::move(send_raw_frame));
    image_publisher = node->create_publisher<sensor_msgs::msg::Image>(topic, 10);
  }

  bool waitForSubscriber()
  {
    return test_support::spinUntil(
      executor, [this]() { return image_publisher->get_subscription_count() == 1U; }, kPipelineWait);
  }

  std::shared_ptr<rclcpp::Node> node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<FakeRoomConnection> connection;
  std::shared_ptr<TrackPublisher> publisher;
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::Image>> image_publisher;
};

// Holds SDK calls made for a stream's frames, then checks that what runs on the ROS executor, in the
// stream's failure handling and in close() does not wait for them. Every publisher here has its
// stream attached, as in production.
class StuckSdkStreamTest : public StreamTest
{
protected:
  static constexpr auto kIdleWait = kPipelineWait;

  void TearDown() override
  {
    for (const auto & gate : gates_) {
      gate.open();
    }
    if (connection_ == nullptr) {
      return;
    }
    test_support::retireUnlessIdle(connection_->blockingCalls(), connection_);
    connection_.reset();
  }

  test_support::Gate makeGate()
  {
    gates_.emplace_back();
    return gates_.back();
  }

  std::shared_ptr<FakeRoomConnection> makeConnection()
  {
    connection_ = std::make_shared<FakeRoomConnection>(FakeSpawnMode::Thread);
    return connection_;
  }

  // Counts the unpublishes the fake sees; set before any publisher exists.
  static std::shared_ptr<std::atomic<int>> countUnpublishes(FakeRoomConnection & connection)
  {
    auto unpublished = std::make_shared<std::atomic<int>>(0);
    connection.state->unpublish_video_track_hook = [unpublished](const std::string &) { ++*unpublished; };
    return unpublished;
  }

  static TrackPublisher::RawFrameSender holdCaptureAt(const test_support::Gate & gate)
  {
    return [gate](livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions &) {
      gate.pass();
    };
  }

  static TrackPublisher::RawFrameSender captureNothing()
  {
    return [](livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions &) {};
  }

  // Starts a pipeline with a first image and waits until its frame is held in the SDK.
  static bool holdFirstFrame(StuckRawStreamRig & rig, const test_support::Gate & capture_gate)
  {
    if (!rig.waitForSubscriber()) {
      return false;
    }
    rig.image_publisher->publish(makeRgbImageOfSize(64U, 48U));
    return test_support::spinUntil(rig.executor, [&]() { return capture_gate.enteredCount() >= 1U; }, kPipelineWait);
  }

private:
  std::vector<test_support::Gate> gates_;
  std::shared_ptr<FakeRoomConnection> connection_;
};

// Every frame is a keyframe, so the feed resumes without asking the source for one. The sends are
// slow, so the publisher's queue fills and drops its oldest frames: the gap the stream must survive.
TEST_F(StuckSdkStreamTest, PassthroughWithSlowSendsStaysWithinThePublisherQueue)
{
  const SlowSendRun run = runPassthroughWithSlowSends(makeConnection(), 1U);

  ASSERT_TRUE(run.worker_went_idle) << "the publisher's worker did not finish";
  EXPECT_EQ(run.key_frame_requests, 0) << "a keyframe after a gap was not sent";
  EXPECT_GE(run.resumes_after_gap, 1U) << "no frame was dropped";
  EXPECT_GE(run.discontinuity_warnings, 1U);
  EXPECT_LE(run.most_frames_behind, kPublisherQueueFrames + kFramesInFlight);
}

TEST_F(StuckSdkStreamTest, PassthroughWithSlowSendsResumesOnlyAtKeyFrames)
{
  const SlowSendRun run = runPassthroughWithSlowSends(makeConnection(), 10U);

  ASSERT_TRUE(run.worker_went_idle) << "the publisher's worker did not finish";
  EXPECT_GE(run.sent_delta_frames, 1U);
  EXPECT_GE(run.resumes_after_gap, 1U) << "no frame was dropped";
  EXPECT_EQ(run.undecodable_delta_frames, 0U);
  EXPECT_GE(run.key_frame_requests, 1);
  EXPECT_EQ(run.key_frame_requests_without_all_headers, 0);
  EXPECT_LE(run.most_frames_behind, kPublisherQueueFrames + kFramesInFlight);
}

// Tasks given to finishesWithin capture non-const copies (rig = rig), which it can move, so none
// outlives the call and destroys the rig later, on another thread.

// The layout change makes the ROS callback stop the pipeline, which used to wait for the frame
// callback that was stuck in the SDK.
TEST_F(StuckSdkStreamTest, RawLayoutChangeReturnsWhileACaptureIsStuck)
{
  const auto logs = std::make_shared<test_support::ScopedLogCapture>();
  const test_support::Gate capture_gate = makeGate();
  const auto rig = std::make_shared<StuckRawStreamRig>(
    "video_pipeline_stuck_layout_test",
    "/video_pipeline/stuck_layout_image",
    makeConnection(),
    holdCaptureAt(capture_gate));
  ASSERT_TRUE(holdFirstFrame(*rig, capture_gate));
  const std::string stream_key_field = "stream_key=" + rig->publisher->spec().stream_key;

  rig->image_publisher->publish(makeRgbImageOfSize(96U, 64U));
  ASSERT_TRUE(test_support::finishesWithin(
    kHangTimeout,
    [rig = rig, logs = logs, stream_key_field = stream_key_field]() {
      test_support::spinUntil(
        rig->executor,
        [logs, stream_key_field]() {
          return logs->countLines({"video_stream_input_layout_changed", stream_key_field.c_str()}) >= 1U;
        },
        kPipelineWait);
    }))
    << "The ROS image callback did not return.";

  EXPECT_EQ(logs->countLines({"video_stream_input_layout_changed", stream_key_field.c_str()}), 1U);
  // The new pipeline's frame queues behind the held capture, and reaches the SDK once that is let go.
  capture_gate.open();
  EXPECT_TRUE(test_support::waitUntil([&]() { return capture_gate.enteredCount() >= 2U; }, kIdleWait));
}

// A failed push stops the pipeline from the ROS callback's catch block.
TEST_F(StuckSdkStreamTest, RawFailurePathReturnsWhileACaptureIsStuck)
{
  const auto logs = std::make_shared<test_support::ScopedLogCapture>();
  const test_support::Gate capture_gate = makeGate();
  const auto rig = std::make_shared<StuckRawStreamRig>(
    "video_pipeline_stuck_failure_test",
    "/video_pipeline/stuck_failure_image",
    makeConnection(),
    holdCaptureAt(capture_gate));
  ASSERT_TRUE(holdFirstFrame(*rig, capture_gate));

  const std::string stream_key_field = "stream_key=" + rig->publisher->spec().stream_key;
  sensor_msgs::msg::Image unsupported = makeRgbImage();
  unsupported.encoding = "unsupported_encoding";
  rig->image_publisher->publish(unsupported);
  ASSERT_TRUE(test_support::finishesWithin(
    kHangTimeout,
    [rig = rig, logs = logs, stream_key_field = stream_key_field]() {
      test_support::spinUntil(
        rig->executor,
        [logs, stream_key_field]() {
          return logs->countLines({"video_stream_push_failed", stream_key_field.c_str()}) >= 1U;
        },
        kPipelineWait);
    }))
    << "The ROS image callback did not return.";

  EXPECT_EQ(logs->countLines({"video_stream_push_failed", stream_key_field.c_str()}), 1U);
}

// Destroying the publisher closes its stream, which used to wait for the stuck frame callback. The
// track that frame published is still unpublished, on a thread of its own.
TEST_F(StuckSdkStreamTest, DestroyingAPublisherWhoseCaptureIsStuckReturnsAndUnpublishesTheTrackOnce)
{
  const test_support::Gate capture_gate = makeGate();
  const auto connection = makeConnection();
  const auto unpublished = countUnpublishes(*connection);
  const auto rig = std::make_shared<StuckRawStreamRig>(
    "video_pipeline_stuck_close_test", "/video_pipeline/stuck_close_image", connection, holdCaptureAt(capture_gate));
  ASSERT_TRUE(holdFirstFrame(*rig, capture_gate));

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, [rig = rig]() { rig->publisher.reset(); }))
    << "Destroying the publisher did not return.";

  EXPECT_TRUE(test_support::waitUntil([&]() { return unpublished->load() == 1; }, kIdleWait));
  capture_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleWait));
  EXPECT_EQ(unpublished->load(), 1);
  EXPECT_EQ(connection->state->publishedVideoTrackCount(), 1U);
}

// Closing while the first publish is stuck finds no track to unpublish; the worker, when the publish
// returns, sees that the publisher is gone and unpublishes the late track itself, once.
TEST_F(StuckSdkStreamTest, DestroyingAPublisherWhosePublishIsStuckUnpublishesTheLateTrackOnce)
{
  const test_support::Gate publish_gate = makeGate();
  const auto connection = makeConnection();
  const auto unpublished = countUnpublishes(*connection);
  connection->state->publish_video_track_hook = [publish_gate](const std::string &) { publish_gate.pass(); };
  const auto rig = std::make_shared<StuckRawStreamRig>(
    "video_pipeline_stuck_publish_test", "/video_pipeline/stuck_publish_image", connection, captureNothing());
  ASSERT_TRUE(rig->waitForSubscriber());
  rig->image_publisher->publish(makeRgbImageOfSize(64U, 48U));
  ASSERT_TRUE(
    test_support::spinUntil(rig->executor, [&]() { return publish_gate.enteredCount() >= 1U; }, kPipelineWait));

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, [rig = rig]() { rig->publisher.reset(); }))
    << "Destroying the publisher did not return.";
  EXPECT_EQ(unpublished->load(), 0);

  publish_gate.open();
  EXPECT_TRUE(test_support::waitUntil([&]() { return unpublished->load() == 1; }, kIdleWait));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleWait));
  EXPECT_EQ(unpublished->load(), 1);
  EXPECT_EQ(connection->state->publishedVideoTrackCount(), 1U);
}

// A failed capture is thrown by the next frame's callback, and the stream logs it as a capture failure.
TEST_F(StuckSdkStreamTest, ACaptureFailureReachesTheStreamOnTheNextFrame)
{
  const auto logs = std::make_shared<test_support::ScopedLogCapture>();
  const auto connection = makeConnection();
  const auto captures = std::make_shared<std::atomic<int>>(0);
  const auto rig = std::make_shared<StuckRawStreamRig>(
    "video_pipeline_capture_failure_test",
    "/video_pipeline/capture_failure_image",
    connection,
    [captures](livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions &) {
      if (captures->fetch_add(1) == 0) {
        throw std::runtime_error("capture failed in the SDK");
      }
    });
  ASSERT_TRUE(rig->waitForSubscriber());
  rig->image_publisher->publish(makeRgbImageOfSize(64U, 48U));
  ASSERT_TRUE(test_support::spinUntil(rig->executor, [&]() { return captures->load() >= 1; }, kPipelineWait));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleWait));

  const std::string stream_key_field = "stream_key=" + rig->publisher->spec().stream_key;
  rig->image_publisher->publish(makeRgbImageOfSize(64U, 48U));
  EXPECT_TRUE(test_support::spinUntil(
    rig->executor,
    [&]() {
      return logs->countLines({"video_stream_capture_failed", stream_key_field.c_str(), "capture failed in the SDK"}) >=
             1U;
    },
    kPipelineWait));
}

// The restart worker used to wait in stop() for the frame callback stuck in the SDK, so the stream
// never started again; close() waited the same way.
TEST_F(StuckSdkStreamTest, PassthroughStreamRestartsAndClosesWhileASendIsStuck)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  const AccessUnitFiles access_unit_files(kH264Extension, {kH264IdrSlice, kH264DeltaSlice, kH264DeltaSlice});
  const test_support::Gate send_gate = makeGate();
  const auto connection = makeConnection();
  const auto unpublished = countUnpublishes(*connection);
  const auto node = std::make_shared<rclcpp::Node>("video_pipeline_stuck_send_test");
  const std::size_t attempts_before = ControlledStartElement::startAttempts();
  const auto attempts = [attempts_before]() { return ControlledStartElement::startAttempts() - attempts_before; };

  auto publisher = TrackPublisher::create(
    *node,
    *connection,
    makePassthroughSpec(access_unit_files.sourceFragment(kH264Caps)),
    nullptr,
    nullptr,
    [send_gate](const livekit::EncodedVideoSource &, const livekit::EncodedVideoSource::Frame &) {
      send_gate.pass();
      return true;
    });
  ASSERT_TRUE(send_gate.waitEntered(1U, kPipelineWait));

  // The initial start and two restarts, each of which stops the pipeline that sent the held frame.
  EXPECT_TRUE(test_support::waitUntil([&]() { return attempts() >= 3U; }, kPipelineWait))
    << "start attempts: " << attempts();
  // The abandoned task owns the node and connection the publisher borrows, and frees the publisher first.
  EXPECT_TRUE(test_support::finishesWithin(
    kHangTimeout,
    [node = node, connection = connection, publisher = std::move(publisher)]() mutable { publisher.reset(); }))
    << "Destroying the publisher did not return.";

  EXPECT_TRUE(test_support::waitUntil([&]() { return unpublished->load() == 1; }, kIdleWait));
  send_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleWait));
  EXPECT_EQ(unpublished->load(), 1);
}

}  // namespace

}  // namespace livekit_ros2_bridge::video
