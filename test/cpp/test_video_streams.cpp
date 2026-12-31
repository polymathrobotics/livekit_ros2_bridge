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
#include <future>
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

struct TrackPublisherTestAccess
{
  static PipelineCallbacks rawCallbacks(TrackPublisher & publisher)
  {
    return publisher.makePipelineCallbacks([]() { return false; }, [](const auto & error) { ADD_FAILURE() << error; });
  }

  static PipelineCallbacks encodedCallbacks(TrackPublisher & publisher, std::function<void()> request)
  {
    return publisher.makeEncodedPipelineCallbacks(
      []() { return false; }, [](const auto & error) { ADD_FAILURE() << error; }, {}, std::move(request));
  }

  static bool senderIdle(const TrackPublisher & publisher)
  {
    return !publisher.sender_.busy();
  }

  static void close(TrackPublisher & publisher)
  {
    publisher.close();
  }

  static bool sendEncodedFrame(TrackPublisher & publisher, livekit::EncodedVideoSource::Frame & frame)
  {
    std::lock_guard<std::mutex> lock(publisher.mutex_);
    return publisher.sendEncodedFrameLocked(frame);
  }
};

namespace
{

// LiveKit 1.6.0+ requires livekit::initialize() before constructing livekit::VideoSource; see ScopedLiveKitInit.
const test_support::ScopedLiveKitInit kLiveKitInit;

// How long a call that could deadlock gets before the test gives up on it.
constexpr auto kHangTimeout = std::chrono::seconds(10);

// The interval the stream throttles its restart warnings to.
constexpr auto kLogThrottle = std::chrono::seconds(5);

// Fragments of the format hint, enough to tell it from the other recovery lines.
constexpr char kPassthroughFormatHintStart[] = "hint=\"the source must output";
constexpr char kPassthroughFormatHintEnd[] = "av1parse\"";

// Expects `event` logged at least once, first with count=1, and at most once per throttle
// interval since `started_at`; bounding by the elapsed time keeps this right on a slow run.
void expectThrottledEvent(
  const test_support::ScopedLogCapture & logs, const char * event, std::chrono::steady_clock::time_point started_at)
{
  const std::vector<std::string> counts = logs.fieldValues({event}, "count");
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
  counts->without_all_headers += all_headers == TRUE ? 0 : 1;
  ++counts->received;
  return GST_PAD_PROBE_OK;
}

struct SlowSendRun
{
  std::uint32_t sent_delta_frames = 0U;
  std::uint32_t undecodable_delta_frames = 0U;
  std::uint32_t resumes_after_gap = 0U;
  // Most frames pushed after a frame by the time it was sent.
  std::uint32_t most_frames_behind = 0U;
  // Force-key-unit events that reached the source.
  int key_frame_requests = 0;
  int key_frame_requests_without_all_headers = 0;
  std::size_t discontinuity_warnings = 0U;
};

constexpr std::uint32_t kSlowSendFramesPerSecond = 30U;
constexpr auto kFramesPerBridgeQueue =
  static_cast<std::uint32_t>(kSlowSendFramesPerSecond * kBridgeQueueDuration / std::chrono::seconds(1));

// A live 30 fps source whose frames take 100 ms each to send, as when the sample thread stalls on a busy host.
SlowSendRun runPassthroughWithSlowSends(std::uint32_t key_frame_interval)
{
  constexpr std::uint32_t kFrameCount = kSlowSendFramesPerSecond * 5U / 2U;
  constexpr auto kSendDuration = std::chrono::milliseconds(100);
  const auto frame_interval = std::chrono::nanoseconds(std::chrono::seconds(1)) / kSlowSendFramesPerSecond;
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  TrackPublisher publisher(connection, makePassthroughSpec(kH264AppSrc));
  // Only the appsink's streaming thread uses these until pipeline.stop() returns.
  SlowSendRun run;
  std::optional<std::uint32_t> last_sent_index;
  ForceKeyUnitCounts force_key_units;
  GStreamerPipeline * pipeline_handle = nullptr;
  const std::function<void()> request_key_frame = [&pipeline_handle]() { pipeline_handle->requestKeyFrame(); };
  std::atomic<std::uint32_t> pushed_frames{0U};
  PipelineCallbacks callbacks = test_support::makeNoOpVideoPipelineCallbacks();
  callbacks.on_encoded_frame = [&](EncodedVideoFrame encoded, bool discontinuous) {
    const std::uint32_t frame_index = readFrameIndex(encoded.frame);
    const std::uint32_t frames_behind = pushed_frames.load() - 1U - frame_index;
    const bool is_keyframe = encoded.frame.is_keyframe;
    if (!publisher.captureEncoded(std::move(encoded), request_key_frame, discontinuous)) {
      return;
    }
    const bool follows_gap = last_sent_index.has_value() && *last_sent_index + 1U != frame_index;
    run.sent_delta_frames += is_keyframe ? 0U : 1U;
    run.undecodable_delta_frames += !is_keyframe && (follows_gap || !last_sent_index.has_value()) ? 1U : 0U;
    run.resumes_after_gap += follows_gap ? 1U : 0U;
    run.most_frames_behind = std::max(run.most_frames_behind, frames_behind);
    last_sent_index = frame_index;
    std::this_thread::sleep_for(kSendDuration);
  };
  GStreamerPipeline pipeline(callbacks, PipelineOutput::EncodedVideo);
  pipeline_handle = &pipeline;

  pipeline.start(buildPassthroughPipelineDescription(kH264AppSrc), true);
  const GstObjectPtr<GstPad> source_pad(gst_element_get_static_pad(GST_ELEMENT(pipeline.appsrc()), "src"));
  gst_pad_add_probe(
    source_pad.get(), GST_PAD_PROBE_TYPE_EVENT_UPSTREAM, &countForceKeyUnitEvent, &force_key_units, nullptr);
  const auto started_at = std::chrono::steady_clock::now();
  for (std::uint32_t frame_index = 0U; frame_index < kFrameCount; ++frame_index) {
    std::this_thread::sleep_until(started_at + frame_index * frame_interval);
    pushed_frames = frame_index + 1U;
    pushIndexedFrame(
      pipeline.appsrc(), frame_index, frame_index % key_frame_interval == 0U, frame_index * frame_interval);
  }
  pipeline.stop();

  run.key_frame_requests = force_key_units.received;
  run.key_frame_requests_without_all_headers = force_key_units.without_all_headers;
  run.discontinuity_warnings = logs.countLines({"video_stream_passthrough_discontinuity"});
  return run;
}

// Every frame is a keyframe, so the feed resumes without asking the source for one.
TEST_F(StreamTest, PassthroughWithSlowSendsStaysWithinTheQueueOfLive)
{
  const SlowSendRun run = runPassthroughWithSlowSends(1U);

  EXPECT_EQ(run.key_frame_requests, 0) << "a keyframe after a gap was not sent";
  EXPECT_GE(run.resumes_after_gap, 1U) << "no frame was dropped";
  EXPECT_GE(run.discontinuity_warnings, 1U);
  EXPECT_LE(run.most_frames_behind, kFramesPerBridgeQueue * 3U / 2U);
}

TEST_F(StreamTest, PassthroughWithSlowSendsResumesOnlyAtKeyFrames)
{
  const SlowSendRun run = runPassthroughWithSlowSends(10U);

  EXPECT_GE(run.sent_delta_frames, 1U);
  EXPECT_GE(run.resumes_after_gap, 1U) << "no frame was dropped";
  EXPECT_EQ(run.undecodable_delta_frames, 0U);
  EXPECT_GE(run.key_frame_requests, 1);
  EXPECT_EQ(run.key_frame_requests_without_all_headers, 0);
  EXPECT_LE(run.most_frames_behind, kFramesPerBridgeQueue * 3U / 2U);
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

TEST_F(StreamTest, OtherVideoLifecycleIsIdempotent)
{
  StreamSpec spec = makeOtherSpec();
  spec.input = OtherInput{"test", "videotestsrc is-live=true pattern=black", ""};

  FakeRoomConnection connection;
  TrackPublisher publisher(connection, spec);
  GStreamerStream stream(spec, publisher);

  stream.start();
  stream.close();
  stream.close();
}

// Owns an other-source stream and what it borrows, so a call that never returns can keep
// all of it alive on its abandoned thread.
struct OtherStreamHarness
{
  explicit OtherStreamHarness(const StreamSpec & spec, TrackPublisher::EncodedFeedbackReader read_feedback = {})
  : track_publisher(connection, spec, std::move(read_feedback))
  , stream(spec, track_publisher)
  {}

  FakeRoomConnection connection;
  TrackPublisher track_publisher;
  GStreamerStream stream;
};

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
  expectThrottledEvent(logs, "video_stream_pipeline_recovery_scheduled", started_at);
  expectThrottledEvent(logs, "video_stream_restart_failed", started_at);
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
  expectThrottledEvent(logs, "video_stream_pipeline_recovery_scheduled", started_at);
  EXPECT_EQ(
    logs.countLines(
      {"video_stream_pipeline_recovery_scheduled",
       kPassthroughFormatHintStart,
       kPassthroughFormatHintEnd,
       "offered_caps=\"video/x-h264"}),
    logs.countLines({"video_stream_pipeline_recovery_scheduled"}));
  EXPECT_EQ(logs.countLines({"video_stream_sample_unpack_failed"}), 0U);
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

TEST_F(StreamTest, PassthroughRestartsAndDropsFramesWhileLiveKitFeedbackIsBlocked)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  const auto path = std::filesystem::temp_directory_path() / ("lkros_blocked_" + std::to_string(::getpid()));
  const ScopeExit remove_input([&]() { std::filesystem::remove(path); });
  const AccessUnit keyframe = concatenate(kH264ParameterSets, kH264IdrSlice);
  std::ofstream(path, std::ios::binary)
    .write(reinterpret_cast<const char *>(keyframe.data()), static_cast<std::streamsize>(keyframe.size()));
  // One keyframe and EOS each run. While the first send is blocked, two more
  // runs must finish without saving their frames for delivery later.
  const StreamSpec spec = makePassthroughSpec(
    "filesrc location=" + path.string() + " ! " + kH264Caps + ",width=64,height=48 ! " +
    ControlledStartElement::kFactoryName);
  std::promise<void> release;
  const auto feedback_reads = std::make_shared<std::atomic<int>>(0);
  auto harness =
    std::make_shared<OtherStreamHarness>(spec, [feedback_reads, released = release.get_future().share()](const auto &) {
      ++*feedback_reads;
      EXPECT_EQ(released.wait_for(kHangTimeout), std::future_status::ready);
      return livekit::EncodedVideoSource::Feedback{};
    });
  {
    const ScopeExit unblock([&]() { release.set_value(); });
    ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, [harness]() { harness->stream.start(); }));
    EXPECT_TRUE(test_support::waitUntil([&]() { return feedback_reads->load() == 1; }));
    const auto attempts = ControlledStartElement::startAttempts();
    EXPECT_TRUE(test_support::waitUntil(
      [&]() { return ControlledStartElement::startAttempts() >= attempts + 3U; }, std::chrono::seconds(5)));
    ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(2), [harness]() { harness->stream.close(); }));
  }
  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, [owned = std::move(harness)]() mutable { owned.reset(); }));
  EXPECT_EQ(feedback_reads->load(), 1);
}

// GStreamerStream owns the pipeline. Retain its bin just while testing so we can feed the
// appsrc and see when the appsink has finished handling a buffer.
GstElementPtr startWithAppSrc(GStreamerStream & stream)
{
  GstElementPtr bin;
  const guint signal = g_signal_lookup("element-added", GST_TYPE_BIN);
  const gulong hook = g_signal_add_emission_hook(
    signal,
    0U,
    [](GSignalInvocationHint *, guint, const GValue * values, gpointer data) -> gboolean {
      if (GST_IS_APP_SRC(g_value_get_object(&values[1]))) {
        static_cast<GstElementPtr *>(data)->reset(GST_ELEMENT(g_value_dup_object(&values[0])));
      }
      return TRUE;
    },
    &bin,
    nullptr);
  const ScopeExit remove_hook([&]() { g_signal_remove_emission_hook(signal, hook); });
  stream.start();
  return bin;
}

TEST_F(StreamTest, PassthroughRetiresAPendingPublishBeforeStopOrRestart)
{
  struct PublishState
  {
    FakeRoomConnection connection;
    std::promise<void> publishing;
    std::promise<void> release;
    std::shared_future<void> released = release.get_future().share();
    std::atomic<bool> release_once{false};
    std::atomic<int> requests{0};
    std::atomic<int> feedback_reads{0};
    std::optional<TrackPublisher> publisher;
    PipelineCallbacks callbacks;

    void unblock()
    {
      if (!release_once.exchange(true)) {
        release.set_value();
      }
    }
  };

  enum class Action
  {
    Stop,
    Restart,
    RestartThenStop
  };
  for (const auto action : {Action::Stop, Action::Restart, Action::RestartThenStop}) {
    SCOPED_TRACE(static_cast<int>(action));
    auto state = std::make_shared<PublishState>();
    const ScopeExit ensure_unblocked([state]() { state->unblock(); });
    state->connection.state->publish_video_track_hook = [weak_state =
                                                           std::weak_ptr<PublishState>(state)](const auto &) {
      const auto locked = weak_state.lock();
      if (!locked) {
        return;
      }
      locked->publishing.set_value();
      EXPECT_EQ(locked->released.wait_for(kHangTimeout), std::future_status::ready);
    };
    const bool expect_request = action == Action::Restart;
    state->publisher.emplace(
      state->connection, makePassthroughSpec(kH264AppSrc), [state_ptr = state.get()](const auto &) {
        ++state_ptr->feedback_reads;
        return livekit::EncodedVideoSource::Feedback{};
      });
    state->callbacks = TrackPublisherTestAccess::encodedCallbacks(
      *state->publisher, [weak_state = std::weak_ptr<PublishState>(state)]() {
        if (const auto locked = weak_state.lock()) {
          ++locked->requests;
        }
      });

    state->callbacks.on_encoded_frame(makeEncodedFrame(true), false);
    ASSERT_EQ(state->publishing.get_future().wait_for(kHangTimeout), std::future_status::ready);
    ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(2), [state]() { state->callbacks.on_stopped(); }));
    if (action != Action::Stop) {
      state->publisher->awaitKeyFrame();
      // The replacement sends only this delta until the bridge asks for a keyframe.
      state->callbacks.on_encoded_frame(makeEncodedFrame(false), false);
      EXPECT_EQ(state->requests.load(), 0);
      if (action == Action::RestartThenStop) {
        ASSERT_TRUE(
          test_support::finishesWithin(std::chrono::seconds(2), [state]() { state->callbacks.on_stopped(); }));
      }
    }
    state->unblock();

    ASSERT_TRUE(test_support::waitUntil([&]() {
      return TrackPublisherTestAccess::senderIdle(*state->publisher) &&
             (!expect_request || state->requests.load() != 0);
    }));
    if (expect_request) {
      EXPECT_EQ(state->feedback_reads.load(), 0);
      EXPECT_EQ(state->requests.load(), 1);
      state->callbacks.on_encoded_frame(makeEncodedFrame(true), false);
      EXPECT_TRUE(test_support::waitUntil([&]() { return state->feedback_reads.load() == 1; }));
    }
    state->callbacks = {};
    state->publisher.reset();

    if (!expect_request) {
      EXPECT_EQ(state->feedback_reads.load(), 0);
    }
    EXPECT_EQ(state->requests.load(), expect_request ? 1 : 0);
  }
}

TEST_F(StreamTest, PassthroughSkipsKeyFrameRequestAndWarningAfterClose)
{
  {
    SCOPED_TRACE("close during publish");
    test_support::ScopedLogCapture logs;
    FakeRoomConnection connection;
    TrackPublisher publisher(connection, makePassthroughSpec(kH264AppSrc));
    connection.state->publish_video_track_hook = [&](const auto &) { TrackPublisherTestAccess::close(publisher); };
    EncodedVideoFrame encoded = makeEncodedFrame(true);
    encoded.lacks_parameter_sets = true;
    std::atomic<int> requests{0};

    const bool sent = publisher.captureEncoded(std::move(encoded), [&]() { ++requests; });

    EXPECT_FALSE(sent);
    EXPECT_EQ(requests.load(), 0);
    EXPECT_EQ(logs.countLines({"video_stream_passthrough_missing_parameter_sets"}), 0U);
  }
  {
    SCOPED_TRACE("close during feedback");
    test_support::ScopedLogCapture logs;
    FakeRoomConnection connection;
    std::optional<TrackPublisher> publisher;
    publisher.emplace(connection, makePassthroughSpec(kH264AppSrc), [&](const auto &) {
      TrackPublisherTestAccess::close(*publisher);
      livekit::EncodedVideoSource::Feedback feedback;
      feedback.keyframe_requested = true;
      return feedback;
    });
    std::atomic<int> requests{0};

    const bool sent = publisher->captureEncoded(makeEncodedFrame(true), [&]() { ++requests; });

    EXPECT_TRUE(sent);
    EXPECT_EQ(requests.load(), 0);
    EXPECT_EQ(logs.countLines({"video_stream_passthrough_viewer_key_frame_request"}), 0U);
  }
}

TEST_F(StreamTest, PassthroughLeaseExpiryAndRenewalDoesNotLogDiscontinuityAndWaitsForKeyFrame)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  ForwardingLease lease;
  std::atomic<int> feedback_reads{0};
  std::atomic<int> requests{0};
  TrackPublisher publisher(
    connection,
    makePassthroughSpec(kH264AppSrc),
    [&](const auto &) {
      ++feedback_reads;
      return livekit::EncodedVideoSource::Feedback{};
    },
    nullptr,
    lease);
  const auto callbacks = TrackPublisherTestAccess::encodedCallbacks(publisher, [&]() { ++requests; });

  // Publish and send a keyframe while active.
  callbacks.on_encoded_frame(makeEncodedFrame(true), false);
  ASSERT_TRUE(test_support::waitUntil(
    [&]() { return feedback_reads.load() == 1 && TrackPublisherTestAccess::senderIdle(publisher); }));

  // Expire the lease, drop a frame, then renew before teardown.
  lease.setExpiry(ForwardingLease::Clock::now());
  callbacks.on_encoded_frame(makeEncodedFrame(false), false);
  lease.setExpiry(ForwardingLease::Clock::time_point::max());

  // The next delta frame must wait for a keyframe without logging a discontinuity.
  callbacks.on_encoded_frame(makeEncodedFrame(false), false);
  ASSERT_TRUE(
    test_support::waitUntil([&]() { return requests.load() == 1 && TrackPublisherTestAccess::senderIdle(publisher); }));
  EXPECT_EQ(feedback_reads.load(), 1);
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_discontinuity"}), 0U);

  // Resuming at a keyframe sends normally without logging a discontinuity.
  callbacks.on_encoded_frame(makeEncodedFrame(true), false);
  ASSERT_TRUE(test_support::waitUntil(
    [&]() { return feedback_reads.load() == 2 && TrackPublisherTestAccess::senderIdle(publisher); }));
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_discontinuity"}), 0U);
}

TEST_F(StreamTest, PassthroughRetiredOrClosedSendFailureDoesNotLogOrStall)
{
  {
    SCOPED_TRACE("retired run");
    auto now = std::chrono::steady_clock::time_point{};
    const auto clock = [&]() { return now; };
    FakeRoomConnection connection;
    TrackPublisher publisher(connection, makePassthroughSpec(kH264AppSrc), nullptr, clock);
    ASSERT_TRUE(publisher.captureEncoded(makeEncodedFrame(true), []() {}));
    // Arm awaiting_since_ at now == 0 without touching send_failed_log_throttle_.
    ASSERT_FALSE(publisher.captureEncoded(makeEncodedFrame(false), []() {}, true));
    test_support::ScopedLogCapture logs;
    publisher.awaitKeyFrame();
    now += std::chrono::seconds(60);

    EncodedVideoFrame empty = makeEncodedFrame(false);
    empty.frame.data.clear();
    bool sent = true;
    EXPECT_NO_THROW(sent = TrackPublisherTestAccess::sendEncodedFrame(publisher, empty.frame));
    EXPECT_FALSE(sent);
    EXPECT_EQ(logs.countLines({"video_stream_passthrough_send_failed"}), 0U);
    EXPECT_EQ(logs.countLines({"video_stream_passthrough_key_frame_stalled"}), 0U);
  }
  {
    SCOPED_TRACE("closed publisher");
    auto now = std::chrono::steady_clock::time_point{};
    const auto clock = [&]() { return now; };
    FakeRoomConnection connection;
    TrackPublisher publisher(connection, makePassthroughSpec(kH264AppSrc), nullptr, clock);
    ASSERT_TRUE(publisher.captureEncoded(makeEncodedFrame(true), []() {}));
    // Arm awaiting_since_ at now == 0 without touching send_failed_log_throttle_.
    ASSERT_FALSE(publisher.captureEncoded(makeEncodedFrame(false), []() {}, true));
    test_support::ScopedLogCapture logs;
    TrackPublisherTestAccess::close(publisher);
    now += std::chrono::seconds(60);

    EncodedVideoFrame empty = makeEncodedFrame(false);
    empty.frame.data.clear();
    bool sent = true;
    EXPECT_NO_THROW(sent = TrackPublisherTestAccess::sendEncodedFrame(publisher, empty.frame));
    EXPECT_FALSE(sent);
    EXPECT_EQ(logs.countLines({"video_stream_passthrough_send_failed"}), 0U);
    EXPECT_EQ(logs.countLines({"video_stream_passthrough_key_frame_stalled"}), 0U);
  }
}

TEST_F(StreamTest, PassthroughResumesAtAKeyFrameAfterDroppingADeltaDuringFeedback)
{
  const StreamSpec spec = makePassthroughSpec(kH264AppSrc);
  FakeRoomConnection connection;
  ForceKeyUnitCounts requests;
  std::promise<void> release;
  std::atomic<int> feedback_reads{0};
  TrackPublisher publisher(connection, spec, [&, resume = release.get_future().share()](const auto &) {
    if (++feedback_reads == 1) {
      EXPECT_EQ(resume.wait_for(kHangTimeout), std::future_status::ready);
    }
    return livekit::EncodedVideoSource::Feedback{};
  });
  GStreamerStream stream(spec, publisher);
  const GstElementPtr bin = startWithAppSrc(stream);
  ASSERT_NE(bin, nullptr);
  const GstElementPtr source(gst_bin_get_by_name(GST_BIN(bin.get()), kBridgeAppSrcName));
  const GstElementPtr sink(gst_bin_get_by_name(GST_BIN(bin.get()), kBridgeAppSinkName));
  ASSERT_NE(source, nullptr);
  ASSERT_NE(sink, nullptr);
  const GstObjectPtr<GstPad> pad(gst_element_get_static_pad(source.get(), "src"));
  gst_pad_add_probe(pad.get(), GST_PAD_PROBE_TYPE_EVENT_UPSTREAM, &countForceKeyUnitEvent, &requests, nullptr);
  const auto push = [&](std::uint32_t index, bool key) {
    pushIndexedFrame(GST_APP_SRC(source.get()), index, key, index * std::chrono::milliseconds(33));
  };

  const GstObjectPtr<GstPad> sink_pad(gst_element_get_static_pad(sink.get(), "sink"));
  ASSERT_NE(sink_pad, nullptr);
  const auto rendered = [&](guint64 expected, bool require_idle) {
    // Sample the render count and sender state between appsink callbacks.
    if (!GST_PAD_STREAM_TRYLOCK(sink_pad.get())) {
      return false;
    }
    const ScopeExit unlock([&]() { GST_PAD_STREAM_UNLOCK(sink_pad.get()); });
    GstStructure * stats = gst_base_sink_get_stats(GST_BASE_SINK(sink.get()));
    guint64 count = 0U;
    gst_structure_get_uint64(stats, "rendered", &count);
    gst_structure_free(stats);
    return count == expected && (!require_idle || TrackPublisherTestAccess::senderIdle(publisher));
  };
  // Wait for feedback and any request from this send before pushing another frame.
  const auto wait_for_send = [&](guint64 count) {
    return test_support::waitUntil([&]() { return rendered(count, true); });
  };

  {
    const ScopeExit unblock([&]() { release.set_value(); });
    push(0U, true);
    ASSERT_TRUE(test_support::waitUntil([&]() { return feedback_reads.load() == 1; }));
    push(1U, false);
    // The second callback must have returned while the first send was still blocked.
    ASSERT_TRUE(test_support::waitUntil([&]() { return rendered(2U, false); }));
  }
  ASSERT_TRUE(wait_for_send(2U));
  push(2U, false);
  // A quiet camera may wait for this request before it sends anything else.
  ASSERT_TRUE(wait_for_send(3U));
  ASSERT_EQ(requests.received.load(), 1);
  EXPECT_EQ(requests.without_all_headers.load(), 0);
  EXPECT_EQ(feedback_reads.load(), 1);

  push(3U, true);
  ASSERT_TRUE(wait_for_send(4U));
  ASSERT_EQ(feedback_reads.load(), 2);
  push(4U, false);
  EXPECT_TRUE(test_support::waitUntil([&]() { return feedback_reads.load() == 3; }));
}

// multifilesrc sends one buffer per file and ends at the first missing one; the stream then restarts it.
void runPassthroughStreamOverAccessUnits(
  const char * file_extension, const char * caps, const std::vector<AccessUnit> & access_units)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  const std::string path_prefix =
    (std::filesystem::temp_directory_path() / ("lkros_access_unit_" + std::to_string(::getpid()))).string();
  const std::string path_suffix = std::string(".") + file_extension;
  std::vector<std::filesystem::path> access_unit_paths;
  for (std::size_t index = 0U; index < access_units.size(); ++index) {
    access_unit_paths.push_back(path_prefix + "_" + std::to_string(index) + path_suffix);
    std::ofstream file(access_unit_paths.back(), std::ios::binary);
    file.write(
      reinterpret_cast<const char *>(access_units[index].data()),
      static_cast<std::streamsize>(access_units[index].size()));
  }
  const ScopeExit remove_access_units([&]() {
    for (const std::filesystem::path & path : access_unit_paths) {
      std::filesystem::remove(path);
    }
  });
  const auto harness = std::make_shared<OtherStreamHarness>(makePassthroughSpec(
    "multifilesrc location=" + path_prefix + "_%d" + path_suffix + " caps=\"" + caps + ",width=64,height=48\" ! " +
    ControlledStartElement::kFactoryName));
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
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_missing_parameter_sets"}), 0U);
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
  const std::function<void()> request_key_frame = [key_frame_requests]() { ++*key_frame_requests; };
  const auto start_stream = [harness]() { harness->stream.start(); };
  const auto close_stream = [harness]() { harness->stream.close(); };

  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  harness->track_publisher.captureEncoded(makeEncodedFrame(true), request_key_frame);
  // A restart already under way may have waited before the keyframe; the second did not.
  const std::size_t attempts_after_key_frame = attempts();
  const bool restarted =
    test_support::waitUntil([&]() { return attempts() >= attempts_after_key_frame + 2U; }, std::chrono::seconds(5));
  harness->track_publisher.captureEncoded(makeEncodedFrame(false), request_key_frame);
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  ASSERT_TRUE(restarted) << "start attempts: " << attempts();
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

TEST_F(StreamTest, RosImageReportsFailedPublishWithoutAnotherImage)
{
  test_support::ScopedLogCapture logs;
  const std::string topic = "/video_pipeline/failed_publish";
  RosImageStreamHarness harness("video_pipeline_ros_publish_test", makeRosTopicSpec(topic, imageInterfaceType()));
  const auto images = harness.node->create_publisher<sensor_msgs::msg::Image>(topic, 10);
  harness.connection.state->publish_video_track_hook = [](const auto &) { throw std::runtime_error("publish failed"); };
  harness.stream->start();
  ASSERT_TRUE(test_support::spinUntil(harness.executor, [&]() { return images->get_subscription_count() == 1U; }));

  images->publish(makeRgbImage());

  EXPECT_TRUE(test_support::spinUntil(harness.executor, [&]() {
    return logs.countLines({"video_stream_pipeline_recovery_disabled"}) == 1U &&
           logs.countLines({"video_stream_capture_failed", "publish failed"}) == 1U;
  }));
}

TEST_F(StreamTest, RetiredRawRunsStopAfterPublishAndUnpublish)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  TrackPublisher publisher(connection, makeOtherSpec());
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::rawCallbacks(publisher);
  const auto retire = [stop = callbacks.on_stopped](const auto &) { stop(); };
  const auto send = [&](int height, std::int64_t timestamp_us) {
    callbacks.on_frame(livekit::VideoFrame::create(64, height, livekit::VideoBufferType::I420), timestamp_us);
    return test_support::waitUntil([&]() { return TrackPublisherTestAccess::senderIdle(publisher); });
  };

  // Stop the first run inside publish. Keep its track for cleanup, but discard its frame.
  connection.state->publish_video_track_hook = retire;
  ASSERT_TRUE(send(48, 1000));
  EXPECT_EQ(logs.countLines({"video_stream_frame_captured"}), 0U);

  // Stop the second run while it removes the first track. Only the third run may republish.
  connection.state->publish_video_track_hook = nullptr;
  connection.state->unpublish_video_track_hook = retire;
  ASSERT_TRUE(send(24, 2000));
  EXPECT_EQ(connection.state->unpublished_video_track_names.size(), 1U);
  EXPECT_EQ(connection.state->publishedVideoTrackCount(), 1U);

  connection.state->unpublish_video_track_hook = nullptr;
  ASSERT_TRUE(send(12, 3000));
  EXPECT_EQ(connection.state->publishedVideoTrackCount(), 2U);
  EXPECT_EQ(logs.fieldValues({"video_stream_frame_captured"}, "timestamp_us"), std::vector<std::string>{"3000"});
}

TEST_F(StreamTest, RosImageCanRebuildThePipelineWhileLiveKitIsPublishing)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  test_support::ScopedLogCapture logs;
  const std::string topic = "/video_pipeline/resize";
  StreamSpec spec = makeRosTopicSpec(topic, imageInterfaceType());
  std::get<RosInput>(spec.input).transform_fragment = ControlledStartElement::kFactoryName;
  auto harness = std::make_shared<RosImageStreamHarness>("video_pipeline_ros_resize_test", spec);
  const auto images = harness->node->create_publisher<sensor_msgs::msg::Image>(topic, 10);
  harness->stream->start();
  ASSERT_TRUE(test_support::spinUntil(harness->executor, [&]() { return images->get_subscription_count() == 1U; }));

  std::promise<void> release;
  auto * state = harness->connection.state.get();
  state->publish_video_track_hook = [state, released = release.get_future().share()](const auto &) {
    if (state->publishedVideoTrackCount() == 1U) {
      EXPECT_EQ(released.wait_for(kHangTimeout), std::future_status::ready);
      throw std::runtime_error("old publish failed");
    }
  };
  auto image = makeRgbImage();
  std::size_t attempts = 0U;
  {
    const ScopeExit unblock([&]() { release.set_value(); });
    images->publish(image);
    ASSERT_TRUE(test_support::spinUntil(harness->executor, [&]() { return state->publishedVideoTrackCount() == 1U; }));

    attempts = ControlledStartElement::startAttempts();
    image.height /= 2U;
    image.data.resize(image.step * image.height);
    images->publish(image);
    const auto resized = std::make_shared<std::atomic<bool>>(false);
    const auto resize = [harness, attempts, resized]() {
      resized->store(test_support::spinUntil(
        harness->executor,
        [attempts]() { return ControlledStartElement::startAttempts() > attempts; },
        std::chrono::seconds(5)));
    };
    ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, resize));
    ASSERT_TRUE(resized->load());
  }

  // Frames can be dropped while the old publish unwinds. Its exception must
  // never fail a sample from the replacement pipeline or cause another start.
  EXPECT_TRUE(test_support::spinUntil(harness->executor, [&]() {
    if (logs.countLines({"video_stream_frame_captured", "height=24"}) != 0U) {
      return true;
    }
    images->publish(image);
    return false;
  }));
  EXPECT_EQ(logs.countLines({"video_stream_pipeline_recovery_disabled"}), 0U);
  EXPECT_EQ(ControlledStartElement::startAttempts(), attempts + 1U);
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

}  // namespace

}  // namespace livekit_ros2_bridge::video
