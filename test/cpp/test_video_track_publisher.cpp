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

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "livekit/encoded_video_source.h"
#include "livekit/video_frame.h"
#include "support/detached_task.hpp"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/zombie_test_support.hpp"
#include "utils/blocking_call_runner.hpp"
#include "video/gstreamer_pipeline.hpp"
#include "video/track_publisher.hpp"

namespace livekit_ros2_bridge::video
{

// Hands tests the callbacks a pipeline calls, so they can play the pipeline's thread.
struct TrackPublisherTestAccess
{
  static PipelineCallbacks rawCallbacks(
    TrackPublisher & publisher, std::function<void(const std::string &)> on_failed = [](const std::string &) {})
  {
    return publisher.makePipelineCallbacks([]() { return false; }, std::move(on_failed));
  }

  static PipelineCallbacks encodedCallbacks(TrackPublisher & publisher, std::function<void()> request_key_frame)
  {
    return publisher.makeEncodedPipelineCallbacks(
      []() { return false; },
      [](const std::string &) {},
      [](const std::string &, const std::string &) {},
      std::move(request_key_frame));
  }

  static void restartFailed(TrackPublisher & publisher, const std::string & error)
  {
    publisher.onRestartFailed(error);
  }
};

namespace
{

// LiveKit 1.6.0+ requires livekit::initialize() before constructing livekit::VideoSource; see ScopedLiveKitInit.
const test_support::ScopedLiveKitInit kLiveKitInit;

// Mirror TrackPublisher's private intervals; the margin makes real sleeps clearly outlast them.
constexpr auto kKeyFrameRequestInterval = std::chrono::milliseconds(500);
constexpr auto kLogThrottle = std::chrono::seconds(5);
constexpr auto kTimingMargin = std::chrono::milliseconds(100);
// Same as TrackPublisher's private stall timeouts and the bitrate window in track_publisher.cpp.
constexpr auto kBaseStallTimeout = std::chrono::seconds(5);
constexpr auto kMaxStallTimeout = std::chrono::seconds(30);
constexpr auto kBitrateWindow = std::chrono::seconds(3);
constexpr auto kOneMillisecond = std::chrono::milliseconds(1);

StreamSpec makeSpec(const std::string & stream_key, const std::string & track_name)
{
  StreamSpec spec;
  spec.stream_key = stream_key;
  spec.track_name = track_name;
  return spec;
}

livekit::VideoFrame makeFrame(int width, int height)
{
  const auto luma_size = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  const auto chroma_width = static_cast<std::size_t>((width + 1) / 2);
  const auto chroma_height = static_cast<std::size_t>((height + 1) / 2);
  const auto chroma_plane_size = chroma_width * chroma_height;
  return livekit::VideoFrame(
    width,
    height,
    livekit::VideoBufferType::I420,
    std::vector<std::uint8_t>(luma_size + (2U * chroma_plane_size), 128U));
}

StreamSpec makePassthroughSpec(const std::string & stream_key, const std::string & track_name)
{
  StreamSpec spec = makeSpec(stream_key, track_name);
  spec.input = OtherInput{"test", "", "", true};
  spec.publish_options.video_encoder = livekit::VideoEncoderBackend::PreEncoded;
  spec.publish_options.simulcast = false;
  return spec;
}

// The publisher forwards the bytes without reading them, so they are H.264 whatever `codec` says.
EncodedVideoFrame makeEncodedFrame(
  bool is_keyframe, std::uint32_t width, std::uint32_t height, livekit::VideoCodec codec = livekit::VideoCodec::H264)
{
  EncodedVideoFrame encoded;
  encoded.codec = codec;
  encoded.frame.is_keyframe = is_keyframe;
  encoded.frame.width = width;
  encoded.frame.height = height;
  encoded.frame.timestamp_us = 1000;
  // Annex-B start code and an IDR (type 5) or non-IDR (type 1) slice header.
  const std::uint8_t nal_header = is_keyframe ? 0x65U : 0x41U;
  encoded.frame.data = {0x00U, 0x00U, 0x00U, 0x01U, nal_header, 0x88U};
  return encoded;
}

EncodedVideoFrame makeKeyFrameWithoutParameterSets(livekit::VideoCodec codec)
{
  EncodedVideoFrame encoded = makeEncodedFrame(true, 64, 48, codec);
  encoded.lacks_parameter_sets = true;
  return encoded;
}

// LiveKit rejects an empty frame, so sending one fails.
EncodedVideoFrame makeEmptyFrame(bool is_keyframe)
{
  EncodedVideoFrame encoded = makeEncodedFrame(is_keyframe, 64, 48);
  encoded.frame.data.clear();
  return encoded;
}

EncodedVideoFrame makeLargeDeltaFrame(std::size_t frame_bytes)
{
  EncodedVideoFrame encoded = makeEncodedFrame(false, 64, 48);
  encoded.frame.data.resize(frame_bytes, 0x55U);
  return encoded;
}

std::shared_ptr<livekit::EncodedVideoSource> publishedEncodedSource(
  const FakeRoomConnection & connection, std::size_t index)
{
  return std::dynamic_pointer_cast<livekit::EncodedVideoSource>(connection.state->published_video_sources.at(index));
}

TEST(TrackPublisherTest, RepublishesOnSizeChangeAndUnpublishesOnDestruction)
{
  FakeRoomConnection connection;
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makeSpec("stream:lifecycle", "lkros.video.camera.lifecycle"));

  publisher->capture(makeFrame(2, 2), 1000);
  publisher->capture(makeFrame(2, 2), 2000);
  publisher->capture(makeFrame(4, 4), 3000);
  publisher.reset();

  EXPECT_EQ(
    connection.state->event_log,
    (std::vector<std::string>{
      "publish_video_track:lkros.video.camera.lifecycle",
      "unpublish_video_track:lkros.video.camera.lifecycle",
      "publish_video_track:lkros.video.camera.lifecycle",
      "unpublish_video_track:lkros.video.camera.lifecycle",
    }));
}

TEST(TrackPublisherTest, EnablesUserTimestampFrameMetadataForPublishedVideo)
{
  FakeRoomConnection connection;
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makeSpec("stream:metadata", "lkros.video.camera.metadata"));

  publisher->capture(makeFrame(2, 2), 1000);

  ASSERT_EQ(connection.state->published_video_options.size(), 1U);
  ASSERT_TRUE(connection.state->published_video_options.front().frame_metadata_features.has_value());
  EXPECT_TRUE(connection.state->published_video_options.front().frame_metadata_features->user_timestamp);
  EXPECT_FALSE(connection.state->published_video_options.front().frame_metadata_features->frame_id);
}

// A failing unpublish is swallowed by the republish and by the close job, so neither throws and the
// runner never sees a failed job.
TEST(TrackPublisherTest, DestructionUsesBestEffortPublishedTrackCleanup)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  connection.state->throw_on_unpublish_video = true;
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makeSpec("stream:unpublish_failure", "lkros.video.camera.unpublish_failure"));

  publisher->capture(makeFrame(2, 2), 1000);
  EXPECT_NO_THROW(publisher->capture(makeFrame(4, 4), 2000));
  EXPECT_NO_THROW(publisher.reset());

  const std::vector<std::string> both_tracks(2U, "lkros.video.camera.unpublish_failure");
  EXPECT_EQ(connection.state->published_video_track_names, both_tracks);
  EXPECT_EQ(connection.state->unpublished_video_track_names, both_tracks);
  EXPECT_EQ(
    logs.countLines({"event=blocking_call_failed", "label=video_unpublish:lkros.video.camera.unpublish_failure"}), 0U);
}

TEST(TrackPublisherTest, PublishFailureOnFirstFrameCanRetryAndStillDestroyCleanly)
{
  FakeRoomConnection connection;
  int publish_attempts = 0;
  connection.state->publish_video_track_hook = [&](const std::string &) {
    ++publish_attempts;
    if (publish_attempts == 1) {
      throw std::runtime_error("simulated video publish failure");
    }
  };
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makeSpec("stream:publish_retry", "lkros.video.camera.publish_retry"));

  EXPECT_THROW(publisher->capture(makeFrame(2, 2), 1000), std::runtime_error);
  publisher->capture(makeFrame(2, 2), 2000);
  publisher.reset();

  EXPECT_EQ(
    connection.state->published_video_track_names,
    (std::vector<std::string>{
      "lkros.video.camera.publish_retry",
      "lkros.video.camera.publish_retry",
    }));
  EXPECT_EQ(
    connection.state->unpublished_video_track_names, (std::vector<std::string>{"lkros.video.camera.publish_retry"}));
}

TEST(TrackPublisherTest, RepublishFailureLeavesPublisherReadyForRetry)
{
  FakeRoomConnection connection;
  int publish_attempts = 0;
  connection.state->publish_video_track_hook = [&](const std::string &) {
    ++publish_attempts;
    if (publish_attempts == 2) {
      throw std::runtime_error("simulated video publish failure");
    }
  };
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makeSpec("stream:republish_retry", "lkros.video.camera.republish_retry"));

  publisher->capture(makeFrame(2, 2), 1000);
  EXPECT_THROW(publisher->capture(makeFrame(4, 4), 2000), std::runtime_error);
  publisher->capture(makeFrame(4, 4), 3000);
  publisher.reset();

  EXPECT_EQ(
    connection.state->published_video_track_names,
    (std::vector<std::string>{
      "lkros.video.camera.republish_retry",
      "lkros.video.camera.republish_retry",
      "lkros.video.camera.republish_retry",
    }));
  EXPECT_EQ(
    connection.state->unpublished_video_track_names,
    (std::vector<std::string>{
      "lkros.video.camera.republish_retry",
      "lkros.video.camera.republish_retry",
    }));
}

TEST(TrackPublisherTest, PassthroughPublishesEncodedSourceOnFirstKeyFrame)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:passthrough", "lkros.video.passthrough"));

  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  EXPECT_EQ(connection.state->publishedVideoTrackCount(), 0U);
  // Two discarded frames, one request: throttled.
  EXPECT_EQ(key_frame_requests, 1);

  publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame);
  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  publisher.reset();

  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_EQ(
    connection.state->event_log,
    (std::vector<std::string>{
      "publish_video_track:lkros.video.passthrough",
      "unpublish_video_track:lkros.video.passthrough",
    }));
  ASSERT_EQ(connection.state->published_video_options.size(), 1U);
  const auto & options = connection.state->published_video_options.front();
  ASSERT_TRUE(options.frame_metadata_features.has_value());
  EXPECT_TRUE(options.frame_metadata_features->user_timestamp);
  // Throttled: one line, logged at the first discarded frame.
  EXPECT_EQ(
    logs.fieldValues(
      {"video_stream_passthrough_waiting_for_key_frame", "stream_key=stream:passthrough"}, "discarded_frames"),
    std::vector<std::string>{"1"});
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_waiting_for_key_frame", "stream_key=stream:passthrough"}, "count"),
    std::vector<std::string>{"1"});
}

TEST(TrackPublisherTest, PassthroughPublishesWithTheCodecOfTheFirstKeyFrame)
{
  struct CodecCase
  {
    livekit::VideoCodec codec;
    const char * codec_name;
  };

  for (const CodecCase & codec_case : {
         CodecCase{livekit::VideoCodec::H264, "h264"},
         CodecCase{livekit::VideoCodec::H265, "h265"},
         CodecCase{livekit::VideoCodec::AV1, "av1"},
       })
  {
    SCOPED_TRACE(codec_case.codec_name);
    FakeRoomConnection connection;
    TrackPublisher publisher(connection, makePassthroughSpec("stream:codec", "lkros.video.codec"));

    publisher.captureEncoded(makeEncodedFrame(true, 64, 48, codec_case.codec), []() {});

    ASSERT_EQ(connection.state->published_video_options.size(), 1U);
    EXPECT_EQ(connection.state->published_video_options.front().video_codec, codec_case.codec);
    const auto source = publishedEncodedSource(connection, 0U);
    ASSERT_NE(source, nullptr);
    EXPECT_EQ(source->codec(), codec_case.codec);
  }
}

// A published track keeps its codec, so frames in another one are dropped, with one warning. No keyframe can fix it,
// so they neither ask the source for one nor trip the stall restart.
TEST(TrackPublisherTest, PassthroughDropsFramesInAnotherCodecThanThePublishedTrack)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&key_frame_requests]() { ++key_frame_requests; };
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:recodec", "lkros.video.recodec"), nullptr, test_clock.now());

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48, livekit::VideoCodec::H264), request_key_frame));

  EXPECT_FALSE(
    publisher->captureEncoded(makeEncodedFrame(false, 64, 48, livekit::VideoCodec::H265), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48, livekit::VideoCodec::H265), request_key_frame));

  // A sustained mismatch must never count as a keyframe stall, which would restart the pipeline for nothing.
  test_clock.advance(kMaxStallTimeout + kOneMillisecond);
  bool sent = true;
  EXPECT_NO_THROW(
    sent = publisher->captureEncoded(makeEncodedFrame(false, 64, 48, livekit::VideoCodec::H265), request_key_frame));
  EXPECT_FALSE(sent);
  // Cumulative, so this also covers the frames before the clock moved.
  EXPECT_EQ(key_frame_requests, 0);

  EXPECT_EQ(
    logs.countLines(
      {"video_stream_passthrough_codec_changed",
       "stream_key=stream:recodec",
       "published_codec=h264",
       "source_codec=h265"}),
    1U);
  publisher.reset();

  EXPECT_EQ(
    connection.state->event_log,
    (std::vector<std::string>{
      "publish_video_track:lkros.video.recodec",
      "unpublish_video_track:lkros.video.recodec",
    }));
}

// The mismatch leaves the publisher waiting for a keyframe, so the original codec has to resume at one.
TEST(TrackPublisherTest, PassthroughResumesAtAKeyFrameWhenTheSourceReturnsToThePublishedCodec)
{
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&key_frame_requests]() { ++key_frame_requests; };
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:resume", "lkros.video.resume"));

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48, livekit::VideoCodec::H264), request_key_frame));
  EXPECT_FALSE(
    publisher->captureEncoded(makeEncodedFrame(false, 64, 48, livekit::VideoCodec::H265), request_key_frame));
  EXPECT_EQ(key_frame_requests, 0);

  // The first discarded delta frame asks for a keyframe at once, and the next keyframe resumes the track.
  EXPECT_FALSE(
    publisher->captureEncoded(makeEncodedFrame(false, 64, 48, livekit::VideoCodec::H264), request_key_frame));
  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48, livekit::VideoCodec::H264), request_key_frame));
  EXPECT_EQ(key_frame_requests, 1);
  publisher.reset();

  EXPECT_EQ(
    connection.state->event_log,
    (std::vector<std::string>{
      "publish_video_track:lkros.video.resume",
      "unpublish_video_track:lkros.video.resume",
    }));
}

TEST(TrackPublisherTest, PassthroughWarnsAboutMissingParameterSetsOnceAndNamesTheCodec)
{
  struct CodecCase
  {
    livekit::VideoCodec codec;
    const char * logged_codec;
    const char * hint_fragment;
  };

  test_support::ScopedLogCapture logs;
  const std::function<void()> request_key_frame = []() {};

  for (const CodecCase & codec_case : {
         CodecCase{livekit::VideoCodec::H264, "codec=h264", "h264parse"},
         CodecCase{livekit::VideoCodec::H265, "codec=h265", "h265parse"},
         CodecCase{livekit::VideoCodec::AV1, "codec=av1", "sequence header"},
       })
  {
    SCOPED_TRACE(codec_case.logged_codec);
    FakeRoomConnection connection;
    TrackPublisher publisher(connection, makePassthroughSpec("stream:params", "lkros.video.params"));

    EXPECT_TRUE(publisher.captureEncoded(makeKeyFrameWithoutParameterSets(codec_case.codec), request_key_frame));
    EXPECT_TRUE(publisher.captureEncoded(makeKeyFrameWithoutParameterSets(codec_case.codec), request_key_frame));
    EXPECT_EQ(
      logs.countLines(
        {"video_stream_passthrough_missing_parameter_sets",
         "stream_key=stream:params",
         codec_case.logged_codec,
         codec_case.hint_fragment}),
      1U);
  }
}

TEST(TrackPublisherTest, PassthroughSizeChangeDoesNotRepublish)
{
  FakeRoomConnection connection;
  const std::function<void()> request_key_frame = []() {};
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:resize", "lkros.video.resize"));

  publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame);
  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  publisher->captureEncoded(makeEncodedFrame(true, 128, 96), request_key_frame);
  publisher->captureEncoded(makeEncodedFrame(false, 128, 96), request_key_frame);
  publisher.reset();

  EXPECT_EQ(
    connection.state->event_log,
    (std::vector<std::string>{
      "publish_video_track:lkros.video.resize",
      "unpublish_video_track:lkros.video.resize",
    }));
}

TEST(TrackPublisherTest, PassthroughAwaitKeyFrameDiscardsUntilNextKeyFrame)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:restart", "lkros.video.restart"));

  publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame);
  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  EXPECT_EQ(key_frame_requests, 0);

  publisher->awaitKeyFrame();
  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  EXPECT_EQ(key_frame_requests, 1);

  publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame);
  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  publisher.reset();

  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_viewer_key_frame_request", "stream_key=stream:restart"}), 0U);
  EXPECT_EQ(connection.state->published_video_track_names, (std::vector<std::string>{"lkros.video.restart"}));
  EXPECT_EQ(connection.state->unpublished_video_track_names, (std::vector<std::string>{"lkros.video.restart"}));
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_resumed", "stream_key=stream:restart"}, "discarded_frames"),
    std::vector<std::string>{"2"});
  // Only the first wait logs: later ones follow a logged restart or discontinuity.
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_waiting_for_key_frame", "stream_key=stream:restart"}), 0U);
}

TEST(TrackPublisherTest, PassthroughDiscontinuousDeltaFrameWaitsForNextKeyFrame)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  auto publisher = std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:gap", "lkros.video.gap"));

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame, true));
  EXPECT_EQ(key_frame_requests, 1);
  // Still waiting: no new request, and another gap changes nothing.
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame, true));
  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));

  // The next gap asks again right away; its warning is throttled.
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame, true));
  EXPECT_EQ(key_frame_requests, 2);
  publisher.reset();

  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_resumed", "stream_key=stream:gap"}, "discarded_frames"),
    std::vector<std::string>{"3"});
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_discontinuity", "stream_key=stream:gap"}, "count"),
    std::vector<std::string>{"1"});
  EXPECT_EQ(connection.state->published_video_track_names, (std::vector<std::string>{"lkros.video.gap"}));
}

// The first buffer of every run is marked discontinuous, but the publisher is already waiting for a keyframe.
TEST(TrackPublisherTest, PassthroughStartOfRunIsNotLoggedAsAGap)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  auto publisher = std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:runs", "lkros.video.runs"));

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame, true));
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  publisher->awaitKeyFrame();
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame, true));
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  publisher.reset();

  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_discontinuity", "stream_key=stream:runs"}), 0U);
}

// Publishing stalls the sample thread, so frames may be dropped meanwhile; that gap is not warned about.
TEST(TrackPublisherTest, PassthroughGapRightAfterPublishWaitsForKeyFrameWithoutWarning)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:slow_publish", "lkros.video.slow_publish"));

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame, true));
  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_discontinuity", "stream_key=stream:slow_publish"}), 0U);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  // Only the frame right after the publish is exempt.
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame, true));
  publisher.reset();

  EXPECT_EQ(key_frame_requests, 2);
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_discontinuity", "stream_key=stream:slow_publish"}), 1U);
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_resumed", "stream_key=stream:slow_publish"}, "discarded_frames"),
    std::vector<std::string>{"1"});
}

TEST(TrackPublisherTest, PassthroughPublishFailureThrowsAndRetriesAtNextKeyFrame)
{
  FakeRoomConnection connection;
  int publish_attempts = 0;
  connection.state->publish_video_track_hook = [&](const std::string &) {
    ++publish_attempts;
    if (publish_attempts == 1) {
      throw std::runtime_error("simulated video publish failure");
    }
  };
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:retry", "lkros.video.retry"));

  // Thrown like a raw-frame failure, so the pipeline fails and restarts.
  EXPECT_THROW(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame), std::runtime_error);
  publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  EXPECT_EQ(publish_attempts, 1);
  EXPECT_EQ(key_frame_requests, 1);

  publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame);
  publisher.reset();

  EXPECT_EQ(
    connection.state->published_video_track_names,
    (std::vector<std::string>{"lkros.video.retry", "lkros.video.retry"}));
  EXPECT_EQ(connection.state->unpublished_video_track_names, (std::vector<std::string>{"lkros.video.retry"}));
}

TEST(TrackPublisherTest, PassthroughSendFailureWaitsForNextKeyFrame)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  auto publisher = std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:send", "lkros.video.send"));

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  bool sent = true;
  EXPECT_NO_THROW(sent = publisher->captureEncoded(makeEmptyFrame(false), request_key_frame));
  EXPECT_FALSE(sent);
  // The picture is broken until the next keyframe.
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_EQ(key_frame_requests, 1);

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  publisher.reset();

  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_EQ(connection.state->published_video_track_names, (std::vector<std::string>{"lkros.video.send"}));
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_send_failed", "stream_key=stream:send"}, "count"),
    std::vector<std::string>{"1"});
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_resumed", "stream_key=stream:send"}, "discarded_frames"),
    std::vector<std::string>{"1"});
}

// Expects a stall check right at `stall_timeout` to throw and one a millisecond earlier not to.
void expectStallsOnlyAfter(
  TrackPublisher & publisher,
  const test_support::TestClock & test_clock,
  std::chrono::milliseconds stall_timeout,
  const EncodedVideoFrame & probe_frame = makeEncodedFrame(false, 64, 48))
{
  const std::function<void()> request_key_frame = []() {};
  // The first discarded frame starts the clock if a send failure has not already.
  EXPECT_FALSE(publisher.captureEncoded(probe_frame, request_key_frame));
  test_clock.advance(stall_timeout - kOneMillisecond);
  bool sent = true;
  EXPECT_NO_THROW(sent = publisher.captureEncoded(probe_frame, request_key_frame));
  EXPECT_FALSE(sent);
  test_clock.advance(2 * kOneMillisecond);
  EXPECT_THROW(publisher.captureEncoded(probe_frame, request_key_frame), std::runtime_error);
}

TEST(TrackPublisherTest, PassthroughStallThrowsAfterTheBaseTimeoutAndLogsTheStalledEvent)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  const std::function<void()> request_key_frame = []() {};
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:stall", "lkros.video.stall"), nullptr, test_clock.now());

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEmptyFrame(false), request_key_frame));
  expectStallsOnlyAfter(*publisher, test_clock, kBaseStallTimeout);

  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_key_frame_stalled", "stream_key=stream:stall"}, "timeout_ms"),
    std::vector<std::string>{"5000"});
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_key_frame_stalled", "stream_key=stream:stall"}, "waited_ms"),
    std::vector<std::string>{"5001"});
}

// A slow reconnect must not count: the clock starts at the first discarded frame, not at the restart.
TEST(TrackPublisherTest, PassthroughRestartStartsTheStallClockAtTheFirstFrame)
{
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  const std::function<void()> request_key_frame = []() {};
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:reconnect", "lkros.video.reconnect"), nullptr, test_clock.now());

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEmptyFrame(false), request_key_frame));
  test_clock.advance(kBaseStallTimeout + kOneMillisecond);

  publisher->awaitKeyFrame();
  test_clock.advance(kBaseStallTimeout + kOneMillisecond);
  bool sent = true;
  EXPECT_NO_THROW(sent = publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_FALSE(sent);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
}

TEST(TrackPublisherTest, PassthroughStallTimeoutDoublesAfterEachRestartUpToTheMaximum)
{
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  const std::function<void()> request_key_frame = []() {};
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:backoff", "lkros.video.backoff"), nullptr, test_clock.now());

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEmptyFrame(false), request_key_frame));
  expectStallsOnlyAfter(*publisher, test_clock, kBaseStallTimeout);

  for (const auto stall_timeout : {2 * kBaseStallTimeout, 4 * kBaseStallTimeout, kMaxStallTimeout, kMaxStallTimeout}) {
    publisher->awaitKeyFrame();
    expectStallsOnlyAfter(*publisher, test_clock, stall_timeout);
  }
}

TEST(TrackPublisherTest, PassthroughStallTimeoutResetsToTheBaseWhenAKeyFrameIsSent)
{
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  const std::function<void()> request_key_frame = []() {};
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:backoff_reset", "lkros.video.backoff_reset"), nullptr, test_clock.now());

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEmptyFrame(false), request_key_frame));
  expectStallsOnlyAfter(*publisher, test_clock, kBaseStallTimeout);

  publisher->awaitKeyFrame();
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));

  // Only a reset makes the next stall come at the base instead of the doubled timeout.
  EXPECT_FALSE(publisher->captureEncoded(makeEmptyFrame(false), request_key_frame));
  expectStallsOnlyAfter(*publisher, test_clock, kBaseStallTimeout);
}

// A source that only sends keyframes never discards a frame, so the send failures start the clock.
TEST(TrackPublisherTest, PassthroughAllKeyFrameSourceStallsWhenEveryKeyFrameIsRefused)
{
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  const std::function<void()> request_key_frame = []() {};
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:all_intra", "lkros.video.all_intra"), nullptr, test_clock.now());

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  expectStallsOnlyAfter(*publisher, test_clock, kBaseStallTimeout, makeEmptyFrame(true));
}

TEST(TrackPublisherTest, PassthroughNeverStallsBeforeTheFirstPublish)
{
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  const std::function<void()> request_key_frame = []() {};
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:not_ready", "lkros.video.not_ready"), nullptr, test_clock.now());

  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  test_clock.advance(kMaxStallTimeout + kOneMillisecond);
  bool sent = true;
  EXPECT_NO_THROW(sent = publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_FALSE(sent);
}

TEST(TrackPublisherTest, PassthroughResumeRestartsTheStallClock)
{
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  const std::function<void()> request_key_frame = []() {};
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:recovers", "lkros.video.recovers"), nullptr, test_clock.now());

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_FALSE(publisher->captureEncoded(makeEmptyFrame(false), request_key_frame));
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));

  // The next wait starts a new clock instead of continuing the one that ended.
  test_clock.advance(kBaseStallTimeout + kOneMillisecond);
  EXPECT_FALSE(publisher->captureEncoded(makeEmptyFrame(false), request_key_frame));
  expectStallsOnlyAfter(*publisher, test_clock, kBaseStallTimeout);
}

TEST(TrackPublisherTest, PassthroughIntermittentSendFailuresStayThrottled)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makePassthroughSpec("stream:send_storm", "lkros.video.send_storm"));
  constexpr int kFailedSends = 20;

  const auto started_at = std::chrono::steady_clock::now();
  for (int failed_send = 0; failed_send < kFailedSends; ++failed_send) {
    publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame);
    publisher->captureEncoded(makeEmptyFrame(false), request_key_frame);
    publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame);
  }
  const auto elapsed = std::chrono::steady_clock::now() - started_at;
  publisher.reset();

  EXPECT_GE(key_frame_requests, 1);
  EXPECT_LE(key_frame_requests, 1 + elapsed / kKeyFrameRequestInterval);
  const std::vector<std::string> counts =
    logs.fieldValues({"video_stream_passthrough_send_failed", "stream_key=stream:send_storm"}, "count");
  ASSERT_FALSE(counts.empty());
  EXPECT_EQ(counts.front(), "1");
  EXPECT_LE(counts.size(), 1U + static_cast<std::size_t>(elapsed / kLogThrottle));
  EXPECT_EQ(connection.state->published_video_track_names, (std::vector<std::string>{"lkros.video.send_storm"}));
}

// LiveKit asks for a keyframe once per gap and drops delta frames until it gets one, so a request
// the throttle holds back must be made later, not lost.
TEST(TrackPublisherTest, PassthroughLiveKitKeyFrameRequestWaitsOutTheThrottle)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  bool livekit_wants_key_frame = false;
  const TrackPublisher::EncodedFeedbackReader read_feedback = [&](const livekit::EncodedVideoSource &) {
    livekit::EncodedVideoSource::Feedback feedback;
    feedback.keyframe_requested = std::exchange(livekit_wants_key_frame, false);
    return feedback;
  };
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:viewer", "lkros.video.viewer"), read_feedback);

  // The discarded delta frame asks for a keyframe, which starts the throttle.
  EXPECT_FALSE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  livekit_wants_key_frame = true;
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_viewer_key_frame_request", "stream_key=stream:viewer"}), 0U);

  std::this_thread::sleep_for(kKeyFrameRequestInterval + kTimingMargin);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_EQ(key_frame_requests, 2);
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_viewer_key_frame_request", "stream_key=stream:viewer"}, "count"),
    std::vector<std::string>{"1"});

  // A sent keyframe answers the request.
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  std::this_thread::sleep_for(kKeyFrameRequestInterval + kTimingMargin);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_EQ(key_frame_requests, 2);
}

TEST(TrackPublisherTest, PassthroughFailedFeedbackReadKeepsSendingAndKeepsTheKeyFrameRequest)
{
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  int key_frame_requests = 0;
  const std::function<void()> request_key_frame = [&]() { ++key_frame_requests; };
  int feedback_reads = 0;
  const TrackPublisher::EncodedFeedbackReader read_feedback = [&](const livekit::EncodedVideoSource &) {
    ++feedback_reads;
    livekit::EncodedVideoSource::Feedback feedback;
    // The first read arrives with the keyframe that was just sent, so the request outlives it.
    feedback.keyframe_requested = feedback_reads == 1;
    if (feedback_reads == 2 || feedback_reads == 3) {
      throw std::runtime_error("feedback unavailable");
    }
    return feedback;
  };
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makePassthroughSpec("stream:feedback", "lkros.video.feedback"), read_feedback);

  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
  EXPECT_EQ(key_frame_requests, 1);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_EQ(key_frame_requests, 1);

  std::this_thread::sleep_for(kKeyFrameRequestInterval + kTimingMargin);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_EQ(key_frame_requests, 2);

  // An empty read doesn't answer the request either.
  std::this_thread::sleep_for(kKeyFrameRequestInterval + kTimingMargin);
  EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  EXPECT_EQ(key_frame_requests, 3);

  // The second failure falls inside the log throttle.
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_feedback_failed", "stream_key=stream:feedback"}, "count"),
    std::vector<std::string>{"1"});
}

TEST(TrackPublisherTest, PassthroughWarnsOverBudgetOnlyWhenMaxBitrateIsSet)
{
  constexpr std::uint64_t kTargetBitrateBps = 1'000'000U;
  constexpr std::size_t kLargeFrameBytes = 2'000'000U;
  test_support::ScopedLogCapture logs;
  FakeRoomConnection connection;
  test_support::TestClock test_clock;
  const std::function<void()> request_key_frame = []() {};
  const TrackPublisher::EncodedFeedbackReader read_feedback = [](const livekit::EncodedVideoSource &) {
    livekit::EncodedVideoSource::Feedback feedback;
    feedback.rate_control = livekit::EncodedVideoSource::RateControl{kTargetBitrateBps, 30.0};
    return feedback;
  };
  StreamSpec capped_spec = makePassthroughSpec("stream:capped", "lkros.video.capped");
  capped_spec.publish_options.video_encoding = livekit::VideoEncodingOptions{2'000'000U, 0.0};
  TrackPublisher capped_publisher(connection, std::move(capped_spec), read_feedback, test_clock.now());
  TrackPublisher uncapped_publisher(
    connection, makePassthroughSpec("stream:uncapped", "lkros.video.uncapped"), read_feedback, test_clock.now());

  for (TrackPublisher * publisher : {&capped_publisher, &uncapped_publisher}) {
    EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(true, 64, 48), request_key_frame));
    EXPECT_TRUE(publisher->captureEncoded(makeLargeDeltaFrame(kLargeFrameBytes), request_key_frame));
  }
  test_clock.advance(kBitrateWindow + kOneMillisecond);
  // This frame closes the window: about 5 Mbit/s against a 1 Mbit/s target.
  for (TrackPublisher * publisher : {&capped_publisher, &uncapped_publisher}) {
    EXPECT_TRUE(publisher->captureEncoded(makeEncodedFrame(false, 64, 48), request_key_frame));
  }

  const std::vector<std::string> reported_bitrates =
    logs.fieldValues({"video_stream_passthrough_over_budget", "stream_key=stream:capped"}, "bitrate_bps");
  ASSERT_EQ(reported_bitrates.size(), 1U);
  EXPECT_GT(std::stoull(reported_bitrates.front()), kTargetBitrateBps * 3U / 2U);
  EXPECT_EQ(
    logs.fieldValues({"video_stream_passthrough_over_budget", "stream_key=stream:capped"}, "target_bitrate_bps"),
    std::vector<std::string>{"1000000"});
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_over_budget", "stream_key=stream:uncapped"}), 0U);
}

TEST(PassthroughBitrateMonitorTest, ReportsEveryWindowThatAveragesWellAboveTarget)
{
  using std::chrono::milliseconds;
  PassthroughBitrateMonitor monitor;
  monitor.setTarget(1'000'000U);
  const auto start = std::chrono::steady_clock::time_point{};

  // 25 kB every 100 ms is 2 Mbit/s, twice the target.
  std::vector<int> report_frame_indexes;
  std::vector<std::uint64_t> reported_bitrates;
  for (int frame_index = 0; frame_index <= 60; ++frame_index) {
    const auto reported = monitor.record(25'000U, start + milliseconds(100 * frame_index));
    if (reported.has_value()) {
      report_frame_indexes.push_back(frame_index);
      reported_bitrates.push_back(*reported);
    }
  }

  // A 3 s window closes at frames 30 and 60; the closing frame's bytes seed the next window.
  EXPECT_EQ(report_frame_indexes, (std::vector<int>{30, 60}));
  EXPECT_EQ(reported_bitrates, (std::vector<std::uint64_t>{2'000'000U, 2'000'000U}));
}

TEST(PassthroughBitrateMonitorTest, StaysQuietWithoutATarget)
{
  using std::chrono::milliseconds;
  PassthroughBitrateMonitor monitor;
  const auto start = std::chrono::steady_clock::time_point{};

  for (int frame_index = 0; frame_index <= 100; ++frame_index) {
    EXPECT_FALSE(monitor.record(25'000U, start + milliseconds(100 * frame_index)).has_value());
  }
}

TEST(PassthroughBitrateMonitorTest, StaysQuietAtExactlyOnePointFiveTimesTheTarget)
{
  using std::chrono::milliseconds;
  PassthroughBitrateMonitor monitor;
  monitor.setTarget(1'000'000U);
  const auto start = std::chrono::steady_clock::time_point{};

  // 18.75 kB every 100 ms is 1.5 Mbit/s, exactly 1.5x the target, which is not over budget.
  for (int frame_index = 0; frame_index <= 100; ++frame_index) {
    EXPECT_FALSE(monitor.record(18'750U, start + milliseconds(100 * frame_index)).has_value());
  }
}

TEST(PassthroughBitrateMonitorTest, StaysQuietWhenTheOverrunIsBrief)
{
  using std::chrono::milliseconds;
  PassthroughBitrateMonitor monitor;
  monitor.setTarget(1'000'000U);
  const auto start = std::chrono::steady_clock::time_point{};

  // One second over budget, then two seconds under, repeated.
  for (int frame_index = 0; frame_index <= 100; ++frame_index) {
    const bool under_budget_second = (frame_index / 10) % 3 != 0;
    const auto reported =
      monitor.record(under_budget_second ? 5'000U : 25'000U, start + milliseconds(100 * frame_index));
    EXPECT_FALSE(reported.has_value());
  }
}

// The publisher's worker runs on a real thread here, so a test can hold an SDK call and look at what
// the pipeline's thread, the queue and close() do meanwhile. The callbacks the pipeline would call are
// driven directly, so these tests speak for the publisher; the stream wiring is tested with the streams.
class StuckSdkTrackPublisherTest : public test_support::ZombieSafeFixture
{
protected:
  // Real thread scheduling on a shared host; only a failing run pays all of it.
  static constexpr auto kPostTimeout = std::chrono::seconds(10);
  static constexpr auto kIdleTimeout = std::chrono::seconds(10);

  // What the seams saw, readable while the worker runs.
  class TimestampLog
  {
  public:
    void add(std::int64_t timestamp_us)
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      timestamps_.push_back(timestamp_us);
    }

    std::vector<std::int64_t> snapshot() const
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      return timestamps_;
    }

  private:
    mutable std::mutex mutex_;
    std::vector<std::int64_t> timestamps_;
  };

  // Holds the call numbered `stuck_call` (counting from 1) at `gate` and logs each frame that completes.
  static TrackPublisher::EncodedFrameSender makeEncodedSender(
    const test_support::Gate & gate, const std::shared_ptr<TimestampLog> & sent, int stuck_call)
  {
    const auto calls = std::make_shared<std::atomic<int>>(0);
    return [gate, sent, calls, stuck_call](
             const livekit::EncodedVideoSource &, const livekit::EncodedVideoSource::Frame & frame) {
      if (++*calls == stuck_call) {
        gate.pass();
      }
      sent->add(frame.timestamp_us);
      return true;
    };
  }

  static EncodedVideoFrame makeEncodedFrameAt(bool is_keyframe, std::int64_t timestamp_us)
  {
    EncodedVideoFrame encoded = makeEncodedFrame(is_keyframe, 64, 48);
    encoded.frame.timestamp_us = timestamp_us;
    return encoded;
  }

  void TearDown() override
  {
    ZombieSafeFixture::TearDown();
    borrowed_connection_.reset();
  }

  // Remembers the connection so a task that may be abandoned can own what its publisher borrows.
  std::shared_ptr<FakeRoomConnection> makeConnection(
    FakeSpawnMode mode = FakeSpawnMode::Thread,
    utils::BlockingCallRunner::Options options = {},
    utils::BlockingCallRunner::Now now = {})
  {
    borrowed_connection_ = ZombieSafeFixture::makeConnection(mode, std::move(options), std::move(now));
    return borrowed_connection_;
  }

  std::shared_ptr<TrackPublisher> makePublisher(
    const std::shared_ptr<FakeRoomConnection> & connection,
    StreamSpec spec,
    TrackPublisher::RawFrameSender send_raw_frame = nullptr,
    TrackPublisher::EncodedFrameSender send_encoded_frame = nullptr)
  {
    return std::make_shared<TrackPublisher>(
      *connection, std::move(spec), nullptr, nullptr, std::move(send_raw_frame), std::move(send_encoded_frame));
  }

  // Posts from a thread of its own, as a pipeline does, and fails if that thread is held up. The task
  // owns the connection the publisher borrows and captures non-const copies, which finishesWithin
  // can move, so none outlives the call.
  bool postsWithoutWaiting(
    const std::shared_ptr<TrackPublisher> & publisher, std::function<void(const PipelineCallbacks &)> post_frames)
  {
    const PipelineCallbacks callbacks = TrackPublisherTestAccess::rawCallbacks(*publisher);
    return test_support::finishesWithin(
      kPostTimeout,
      [connection = borrowed_connection_, publisher = publisher, callbacks = callbacks, post_frames = post_frames]() {
        post_frames(callbacks);
      });
  }

  bool postsEncodedWithoutWaiting(
    const std::shared_ptr<TrackPublisher> & publisher,
    const std::shared_ptr<std::atomic<int>> & key_frame_requests,
    std::function<void(const PipelineCallbacks &)> post_frames)
  {
    const PipelineCallbacks callbacks = TrackPublisherTestAccess::encodedCallbacks(
      *publisher, [key_frame_requests]() { key_frame_requests->fetch_add(1); });
    return test_support::finishesWithin(
      kPostTimeout,
      [connection = borrowed_connection_, publisher = publisher, callbacks = callbacks, post_frames = post_frames]() {
        post_frames(callbacks);
      });
  }

  bool awaitsKeyFrameWithoutWaiting(const std::shared_ptr<TrackPublisher> & publisher)
  {
    return test_support::finishesWithin(
      kPostTimeout, [connection = borrowed_connection_, publisher = publisher]() { publisher->awaitKeyFrame(); });
  }

private:
  std::shared_ptr<FakeRoomConnection> borrowed_connection_;
};

// A capture that is held in the SDK must never hold the pipeline's thread. Raw video keeps only the
// newest frame behind it.
TEST_F(StuckSdkTrackPublisherTest, RawFramesPostedBehindAStuckCaptureDoNotBlockAndOnlyTheNewestSurvives)
{
  const auto connection = makeConnection();
  const test_support::Gate capture_gate = makeGate();
  const auto captured = std::make_shared<TimestampLog>();
  const auto publisher = makePublisher(
    connection,
    makeSpec("stream:raw_latest", "lkros.video.raw_latest"),
    [capture_gate, captured](
      livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions & options) {
      if (captured->snapshot().empty()) {
        capture_gate.pass();
      }
      captured->add(options.timestamp_us);
    });

  ASSERT_TRUE(postsWithoutWaiting(
    publisher, [](const PipelineCallbacks & callbacks) { callbacks.on_frame(makeFrame(2, 2), 1); }));
  ASSERT_TRUE(capture_gate.waitEntered());
  ASSERT_TRUE(postsWithoutWaiting(publisher, [](const PipelineCallbacks & callbacks) {
    for (std::int64_t timestamp_us = 2; timestamp_us <= 6; ++timestamp_us) {
      callbacks.on_frame(makeFrame(2, 2), timestamp_us);
    }
  }));

  capture_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(captured->snapshot(), (std::vector<std::int64_t>{1, 6}));
}

// The worker has no way to hand an exception to the pipeline that posted the frame, so the next frame
// carries it: the pipeline fails, as it does when capturing inline, one frame later.
TEST_F(StuckSdkTrackPublisherTest, ACaptureFailureOnTheWorkerThrowsOnTheNextPostedFrameOnly)
{
  const auto connection = makeConnection();
  const auto captures = std::make_shared<std::atomic<int>>(0);
  const auto publisher = makePublisher(
    connection,
    makeSpec("stream:raw_failure", "lkros.video.raw_failure"),
    [captures](livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions &) {
      if (captures->fetch_add(1) == 0) {
        throw std::runtime_error("capture failed in the SDK");
      }
    });
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::rawCallbacks(*publisher);

  EXPECT_NO_THROW(callbacks.on_frame(makeFrame(2, 2), 1));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  try {
    callbacks.on_frame(makeFrame(2, 2), 2);
    ADD_FAILURE() << "The failure of the first capture was not thrown.";
  } catch (const std::runtime_error & error) {
    EXPECT_STREQ(error.what(), "capture failed in the SDK");
  }

  // Thrown once: the pipeline restarts, and its frames capture again.
  EXPECT_NO_THROW(callbacks.on_frame(makeFrame(2, 2), 3));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(captures->load(), 2);
}

// The encoded path carries a failure the same way: the next posted frame throws it, once.
TEST_F(StuckSdkTrackPublisherTest, AnEncodedSendFailureOnTheWorkerThrowsOnTheNextPostedFrameOnly)
{
  const auto connection = makeConnection();
  const auto sends = std::make_shared<std::atomic<int>>(0);
  const auto publisher = makePublisher(
    connection,
    makePassthroughSpec("stream:encoded_failure", "lkros.video.encoded_failure"),
    nullptr,
    [sends](const livekit::EncodedVideoSource &, const livekit::EncodedVideoSource::Frame &) {
      if (sends->fetch_add(1) == 0) {
        throw std::runtime_error("send failed in the SDK");
      }
      return true;
    });
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::encodedCallbacks(*publisher, []() {});

  EXPECT_NO_THROW(callbacks.on_encoded_frame(makeEncodedFrameAt(true, 1), false));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  try {
    callbacks.on_encoded_frame(makeEncodedFrameAt(true, 2), false);
    ADD_FAILURE() << "The failure of the first send was not thrown.";
  } catch (const std::runtime_error & error) {
    EXPECT_STREQ(error.what(), "send failed in the SDK");
  }

  // Thrown once, and the frame that carried it was not posted: the next frame is the second send.
  EXPECT_NO_THROW(callbacks.on_encoded_frame(makeEncodedFrameAt(true, 3), false));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(sends->load(), 2);
}

// Frames dropped from a full queue leave a hole in the stream; the worker must see it as a gap.
TEST_F(StuckSdkTrackPublisherTest, EncodedFramesDroppedFromAFullQueueBecomeAGapAndWaitForAKeyFrame)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection();
  const test_support::Gate send_gate = makeGate();
  const auto sent = std::make_shared<TimestampLog>();
  const auto key_frame_requests = std::make_shared<std::atomic<int>>(0);
  const auto publisher = makePublisher(
    connection,
    makePassthroughSpec("stream:overflow", "lkros.video.overflow"),
    nullptr,
    makeEncodedSender(send_gate, sent, 3));

  // Two frames go through, so the publish is past and a gap after it is worth a warning; the third is held.
  ASSERT_TRUE(postsEncodedWithoutWaiting(publisher, key_frame_requests, [](const PipelineCallbacks & callbacks) {
    callbacks.on_encoded_frame(makeEncodedFrameAt(true, 1), false);
    callbacks.on_encoded_frame(makeEncodedFrameAt(false, 2), false);
    callbacks.on_encoded_frame(makeEncodedFrameAt(false, 3), false);
  }));
  ASSERT_TRUE(send_gate.waitEntered());

  // Far more than the queue holds, so the oldest are dropped.
  ASSERT_TRUE(postsEncodedWithoutWaiting(publisher, key_frame_requests, [](const PipelineCallbacks & callbacks) {
    for (std::int64_t timestamp_us = 4; timestamp_us <= 63; ++timestamp_us) {
      callbacks.on_encoded_frame(makeEncodedFrameAt(false, timestamp_us), false);
    }
  }));
  send_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));

  // The frames after the hole can't be decoded, so none is sent and the source is asked for a keyframe.
  EXPECT_EQ(sent->snapshot(), (std::vector<std::int64_t>{1, 2, 3}));
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_discontinuity", "stream_key=stream:overflow"}), 1U);
  EXPECT_EQ(key_frame_requests->load(), 1);

  ASSERT_TRUE(postsEncodedWithoutWaiting(publisher, key_frame_requests, [](const PipelineCallbacks & callbacks) {
    callbacks.on_encoded_frame(makeEncodedFrameAt(true, 100), false);
  }));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(sent->snapshot(), (std::vector<std::int64_t>{1, 2, 3, 100}));
}

// A restart's awaitKeyFrame() must act after the frames the old pipeline had queued, or one of them
// could end the wait before the new pipeline's first frame.
TEST_F(StuckSdkTrackPublisherTest, AwaitKeyFrameActsAfterTheFramesQueuedBeforeIt)
{
  const auto connection = makeConnection();
  const test_support::Gate send_gate = makeGate();
  const auto sent = std::make_shared<TimestampLog>();
  const auto key_frame_requests = std::make_shared<std::atomic<int>>(0);
  const auto publisher = makePublisher(
    connection,
    makePassthroughSpec("stream:ordering", "lkros.video.ordering"),
    nullptr,
    makeEncodedSender(send_gate, sent, 2));

  ASSERT_TRUE(postsEncodedWithoutWaiting(publisher, key_frame_requests, [](const PipelineCallbacks & callbacks) {
    callbacks.on_encoded_frame(makeEncodedFrameAt(true, 1), false);
    callbacks.on_encoded_frame(makeEncodedFrameAt(false, 2), false);
  }));
  ASSERT_TRUE(send_gate.waitEntered());

  // Queued behind the held send: a keyframe of the old pipeline, the restart, a delta frame of the new one.
  ASSERT_TRUE(postsEncodedWithoutWaiting(publisher, key_frame_requests, [](const PipelineCallbacks & callbacks) {
    callbacks.on_encoded_frame(makeEncodedFrameAt(true, 3), false);
  }));
  ASSERT_TRUE(awaitsKeyFrameWithoutWaiting(publisher));
  ASSERT_TRUE(postsEncodedWithoutWaiting(publisher, key_frame_requests, [](const PipelineCallbacks & callbacks) {
    callbacks.on_encoded_frame(makeEncodedFrameAt(false, 4), false);
  }));
  send_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));

  // Frame 4 waited for a keyframe because the restart came before it.
  EXPECT_EQ(sent->snapshot(), (std::vector<std::int64_t>{1, 2, 3}));
  EXPECT_EQ(key_frame_requests->load(), 1);
}

// The old track goes before the new one, even though both calls now run on the worker.
TEST_F(StuckSdkTrackPublisherTest, ARepublishUnpublishesTheOldTrackBeforePublishingTheNewOne)
{
  const auto connection = makeConnection();
  const test_support::Gate unpublish_gate = makeGate();
  connection->state->unpublish_video_track_hook = [unpublish_gate](const std::string &) { unpublish_gate.pass(); };
  const auto publisher = makePublisher(connection, makeSpec("stream:order", "lkros.video.order"));

  ASSERT_TRUE(postsWithoutWaiting(
    publisher, [](const PipelineCallbacks & callbacks) { callbacks.on_frame(makeFrame(2, 2), 1); }));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  ASSERT_TRUE(postsWithoutWaiting(
    publisher, [](const PipelineCallbacks & callbacks) { callbacks.on_frame(makeFrame(4, 4), 2); }));
  ASSERT_TRUE(unpublish_gate.waitEntered());
  EXPECT_EQ(connection->state->publishedVideoTrackCount(), 1U);

  unpublish_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(
    connection->state->event_log,
    (std::vector<std::string>{
      "publish_video_track:lkros.video.order",
      "unpublish_video_track:lkros.video.order",
      "publish_video_track:lkros.video.order",
    }));
}

// Destroying the publisher does not wait for the held unpublish, and the worker, back from it, must
// notice and not publish a track nobody owns. The old track is unpublished once, by the worker.
TEST_F(StuckSdkTrackPublisherTest, DestroyingThePublisherDuringARepublishUnpublishPublishesNoNewTrack)
{
  const auto connection = makeConnection();
  const test_support::Gate unpublish_gate = makeGate();
  connection->state->unpublish_video_track_hook = [unpublish_gate](const std::string &) { unpublish_gate.pass(); };
  auto publisher = makePublisher(connection, makeSpec("stream:close_republish", "lkros.video.close_republish"));
  ASSERT_TRUE(postsWithoutWaiting(
    publisher, [](const PipelineCallbacks & callbacks) { callbacks.on_frame(makeFrame(2, 2), 1); }));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  ASSERT_TRUE(postsWithoutWaiting(
    publisher, [](const PipelineCallbacks & callbacks) { callbacks.on_frame(makeFrame(4, 4), 2); }));
  ASSERT_TRUE(unpublish_gate.waitEntered());

  // The abandoned task owns the connection the publisher borrows, and frees the publisher first.
  EXPECT_TRUE(test_support::finishesWithin(
    kPostTimeout, [connection = connection, publisher = std::move(publisher)]() mutable { publisher.reset(); }));
  unpublish_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));

  EXPECT_EQ(connection->state->publishedVideoTrackCount(), 1U);
  EXPECT_EQ(
    connection->state->unpublished_video_track_names, (std::vector<std::string>{"lkros.video.close_republish"}));
}

// A restart ends the pipeline whose frame failed, so the failure it left behind must not be thrown
// into the pipeline that replaces it.
TEST_F(StuckSdkTrackPublisherTest, AFailureStoredBeforeARestartIsNotThrownIntoTheNewPipeline)
{
  const auto connection = makeConnection();
  const auto captures = std::make_shared<std::atomic<int>>(0);
  const auto publisher = makePublisher(
    connection,
    makeSpec("stream:stale_failure", "lkros.video.stale_failure"),
    [captures](livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions &) {
      if (captures->fetch_add(1) == 0) {
        throw std::runtime_error("capture failed in the SDK");
      }
    });
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::rawCallbacks(*publisher);

  EXPECT_NO_THROW(callbacks.on_frame(makeFrame(2, 2), 1));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  callbacks.on_failed("the pipeline failed");

  EXPECT_NO_THROW(callbacks.on_frame(makeFrame(2, 2), 2));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(captures->load(), 2);
}

TEST_F(StuckSdkTrackPublisherTest, AFailureStoredBeforeARestartThatFailedToStartIsNotThrownEither)
{
  const auto connection = makeConnection();
  const auto captures = std::make_shared<std::atomic<int>>(0);
  const auto publisher = makePublisher(
    connection,
    makeSpec("stream:stale_restart_failure", "lkros.video.stale_restart_failure"),
    [captures](livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions &) {
      if (captures->fetch_add(1) == 0) {
        throw std::runtime_error("capture failed in the SDK");
      }
    });
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::rawCallbacks(*publisher);

  EXPECT_NO_THROW(callbacks.on_frame(makeFrame(2, 2), 1));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  TrackPublisherTestAccess::restartFailed(*publisher, "the source is gone");

  EXPECT_NO_THROW(callbacks.on_frame(makeFrame(2, 2), 2));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(captures->load(), 2);
}

// The worker can still be inside the old pipeline's capture when the restart happens, and that capture
// fails afterwards. Its failure belongs to the old pipeline too.
TEST_F(StuckSdkTrackPublisherTest, AFailureThatArrivesAfterARestartIsDiscarded)
{
  const auto connection = makeConnection();
  const test_support::Gate capture_gate = makeGate();
  const auto captures = std::make_shared<std::atomic<int>>(0);
  const auto publisher = makePublisher(
    connection,
    makeSpec("stream:late_failure", "lkros.video.late_failure"),
    [capture_gate, captures](
      livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions &) {
      if (captures->fetch_add(1) != 0) {
        return;
      }
      capture_gate.pass();
      throw std::runtime_error("capture failed in the SDK");
    });
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::rawCallbacks(*publisher);

  ASSERT_TRUE(postsWithoutWaiting(
    publisher, [](const PipelineCallbacks & posted_callbacks) { posted_callbacks.on_frame(makeFrame(2, 2), 1); }));
  ASSERT_TRUE(capture_gate.waitEntered());
  ASSERT_TRUE(postsWithoutWaiting(publisher, [](const PipelineCallbacks & failing_callbacks) {
    failing_callbacks.on_failed("the pipeline failed");
  }));
  capture_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));

  EXPECT_NO_THROW(callbacks.on_frame(makeFrame(2, 2), 2));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(captures->load(), 2);
}

// A passthrough restart calls awaitKeyFrame() before the new pipeline starts, so that is the signal.
TEST_F(StuckSdkTrackPublisherTest, AwaitKeyFrameDiscardsAFailureThatTheOldPipelineLeftBehind)
{
  const auto connection = makeConnection();
  const test_support::Gate send_gate = makeGate();
  const auto key_frame_requests = std::make_shared<std::atomic<int>>(0);
  const auto sends = std::make_shared<std::atomic<int>>(0);
  const auto publisher = makePublisher(
    connection,
    makePassthroughSpec("stream:stale_encoded", "lkros.video.stale_encoded"),
    nullptr,
    [send_gate, sends](const livekit::EncodedVideoSource &, const livekit::EncodedVideoSource::Frame &) {
      if (sends->fetch_add(1) != 0) {
        return true;
      }
      send_gate.pass();
      throw std::runtime_error("send failed in the SDK");
    });

  ASSERT_TRUE(postsEncodedWithoutWaiting(publisher, key_frame_requests, [](const PipelineCallbacks & callbacks) {
    callbacks.on_encoded_frame(makeEncodedFrameAt(true, 1), false);
  }));
  ASSERT_TRUE(send_gate.waitEntered());
  ASSERT_TRUE(awaitsKeyFrameWithoutWaiting(publisher));
  send_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));

  EXPECT_TRUE(postsEncodedWithoutWaiting(publisher, key_frame_requests, [](const PipelineCallbacks & callbacks) {
    callbacks.on_encoded_frame(makeEncodedFrameAt(true, 2), false);
  }));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kIdleTimeout));
  EXPECT_EQ(sends->load(), 2);
}

// The runner refuses at its cap. The publishers have no stream attached here, so these say what the
// publisher does when a call is refused, not how a stream wires it.
class RefusedSdkCallTrackPublisherTest : public StuckSdkTrackPublisherTest
{
protected:
  static utils::BlockingCallRunner::Options onlyOneSlot(std::size_t required_headroom = 0U)
  {
    utils::BlockingCallRunner::Options options;
    options.max_alive = 1U;
    options.required_headroom = required_headroom;
    return options;
  }

  // A queued job in the fake's manual spawn: it holds the only slot until the test runs it.
  static void takeTheOnlySlot(const std::shared_ptr<FakeRoomConnection> & connection)
  {
    ASSERT_TRUE(connection->blockingCalls()->run("holder", [](utils::BlockingCallRunner::Lease &) {}));
  }
};

TEST_F(RefusedSdkCallTrackPublisherTest, ARefusedDrainDropsTheFrameLogsItAndTheNextFrameIsCaptured)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Manual, onlyOneSlot());
  const auto captured = std::make_shared<std::atomic<int>>(0);
  TrackPublisher publisher(
    *connection,
    makeSpec("stream:refused_drain", "lkros.video.refused_drain"),
    nullptr,
    nullptr,
    [captured](livekit::VideoSource &, const livekit::VideoFrame &, const livekit::VideoCaptureOptions &) {
      captured->fetch_add(1);
    });
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::rawCallbacks(publisher);
  takeTheOnlySlot(connection);

  EXPECT_NO_THROW(callbacks.on_frame(makeFrame(2, 2), 1));
  EXPECT_EQ(connection->runAll(), 1U);

  EXPECT_EQ(captured->load(), 0);
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=video_capture:stream:refused_drain"}), 1U);

  callbacks.on_frame(makeFrame(2, 2), 2);
  connection->runAll();
  EXPECT_EQ(captured->load(), 1);
}

// The refused control task cannot reorder anything, but the restart it stands for must still happen:
// the next frame waits for a keyframe as after a restart, not as after a gap, so it logs no warning.
TEST_F(RefusedSdkCallTrackPublisherTest, ARefusedAwaitKeyFrameStillMakesTheNextFrameWaitForAKeyFrame)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Manual, onlyOneSlot());
  const auto sent = std::make_shared<TimestampLog>();
  const auto key_frame_requests = std::make_shared<std::atomic<int>>(0);
  TrackPublisher publisher(
    *connection,
    makePassthroughSpec("stream:refused_await", "lkros.video.refused_await"),
    nullptr,
    nullptr,
    nullptr,
    [sent](const livekit::EncodedVideoSource &, const livekit::EncodedVideoSource::Frame & frame) {
      sent->add(frame.timestamp_us);
      return true;
    });
  const PipelineCallbacks callbacks =
    TrackPublisherTestAccess::encodedCallbacks(publisher, [key_frame_requests]() { key_frame_requests->fetch_add(1); });
  // The delta frame uses up the exemption a frame right after the publish has from gap warnings.
  callbacks.on_encoded_frame(makeEncodedFrameAt(true, 1), false);
  callbacks.on_encoded_frame(makeEncodedFrameAt(false, 2), false);
  connection->runAll();
  ASSERT_EQ(sent->snapshot(), (std::vector<std::int64_t>{1, 2}));

  takeTheOnlySlot(connection);
  publisher.awaitKeyFrame();
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=video_capture:stream:refused_await"}), 1U);
  connection->runAll();

  callbacks.on_encoded_frame(makeEncodedFrameAt(false, 3), false);
  connection->runAll();
  EXPECT_EQ(sent->snapshot(), (std::vector<std::int64_t>{1, 2}));
  EXPECT_EQ(key_frame_requests->load(), 1);
  EXPECT_EQ(logs.countLines({"video_stream_passthrough_discontinuity", "stream_key=stream:refused_await"}), 0U);

  callbacks.on_encoded_frame(makeEncodedFrameAt(true, 4), false);
  connection->runAll();
  EXPECT_EQ(sent->snapshot(), (std::vector<std::int64_t>{1, 2, 4}));
}

TEST_F(RefusedSdkCallTrackPublisherTest, ARefusedUnpublishLeavesTheTrackPublishedAndLogsIt)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Manual, onlyOneSlot());
  auto publisher = std::make_unique<TrackPublisher>(
    *connection, makeSpec("stream:refused_unpublish", "lkros.video.refused_unpublish"));
  publisher->capture(makeFrame(2, 2), 1);
  ASSERT_EQ(connection->state->publishedVideoTrackCount(), 1U);
  takeTheOnlySlot(connection);

  publisher.reset();
  connection->runAll();

  EXPECT_TRUE(connection->state->unpublished_video_track_names.empty());
  EXPECT_EQ(
    logs.countLines({"event=blocking_call_dropped", "label=video_unpublish:lkros.video.refused_unpublish"}), 1U);
}

// The unpublish at close is Required, so a holder on the only Droppable slot cannot refuse it.
TEST_F(RefusedSdkCallTrackPublisherTest, ARequiredUnpublishRunsInTheHeadroomWhileTheDroppableSlotIsTaken)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Manual, onlyOneSlot(1U));
  auto publisher = std::make_unique<TrackPublisher>(
    *connection, makeSpec("stream:headroom_unpublish", "lkros.video.headroom_unpublish"));
  publisher->capture(makeFrame(2, 2), 1);
  ASSERT_EQ(connection->state->publishedVideoTrackCount(), 1U);
  takeTheOnlySlot(connection);

  publisher.reset();
  connection->runAll();

  EXPECT_EQ(
    connection->state->unpublished_video_track_names, (std::vector<std::string>{"lkros.video.headroom_unpublish"}));
  EXPECT_EQ(
    logs.countLines({"event=blocking_call_dropped", "label=video_unpublish:lkros.video.headroom_unpublish"}), 0U);
}

}  // namespace
}  // namespace livekit_ros2_bridge::video
