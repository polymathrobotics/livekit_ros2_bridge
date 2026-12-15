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

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "audio/track_publisher.hpp"
#include "gtest/gtest.h"
#include "livekit/audio_frame.h"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/zombie_test_support.hpp"

namespace livekit_ros2_bridge::audio
{
namespace
{

// LiveKit 1.6.0+ requires livekit::initialize() before constructing livekit::AudioSource; see ScopedLiveKitInit.
const test_support::ScopedLiveKitInit kLiveKitInit;

StreamSpec makeSpec(const std::string & stream_key, const std::string & track_name)
{
  StreamSpec spec;
  spec.stream_key = stream_key;
  spec.track_name = track_name;
  return spec;
}

livekit::AudioFrame makeFrame(int sample_rate = 48000, int channels = 1, int samples_per_channel = 480)
{
  return livekit::AudioFrame::create(sample_rate, channels, samples_per_channel);
}

TEST(AudioTrackPublisherTest, FirstFramePublishesAndDestructionUnpublishes)
{
  FakeRoomConnection connection;
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makeSpec("other_audio:lifecycle", "lkros.audio.other.lifecycle"));

  publisher->capture(makeFrame());
  publisher->capture(makeFrame());
  publisher.reset();

  EXPECT_EQ(
    connection.state->event_log,
    (std::vector<std::string>{
      "publish_audio_track:lkros.audio.other.lifecycle",
      "unpublish_audio_track:lkros.audio.other.lifecycle",
    }));
}

TEST(AudioTrackPublisherTest, PublishOptionsFlowThroughToRoomConnection)
{
  FakeRoomConnection connection;
  StreamSpec spec = makeSpec("other_audio:options", "lkros.audio.other.options");
  livekit::TrackPublishOptions options;
  options.dtx = true;
  options.red = true;
  livekit::AudioEncodingOptions encoding;
  encoding.max_bitrate = 96000U;
  options.audio_encoding = encoding;
  spec.publish_options = options;

  auto publisher = std::make_unique<TrackPublisher>(connection, std::move(spec));

  publisher->capture(makeFrame());

  ASSERT_EQ(connection.state->published_audio_options.size(), 1U);
  const auto & published = connection.state->published_audio_options.front();
  EXPECT_EQ(published.dtx, true);
  EXPECT_EQ(published.red, true);
  ASSERT_TRUE(published.audio_encoding.has_value());
  EXPECT_EQ(published.audio_encoding->max_bitrate, 96000U);
}

TEST(AudioTrackPublisherTest, DestructionUsesBestEffortPublishedTrackCleanup)
{
  FakeRoomConnection connection;
  connection.state->throw_on_unpublish_audio = true;
  auto publisher = std::make_unique<TrackPublisher>(
    connection, makeSpec("other_audio:unpublish_failure", "lkros.audio.other.unpublish_failure"));

  publisher->capture(makeFrame());
  EXPECT_NO_THROW(publisher.reset());

  EXPECT_EQ(
    connection.state->published_audio_track_names, (std::vector<std::string>{"lkros.audio.other.unpublish_failure"}));
  EXPECT_EQ(
    connection.state->unpublished_audio_track_names, (std::vector<std::string>{"lkros.audio.other.unpublish_failure"}));
}

TEST(AudioTrackPublisherTest, TeardownSurvivesForeignAndFailingTrackUnpublish)
{
  FakeRoomConnection connection;

  // A foreign/untracked LocalAudioTrack handle (e.g. a stale SID after a
  // reconnect swapped publications) is treated as unknown and must not throw.
  auto foreign_track = connection.makeSyntheticAudioTrack();
  EXPECT_NO_THROW(connection.unpublishAudioTrack(foreign_track));
  EXPECT_EQ(connection.state->unpublished_audio_track_names, (std::vector<std::string>{kUnknownDataTrackName}));

  // The best-effort teardown path also swallows a throwing unpublish rather
  // than letting a stale-SID failure escape destruction.
  connection.state->throw_on_unpublish_audio = true;
  auto publisher =
    std::make_unique<TrackPublisher>(connection, makeSpec("other_audio:stale_sid", "lkros.audio.other.stale_sid"));

  publisher->capture(makeFrame());
  EXPECT_NO_THROW(publisher.reset());
}

TEST(AudioTrackPublisherTest, PublishFailureIsNonFatalAndRetriesAfterBackoff)
{
  FakeRoomConnection connection;
  int publish_attempts = 0;
  connection.state->publish_audio_track_hook = [&](const std::string &) {
    ++publish_attempts;
    if (publish_attempts == 1) {
      throw std::runtime_error("simulated audio publish failure");
    }
  };
  // The publish-retry interval is injected at 50 ms so the retry can be
  // observed deterministically: a 60 ms sleep (adding ~60 ms to the suite,
  // well under the old 350 ms default wait) is always past the backoff, and
  // the former in-backoff negative assertion is omitted because with a tiny
  // interval an "immediate" second capture could already land outside it.
  auto publisher = std::make_unique<TrackPublisher>(
    connection,
    makeSpec("other_audio:publish_retry", "lkros.audio.other.publish_retry"),
    std::chrono::milliseconds(50));

  // First frame: the LiveKit publish fails. This must NOT throw or tear the
  // pipeline down; the frame is dropped and a retry is scheduled.
  EXPECT_NO_THROW(publisher->capture(makeFrame()));
  EXPECT_EQ(publish_attempts, 1);

  // After the backoff elapses, the next frame retries the publish and succeeds.
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  publisher->capture(makeFrame());
  EXPECT_EQ(publish_attempts, 2);

  publisher.reset();

  // The fake records both publish calls (the failed first one and the retry);
  // only the successful track is unpublished on destruction.
  EXPECT_EQ(
    connection.state->published_audio_track_names,
    (std::vector<std::string>{
      "lkros.audio.other.publish_retry",
      "lkros.audio.other.publish_retry",
    }));
  EXPECT_EQ(
    connection.state->unpublished_audio_track_names, (std::vector<std::string>{"lkros.audio.other.publish_retry"}));
}

TEST(AudioTrackPublisherTest, PublishRetryBackoffFollowsTheInjectedClock)
{
  FakeRoomConnection connection;
  int publish_attempts = 0;
  connection.state->publish_audio_track_hook = [&](const std::string &) {
    ++publish_attempts;
    if (publish_attempts == 1) {
      throw std::runtime_error("simulated audio publish failure");
    }
  };
  const test_support::TestClock clock;
  TrackPublisher::Seams seams;
  seams.now = clock.now();
  TrackPublisher publisher(
    connection,
    makeSpec("other_audio:backoff", "lkros.audio.other.backoff"),
    std::chrono::milliseconds(50),
    std::move(seams));

  EXPECT_NO_THROW(publisher.capture(makeFrame()));
  EXPECT_EQ(publish_attempts, 1);

  // Inside the backoff nothing is attempted, however many frames arrive.
  publisher.capture(makeFrame());
  clock.advance(std::chrono::milliseconds(49));
  publisher.capture(makeFrame());
  EXPECT_EQ(publish_attempts, 1);

  clock.advance(std::chrono::milliseconds(1));
  publisher.capture(makeFrame());
  EXPECT_EQ(publish_attempts, 2);
}

// The publishers below have no stream attached, so they say nothing about how close() and the pipeline
// stop behave in production; the stream tests cover that. They only exercise the frame queue.
class AudioTrackPublisherQueueTest : public test_support::ZombieSafeFixture
{
protected:
  struct CapturedFrames
  {
    std::mutex mutex;
    std::vector<int> markers;
  };

  static livekit::AudioFrame makeMarkedFrame(int marker)
  {
    auto frame = makeFrame();
    frame.data().front() = static_cast<std::int16_t>(marker);
    return frame;
  }

  // Owned by the seam, so a task that outlives the test still has somewhere to write.
  const std::shared_ptr<CapturedFrames> captured_ = std::make_shared<CapturedFrames>();
};

TEST_F(AudioTrackPublisherQueueTest, FullQueueDropsTheOldestFramesAndCountsThem)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread);
  const test_support::Gate first_capture_gate = makeGate();
  TrackPublisher::Seams seams;
  seams.capture_frame = [captured = captured_, first_capture_gate](
                          livekit::AudioSource &, const livekit::AudioFrame & frame) {
    const int marker = frame.data().front();
    if (marker == 1) {
      first_capture_gate.pass();
    }
    const std::lock_guard<std::mutex> lock(captured->mutex);
    captured->markers.push_back(marker);
  };
  TrackPublisher publisher(
    *connection,
    makeSpec("other_audio:overflow", "lkros.audio.other.overflow"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));

  publisher.submitFrame(makeMarkedFrame(1));
  ASSERT_TRUE(first_capture_gate.waitEntered()) << "the first capture never started";
  // The queue holds ten frames behind the running one, so frames 2 to 5 are pushed out.
  for (int marker = 2; marker <= 15; ++marker) {
    publisher.submitFrame(makeMarkedFrame(marker));
  }
  EXPECT_EQ(publisher.droppedFrameCount(), 4U);

  first_capture_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(std::chrono::seconds(5)));
  const std::lock_guard<std::mutex> lock(captured_->mutex);
  EXPECT_EQ(captured_->markers, (std::vector<int>{1, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}));
}

TEST_F(AudioTrackPublisherQueueTest, CaptureFailureThrowsOnTheNextSubmittedFrameOnly)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread);
  TrackPublisher::Seams seams;
  // Not a std::exception, so capture() lets it through instead of dropping the frame.
  seams.capture_frame = [captured = captured_](livekit::AudioSource &, const livekit::AudioFrame & frame) {
    const std::lock_guard<std::mutex> lock(captured->mutex);
    captured->markers.push_back(frame.data().front());
    throw 42;
  };
  TrackPublisher publisher(
    *connection,
    makeSpec("other_audio:failure", "lkros.audio.other.failure"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));

  EXPECT_NO_THROW(publisher.submitFrame(makeMarkedFrame(1)));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(std::chrono::seconds(5)));

  EXPECT_THROW(publisher.submitFrame(makeMarkedFrame(2)), int);
  // The failure is reported once, and the frame that carried it is not captured.
  EXPECT_NO_THROW(publisher.submitFrame(makeMarkedFrame(3)));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(std::chrono::seconds(5)));
  const std::lock_guard<std::mutex> lock(captured_->mutex);
  EXPECT_EQ(captured_->markers, (std::vector<int>{1, 3}));
}

}  // namespace
}  // namespace livekit_ros2_bridge::audio
