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
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "audio/gstreamer_pipeline.hpp"
#include "audio/track_publisher.hpp"
#include "gtest/gtest.h"
#include "livekit/audio_frame.h"
#include "rcutils/logging.h"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/zombie_test_support.hpp"
#include "utils/blocking_call_runner.hpp"

namespace livekit_ros2_bridge::audio
{

// Hands tests the callbacks a pipeline calls, so they can play the pipeline's thread.
struct TrackPublisherTestAccess
{
  static PipelineCallbacks callbacks(TrackPublisher & publisher)
  {
    return publisher.makePipelineCallbacks([]() { return false; }, [](const std::string &) {});
  }

  static void restartFailed(TrackPublisher & publisher, const std::string & error)
  {
    publisher.onRestartFailed(error);
  }
};

namespace
{

// Records each log line with its severity, which ScopedLogCapture does not keep.
class SeverityLogCapture final
{
public:
  SeverityLogCapture()
  {
    const std::lock_guard<std::mutex> lock(mutex());
    records().clear();
    previousHandler() = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(&SeverityLogCapture::handle);
  }

  ~SeverityLogCapture()
  {
    const std::lock_guard<std::mutex> lock(mutex());
    rcutils_logging_set_output_handler(previousHandler());
  }

  SeverityLogCapture(const SeverityLogCapture &) = delete;
  SeverityLogCapture & operator=(const SeverityLogCapture &) = delete;
  SeverityLogCapture(SeverityLogCapture &&) = delete;
  SeverityLogCapture & operator=(SeverityLogCapture &&) = delete;

  std::size_t countLines(int severity, std::initializer_list<const char *> fragments) const
  {
    const std::lock_guard<std::mutex> lock(mutex());
    std::size_t count = 0U;
    for (const auto & record : records()) {
      if (record.severity != severity) {
        continue;
      }
      bool matches = true;
      for (const char * fragment : fragments) {
        matches = matches && record.line.find(fragment) != std::string::npos;
      }
      if (matches) {
        ++count;
      }
    }
    return count;
  }

private:
  struct Record
  {
    int severity;
    std::string line;
  };

  static void handle(
    const rcutils_log_location_t * location,
    int severity,
    const char * name,
    rcutils_time_point_value_t timestamp,
    const char * format,
    va_list * args)
  {
    va_list arguments;
    va_copy(arguments, *args);
    char buffer[4096];
    std::vsnprintf(buffer, sizeof(buffer), format, arguments);
    va_end(arguments);

    rcutils_logging_output_handler_t previous_handler = nullptr;
    {
      const std::lock_guard<std::mutex> lock(mutex());
      records().push_back(Record{severity, buffer});
      previous_handler = previousHandler();
    }
    if (previous_handler != nullptr) {
      previous_handler(location, severity, name, timestamp, format, args);
    }
  }

  static std::mutex & mutex()
  {
    static std::mutex instance;
    return instance;
  }

  static std::vector<Record> & records()
  {
    static std::vector<Record> instance;
    return instance;
  }

  static rcutils_logging_output_handler_t & previousHandler()
  {
    static rcutils_logging_output_handler_t instance = nullptr;
    return instance;
  }
};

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

  static livekit::AudioFrame makeTwentyMillisecondMarkedFrame(int marker)
  {
    auto frame = makeFrame(48000, 1, 960);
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

// The queue is capped by the audio it holds, not by a frame count, so the delay it adds stays the
// same whatever size of buffers the source delivers.
TEST_F(AudioTrackPublisherQueueTest, QueueIsBoundedByTheDurationOfTheAudioItHolds)
{
  constexpr int kFrameMilliseconds = 20;
  constexpr int kQueuedFrames = static_cast<int>(TrackPublisher::kMaxQueuedAudioDuration.count()) / kFrameMilliseconds;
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
    makeSpec("other_audio:duration", "lkros.audio.other.duration"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));

  publisher.submitFrame(makeTwentyMillisecondMarkedFrame(1));
  ASSERT_TRUE(first_capture_gate.waitEntered()) << "the first capture never started";
  constexpr int kLastMarker = 15;
  for (int marker = 2; marker <= kLastMarker; ++marker) {
    publisher.submitFrame(makeTwentyMillisecondMarkedFrame(marker));
  }
  EXPECT_EQ(publisher.droppedFrameCount(), static_cast<std::size_t>(kLastMarker - 1 - kQueuedFrames));

  first_capture_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(std::chrono::seconds(5)));
  std::vector<int> expected{1};
  for (int marker = kLastMarker - kQueuedFrames + 1; marker <= kLastMarker; ++marker) {
    expected.push_back(marker);
  }
  const std::lock_guard<std::mutex> lock(captured_->mutex);
  EXPECT_EQ(captured_->markers, expected);
}

// The first publish stalls the worker for as long as the SDK takes, so frames pile up and drop. That is
// expected, and no warning until the track is published; after that a drop is a real problem.
TEST_F(AudioTrackPublisherQueueTest, DropsDuringTheFirstPublishAreNotWarnedAboutAndLaterOnesAre)
{
  const SeverityLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Thread);
  const test_support::Gate publish_gate = makeGate();
  const test_support::Gate capture_gate = makeGate();
  connection->state->publish_audio_track_hook = [publish_gate](const std::string &) { publish_gate.pass(); };
  TrackPublisher::Seams seams;
  seams.capture_frame = [capture_gate](livekit::AudioSource &, const livekit::AudioFrame & frame) {
    if (frame.data().front() == 100) {
      capture_gate.pass();
    }
  };
  TrackPublisher publisher(
    *connection,
    makeSpec("other_audio:startup_drops", "lkros.audio.other.startup_drops"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));
  constexpr int kBurstFrames = 15;

  publisher.submitFrame(makeTwentyMillisecondMarkedFrame(1));
  ASSERT_TRUE(publish_gate.waitEntered()) << "the first publish never started";
  for (int marker = 2; marker <= kBurstFrames; ++marker) {
    publisher.submitFrame(makeTwentyMillisecondMarkedFrame(marker));
  }
  ASSERT_GT(publisher.droppedFrameCount(), 0U);
  EXPECT_EQ(logs.countLines(RCUTILS_LOG_SEVERITY_WARN, {"event=audio_stream_frames_dropped"}), 0U);
  EXPECT_EQ(logs.countLines(RCUTILS_LOG_SEVERITY_INFO, {"event=audio_stream_frames_dropped"}), 1U);

  publish_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(std::chrono::seconds(5)));
  publisher.submitFrame(makeTwentyMillisecondMarkedFrame(100));
  ASSERT_TRUE(capture_gate.waitEntered()) << "the capture after the publish never started";
  for (int marker = 2; marker <= kBurstFrames; ++marker) {
    publisher.submitFrame(makeTwentyMillisecondMarkedFrame(marker));
  }

  EXPECT_EQ(logs.countLines(RCUTILS_LOG_SEVERITY_WARN, {"event=audio_stream_frames_dropped"}), 1U);
}

// A restart ends the pipeline whose frame failed, so the failure it left behind must not be thrown
// into the pipeline that replaces it.
TEST_F(AudioTrackPublisherQueueTest, AFailureStoredBeforeARestartIsNotThrownIntoTheNewPipeline)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread);
  TrackPublisher::Seams seams;
  seams.capture_frame = [captured = captured_](livekit::AudioSource &, const livekit::AudioFrame & frame) {
    const std::lock_guard<std::mutex> lock(captured->mutex);
    captured->markers.push_back(frame.data().front());
    if (frame.data().front() == 1) {
      throw 42;
    }
  };
  TrackPublisher publisher(
    *connection,
    makeSpec("other_audio:stale_failure", "lkros.audio.other.stale_failure"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::callbacks(publisher);

  callbacks.on_frame(makeMarkedFrame(1));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(std::chrono::seconds(5)));
  callbacks.on_failed("the pipeline failed");

  EXPECT_NO_THROW(callbacks.on_frame(makeMarkedFrame(2)));
}

TEST_F(AudioTrackPublisherQueueTest, AFailureStoredBeforeARestartThatFailedToStartIsNotThrownEither)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread);
  TrackPublisher::Seams seams;
  seams.capture_frame = [](livekit::AudioSource &, const livekit::AudioFrame & frame) {
    if (frame.data().front() == 1) {
      throw 42;
    }
  };
  TrackPublisher publisher(
    *connection,
    makeSpec("other_audio:stale_restart", "lkros.audio.other.stale_restart"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));

  publisher.submitFrame(makeMarkedFrame(1));
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(std::chrono::seconds(5)));
  TrackPublisherTestAccess::restartFailed(publisher, "the source is gone");

  EXPECT_NO_THROW(publisher.submitFrame(makeMarkedFrame(2)));
}

// The worker can still be inside the old pipeline's capture when the restart happens, and that capture
// fails afterwards. Its failure belongs to the old pipeline too.
TEST_F(AudioTrackPublisherQueueTest, AFailureThatArrivesAfterARestartIsDiscarded)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread);
  const test_support::Gate capture_gate = makeGate();
  TrackPublisher::Seams seams;
  seams.capture_frame = [capture_gate](livekit::AudioSource &, const livekit::AudioFrame & frame) {
    if (frame.data().front() != 1) {
      return;
    }
    capture_gate.pass();
    throw 42;
  };
  TrackPublisher publisher(
    *connection,
    makeSpec("other_audio:late_failure", "lkros.audio.other.late_failure"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));
  const PipelineCallbacks callbacks = TrackPublisherTestAccess::callbacks(publisher);

  callbacks.on_frame(makeMarkedFrame(1));
  ASSERT_TRUE(capture_gate.waitEntered());
  callbacks.on_failed("the pipeline failed");
  capture_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(std::chrono::seconds(5)));

  EXPECT_NO_THROW(callbacks.on_frame(makeMarkedFrame(2)));
}

// The runner refuses at its cap. These publishers have no stream attached, so they say what the
// publisher does when a call is refused, not how a stream wires it.
class RefusedSdkCallAudioTrackPublisherTest : public AudioTrackPublisherQueueTest
{
protected:
  static utils::BlockingCallRunner::Options onlyOneSlot()
  {
    utils::BlockingCallRunner::Options options;
    options.max_alive = 1U;
    options.required_headroom = 0U;
    return options;
  }

  // A queued job in the fake's manual spawn: it holds the only slot until the test runs it.
  static void takeTheOnlySlot(const std::shared_ptr<FakeRoomConnection> & connection)
  {
    ASSERT_TRUE(connection->blockingCalls()->run("holder", [](utils::BlockingCallRunner::Lease &) {}));
  }
};

TEST_F(RefusedSdkCallAudioTrackPublisherTest, ARefusedDrainDropsTheFrameLogsItAndTheNextFrameIsCaptured)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Manual, onlyOneSlot());
  TrackPublisher::Seams seams;
  seams.capture_frame = [captured = captured_](livekit::AudioSource &, const livekit::AudioFrame & frame) {
    const std::lock_guard<std::mutex> lock(captured->mutex);
    captured->markers.push_back(frame.data().front());
  };
  TrackPublisher publisher(
    *connection,
    makeSpec("other_audio:refused_drain", "lkros.audio.other.refused_drain"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));
  takeTheOnlySlot(connection);

  EXPECT_NO_THROW(publisher.submitFrame(makeMarkedFrame(1)));
  EXPECT_EQ(connection->runAll(), 1U);

  EXPECT_EQ(publisher.droppedFrameCount(), 1U);
  EXPECT_EQ(logs.countLines({"event=blocking_call_dropped", "label=audio_capture:other_audio:refused_drain"}), 1U);
  {
    const std::lock_guard<std::mutex> lock(captured_->mutex);
    EXPECT_TRUE(captured_->markers.empty());
  }

  publisher.submitFrame(makeMarkedFrame(2));
  connection->runAll();
  const std::lock_guard<std::mutex> lock(captured_->mutex);
  EXPECT_EQ(captured_->markers, (std::vector<int>{2}));
}

TEST_F(RefusedSdkCallAudioTrackPublisherTest, ARefusedUnpublishLeavesTheTrackPublishedAndLogsIt)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Manual, onlyOneSlot());
  auto publisher = std::make_unique<TrackPublisher>(
    *connection, makeSpec("other_audio:refused_unpublish", "lkros.audio.other.refused_unpublish"));
  publisher->capture(makeFrame());
  ASSERT_EQ(connection->state->published_audio_track_names.size(), 1U);
  takeTheOnlySlot(connection);

  publisher.reset();
  connection->runAll();

  EXPECT_TRUE(connection->state->unpublished_audio_track_names.empty());
  EXPECT_EQ(
    logs.countLines({"event=blocking_call_dropped", "label=audio_unpublish:lkros.audio.other.refused_unpublish"}), 1U);
}

}  // namespace
}  // namespace livekit_ros2_bridge::audio
