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
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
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
#include "rcutils/logging.h"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/zombie_test_support.hpp"
#include "utils/blocking_call_runner.hpp"

namespace livekit_ros2_bridge::audio
{

namespace
{

// How long a positive wait on another thread gets. Only a failing run pays for it.
constexpr auto kPositiveWait = std::chrono::seconds(10);

// How long a call that must stay blocked is watched. A short window can only miss a bug, never fail.
constexpr auto kBlockedWindow = std::chrono::milliseconds(200);

struct CloseProgress
{
  std::atomic<bool> started{false};
  std::atomic<bool> returned{false};
  std::atomic<bool> submit_returned{false};
};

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

  // The value of the last ` key=` field, up to the next space, in each line that has the severity
  // and every fragment; empty when the line lacks it.
  std::vector<std::string> fieldValues(
    int severity, std::initializer_list<const char *> fragments, const std::string & key) const
  {
    const std::lock_guard<std::mutex> lock(mutex());
    const std::string field_prefix = " " + key + "=";
    std::vector<std::string> values;
    for (const auto & record : records()) {
      if (record.severity != severity) {
        continue;
      }
      bool matches = true;
      for (const char * fragment : fragments) {
        matches = matches && record.line.find(fragment) != std::string::npos;
      }
      if (!matches) {
        continue;
      }
      const std::size_t field_start = record.line.rfind(field_prefix);
      if (field_start == std::string::npos) {
        values.emplace_back();
        continue;
      }
      const std::size_t value_start = field_start + field_prefix.size();
      values.push_back(record.line.substr(value_start, record.line.find(' ', value_start) - value_start));
    }
    return values;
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
  test_support::ScopedLogCapture logs;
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
  // The runner would log a failure that escaped the publisher's own catch; none may reach it.
  EXPECT_EQ(
    logs.countLines({"event=blocking_call_failed", "label=audio_unpublish:lkros.audio.other.unpublish_failure"}), 0U);
}

TEST(AudioTrackPublisherTest, PublishFailureIsNonFatalAndRetriesWhenTheInjectedClockPassesTheBackoff)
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
  auto publisher = std::make_unique<TrackPublisher>(
    connection,
    makeSpec("other_audio:backoff", "lkros.audio.other.backoff"),
    std::chrono::milliseconds(50),
    std::move(seams));

  EXPECT_NO_THROW(publisher->capture(makeFrame()));
  EXPECT_EQ(publish_attempts, 1);

  // Inside the backoff nothing is attempted, however many frames arrive.
  publisher->capture(makeFrame());
  clock.advance(std::chrono::milliseconds(49));
  publisher->capture(makeFrame());
  EXPECT_EQ(publish_attempts, 1);

  clock.advance(std::chrono::milliseconds(1));
  publisher->capture(makeFrame());
  EXPECT_EQ(publish_attempts, 2);

  publisher.reset();

  // The fake records the failed first publish and the retry; only the successful track is unpublished.
  EXPECT_EQ(
    connection.state->published_audio_track_names,
    (std::vector<std::string>{"lkros.audio.other.backoff", "lkros.audio.other.backoff"}));
  EXPECT_EQ(connection.state->unpublished_audio_track_names, (std::vector<std::string>{"lkros.audio.other.backoff"}));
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

  static livekit::AudioFrame makeMarkedFrameOfDuration(int marker, int milliseconds)
  {
    auto frame = makeFrame(48000, 1, 48 * milliseconds);
    frame.data().front() = static_cast<std::int16_t>(marker);
    return frame;
  }

  static livekit::AudioFrame makeTwentyMillisecondMarkedFrame(int marker)
  {
    return makeMarkedFrameOfDuration(marker, 20);
  }

  // Owned by the seam, so a task that outlives the test still has somewhere to write.
  const std::shared_ptr<CapturedFrames> captured_ = std::make_shared<CapturedFrames>();
};

class AudioTrackPublisherDurationQueueTest : public AudioTrackPublisherQueueTest,
                                             public ::testing::WithParamInterface<int>
{};

// The queue is capped by the audio it holds, not by a frame count, so the delay it adds stays the
// same whatever size of buffers the source delivers.
TEST_P(AudioTrackPublisherDurationQueueTest, QueueIsBoundedByTheDurationOfTheAudioItHolds)
{
  const int frame_milliseconds = GetParam();
  const int queued_frames = static_cast<int>(TrackPublisher::kMaxQueuedAudioDuration.count()) / frame_milliseconds;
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

  publisher.submitFrame(makeMarkedFrameOfDuration(1, frame_milliseconds));
  ASSERT_TRUE(first_capture_gate.waitEntered(1U, kPositiveWait)) << "the first capture never started";
  const int last_marker = queued_frames + 10;
  for (int marker = 2; marker <= last_marker; ++marker) {
    publisher.submitFrame(makeMarkedFrameOfDuration(marker, frame_milliseconds));
  }

  first_capture_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));
  std::vector<int> expected{1};
  for (int marker = last_marker - queued_frames + 1; marker <= last_marker; ++marker) {
    expected.push_back(marker);
  }
  const std::lock_guard<std::mutex> lock(captured_->mutex);
  EXPECT_EQ(captured_->markers, expected);
}

INSTANTIATE_TEST_SUITE_P(
  FrameDurations,
  AudioTrackPublisherDurationQueueTest,
  ::testing::Values(10, 20, 50),
  [](const ::testing::TestParamInfo<int> & info) { return std::to_string(info.param) + "Milliseconds"; });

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
  constexpr const char * kStartupStream = "stream_key=other_audio:startup_drops";

  publisher.submitFrame(makeTwentyMillisecondMarkedFrame(1));
  ASSERT_TRUE(publish_gate.waitEntered(1U, kPositiveWait)) << "the first publish never started";
  for (int marker = 2; marker <= kBurstFrames; ++marker) {
    publisher.submitFrame(makeTwentyMillisecondMarkedFrame(marker));
  }
  EXPECT_EQ(logs.countLines(RCUTILS_LOG_SEVERITY_WARN, {"event=audio_stream_frames_dropped", kStartupStream}), 0U);
  EXPECT_EQ(
    logs.fieldValues(RCUTILS_LOG_SEVERITY_INFO, {"event=audio_stream_frames_dropped", kStartupStream}, "count"),
    std::vector<std::string>{"1"});

  publish_gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kPositiveWait));
  publisher.submitFrame(makeTwentyMillisecondMarkedFrame(100));
  ASSERT_TRUE(capture_gate.waitEntered(1U, kPositiveWait)) << "the capture after the publish never started";
  for (int marker = 2; marker <= kBurstFrames; ++marker) {
    publisher.submitFrame(makeTwentyMillisecondMarkedFrame(marker));
  }

  EXPECT_EQ(logs.countLines(RCUTILS_LOG_SEVERITY_WARN, {"event=audio_stream_frames_dropped", kStartupStream}), 1U);
}

// A throwing capture_frame (the sink is backpressured) costs only that frame. It is a drop, not a
// pipeline failure, so nothing is restarted and later frames are still captured.
TEST_F(AudioTrackPublisherQueueTest, AFailingCaptureDropsTheFrameLogsItAndKeepsCapturing)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Thread);
  const test_support::TestClock test_clock;
  TrackPublisher::Seams seams;
  seams.now = test_clock.now();
  seams.capture_frame = [captured = captured_](livekit::AudioSource &, const livekit::AudioFrame & frame) {
    const int marker = frame.data().front();
    {
      const std::lock_guard<std::mutex> lock(captured->mutex);
      captured->markers.push_back(marker);
    }
    if (marker <= 3) {
      throw std::runtime_error("sink backpressured");
    }
  };
  TrackPublisher publisher(
    *connection,
    makeSpec("other_audio:capture_failure", "lkros.audio.other.capture_failure"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));
  const auto submit_and_drain = [&publisher, &connection](int marker) {
    EXPECT_NO_THROW(publisher.submitFrame(makeMarkedFrame(marker)));
    return connection->blockingCalls()->waitIdle(kPositiveWait);
  };

  ASSERT_TRUE(submit_and_drain(1));
  ASSERT_TRUE(submit_and_drain(2));
  EXPECT_EQ(
    logs.countLines(
      {"event=audio_stream_capture_failed_drop", "stream_key=other_audio:capture_failure", "sink backpressured"}),
    1U);

  test_clock.advance(std::chrono::seconds(1));
  ASSERT_TRUE(submit_and_drain(3));
  EXPECT_EQ(
    logs.countLines(
      {"event=audio_stream_capture_failed_drop", "stream_key=other_audio:capture_failure", "sink backpressured"}),
    2U);

  ASSERT_TRUE(submit_and_drain(4));
  EXPECT_EQ(logs.countLines({"event=audio_stream_capture_failed ", "stream_key=other_audio:capture_failure"}), 0U);
  const std::lock_guard<std::mutex> lock(captured_->mutex);
  EXPECT_EQ(captured_->markers, (std::vector<int>{1, 2, 3, 4}));
}

// A frame queued while close() starts must be counted: close() waits for the submit holding the
// submit mutex, then drops the frame it queued. The wait is observed over a short window.
TEST_F(AudioTrackPublisherQueueTest, FrameQueuedWhileCloseRunsIsCountedAsDropped)
{
  test_support::ScopedLogCapture logs;
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  const test_support::Gate queued_gate = makeGate();
  TrackPublisher::Seams seams;
  seams.after_submit_queued = [queued_gate]() { queued_gate.pass(); };
  seams.capture_frame = [captured = captured_](livekit::AudioSource &, const livekit::AudioFrame & frame) {
    const std::lock_guard<std::mutex> lock(captured->mutex);
    captured->markers.push_back(frame.data().front());
  };
  auto publisher = std::make_unique<TrackPublisher>(
    *connection,
    makeSpec("other_audio:queued_close", "lkros.audio.other.queued_close"),
    TrackPublisher::kDefaultPublishRetryInterval,
    std::move(seams));
  const auto progress = std::make_shared<CloseProgress>();
  // The threads own what they use, so one that outlives a failed test cannot touch freed state.
  std::thread([raw_publisher = publisher.get(),
               frame = makeMarkedFrame(1),
               progress,
               owned_connection = connection]() mutable {
    raw_publisher->submitFrame(std::move(frame));
    progress->submit_returned = true;
  }).detach();

  if (!queued_gate.waitEntered(1U, kPositiveWait)) {
    queued_gate.open();
    const bool submit_finished =
      test_support::waitUntil([&]() { return progress->submit_returned.load(); }, kPositiveWait);
    if (!submit_finished) {
      (void)publisher.release();
    }
    FAIL() << "submitFrame never reached the seam";
  }
  std::thread([owned_connection = connection, progress, owned_publisher = std::move(publisher)]() mutable {
    progress->started = true;
    owned_publisher.reset();
    progress->returned = true;
  }).detach();
  const bool close_started = test_support::waitUntil([&]() { return progress->started.load(); }, kPositiveWait);
  const bool returned_while_submit_held =
    test_support::waitUntil([&]() { return progress->returned.load(); }, kBlockedWindow);
  queued_gate.open();
  const bool closed = test_support::waitUntil([&]() { return progress->returned.load(); }, kPositiveWait);
  const bool submit_finished =
    test_support::waitUntil([&]() { return progress->submit_returned.load(); }, kPositiveWait);
  (void)connection->runAll();

  EXPECT_TRUE(close_started);
  EXPECT_FALSE(returned_while_submit_held) << "close() returned while a submit held the submit mutex";
  EXPECT_TRUE(closed);
  EXPECT_TRUE(submit_finished);
  EXPECT_EQ(
    logs.fieldValues({"event=audio_stream_frames_dropped", "stream_key=other_audio:queued_close"}, "count"),
    std::vector<std::string>{"1"});
  EXPECT_TRUE(connection->state->published_audio_track_names.empty());
  const std::lock_guard<std::mutex> lock(captured_->mutex);
  EXPECT_TRUE(captured_->markers.empty());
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

  EXPECT_EQ(
    logs.fieldValues({"event=audio_stream_frames_dropped", "stream_key=other_audio:refused_drain"}, "count"),
    std::vector<std::string>{"1"});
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
