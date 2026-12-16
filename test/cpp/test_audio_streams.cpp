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
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "audio/gstreamer_pipeline.hpp"
#include "audio/gstreamer_stream.hpp"
#include "audio/pipeline_description.hpp"
#include "audio/track_publisher.hpp"
#include "gtest/gtest.h"
#include "livekit/audio_frame.h"
#include "support/controlled_start_element.hpp"
#include "support/detached_task.hpp"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/zombie_test_support.hpp"
#include "utils/gstreamer_resources.hpp"
#include "utils/log_event.hpp"
#include "utils/scope_exit.hpp"

namespace livekit_ros2_bridge::audio
{

// Reaches the pipeline's callback counter, which a real start can't be made to race on demand.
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
    return pipeline.callback_state_.load();
  }
};

namespace
{

// LiveKit 1.6.0+ requires livekit::initialize() before constructing livekit::AudioSource; see ScopedLiveKitInit.
const test_support::ScopedLiveKitInit kLiveKitInit;

// How long a call that could deadlock, or a real pipeline step, gets before the test gives up on it.
// Only a failing run pays for it.
constexpr auto kHangTimeout = std::chrono::seconds(10);

// The interval the stream throttles its restart warnings to.
constexpr auto kLogThrottle = std::chrono::seconds(5);

// Expects `event` for `stream_key` logged at least once, first with count=1, and at most once per
// throttle interval since `started_at`; bounding by the elapsed time keeps this right on a slow run.
void expectThrottledEvent(
  const test_support::ScopedLogCapture & logs,
  const char * event,
  const char * stream_key,
  std::chrono::steady_clock::time_point started_at)
{
  const std::vector<std::string> counts = logs.fieldValues({event, stream_key}, "count");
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
  spec.stream_key = "other_audio:test";
  spec.track_name = "lkros.audio.other.test";
  spec.input = OtherInput{"test", "", ""};
  return spec;
}

PipelineCallbacks makeNoOpPipelineCallbacks()
{
  return PipelineCallbacks{
    []() { return false; },
    [](const livekit::AudioFrame &) {},
    [](const std::string &) {},
    [](const std::string &) {},
    [](const std::string &) {},
  };
}

void expectStartErrorContains(GStreamerPipeline & pipeline, const std::string & description, const char * fragment)
{
  try {
    pipeline.start(description);
    FAIL() << "Expected start to throw an error containing '" << fragment << "'";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find(fragment), std::string::npos) << "actual error: " << error.what();
  }
}

class AudioStreamTest : public test_support::RclcppTestSuite
{
protected:
  static void SetUpTestSuite()
  {
    utils::ensureGStreamerInitialized();
    RclcppTestSuite::SetUpTestSuite();
  }
};

TEST_F(AudioStreamTest, PipelineStartRejectsNamedNonAppSink)
{
  GStreamerPipeline pipeline(makeNoOpPipelineCallbacks());

  expectStartErrorContains(
    pipeline, "audiotestsrc is-live=true ! fakesink name=bridge_audio_sink", "must be a GstAppSink");
}

// A callback such as a new-sample handler can be running when a restart resumes the callbacks. Resuming
// must leave its count alone, or its end underflows the counter and every later sample is refused.
TEST_F(AudioStreamTest, ResumingCallbacksKeepsTheCountOfACallbackThatIsStillRunning)
{
  GStreamerPipeline pipeline(makeNoOpPipelineCallbacks());

  ASSERT_TRUE(GStreamerPipelineTestAccess::beginCallback(pipeline));
  GStreamerPipelineTestAccess::resumeCallbacks(pipeline);
  GStreamerPipelineTestAccess::endCallback(pipeline);

  EXPECT_EQ(GStreamerPipelineTestAccess::callbackState(pipeline), 0U);
  EXPECT_TRUE(GStreamerPipelineTestAccess::beginCallback(pipeline));
  GStreamerPipelineTestAccess::endCallback(pipeline);
}

// Without a pipeline there is nothing to stop, but a callback can still be running, so stop() must
// refuse new ones all the same.
TEST_F(AudioStreamTest, StoppingAPipelineWithoutAnActivePipelineStopsAdmittingCallbacks)
{
  GStreamerPipeline pipeline(makeNoOpPipelineCallbacks());

  pipeline.stop();

  EXPECT_FALSE(GStreamerPipelineTestAccess::beginCallback(pipeline));
}

TEST_F(AudioStreamTest, APipelineStillStartsAfterAStopWithoutAnActivePipeline)
{
  GStreamerPipeline pipeline(makeNoOpPipelineCallbacks());
  pipeline.stop();

  pipeline.start("audiotestsrc is-live=true ! appsink name=bridge_audio_sink");

  EXPECT_TRUE(pipeline.isActive());
  EXPECT_TRUE(GStreamerPipelineTestAccess::beginCallback(pipeline));
  GStreamerPipelineTestAccess::endCallback(pipeline);
  pipeline.stop();
}

TEST_F(AudioStreamTest, PipelineContainsNonStandardCallbackExceptions)
{
  std::mutex error_mutex;
  std::string capture_error;
  std::string failure_reason;
  PipelineCallbacks callbacks = makeNoOpPipelineCallbacks();
  // on_capture_failed also throws, so the exception reaches the new_sample catch;
  // the failed sample makes the pipeline post an error, which on_failed throws on.
  callbacks.on_frame = [](const livekit::AudioFrame &) { throw 42; };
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

  pipeline.start(buildPipelineDescription("audiotestsrc is-live=true", ""));
  const bool reported = test_support::waitUntil(
    [&]() {
      const std::lock_guard<std::mutex> lock(error_mutex);
      return !failure_reason.empty();
    },
    kHangTimeout);
  pipeline.stop();

  EXPECT_EQ(capture_error, std::string(kUnknownExceptionValue));
  EXPECT_TRUE(reported);
  EXPECT_NE(failure_reason, "eos");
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

TEST_F(AudioStreamTest, OtherAudioLifecycleIsIdempotent)
{
  StreamSpec spec = makeOtherSpec();
  spec.input = OtherInput{"test", "audiotestsrc is-live=true wave=sine", ""};
  const auto harness = std::make_shared<OtherStreamHarness>(spec);

  const auto start_and_close_twice = [harness]() {
    EXPECT_NO_THROW(harness->stream.start());
    EXPECT_NO_THROW(harness->stream.close());
    EXPECT_NO_THROW(harness->stream.close());
  };

  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, start_and_close_twice)) << "the lifecycle did not finish.";
}

// A source that fails while the state change runs (missing file) is delivered
// through the sync bus handler on the calling thread. The failure path must not
// take the stream mutex_: start() has to return or throw promptly, and close()
// has to complete afterwards.
TEST_F(AudioStreamTest, StartWithUnavailableSourceDoesNotWedge)
{
  StreamSpec spec = makeOtherSpec();
  spec.input = OtherInput{"test", "filesrc location=/nonexistent/lkros_missing_source.mp3", ""};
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
TEST_F(AudioStreamTest, SourceThatStaysBrokenKeepsBeingRestarted)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  // The mode is process-wide, so put it back for later tests.
  const ScopeExit restore_mode([]() { ControlledStartElement::setMode(ControlledStartElement::Mode::Normal); });
  StreamSpec spec = makeOtherSpec();
  // About 100 ms of audio, then EOS: well after the restart that started it has returned.
  spec.input = OtherInput{
    "test",
    std::string("audiotestsrc is-live=true num-buffers=4 samplesperbuffer=1600 ! audio/x-raw,rate=48000 ! ") +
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
  const bool restarted_after_eos = test_support::waitUntil([&]() { return attempts() >= 3U; }, kHangTimeout);
  // From the next restart on, every start() throws.
  ControlledStartElement::setMode(ControlledStartElement::Mode::FailStart);
  const bool retried_failed_restart =
    restarted_after_eos && test_support::waitUntil([&]() { return attempts() >= 6U; }, kHangTimeout);
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  EXPECT_TRUE(restarted_after_eos) << "start attempts: " << attempts();
  EXPECT_TRUE(retried_failed_restart) << "start attempts: " << attempts();
  // Three EOS failures and at least two failed restarts, logged as one line each unless
  // the run took longer than a throttle interval.
  expectThrottledEvent(logs, "audio_stream_pipeline_recovery_scheduled", "stream_key=other_audio:test", started_at);
  expectThrottledEvent(logs, "audio_stream_restart_failed", "stream_key=other_audio:test", started_at);
}

// A failure that arrives while a restart's start() runs, without making it throw,
// lands while the restart callback runs. It must still lead to another restart.
TEST_F(AudioStreamTest, FailureDuringRestartLeadsToAnotherRestart)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::PostErrorOnStart);
  // The mode is process-wide, so put it back for later tests.
  const ScopeExit restore_mode([]() { ControlledStartElement::setMode(ControlledStartElement::Mode::Normal); });
  StreamSpec spec = makeOtherSpec();
  spec.input =
    OtherInput{"test", std::string("audiotestsrc is-live=true ! ") + ControlledStartElement::kFactoryName, ""};
  const auto harness = std::make_shared<OtherStreamHarness>(spec);
  const std::size_t attempts_before = ControlledStartElement::startAttempts();
  const auto attempts = [attempts_before]() { return ControlledStartElement::startAttempts() - attempts_before; };
  const auto start_stream = [harness]() { harness->stream.start(); };
  const auto close_stream = [harness]() { harness->stream.close(); };

  // The first start's failure schedules a restart; that restart's failure is the
  // one that lands during the callback.
  ASSERT_TRUE(test_support::finishesWithin(kHangTimeout, start_stream)) << "start() did not return.";
  const bool restarted_after_failed_restart = test_support::waitUntil([&]() { return attempts() >= 3U; }, kHangTimeout);
  EXPECT_TRUE(test_support::finishesWithin(kHangTimeout, close_stream)) << "close() did not return.";

  EXPECT_TRUE(restarted_after_failed_restart) << "start attempts: " << attempts();
}

TEST_F(AudioStreamTest, RealPipelineProducesMono48kFrames)
{
  std::mutex mutex;
  std::condition_variable condition;
  bool frame_captured = false;
  int sample_rate = 0;
  int channels = 0;

  PipelineCallbacks callbacks{
    []() { return false; },
    [&](const livekit::AudioFrame & frame) {
      std::lock_guard<std::mutex> lock(mutex);
      sample_rate = frame.sampleRate();
      channels = frame.numChannels();
      frame_captured = true;
      condition.notify_all();
    },
    [](const std::string &) {},
    [](const std::string &) {},
    [](const std::string &) {},
  };
  GStreamerPipeline pipeline(std::move(callbacks));

  pipeline.start(
    "audiotestsrc is-live=true wave=sine ! audioconvert ! audioresample ! "
    "audio/x-raw,format=S16LE,channels=1,rate=48000 ! appsink name=bridge_audio_sink sync=false drop=true "
    "max-buffers=1");

  std::unique_lock<std::mutex> lock(mutex);
  const bool captured = condition.wait_for(lock, kHangTimeout, [&]() { return frame_captured; });
  lock.unlock();
  pipeline.stop();

  ASSERT_TRUE(captured) << "no audio frame captured from the real pipeline";
  EXPECT_EQ(sample_rate, 48000);
  EXPECT_EQ(channels, 1);
}

// Production wiring: TrackPublisher::create() starts a real GStreamer pipeline whose callbacks feed
// the publisher, over a fake connection that runs its blocking calls on real threads. A held SDK
// call blocks only the thread that runs it, as in production.
class StuckAudioSdkTest : public test_support::ZombieSafeFixture
{
protected:
  static constexpr char kTrackName[] = "lkros.audio.other.stuck";
  static constexpr char kSineSource[] = "audiotestsrc is-live=true wave=sine";
  // About 130 ms of audio, then EOS, so the stream restarts on its own.
  static constexpr char kEndingSource[] =
    "audiotestsrc is-live=true num-buffers=4 samplesperbuffer=1600 ! audio/x-raw,rate=48000 ! lkroscontrolledstart";

  static void SetUpTestSuite()
  {
    utils::ensureGStreamerInitialized();
    rclcpp_init_.emplace();
  }

  static void TearDownTestSuite()
  {
    rclcpp_init_.reset();
  }

  void SetUp() override
  {
    connection_ = makeConnection(FakeSpawnMode::Thread);
    publish_gate_ = makeGate();
    capture_gate_ = makeGate();
    // Never closed: it only counts the unpublish calls that arrive.
    unpublish_events_ = makeGate();
    unpublish_events_.open();
    connection_->state->unpublish_audio_track_hook = [gate = unpublish_events_](const std::string &) { gate.pass(); };
  }

  void TearDown() override
  {
    // Release every held call before the publisher goes, so a failed test cannot hang here.
    publish_gate_.open();
    capture_gate_.open();
    publisher_.reset();
    ZombieSafeFixture::TearDown();
  }

  void holdPublishes()
  {
    connection_->state->publish_audio_track_hook = [gate = publish_gate_](const std::string &) { gate.pass(); };
  }

  void holdCaptures()
  {
    seams_.capture_frame = [gate = capture_gate_](livekit::AudioSource &, const livekit::AudioFrame &) { gate.pass(); };
  }

  void startPublisher(const std::string & source_fragment)
  {
    StreamSpec spec;
    spec.stream_key = "other_audio:stuck";
    spec.track_name = kTrackName;
    spec.input = OtherInput{"test", source_fragment, ""};
    publisher_ = TrackPublisher::create(
      *connection_, std::move(spec), TrackPublisher::kDefaultPublishRetryInterval, std::move(seams_));
  }

  // Destroys the publisher on its own thread; false when that did not finish in time. The task also owns
  // the connection the publisher borrows, so an abandoned one cannot outlive it.
  bool closesWithin(std::shared_ptr<TrackPublisher> publisher) const
  {
    return test_support::finishesWithin(
      kHangTimeout,
      [owned_publisher = std::move(publisher), owned_connection = connection_]() mutable { owned_publisher.reset(); });
  }

  // Waits for the blocking-call jobs to finish, which also makes the fake's records safe to read.
  bool waitForQuiescence()
  {
    return connection_->blockingCalls()->waitIdle(kHangTimeout);
  }

  static std::size_t startAttemptsSince(std::size_t attempts_before)
  {
    return test_support::ControlledStartElement::startAttempts() - attempts_before;
  }

  std::shared_ptr<FakeRoomConnection> connection_;
  std::shared_ptr<TrackPublisher> publisher_;
  TrackPublisher::Seams seams_;
  test_support::Gate publish_gate_;
  test_support::Gate capture_gate_;
  test_support::Gate unpublish_events_;

private:
  inline static std::optional<test_support::ScopedRclcppInit> rclcpp_init_;
};

TEST_F(StuckAudioSdkTest, CloseReturnsWhilePublishIsStuckAndTheLateTrackIsDiscardedOnce)
{
  holdPublishes();
  startPublisher(kSineSource);
  ASSERT_TRUE(publish_gate_.waitEntered(1U, kHangTimeout)) << "the publish never started";

  ASSERT_TRUE(closesWithin(std::move(publisher_))) << "close() waited for the stuck publish.";
  // The publish has not returned, so there is no track to unpublish yet.
  EXPECT_EQ(unpublish_events_.enteredCount(), 0U);

  publish_gate_.open();
  ASSERT_TRUE(unpublish_events_.waitEntered(1U, kHangTimeout)) << "the late track was never unpublished";
  ASSERT_TRUE(waitForQuiescence());
  EXPECT_EQ(connection_->state->published_audio_track_names, (std::vector<std::string>{kTrackName}));
  EXPECT_EQ(connection_->state->unpublished_audio_track_names, (std::vector<std::string>{kTrackName}));
}

TEST_F(StuckAudioSdkTest, CloseReturnsWhileCaptureIsStuckAndUnpublishesOnce)
{
  holdCaptures();
  startPublisher(kSineSource);
  ASSERT_TRUE(capture_gate_.waitEntered(1U, kHangTimeout)) << "no frame reached the source";

  ASSERT_TRUE(closesWithin(std::move(publisher_))) << "close() waited for the stuck capture.";
  // The unpublish runs on its own job, so it does not wait for the stuck capture either.
  ASSERT_TRUE(unpublish_events_.waitEntered(1U, kHangTimeout)) << "the unpublish waited for the stuck capture";

  capture_gate_.open();
  ASSERT_TRUE(waitForQuiescence());
  EXPECT_EQ(connection_->state->published_audio_track_names, (std::vector<std::string>{kTrackName}));
  EXPECT_EQ(connection_->state->unpublished_audio_track_names, (std::vector<std::string>{kTrackName}));
}

// A throwing capture_frame is a dropped frame, not a pipeline failure: the stream keeps running and
// is never restarted, however many frames fail.
TEST_F(StuckAudioSdkTest, AFailingCaptureDoesNotRestartThePipeline)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  const ScopeExit restore_mode([]() { ControlledStartElement::setMode(ControlledStartElement::Mode::Normal); });
  const auto failed_captures = std::make_shared<std::atomic<int>>(0);
  seams_.capture_frame = [failed_captures](livekit::AudioSource &, const livekit::AudioFrame &) {
    ++*failed_captures;
    throw std::runtime_error("sink backpressured");
  };
  const std::size_t attempts_before = ControlledStartElement::startAttempts();

  startPublisher(std::string(kSineSource) + " ! audio/x-raw,rate=48000 ! lkroscontrolledstart");
  // Far longer than the stream's restart delay, so a restart caused by a failed capture would show.
  constexpr int kFailedCaptures = 30;
  ASSERT_TRUE(test_support::waitUntil([&]() { return failed_captures->load() >= kFailedCaptures; }, kHangTimeout))
    << "captures seen: " << failed_captures->load();

  EXPECT_EQ(startAttemptsSince(attempts_before), 1U);
  EXPECT_TRUE(closesWithin(std::move(publisher_))) << "close() did not return.";
}

enum class StuckCall
{
  Publish,
  Capture
};

class StuckAudioSdkRestartTest : public StuckAudioSdkTest, public ::testing::WithParamInterface<StuckCall>
{};

TEST_P(StuckAudioSdkRestartTest, PipelineRestartsAfterEosWhileTheCallIsStuck)
{
  using test_support::ControlledStartElement;
  ControlledStartElement::registerFactory();
  ControlledStartElement::setMode(ControlledStartElement::Mode::Normal);
  const ScopeExit restore_mode([]() { ControlledStartElement::setMode(ControlledStartElement::Mode::Normal); });
  const bool hold_publish = GetParam() == StuckCall::Publish;
  if (hold_publish) {
    holdPublishes();
  } else {
    holdCaptures();
  }
  const std::size_t attempts_before = ControlledStartElement::startAttempts();

  startPublisher(kEndingSource);
  const test_support::Gate & stuck_gate = hold_publish ? publish_gate_ : capture_gate_;
  ASSERT_TRUE(stuck_gate.waitEntered(1U, kHangTimeout)) << "the call never started";

  // The restart stops the old pipeline, which must not wait for the stuck call.
  const bool restarted =
    test_support::waitUntil([&]() { return startAttemptsSince(attempts_before) >= 2U; }, kHangTimeout);
  EXPECT_TRUE(restarted) << "start attempts: " << startAttemptsSince(attempts_before);
  EXPECT_TRUE(closesWithin(std::move(publisher_))) << "close() did not return.";
}

INSTANTIATE_TEST_SUITE_P(
  StuckCalls,
  StuckAudioSdkRestartTest,
  ::testing::Values(StuckCall::Publish, StuckCall::Capture),
  [](const ::testing::TestParamInfo<StuckCall> & info) {
    return info.param == StuckCall::Publish ? std::string("Publish") : std::string("Capture");
  });

}  // namespace

}  // namespace livekit_ros2_bridge::audio
